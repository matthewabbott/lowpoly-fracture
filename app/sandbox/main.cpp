// SPDX-License-Identifier: MIT
// lowpoly-fracture sandbox: smash, blow up and grab a low-poly world.
//
// Interactive:  sandbox --scene town
// Automation:   sandbox --scene walls --script scripts/walls_demo.txt --frames 300 --screenshot shot.png --hash-log h.txt
//               (--screenshot-at 60,120 saves shot_0060.png and shot_0120.png; --dump 120:state.json the state as JSON)
//
// Co-op:        sandbox --scene track --host 7777     and   sandbox --scene track --join 192.168.1.20:7777
//               (lockstep, app/net: the host keeps the clock; each player's commands apply --input-delay ticks later,
//               4 by default; V takes a free car or mech, or leaves it; a desync stops both and names what differs)
//
// Agents:       sandbox --scene track --control 0 --paused --background   (control.h; tools/coop.py launches these)
//               a loopback port taking one request a line (keys, step, turn, shot, state), answering with JSON
//
// The simulation runs at a fixed 60 Hz. With --frames it advances exactly one tick per rendered frame, so scripted
// runs are independent of machine speed and their hash logs are comparable across runs. In co-op, --frames N runs
// until the host has sent N ticks and both have stepped them. Under --control the clock is the agent's: held, it
// steps only what step and turn ask for.

#include "control.h"
#include "drive.h"
#include "math3d.h"
#include "renderer.h"

#include "dump.h"
#include "lockstep.h"
#include "lpf/lplab.h"
#include "scenes.h"
#include "script.h"
#include "unattended.h"

#include "imgui.h"
#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_glue.h"
#include "sokol_imgui.h"
#include "sokol_log.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

extern "C" void Sandbox_PlaceWindow( int x, int y ); // sokol_impl.c
extern "C" void lpSetDefaultPhysics( int physics ); // src/world.h: --physics integer

namespace
{

// The tools are the replay scripts' (scenes/script.h), in their order, then the grab
enum Tool
{
	ToolRifle = lp_toolRifle,
	ToolGrenade = lp_toolGrenade,
	ToolCannon = lp_toolCannon,
	ToolHammer = lp_toolHammer,
	ToolBall = lp_toolBall,
	ToolFlask = lp_toolFlask,
	ToolPull = lp_toolCount,
	ToolSword, // press, turn the view (the mouse turns it while pressed), release: a stroke (scenes/script.h)
	ToolAxe,   // a blow where the aim hits within 3 m
	ToolBlower, // held: the leaf blower (lpWorld_Blow) from just below the eye along the aim, dust along its cone
	ToolCount
};

const char* kToolNames[ToolCount] = { "Rifle", "Grenade", "Cannon blast", "Sledgehammer", "Cannonball", "Volatile flask",
									  "Grab / pull",  "Sword", "Axe", "Leaf blower" };

lpVec3 ToLp( V3 v )
{
	return lpVec3{ v.x, v.y, v.z };
}

struct Options
{
	int scene = lp_sceneWall;
	int workers = 4;
	int frames = 0; // 0 = interactive
	std::string screenshot;
	std::vector<int> shotsAt; // --screenshot-at: frames to save (numbered), instead of only the last
	std::vector<std::pair<int64_t, std::string>> dumps; // --dump tick:path, the state after that tick's step as JSON
	std::string script;
	std::string record;
	std::string hashLog;
	int bombard = 0;
	float fragmentScale = 1.0f;
	float finer = -1.0f; // --finer s: lpWorldDef.finerFragments (-1: the default, 1)
	int fullJobs = -1; // --full-jobs N: lpWorldDef.fullFractureJobsPerStep (-1: the default)
	int maxDebris = 400;
	int rest = 0; // --rest N: N rocks laid at rest over the scene, static (the render cost of resting pieces: floor-caps.md)
	float renderScale = 1.0f;
	bool vsync = true;
	bool hideUi = false;
	int inputDelay = -1; // ticks every command of this player's waits before it applies (-1: 0 alone, 4 in co-op)
	int hostPort = -1;	 // co-op: host on this port (0: any free one)
	bool hostLoopback = false; // --host 127.0.0.1:port: listen on loopback only
	std::string joinHost; // co-op: join this host
	int joinPort = 7777;
	int peers = 1; // co-op: the players to wait for (the host's)
	bool follow = false; // the camera chases the vehicle or the rig this player's commands drive (else the scene's first rig)
	bool haveCamera = false;
	float camera[5] = {};
	int width = 1600;
	int height = 900;
	int controlPort = -1;	  // --control: an agent drives this sandbox through a loopback port (control.h); 0: any free one
	bool startPaused = false; // --paused: the clock starts held
	bool allowInput = false;  // --allow-input: real keys and mouse still count under --control
	bool background = false;  // --background: the window opens without taking focus
	bool haveWindowPos = false;
	int windowPos[2] = {};
};

// A control request (control.h) waiting for ticks to be stepped
struct Waiting
{
	bool everyone; // every machine has stepped to `target` (step and turn), or this one has (wait)
	int id;
	int64_t target;
};

// A screenshot asked for, taken after the next frame is drawn
struct Shot
{
	int id;
	std::string path;
	bool ui;
};

// A player's turn: ready for `ticks` more once every player is
struct Turn
{
	int id;
	int peer;
	int ticks;
};

struct App
{
	Options opt;
	lpWorld* world = nullptr;
	int64_t tick = 0;
	double accumulator = 0.0;
	bool paused = false;

	V3 camPos = { 0.0f, 2.0f, 8.0f };
	float yaw = 0.0f;
	float pitch = 0.0f;
	bool looking = false;
	bool keys[512] = {};
	float moveSpeed = 8.0f;

	int tool = ToolGrenade;
	bool firing = false;
	int fireCooldown = 0;

	// the script's next command to submit, and the number of this player's next live command (after any script's)
	int scriptNext = 0;
	uint32_t seq = 0x80000000u;
	// driving: the vehicle the keys drive here
	int driving = -1;
	lpVehicleControl sent = {};
	// walking: likewise for a rig
	int walking = -1;
	lpRigControl walkSent = {};
	// its arms: the leg F strikes with (-1: none)
	int striking = -1;
	// V asks for a car or a rig; the world decides whose it is once that tick applies (another player may ask too)
	int64_t claimTick = -1;
	std::string notice; // the last such answer that was no

	// grab tool
	int grabPiece = -1;
	uint32_t grabGeneration = 0;
	V3 grabLocal = {};
	float grabDistance = 5.0f;
	V3 swordAim = {}; // the sword's aim when pressed

	lpScript script = {};
	FILE* recordFile = nullptr;
	FILE* hashFile = nullptr;

	// co-op (app/net): the session, its sockets, and this machine's peer (0: the host, or playing alone)
	lpLockstep* lockstep = nullptr;
	lpTcp* listener = nullptr;
	std::vector<lpTcp*> links;
	lpFault* fault = nullptr; // a joiner's link to the host, delayed or stalled on request (net.h)
	int peer = 0;
	bool titled = false; // the window's title names this player

	// agent control (control.h): the ticks a held clock may still step, and the requests waiting
	bool control = false;
	int64_t budget = 0;
	std::vector<Waiting> waits;
	std::vector<Shot> shots;
	std::vector<Turn> turns;

	std::vector<Particle> particles;
	std::vector<Particle> drawn; // particles plus rope segments, rebuilt each frame
	RenderSettings rs;
	bool showUi = true;
	bool showLinks = false; // overlay: every link, coloured by how close it is to its limit
	lpMat4 viewProj = {};
	int frame = 0;
	bool wantScreenshot = false;
	int screenshotCounter = 0;

	float stepMs = 0.0f;
	float frameMs = 0.0f;
	float renderMs = 0.0f;
	lpStats last = {};
	uint64_t lastHash = 0;
	bool quitting = false;
	double sumFrameMs = 0.0;
	double sumStepMs = 0.0;
	double sumRenderMs = 0.0;
	double sumPrepareMs = 0.0;
	float maxFrameMs = 0.0f;
};

App app;

V3 Forward()
{
	return { sinf( app.yaw ) * cosf( app.pitch ), sinf( app.pitch ), -cosf( app.yaw ) * cosf( app.pitch ) };
}

void SetSceneCamera( int scene )
{
	app.pitch = -0.1f;
	app.yaw = 0.0f;
	switch ( scene )
	{
		case lp_sceneWall:
			app.camPos = { 0.0f, 2.2f, 8.0f };
			break;
		case lp_sceneHouse:
			app.camPos = { 2.0f, 3.2f, 8.0f };
			app.pitch = -0.15f;
			break;
		case lp_sceneTown:
			app.camPos = { -40.0f, 6.0f, 2.0f };
			app.yaw = 0.5f * 3.14159265f;
			app.pitch = -0.12f;
			break;
		case lp_sceneTower:
			app.camPos = { 0.0f, 4.0f, 12.0f };
			app.pitch = 0.2f;
			break;
		case lp_scenePile:
			app.camPos = { 0.0f, 6.0f, 10.0f };
			app.pitch = -0.3f;
			break;
		case lp_sceneLumber:
			app.camPos = { 0.0f, 2.0f, 3.0f };
			app.pitch = -0.12f;
			break;
		case lp_sceneRuins:
			app.camPos = { 2.0f, 3.0f, 8.0f };
			app.pitch = -0.08f;
			break;
		case lp_sceneYard:
			app.camPos = { -1.3f, 2.8f, 3.5f };
			app.pitch = -0.1f;
			break;
		case lp_sceneKeep:
			app.camPos = { 0.0f, 7.0f, 19.0f };
			app.pitch = -0.02f;
			break;
		case lp_sceneTrack:
			app.camPos = { 0.0f, 22.0f, 78.0f };
			app.pitch = -0.3f;
			break;
		case lp_sceneMech:
			app.camPos = { -9.0f, 6.0f, -32.0f };
			app.yaw = 0.95f * 3.14159265f;
			app.pitch = -0.2f;
			break;
		case lp_sceneContraption:
			app.camPos = { 0.0f, 7.5f, 9.0f };
			app.pitch = -0.65f;
			break;
		case lp_sceneOverpass:
			app.camPos = { 26.0f, 12.0f, 24.0f };
			app.yaw = -0.25f * 3.14159265f;
			app.pitch = -0.3f;
			break;
		default:
			break;
	}
	if ( app.opt.haveCamera )
	{
		app.camPos = { app.opt.camera[0], app.opt.camera[1], app.opt.camera[2] };
		app.yaw = app.opt.camera[3] * 3.14159265f / 180.0f;
		app.pitch = app.opt.camera[4] * 3.14159265f / 180.0f;
	}
}

void DestroyWorld()
{
	if ( app.world != nullptr )
	{
		lpDestroyWorld( app.world );
		app.world = nullptr;
	}
}

// --rest N: N stone rocks of the bench's rain (0.2 to 0.45 m, 12-point hulls) on a 0.5 m grid about (5, 0, 0), anchored
// and static: drawn as N resting pieces are, one body each, and nothing to simulate
void AddRestingRocks( lpWorld* world, int count )
{
	uint64_t rng = 11u;
	auto unit = [&rng]() {
		rng = rng * 6364136223846793005ull + 1442695040888963407ull;
		uint32_t x = (uint32_t)( ( ( rng >> 18u ) ^ rng ) >> 27u ), rot = (uint32_t)( rng >> 59u );
		return (float)( ( ( x >> rot ) | ( x << ( ( 0u - rot ) & 31u ) ) ) >> 8 ) * ( 1.0f / 16777216.0f );
	};
	int side = 1;
	while ( side * side < count )
	{
		++side;
	}
	for ( int n = 0; n < count; ++n )
	{
		lpVec3 pts[12];
		float size = 0.1f + 0.125f * unit(), low = 0.0f;
		for ( int i = 0; i < 12; ++i )
		{
			float r[4];
			for ( int k = 0; k < 4; ++k )
			{
				r[k] = unit();
			}
			lpVec3 d = lpNormalize( lpVec3{ r[0] - 0.5f, r[1] - 0.5f, r[2] - 0.5f } );
			pts[i] = lpMulSV( size * ( 0.8f + 0.4f * r[3] ), d );
			low = pts[i].y < low ? pts[i].y : low;
		}
		lpPartDef part = lpDefaultPartDef();
		part.points = pts;
		part.pointCount = 12;
		part.material = lp_stone;
		part.color = 0x9a958cu;
		part.anchored = true;
		lpObjectDef def = lpDefaultObjectDef();
		def.transform.p = lpPos{ 5.0f + 0.5f * ( (float)( n % side ) - 0.5f * (float)( side - 1 ) ), 0.001f - low,
								 0.5f * ( (float)( n / side ) - 0.5f * (float)( side - 1 ) ) };
		def.isStatic = true;
		def.parts = &part;
		def.partCount = 1;
		lpCreateObject( world, &def );
	}
}

void LoadScene( int scene )
{
	DestroyWorld();
	lpWorldDef ld = lpDefaultWorldDef();
	ld.fragmentScale = app.opt.fragmentScale;
	ld.finerFragments = app.opt.finer >= 0.0f ? app.opt.finer : ld.finerFragments;
	ld.fullFractureJobsPerStep = app.opt.fullJobs >= 0 ? app.opt.fullJobs : ld.fullFractureJobsPerStep;
	ld.maxFullDebris = app.opt.maxDebris;
	ld.workerCount = app.opt.workers;
	ld.debugLog = getenv( "LPF_DEBUG" ) != nullptr;
	app.world = lpCreateWorld( &ld );
	lpBuildScene( app.world, scene );
	AddRestingRocks( app.world, app.opt.rest );

	app.opt.scene = scene;
	app.tick = 0;
	app.accumulator = 0.0;
	app.scriptNext = 0;
	app.driving = -1;
	app.sent = {};
	app.walking = -1;
	app.walkSent = {};
	app.striking = -1;
	app.particles.clear();
	Renderer_Reset();
	SetSceneCamera( scene );
}

void LoadScript( const std::string& path )
{
	if ( lpScriptLoad( &app.script, path.c_str() ) )
	{
		printf( "script: %d commands from %s\n", app.script.count, path.c_str() );
	}
}

// A command of this player's: it applies after the input delay (a recording writes what the world applied). In
// co-op it goes through the host, stamped there with this machine's peer.
void Submit( lpCommand c )
{
	if ( app.lockstep != nullptr )
	{
		lpLockstep_Command( app.lockstep, &c );
		return;
	}
	c.tick = app.tick + app.opt.inputDelay;
	c.peer = 0;
	c.seq = app.seq++;
	lpWorld_Submit( app.world, &c );
}

// The vehicle and the rig this player's commands drive (-1: none): the scene's drivers leave them alone
int ControlledVehicle()
{
	for ( int v = 0; v < lpWorld_GetVehicleCapacity( app.world ); ++v )
	{
		if ( lpWorld_GetVehicleState( app.world, v ).controller == app.peer )
		{
			return v;
		}
	}
	return -1;
}

int ControlledRig()
{
	for ( int r = 0; r < lpWorld_GetRigCapacity( app.world ); ++r )
	{
		if ( lpWorld_GetRigState( app.world, r ).controller == app.peer )
		{
			return r;
		}
	}
	return -1;
}

// The limb of the walked rig whose claw holds something (-1: none)
int GripLimb()
{
	int limbs = app.walking >= 0 ? lpWorld_GetRigState( app.world, app.walking ).limbCount : 0;
	for ( int k = 0; k < limbs; ++k )
	{
		if ( lpWorld_GetLimbState( app.world, app.walking, k ).grip >= 0 )
		{
			return k;
		}
	}
	return -1;
}

// The keys drive `app.driving`: a control command whenever the controls change
void QueueDrive( const lpVehicleControl& control )
{
	lpCommand c = {};
	c.kind = lp_commandVehicleControl;
	c.vehicleControl.vehicle = app.driving;
	c.vehicleControl.control = control;
	Submit( c );
	app.sent = control;
}

// The keys walk `app.walking`: a control command whenever the controls change
void QueueWalk( const lpRigControl& control )
{
	lpCommand c = {};
	c.kind = lp_commandRigControl;
	c.rigControl.rig = app.walking;
	c.rigControl.control = control;
	Submit( c );
	app.walkSent = control;
}

void StrikeKey( bool down );

// The tick a command of this player's submitted now applies at
int64_t ApplyTick()
{
	return app.lockstep != nullptr ? (int64_t)lpWorld_GetTick( app.world ) + lpLockstep_GetDelay( app.lockstep ) : app.tick + app.opt.inputDelay;
}

// Lets go of a vehicle or a rig: anyone may take it then (and the scene's drivers do, until someone does)
void Release( int vehicle, int rig )
{
	lpCommand c = {};
	c.kind = lp_commandRelease;
	c.release.vehicle = vehicle;
	c.release.rig = rig;
	Submit( c );
}

// V: get into the nearest vehicle or rig, or out of the one being driven (a car brakes and parks, a rig stands)
void ToggleDriving()
{
	if ( app.driving >= 0 )
	{
		lpVehicleControl park = {};
		park.brake = 1.0f;
		park.handbrake = true;
		QueueDrive( park );
		Release( app.driving, -1 );
		app.driving = -1;
		return;
	}
	if ( app.walking >= 0 )
	{
		QueueWalk( lpRigControl{} );
		StrikeKey( false ); // a striking leg steps back; a claw keeps its grip
		Release( -1, app.walking );
		app.walking = -1;
		return;
	}
	float rigDistance = 0.0f;
	int rig = Walk_Nearest( app.world, app.camPos, 25.0f, app.peer, &rigDistance ); // free, or this player's already
	int car = Drive_Nearest( app.world, app.camPos, rig >= 0 ? rigDistance : 25.0f, app.peer );
	if ( car < 0 && rig < 0 )
	{
		app.notice = "tick " + std::to_string( app.tick ) + ": V found nothing free within 25 m of the camera";
		return;
	}
	if ( car >= 0 )
	{
		app.driving = car;
		QueueDrive( lpVehicleControl{} );
	}
	else
	{
		app.walking = rig;
		QueueWalk( lpRigControl{} );
	}
	app.claimTick = ApplyTick();
	app.notice.clear();
}

// Once a claim's tick has applied, the world says whose the car or rig is: another player's command for it may have
// come first on that tick (commands apply in peer order). If so, this window lets go and says so.
void SettleClaim()
{
	if ( (int64_t)lpWorld_GetTick( app.world ) <= app.claimTick )
	{
		return;
	}
	int owner = app.driving >= 0 ? lpWorld_GetVehicleState( app.world, app.driving ).controller
								  : ( app.walking >= 0 ? lpWorld_GetRigState( app.world, app.walking ).controller : app.peer );
	if ( owner != app.peer )
	{
		char text[96];
		const char* what = app.driving >= 0 ? "car" : "rig";
		int index = app.driving >= 0 ? app.driving : app.walking;
		if ( owner >= 0 )
		{
			snprintf( text, sizeof( text ), "tick %lld: %s %d went to peer %d first", (long long)app.tick, what, index, owner );
		}
		else
		{
			snprintf( text, sizeof( text ), "tick %lld: %s %d could not be taken (wrecked?)", (long long)app.tick, what, index );
		}
		app.notice = text;
		printf( "%s\n", text );
		app.driving = -1;
		app.walking = -1;
	}
	app.claimTick = INT64_MAX; // settled
}

void QueueReach( int limb, bool active, V3 point )
{
	lpCommand c = {};
	c.kind = lp_commandLimbTarget;
	c.limbTarget.rig = app.walking;
	c.limbTarget.limb = limb;
	c.limbTarget.active = active;
	c.limbTarget.point = ToLp( point );
	Submit( c );
}

// F held: the walked rig strikes at what the crosshair is on, with the leg nearest it; let go, the leg steps back into
// the gait (unless its claw holds something: G lets go)
void StrikeKey( bool down )
{
	if ( app.walking < 0 )
	{
		return;
	}
	int limb = -1;
	V3 point = {};
	int grip = GripLimb();
	if ( down && Walk_Aim( app.world, app.walking, app.camPos, Forward(), &limb, &point ) )
	{
		if ( app.striking >= 0 && app.striking != limb && grip < 0 )
		{
			QueueReach( app.striking, false, V3{} );
		}
		app.striking = grip >= 0 ? grip : limb;
		QueueReach( app.striking, true, point );
	}
	else if ( down == false && app.striking >= 0 && grip < 0 )
	{
		QueueReach( app.striking, false, V3{} );
		app.striking = -1;
	}
}

// G: the striking leg's claw grabs what it touches and lifts it; G again lets go, and the leg steps back into the gait
void ClawKey()
{
	if ( app.walking < 0 )
	{
		return;
	}
	lpCommand c = {};
	c.kind = lp_commandClaw;
	c.claw.rig = app.walking;
	c.claw.maxForce = 40000.0f; // the hexapod's claw
	c.claw.maxTorque = 15000.0f;
	c.claw.strength = 5000.0f;
	int grip = GripLimb();
	if ( grip >= 0 )
	{
		c.claw.limb = grip;
		c.claw.mode = lp_clawRelease;
		Submit( c );
		QueueReach( grip, false, V3{} );
		app.striking = -1;
		return;
	}
	lpLimbState st = app.striking >= 0 ? lpWorld_GetLimbState( app.world, app.walking, app.striking ) : lpLimbState{};
	if ( app.striking < 0 || st.touching < 0 )
	{
		return;
	}
	c.claw.limb = app.striking;
	c.claw.mode = lp_clawGrab;
	Submit( c );
	QueueReach( app.striking, true, V3{ (float)st.foot.x, (float)st.foot.y + 0.8f, (float)st.foot.z } );
}

void QueueFire()
{
	Submit( lpScriptToolCommand( app.tool, ToLp( app.camPos ), ToLp( Forward() ) ) );
}

// An axe's blow where the aim first hits within 3 m
void QueueAxe()
{
	V3 f = Forward();
	lpRayHit hit = lpWorld_CastRay( app.world, ToLp( app.camPos ), lpVec3{ 3.0f * f.x, 3.0f * f.y, 3.0f * f.z } );
	if ( hit.hit && hit.piece >= 0 )
	{
		Submit( lpScriptAxeCommand( lpVec3{ (float)hit.point.x, (float)hit.point.y, (float)hit.point.z }, ToLp( f ) ) );
	}
}

// Start holding whatever loose piece is under the crosshair
void BeginGrab()
{
	V3 f = Forward();
	lpVec3 origin = { app.camPos.x, app.camPos.y, app.camPos.z };
	lpRayHit hit = lpWorld_CastRay( app.world, origin, lpVec3{ 40.0f * f.x, 40.0f * f.y, 40.0f * f.z } );
	app.grabPiece = -1;
	if ( hit.hit && hit.piece >= 0 )
	{
		app.grabPiece = hit.piece;
		app.grabGeneration = hit.pieceGeneration;
		lpVec3 local = lpWorld_ToBodyFrame( app.world, hit.piece, hit.point );
		app.grabLocal = { local.x, local.y, local.z };
		V3 p = { (float)hit.point.x, (float)hit.point.y, (float)hit.point.z };
		app.grabDistance = sqrtf( Dot( p - app.camPos, p - app.camPos ) );
	}
}

// While held, one pull command per tick toward the point in front of the camera
void QueueGrab()
{
	if ( app.grabPiece < 0 )
	{
		return;
	}
	lpPieceInfo info = lpWorld_GetPieceInfo( app.world, app.grabPiece );
	if ( info.body < 0 || info.generation != app.grabGeneration )
	{
		app.grabPiece = -1;
		return;
	}
	V3 target = app.camPos + app.grabDistance * Forward();
	lpCommand c = {};
	c.kind = lp_commandPull;
	c.pull.piece = app.grabPiece;
	c.pull.generation = app.grabGeneration;
	c.pull.localPoint = ToLp( app.grabLocal );
	c.pull.target = ToLp( target );
	c.pull.maxAccel = 40.0f;
	c.pull.maxMass = 400.0f;
	Submit( c );
}

// While held, one blow command per tick from just below the eye along the aim, and dust drawn along its cone (render
// only: the dust pushes nothing)
void QueueBlow()
{
	lpCommand c = {};
	c.kind = lp_commandBlow;
	c.blow = lpDefaultBlowDef();
	c.blow.origin = ToLp( app.camPos + V3{ 0.0f, -0.3f, 0.0f } );
	c.blow.direction = ToLp( Forward() );
	Submit( c );
	for ( int i = 0; i < 6 && app.particles.size() < 16000; ++i )
	{
		uint32_t h = (uint32_t)( app.tick * 2654435761u ) ^ (uint32_t)( ( i + 1 ) * 2246822519u );
		V3 jitter = { (float)( h & 255 ) - 127.5f, (float)( ( h >> 8 ) & 255 ) - 127.5f,
					  (float)( ( h >> 16 ) & 255 ) - 127.5f };
		Particle p = {};
		p.position = V3{ c.blow.origin.x, c.blow.origin.y, c.blow.origin.z } + 0.6f * Forward();
		p.velocity = 0.6f * c.blow.airSpeed * Normalize( Forward() + 0.0025f * jitter );
		p.size = 0.04f;
		p.life = 0.5f;
		p.color = 0x80B0C8D8u;
		p.kind = lp_particleDust;
		p.axis = Normalize( jitter );
		p.seed = (float)( h >> 24 ) / 255.0f;
		app.particles.push_back( p );
	}
}

// The held keys and buttons, read once per tick (not per frame, which would tie what they send to the frame rate: S
// brakes or reverses by the car's speed, the rifle fires every sixth tick)
void PollControls()
{
	if ( app.driving >= 0 )
	{
		DriveKeys keys = { app.keys[SAPP_KEYCODE_W], app.keys[SAPP_KEYCODE_S], app.keys[SAPP_KEYCODE_A], app.keys[SAPP_KEYCODE_D],
						   app.keys[SAPP_KEYCODE_SPACE] };
		lpVehicleControl control = Drive_Control( app.world, app.driving, keys );
		if ( Drive_Same( control, app.sent ) == false )
		{
			QueueDrive( control );
		}
	}
	if ( app.walking >= 0 )
	{
		WalkKeys keys = { app.keys[SAPP_KEYCODE_W], app.keys[SAPP_KEYCODE_S], app.keys[SAPP_KEYCODE_A], app.keys[SAPP_KEYCODE_D],
						  app.keys[SAPP_KEYCODE_Q], app.keys[SAPP_KEYCODE_E], app.keys[SAPP_KEYCODE_C] };
		lpRigControl control = Walk_Control( keys );
		if ( Walk_Same( control, app.walkSent ) == false )
		{
			QueueWalk( control );
		}
	}
	if ( app.firing && app.tool == ToolRifle && app.fireCooldown <= 0 )
	{
		QueueFire();
		app.fireCooldown = 6;
	}
	app.fireCooldown -= 1;
	if ( app.firing && app.tool == ToolPull )
	{
		QueueGrab();
	}
	if ( app.firing && app.tool == ToolBlower )
	{
		QueueBlow();
	}
}

// Commands for this tick: the player's held controls, the script's (this player's) and the scene's (keys pressed were
// submitted as they came). In co-op the player's go through the host, and the scene's are made here from this
// machine's world.
void PreStep( int64_t tick )
{
	PollControls();
	if ( app.lockstep != nullptr )
	{
		while ( app.scriptNext < app.script.count && app.script.commands[app.scriptNext].tick <= tick )
		{
			lpLockstep_Command( app.lockstep, app.script.commands + app.scriptNext );
			app.scriptNext += 1;
		}
	}
	else
	{
		app.scriptNext = lpScriptPlay( app.world, &app.script, app.scriptNext );
	}
	if ( app.opt.bombard > 0 )
	{
		lpSceneBombard( app.world, app.opt.scene, (int)tick, app.opt.bombard );
	}
	lpSceneDrive( app.world, app.opt.scene, (int)tick );
}

void PostStep();
void UpdateCamera( float dt );
void UpdateParticles( float dt );

void StepSimulation()
{
	PreStep( app.tick );
	uint64_t t0 = lpGetTicks();
	lpWorld_Step( app.world, 1.0f / 60.0f, 4 );
	app.stepMs = lpGetMilliseconds( t0 );
	PostStep();
}

void NetBefore( void* context, lpLockstep* lockstep, int64_t tick )
{
	(void)context;
	(void)lockstep;
	PreStep( tick );
}

// Co-op: the host closes up to `close` ticks (its clock), and every tick a packet has come for is stepped (a peer
// catches up a few a frame). An automated host stops the session once it has sent and confirmed its frames.
void NetStep( int close )
{
	if ( app.listener != nullptr )
	{
		lpTcp* c = lpTcp_Accept( app.listener );
		if ( c != nullptr )
		{
			app.links.push_back( c );
			lpLockstep_AddPeer( app.lockstep, lpTcp_Transport( c ) );
		}
	}
	bool host = app.listener != nullptr;
	if ( host && app.opt.frames > 0 && lpLockstep_GetClosed( app.lockstep ) >= app.opt.frames )
	{
		close = 0;
	}
	uint64_t t0 = lpGetTicks();
	int steps = 0;
	for ( int i = 0; i < ( host ? close : ( app.control ? 32 : 8 ) ) || i == 0; ++i )
	{
		if ( lpLockstep_Pump( app.lockstep, NetBefore, nullptr, host ? ( close > 0 ? 1 : 0 ) : 0, 1 ) == 0 )
		{
			break;
		}
		PostStep();
		steps += 1;
	}
	app.stepMs = steps > 0 ? lpGetMilliseconds( t0 ) / (float)steps : app.stepMs;
	app.peer = lpLockstep_GetPeer( app.lockstep );
	if ( host && app.opt.frames > 0 && lpLockstep_GetState( app.lockstep ) == lp_lockstepRunning && app.tick >= app.opt.frames &&
		 lpLockstep_GetConfirmed( app.lockstep ) >= app.opt.frames - 1 )
	{
		lpLockstep_Stop( app.lockstep, "done" );
	}
}

void PostStep()
{
	SettleClaim();
	app.last = lpWorld_GetStats( app.world );
	if ( app.recordFile != nullptr )
	{
		// What the step applied, as it applied it (the scene's own commands are made again on replay)
		int count = 0;
		const lpCommand* applied = lpWorld_GetAppliedCommands( app.world, &count );
		for ( int i = 0; i < count; ++i )
		{
			lpScriptWrite( app.recordFile, applied + i );
		}
	}

	int count = 0;
	const lpParticle* emitted = lpWorld_GetParticles( app.world, &count );
	for ( int i = 0; i < count && app.particles.size() < 16000; ++i )
	{
		const lpParticle& src = emitted[i];
		Particle p = {};
		p.position = { src.position[0], src.position[1], src.position[2] };
		p.velocity = { src.velocity[0], src.velocity[1] + 1.5f, src.velocity[2] };
		p.size = src.size < 0.03f ? 0.03f : ( src.size > 0.2f ? 0.2f : src.size );
		p.life = 1.5f + 0.5f * (float)( i % 5 ) / 5.0f;
		p.spin = (float)i;
		p.color = src.color;
		p.kind = src.kind;
		// A spin axis and a shape seed per particle, hashed from its tick and index
		uint32_t h = (uint32_t)( app.tick * 2654435761u ) ^ (uint32_t)( ( i + 1 ) * 2246822519u );
		V3 axis = { (float)( h & 255 ) - 127.5f, (float)( ( h >> 8 ) & 255 ) - 127.5f, (float)( ( h >> 16 ) & 255 ) - 127.5f };
		p.axis = Normalize( axis );
		p.seed = (float)( h >> 24 ) / 255.0f;
		app.particles.push_back( p );
	}

	if ( app.hashFile != nullptr )
	{
		app.lastHash = lpWorld_Hash( app.world );
		fprintf( app.hashFile, "%lld %016llx %016llx\n", (long long)app.tick, (unsigned long long)app.lastHash,
				 (unsigned long long)lpWorld_HashStress( app.world ) );
	}
	for ( const auto& dump : app.opt.dumps )
	{
		FILE* f = dump.first == app.tick ? fopen( dump.second.c_str(), "w" ) : nullptr;
		if ( f != nullptr )
		{
			lpDumpWorld( f, app.world );
			fclose( f );
			printf( "dump %s\n", dump.second.c_str() );
		}
	}
	if ( app.control )
	{
		// An agent's clock: the camera (the tools' aim, what V takes) and the particles move per tick, not per frame
		UpdateCamera( 1.0f / 60.0f );
		UpdateParticles( 1.0f / 60.0f );
	}
	app.tick += 1;
}

// Ropes, drawn as short knotted segments of the particle shape, sagging when slack. Render only.
void AppendRopes( std::vector<Particle>& out )
{
	int capacity = lpWorld_GetLinkCapacity( app.world );
	for ( int i = 0; i < capacity; ++i )
	{
		lpLinkState st = lpWorld_GetLinkState( app.world, i );
		if ( st.alive == false || st.type != lp_linkRope )
		{
			continue;
		}
		V3 a = { (float)st.pointA.x, (float)st.pointA.y, (float)st.pointA.z };
		V3 b = { (float)st.pointB.x, (float)st.pointB.y, (float)st.pointB.z };
		V3 ab = b - a;
		float span = sqrtf( Dot( ab, ab ) );
		// A slack rope as a parabola whose arc is about the rope's length
		float sag = st.length > span ? sqrtf( 3.0f * span * ( st.length - span ) / 8.0f ) : 0.0f;
		int n = (int)ceilf( ( st.length > span ? st.length : span ) / 0.12f );
		n = n < 1 ? 1 : ( n > 64 ? 64 : n );
		const float thickness = 0.035f;
		V3 prev = a;
		for ( int k = 1; k <= n; ++k )
		{
			float t = (float)k / (float)n;
			V3 p = a + t * ab;
			p.y -= 4.0f * sag * t * ( 1.0f - t );
			V3 seg = p - prev;
			float len = sqrtf( Dot( seg, seg ) );
			V3 dir = len > 1e-6f ? ( 1.0f / len ) * seg : V3{ 0.0f, 0.0f, 1.0f };
			V3 axis = Cross( V3{ 0.0f, 0.0f, 1.0f }, dir );
			float axisLength = sqrtf( Dot( axis, axis ) );
			Particle q = {};
			q.position = 0.5f * ( prev + p );
			q.size = thickness;
			q.color = 0xFF5E8AAEu; // hemp
			q.kind = 5;
			q.axis = axisLength > 1e-6f ? ( 1.0f / axisLength ) * axis : V3{ 1.0f, 0.0f, 0.0f };
			q.spin = atan2f( axisLength, dir.z );
			q.seed = fmodf( 0.618034f * (float)( 37 * i + k ), 1.0f );
			q.stretch = 1.3f * len / thickness; // overlapping, so the lumps never open a gap
			q.life = 1.0f;
			out.push_back( q );
			prev = p;
		}
	}
}

// Overlay: every link from end to end, green when easy, red at its limit
void DrawLinks( ImDrawList* dl )
{
	ImVec2 size = ImGui::GetIO().DisplaySize;
	auto project = [&]( lpPos w, ImVec2* out ) {
		const float* m = app.viewProj.m;
		float x = (float)w.x, y = (float)w.y, z = (float)w.z;
		float cx = m[0] * x + m[4] * y + m[8] * z + m[12];
		float cy = m[1] * x + m[5] * y + m[9] * z + m[13];
		float cw = m[3] * x + m[7] * y + m[11] * z + m[15];
		if ( cw <= 0.01f )
		{
			return false;
		}
		*out = ImVec2( ( 0.5f + 0.5f * cx / cw ) * size.x, ( 0.5f - 0.5f * cy / cw ) * size.y );
		return true;
	};
	int capacity = lpWorld_GetLinkCapacity( app.world );
	for ( int i = 0; i < capacity; ++i )
	{
		lpLinkState st = lpWorld_GetLinkState( app.world, i );
		ImVec2 a, b;
		if ( st.alive == false || project( st.pointA, &a ) == false || project( st.pointB, &b ) == false )
		{
			continue;
		}
		float u = st.utilization < 1.0f ? st.utilization : 1.0f;
		ImU32 col = IM_COL32( (int)( 255.0f * fminf( 1.0f, 2.0f * u ) ), (int)( 255.0f * fminf( 1.0f, 2.0f - 2.0f * u ) ), 40, 230 );
		dl->AddLine( a, b, col, 2.0f );
		dl->AddCircle( a, 4.0f, col, 8, 2.0f );
	}
}

void UpdateParticles( float dt )
{
	size_t k = 0;
	for ( size_t i = 0; i < app.particles.size(); ++i )
	{
		Particle p = app.particles[i];
		p.life -= dt;
		if ( p.life <= 0.0f )
		{
			continue;
		}
		p.velocity.y -= 9.8f * dt;
		if ( p.kind == lp_particleLeaf || p.kind == lp_particleDust )
		{
			// Air drag: leaves flutter down, dust hangs
			float drag = p.kind == lp_particleLeaf ? 3.0f : 1.5f;
			p.velocity = ( 1.0f - drag * dt ) * p.velocity;
		}
		p.position = p.position + dt * p.velocity;
		if ( p.position.y < 0.5f * p.size )
		{
			p.position.y = 0.5f * p.size;
			p.velocity = 0.3f * p.velocity;
			p.velocity.y = -p.velocity.y;
		}
		p.spin += 6.0f * dt;
		float shrink = p.life < 0.4f ? p.life / 0.4f : 1.0f;
		p.size *= shrink < 1.0f ? ( 0.97f ) : 1.0f;
		app.particles[k++] = p;
	}
	app.particles.resize( k );
}

void UpdateCamera( float dt )
{
	int controlledVehicle = ControlledVehicle();
	int controlledRig = ControlledRig();
	int chase = app.driving >= 0 ? app.driving : ( app.opt.follow ? controlledVehicle : -1 );
	if ( chase >= 0 )
	{
		Drive_Camera( app.world, chase, dt, &app.camPos, &app.yaw, &app.pitch );
		return; // the keys drive
	}
	// Following with no rig walked by commands, the scene's first rig (the mech on patrol)
	int followed = controlledRig >= 0 ? controlledRig : ( controlledVehicle < 0 && lpWorld_GetRigCapacity( app.world ) > 0 ? 0 : -1 );
	int walker = app.walking >= 0 ? app.walking : ( app.opt.follow ? followed : -1 );
	if ( walker >= 0 )
	{
		Walk_Camera( app.world, walker, dt, &app.camPos, &app.yaw, &app.pitch );
		return; // the keys walk
	}
	V3 f = Forward();
	V3 flat = Normalize( V3{ f.x, 0.0f, f.z } );
	V3 right = Normalize( Cross( flat, V3{ 0.0f, 1.0f, 0.0f } ) );
	float speed = app.moveSpeed * ( app.keys[SAPP_KEYCODE_LEFT_SHIFT] ? 3.0f : 1.0f );
	V3 move = { 0.0f, 0.0f, 0.0f };
	if ( app.keys[SAPP_KEYCODE_W] )
		move = move + f;
	if ( app.keys[SAPP_KEYCODE_S] )
		move = move - f;
	if ( app.keys[SAPP_KEYCODE_D] )
		move = move + right;
	if ( app.keys[SAPP_KEYCODE_A] )
		move = move - right;
	if ( app.keys[SAPP_KEYCODE_E] )
		move.y += 1.0f;
	if ( app.keys[SAPP_KEYCODE_Q] )
		move.y -= 1.0f;
	app.camPos = app.camPos + ( speed * dt ) * move;
}

void DrawUi()
{
	const RenderStats& r = Renderer_GetStats();
	ImGui::SetNextWindowPos( ImVec2( 10, 10 ), ImGuiCond_FirstUseEver );
	ImGui::SetNextWindowBgAlpha( 0.8f );
	ImGui::Begin( "lowpoly-fracture", nullptr, ImGuiWindowFlags_AlwaysAutoResize );
	ImGui::Text( "frame %.2f ms (%.0f fps)  step %.2f ms  render %.2f ms", app.frameMs, app.frameMs > 0.0f ? 1000.0f / app.frameMs : 0.0f,
				 app.stepMs, app.renderMs );
	ImGui::Text( "fracture %.2f  physics %.2f  update %.2f ms", app.last.fractureMs, app.last.physicsMs, app.last.updateMs );
	ImGui::Text( "pieces %d  bonds %d  structures %d", app.last.pieceCount, app.last.bondCount, app.last.structureBodies );
	ImGui::Text( "debris %d (awake %d)  rubble %d  particles %d", app.last.debrisBodies, app.last.awakeDebris, app.last.rubbleBodies,
				 (int)app.particles.size() );
	ImGui::Text( "stress %.2f ms  %d solves (%d waiting)  %d iterations  unsettled %d  joints broke %d", app.last.stressMs,
				 app.last.stressSolves, app.last.stressWaiting, app.last.stressIterations, app.last.unsettledStructures,
				 app.last.stressBreaks );
	ImGui::Text( "clustered pieces %d  provisional %d (audits queued %d)  meter dissolved %d", app.last.clusteredPieces,
				 app.last.provisionalStructures, app.last.auditBacklog, app.last.stressDissolved );
	float peak = 0.0f;
	for ( int i = 0; i < lpWorld_GetLinkCapacity( app.world ); ++i )
	{
		lpLinkState st = lpWorld_GetLinkState( app.world, i );
		peak = st.alive && st.utilization > peak ? st.utilization : peak;
	}
	ImGui::Text( "links %d  broke %d  rebuilt %d  peak load %.0f%% of limit (L: show)", app.last.linkCount, app.last.linkBreaks,
				 app.last.linkRebuilds, 100.0f * peak );
	ImGui::Text( "tiers: full %d  light %d  ghosts %d  scrap %d", app.last.fullDebris, app.last.lightDebris, app.last.ghostBodies,
				 app.last.scrapBodies );
	ImGui::Text( "deferred jobs %d  demotions %d  ghost casts %d", app.last.deferredJobs, app.last.demotionsThisStep, app.last.ghostCasts );
	ImGui::Text( "triangles %d  draws %d  pages %d  upload %d KB", r.triangles, r.drawCalls, r.pages, r.uploadKB );
	ImGui::Text( "vehicles %.2f ms  wheel casts %d", app.last.vehicleMs, app.last.wheelCasts );
	int shown = app.driving >= 0 ? app.driving : ControlledVehicle();
	if ( shown >= 0 )
	{
		char line[160];
		Drive_Describe( app.world, shown, line, (int)sizeof( line ) );
		ImGui::Text( "%s%s", app.driving >= 0 ? "driving " : "", line );
	}
	if ( lpWorld_GetRigCapacity( app.world ) > 0 )
	{
		int controlled = ControlledRig();
		int walker = app.walking >= 0 ? app.walking : ( controlled >= 0 ? controlled : 0 );
		char line[256];
		Walk_Describe( app.world, walker, line, (int)sizeof( line ) );
		ImGui::Text( "rigs %.2f ms  foot casts %d", app.last.rigMs, app.last.footCasts );
		ImGui::Text( "%s%s%s", app.walking >= 0 ? "walking " : "", line, GripLimb() >= 0 ? "  gripping" : "" );
	}
	ImGui::Text( "tick %lld", (long long)app.tick );
	if ( app.lockstep != nullptr )
	{
		lpLockstepState state = lpLockstep_GetState( app.lockstep );
		bool host = app.listener != nullptr;
		int64_t ahead = lpLockstep_GetClosed( app.lockstep ) - app.tick;
		if ( state == lp_lockstepJoining )
		{
			ImGui::Text( host ? "co-op: waiting for %d player(s)" : "co-op: joining", app.opt.peers - lpLockstep_GetPeerCount( app.lockstep ) );
		}
		else if ( state == lp_lockstepRunning )
		{
			ImGui::Text( "co-op: %s%d, %d player(s), input delay %d, %lld tick(s) %s", host ? "host, peer " : "peer ", app.peer,
						 host ? lpLockstep_GetPeerCount( app.lockstep ) + 1 : 0, lpLockstep_GetDelay( app.lockstep ), (long long)ahead,
						 host ? "sent ahead" : "received ahead" );
		}
		else
		{
			ImGui::TextColored( ImVec4( 1.0f, 0.35f, 0.3f, 1.0f ), "co-op stopped: %s", lpLockstep_GetReport( app.lockstep ) );
		}
	}
	if ( app.notice.empty() == false )
	{
		ImGui::TextColored( ImVec4( 1.0f, 0.8f, 0.3f, 1.0f ), "%s", app.notice.c_str() );
	}
	if ( app.control )
	{
		ImGui::Text( "agent control: %s%s", app.paused ? "clock held" : "clock running", app.opt.allowInput ? "" : ", this window's own keyboard and mouse ignored" );
	}
	ImGui::Separator();

	for ( int t = 0; t < ToolCount; ++t )
	{
		char label[64];
		snprintf( label, sizeof( label ), "%d %s", ( t + 1 ) % 10, kToolNames[t] );
		if ( ImGui::RadioButton( label, app.tool == t ) )
		{
			app.tool = t;
		}
	}
	ImGui::Separator();
	for ( int sc = 0; sc < lp_sceneCount && app.lockstep == nullptr; ++sc ) // in co-op the session's scene stays
	{
		if ( sc > 0 )
		{
			ImGui::SameLine();
		}
		if ( ImGui::Button( lpSceneName( sc ) ) )
		{
			LoadScene( sc );
		}
	}
	if ( app.lockstep == nullptr )
	{
		ImGui::SliderFloat( "fragment scale", &app.opt.fragmentScale, 0.5f, 4.0f, "%.2f" );
		ImGui::SliderInt( "debris cap", &app.opt.maxDebris, 100, 5000 );
		ImGui::SliderInt( "bombard period", &app.opt.bombard, 0, 60 );
		ImGui::Text( "(fragment scale / debris cap apply on reload: R)" );
	}
	ImGui::Separator();
	ImGui::SliderFloat( "render scale", &app.rs.renderScale, 0.25f, 1.0f, "%.2f" );
	ImGui::Checkbox( "shadows", &app.rs.shadows );
	ImGui::SliderFloat( "fog", &app.rs.fogDensity, 0.0f, 0.04f, "%.3f" );
	ImGui::Checkbox( "paused (P)", &app.paused );
	ImGui::TextDisabled( "RMB look, WASD/QE move, shift fast, LMB fire, 1-0 tools (0: the leaf blower, held)" );
	ImGui::TextDisabled( "grab: hold LMB, wheel changes grab distance" );
	ImGui::TextDisabled( "R reload, B bombard, L links, F1 ui, F12 screenshot" );
	ImGui::TextDisabled( "V drive the nearest car (WASD, space handbrake) or mech (WASD, QE sideways, C crouch," );
	ImGui::TextDisabled( "  F strike at the crosshair, G grab and lift what the claw touches / let go), V again to get out" );
	ImGui::End();

	// Crosshair
	ImDrawList* dl = ImGui::GetForegroundDrawList();
	if ( app.showLinks )
	{
		DrawLinks( dl );
	}
	ImVec2 c = ImVec2( 0.5f * ImGui::GetIO().DisplaySize.x, 0.5f * ImGui::GetIO().DisplaySize.y );
	ImU32 col = app.grabPiece >= 0 ? IM_COL32( 255, 220, 80, 230 ) : IM_COL32( 255, 255, 255, 200 );
	dl->AddLine( ImVec2( c.x - 8, c.y ), ImVec2( c.x - 3, c.y ), col, 2.0f );
	dl->AddLine( ImVec2( c.x + 3, c.y ), ImVec2( c.x + 8, c.y ), col, 2.0f );
	dl->AddLine( ImVec2( c.x, c.y - 8 ), ImVec2( c.x, c.y - 3 ), col, 2.0f );
	dl->AddLine( ImVec2( c.x, c.y + 3 ), ImVec2( c.x, c.y + 8 ), col, 2.0f );
}

void Init()
{
	sg_desc desc = {};
	desc.environment = sglue_environment();
	desc.logger.func = slog_func;
	desc.buffer_pool_size = 1024;
	desc.view_pool_size = 1024;
	sg_setup( &desc );

	simgui_desc_t sd = {};
	sd.logger.func = slog_func;
	simgui_setup( &sd );

	Renderer_Init();
	app.rs.renderScale = app.opt.renderScale;
	app.showUi = !app.opt.hideUi;
	if ( app.opt.haveWindowPos )
	{
		Sandbox_PlaceWindow( app.opt.windowPos[0], app.opt.windowPos[1] );
	}
	if ( app.opt.controlPort >= 0 )
	{
		// First, so a launcher waiting for the port hears of it while the scene builds
		app.control = Control_Start( app.opt.controlPort );
		if ( app.control == false )
		{
			app.quitting = true;
			sapp_request_quit();
			return;
		}
		app.paused = app.opt.startPaused;
	}

	if ( !app.opt.script.empty() )
	{
		LoadScript( app.opt.script );
	}
	if ( !app.opt.record.empty() )
	{
		app.recordFile = fopen( app.opt.record.c_str(), "w" );
		if ( app.recordFile != nullptr )
		{
			fprintf( app.recordFile, "# the commands applied (scenes/script.h); scene %s\n", lpSceneName( app.opt.scene ) );
		}
	}
	if ( !app.opt.hashLog.empty() )
	{
		app.hashFile = fopen( app.opt.hashLog.c_str(), "w" );
	}
	LoadScene( app.opt.scene );

	// Co-op: host or join (the description must match the host's: scene, bombardment, settings, build)
	bool coop = app.opt.hostPort >= 0 || !app.opt.joinHost.empty();
	app.opt.inputDelay = app.opt.inputDelay >= 0 ? app.opt.inputDelay : ( coop ? 4 : 0 );
	if ( coop )
	{
		static char session[8192];
		lpSceneDescribeSession( app.world, app.opt.scene, app.opt.bombard, 1.0f / 60.0f, 4, session, (int)sizeof( session ) );
		lpLockstepDef def = { app.world, session, app.opt.inputDelay > 0 ? app.opt.inputDelay : 1, app.opt.peers, 1.0f / 60.0f, 4 };
		if ( app.opt.hostPort >= 0 )
		{
			app.listener = lpTcp_Listen( app.opt.hostPort, app.opt.hostLoopback );
			app.lockstep = app.listener != nullptr ? lpLockstep_CreateHost( &def ) : nullptr;
			printf( "co-op: hosting %s on port %d for %d peer(s)\n", lpSceneName( app.opt.scene ),
					app.listener != nullptr ? lpTcp_Port( app.listener ) : app.opt.hostPort, app.opt.peers );
		}
		else
		{
			lpTcp* host = lpTcp_Connect( app.opt.joinHost.c_str(), app.opt.joinPort, 10000 );
			if ( host != nullptr )
			{
				app.links.push_back( host );
				app.fault = lpFault_Create( lpTcp_Transport( host ) ); // passes lines straight on until told otherwise
				app.lockstep = lpLockstep_CreatePeer( &def, lpFault_Transport( app.fault ) );
				printf( "co-op: joined %s:%d\n", app.opt.joinHost.c_str(), app.opt.joinPort );
			}
		}
		if ( app.lockstep == nullptr )
		{
			printf( "co-op: no session; playing alone\n" );
		}
	}
}

// ---- agent control (control.h) ----

void HandleInput( const sapp_event* ev );

const char* kKeyNames[] = { "SPACE", "SHIFT", "F1", "F12" };
const int kKeyCodes[] = { SAPP_KEYCODE_SPACE, SAPP_KEYCODE_LEFT_SHIFT, SAPP_KEYCODE_F1, SAPP_KEYCODE_F12 };

// A key's code by name (A-Z, 0-9, SPACE, SHIFT, F1, F12, in any case); -1 if none of those
int KeyCode( std::string name )
{
	for ( char& c : name )
	{
		c = (char)toupper( (unsigned char)c );
	}
	if ( name.size() == 1 && name[0] >= 'A' && name[0] <= 'Z' )
	{
		return SAPP_KEYCODE_A + ( name[0] - 'A' );
	}
	if ( name.size() == 1 && name[0] >= '0' && name[0] <= '9' )
	{
		return SAPP_KEYCODE_0 + ( name[0] - '0' );
	}
	for ( int k = 0; k < 4; ++k )
	{
		if ( name == kKeyNames[k] )
		{
			return kKeyCodes[k];
		}
	}
	return -1;
}

std::string KeyName( int code )
{
	if ( code >= SAPP_KEYCODE_A && code <= SAPP_KEYCODE_Z )
	{
		return std::string( 1, (char)( 'A' + code - SAPP_KEYCODE_A ) );
	}
	if ( code >= SAPP_KEYCODE_0 && code <= SAPP_KEYCODE_9 )
	{
		return std::string( 1, (char)( '0' + code - SAPP_KEYCODE_0 ) );
	}
	for ( int k = 0; k < 4; ++k )
	{
		if ( code == kKeyCodes[k] )
		{
			return kKeyNames[k];
		}
	}
	return std::to_string( code );
}

// A key pressed or let go, as a person would (a key held already repeats)
void Press( int code, bool down )
{
	sapp_event ev = {};
	ev.type = down ? SAPP_EVENTTYPE_KEY_DOWN : SAPP_EVENTTYPE_KEY_UP;
	ev.key_code = (sapp_keycode)code;
	ev.key_repeat = down && app.keys[code];
	HandleInput( &ev );
}

bool Stopped()
{
	return app.lockstep != nullptr && lpLockstep_GetState( app.lockstep ) > lp_lockstepRunning;
}

// What the held clock counts from: the ticks a host has sent, or this machine's own alone
int64_t Clock()
{
	return app.lockstep != nullptr ? lpLockstep_GetClosed( app.lockstep ) : app.tick;
}

int Players()
{
	return app.lockstep != nullptr ? app.opt.peers + 1 : 1;
}

std::string Ok()
{
	return Json().Bool( "ok", true ).Done();
}

std::string StoppedReply()
{
	return Json().Bool( "ok", false ).Str( "error", "stopped" ).Str( "report", lpLockstep_GetReport( app.lockstep ) ).Int( "tick", app.tick ).Done();
}

std::string Position( lpPos p )
{
	return JsonArray( { JsonNumber( p.x ), JsonNumber( p.y ), JsonNumber( p.z ) } );
}

std::string StateJson()
{
	static const char* kStates[] = { "joining", "running", "desync", "refused", "stopped" };
	const float degrees = 180.0f / 3.14159265f;
	Json j;
	j.Bool( "ok", true ).Int( "tick", app.tick ).Int( "frame", app.frame );
	j.Str( "role", app.lockstep == nullptr ? "solo" : ( app.listener != nullptr ? "host" : "peer" ) ).Int( "peer", app.peer );
	j.Bool( "held", app.paused ).Int( "budget", app.budget );
	if ( app.lockstep != nullptr )
	{
		Json s;
		s.Str( "state", kStates[lpLockstep_GetState( app.lockstep )] ).Str( "report", lpLockstep_GetReport( app.lockstep ) );
		s.Int( "closed", lpLockstep_GetClosed( app.lockstep ) ).Int( "delay", lpLockstep_GetDelay( app.lockstep ) );
		if ( app.listener != nullptr )
		{
			s.Int( "players", Players() ).Int( "welcome", lpLockstep_GetPeerCount( app.lockstep ) ).Int( "confirmed", lpLockstep_GetConfirmed( app.lockstep ) );
			s.Int( "desyncTick", lpLockstep_GetDesyncTick( app.lockstep ) );
		}
		j.Raw( "session", s.Done() );
	}
	j.Int( "driving", app.driving ).Int( "walking", app.walking ).Str( "notice", app.notice.c_str() );
	j.Raw( "camera", Json()
						 .Num( "x", app.camPos.x )
						 .Num( "y", app.camPos.y )
						 .Num( "z", app.camPos.z )
						 .Num( "yaw", app.yaw * degrees )
						 .Num( "pitch", app.pitch * degrees )
						 .Done() );
	j.Str( "tool", kToolNames[app.tool] ).Int( "toolKey", ( app.tool + 1 ) % 10 );
	std::vector<std::string> held;
	for ( int k = 0; k < 512; ++k )
	{
		if ( app.keys[k] )
		{
			held.push_back( "\"" + KeyName( k ) + "\"" );
		}
	}
	j.Raw( "keys", JsonArray( held ) );
	j.Hex( "hash", lpWorld_Hash( app.world ) );
	std::vector<std::string> vehicles, rigs;
	char hud[256];
	for ( int v = 0; v < lpWorld_GetVehicleCapacity( app.world ); ++v )
	{
		lpVehicleState st = lpWorld_GetVehicleState( app.world, v );
		Json e;
		e.Int( "index", v ).Bool( "alive", st.alive ).Int( "controller", st.controller );
		if ( st.alive && st.body >= 0 )
		{
			Drive_Describe( app.world, v, hud, (int)sizeof( hud ) );
			e.Raw( "position", Position( st.position ) ).Raw( "forward", Position( st.forward ) ).Num( "speed", st.speed );
			e.Int( "wheels", st.attached ).Str( "hud", hud );
		}
		vehicles.push_back( e.Done() );
	}
	for ( int r = 0; r < lpWorld_GetRigCapacity( app.world ); ++r )
	{
		lpRigState st = lpWorld_GetRigState( app.world, r );
		Json e;
		e.Int( "index", r ).Bool( "alive", st.alive ).Int( "controller", st.controller );
		if ( st.alive && st.body >= 0 )
		{
			Walk_Describe( app.world, r, hud, (int)sizeof( hud ) );
			e.Raw( "position", Position( st.position ) ).Raw( "forward", Position( st.forward ) ).Num( "speed", st.speed );
			e.Int( "able", st.able ).Str( "hud", hud );
		}
		rigs.push_back( e.Done() );
	}
	j.Raw( "vehicles", JsonArray( vehicles ) ).Raw( "rigs", JsonArray( rigs ) );
	return j.Done();
}

// The text after the verb, and whether it ends with the word `flag` (taken off)
std::string Rest( const std::string& line, size_t verb, const char* flag, bool* has )
{
	std::string rest = line.size() > verb + 1 ? line.substr( verb + 1 ) : "";
	std::string tail = std::string( " " ) + flag;
	*has = rest.size() > tail.size() && rest.compare( rest.size() - tail.size(), tail.size(), tail ) == 0;
	return *has ? rest.substr( 0, rest.size() - tail.size() ) : rest;
}

// A request's form, for the reply to one whose verb is known but whose words do not fit (nullptr: no such verb)
const char* Usage( const std::string& verb )
{
	static const char* kUsages[][2] = {
		{ "state", "state" },
		{ "key", "key A-Z|0-9|SPACE|SHIFT|F1|F12 down|up|tap" },
		{ "mouse", "mouse down|up" },
		{ "camera", "camera x y z [yaw pitch | at x y z]" },
		{ "cmd", "cmd <script line without its tick>" },
		{ "pause", "pause (alone, or the host)" },
		{ "run", "run (alone, or the host)" },
		{ "step", "step N (N > 0; alone, or the host)" },
		{ "wait", "wait T" },
		{ "turn", "turn PEER N (N > 0; sent to the host)" },
		{ "shot", "shot PATH [ui]" },
		{ "dump", "dump PATH" },
		{ "inject", "inject" },
		{ "net", "net delay MS [JITTER] | net stall MS (a joiner)" },
		{ "quit", "quit" },
	};
	for ( const auto& u : kUsages )
	{
		if ( verb == u[0] )
		{
			return u[1];
		}
	}
	return nullptr;
}

// One request: its reply, or "" if it waits (FinishWaits and FinishShots answer it)
std::string Request( const ControlRequest& r )
{
	std::vector<std::string> w;
	for ( size_t at = 0; at < r.line.size(); )
	{
		size_t end = r.line.find( ' ', at );
		end = end == std::string::npos ? r.line.size() : end;
		if ( end > at )
		{
			w.push_back( r.line.substr( at, end - at ) );
		}
		at = end + 1;
	}
	const std::string verb = w.empty() ? "" : w[0];
	bool peerOnly = app.lockstep != nullptr && app.listener == nullptr;
	if ( verb == "state" )
	{
		return StateJson();
	}
	if ( verb == "key" && w.size() == 3 && ( w[2] == "down" || w[2] == "up" || w[2] == "tap" ) )
	{
		int code = KeyCode( w[1] );
		if ( code < 0 )
		{
			return JsonError( "no such key (A-Z, 0-9, SPACE, SHIFT, F1, F12)" );
		}
		if ( w[2] != "up" )
		{
			Press( code, true );
		}
		if ( w[2] != "down" )
		{
			Press( code, false );
		}
		return Ok();
	}
	if ( verb == "mouse" && w.size() == 2 && ( w[1] == "down" || w[1] == "up" ) )
	{
		sapp_event ev = {};
		ev.type = w[1] == "down" ? SAPP_EVENTTYPE_MOUSE_DOWN : SAPP_EVENTTYPE_MOUSE_UP;
		ev.mouse_button = SAPP_MOUSEBUTTON_LEFT; // never the right: it would capture the desktop's mouse
		HandleInput( &ev );
		return Ok();
	}
	if ( verb == "camera" && ( w.size() == 4 || w.size() == 6 || ( w.size() == 8 && w[4] == "at" ) ) )
	{
		app.camPos = { (float)atof( w[1].c_str() ), (float)atof( w[2].c_str() ), (float)atof( w[3].c_str() ) };
		if ( w.size() == 6 )
		{
			app.yaw = (float)atof( w[4].c_str() ) * 3.14159265f / 180.0f;
			app.pitch = (float)atof( w[5].c_str() ) * 3.14159265f / 180.0f;
		}
		else if ( w.size() == 8 )
		{
			V3 d = V3{ (float)atof( w[5].c_str() ), (float)atof( w[6].c_str() ), (float)atof( w[7].c_str() ) } - app.camPos;
			app.yaw = atan2f( d.x, -d.z );
			app.pitch = atan2f( d.y, sqrtf( d.x * d.x + d.z * d.z ) );
		}
		return Ok();
	}
	if ( verb == "cmd" && w.size() > 1 )
	{
		std::string line = "0 " + r.line.substr( 4 ); // a script line wants a tick; this player's commands get their own
		lpCommand c;
		if ( lpScriptParseCommand( line.c_str(), &c ) == false )
		{
			return JsonError( "not a script line (scenes/script.h), or one without its tick" );
		}
		int64_t applies = ApplyTick();
		Submit( c );
		return Json().Bool( "ok", true ).Int( "applies", applies ).Done();
	}
	if ( ( verb == "pause" || verb == "run" ) && w.size() == 1 )
	{
		if ( peerOnly )
		{
			return JsonError( "a peer: the host keeps the clock (send pause or run to the host)" );
		}
		app.paused = verb == "pause"; // held, it still steps what step and turn allowed already
		app.budget = app.paused ? app.budget : 0;
		app.accumulator = 0.0;
		return Ok();
	}
	if ( verb == "step" && w.size() == 2 && atoi( w[1].c_str() ) > 0 )
	{
		if ( peerOnly )
		{
			return JsonError( "a peer: the host keeps the clock (send step or turn to the host)" );
		}
		if ( Stopped() )
		{
			return StoppedReply();
		}
		app.paused = true;
		app.budget += atoi( w[1].c_str() );
		app.waits.push_back( Waiting{ true, r.id, Clock() + app.budget } );
		return "";
	}
	if ( verb == "wait" && w.size() == 2 )
	{
		app.waits.push_back( Waiting{ false, r.id, atoll( w[1].c_str() ) } );
		return "";
	}
	if ( verb == "turn" && w.size() == 3 && atoi( w[2].c_str() ) > 0 )
	{
		int peer = atoi( w[1].c_str() );
		if ( peerOnly )
		{
			return JsonError( "a peer: turns go to the host, which keeps the clock" );
		}
		if ( peer < 0 || peer >= Players() )
		{
			return JsonError( "no such player" );
		}
		for ( const Turn& t : app.turns )
		{
			if ( t.peer == peer )
			{
				return JsonError( ( "player " + std::to_string( peer ) + " is waiting for its turn already" ).c_str() );
			}
		}
		app.turns.push_back( Turn{ r.id, peer, atoi( w[2].c_str() ) } );
		return "";
	}
	if ( verb == "shot" && w.size() > 1 )
	{
		bool ui = false;
		std::string path = Rest( r.line, verb.size(), "ui", &ui );
		app.shots.push_back( Shot{ r.id, path, ui } );
		return "";
	}
	if ( verb == "dump" && w.size() > 1 )
	{
		std::string path = r.line.substr( 5 );
		FILE* f = fopen( path.c_str(), "w" );
		if ( f == nullptr )
		{
			return JsonError( "cannot write there" );
		}
		lpDumpWorld( f, app.world );
		fclose( f );
		return Json().Bool( "ok", true ).Str( "path", path.c_str() ).Int( "tick", app.tick ).Done();
	}
	if ( verb == "inject" )
	{
		// The first moving debris body, nudged here only (as lpf_bench --inject-desync): the others must find it
		for ( int i = 0; i < lpWorld_GetBodyCapacity( app.world ); ++i )
		{
			lpBodyInfo info = lpWorld_GetBodyInfo( app.world, i );
			lpVec3 v = info.linearVelocity;
			if ( info.alive && info.kind == lp_kindDebris && info.awake && v.x * v.x + v.y * v.y + v.z * v.z > 0.01f )
			{
				lpLab_NudgeVelocity( app.world, i, 1 );
				return Json().Bool( "ok", true ).Int( "body", i ).Int( "tick", app.tick ).Done();
			}
		}
		return JsonError( "no moving debris to nudge" );
	}
	if ( verb == "net" && w.size() >= 3 && w.size() <= 4 && ( w[1] == "delay" || w[1] == "stall" ) && atoi( w[2].c_str() ) >= 0 &&
		 ( w.size() == 3 || atoi( w[3].c_str() ) >= 0 ) )
	{
		if ( app.fault == nullptr )
		{
			return JsonError( "only a joiner has a link to the host to slow" );
		}
		if ( w[1] == "delay" )
		{
			lpFault_SetDelay( app.fault, atoi( w[2].c_str() ), w.size() > 3 ? atoi( w[3].c_str() ) : 0 );
		}
		else
		{
			lpFault_Stall( app.fault, atoi( w[2].c_str() ) );
		}
		return Ok();
	}
	if ( verb == "quit" )
	{
		for ( const Waiting& wait : app.waits )
		{
			Control_Reply( wait.id, JsonError( "quit" ) );
		}
		for ( const Turn& t : app.turns )
		{
			Control_Reply( t.id, JsonError( "quit" ) );
		}
		for ( const Shot& shot : app.shots )
		{
			Control_Reply( shot.id, JsonError( "quit" ) );
		}
		app.waits.clear();
		app.turns.clear();
		app.shots.clear();
		app.quitting = true;
		return Ok();
	}
	const char* usage = Usage( verb );
	return JsonError( usage != nullptr ? ( std::string( "usage: " ) + usage ).c_str() : "unknown request (control.h lists them)" );
}

void Serve()
{
	for ( const ControlRequest& r : Control_Poll() )
	{
		std::string reply = Request( r );
		if ( reply.empty() == false )
		{
			Control_Reply( r.id, reply );
		}
	}
	if ( app.quitting )
	{
		sapp_request_quit();
	}
}

// Answers what waited on ticks: turns that every player has taken, steps done, the session stopped, agents gone
void FinishWaits()
{
	for ( size_t i = 0; i < app.turns.size(); )
	{
		bool open = Control_Open( app.turns[i].id );
		if ( open && Stopped() == false )
		{
			++i;
			continue;
		}
		Control_Reply( app.turns[i].id, open ? StoppedReply() : JsonError( "gone" ) );
		app.turns.erase( app.turns.begin() + (long long)i );
	}
	if ( (int)app.turns.size() == Players() )
	{
		// Every player is ready: the clock moves on by the fewest ticks asked for
		int ticks = app.turns[0].ticks;
		for ( const Turn& t : app.turns )
		{
			ticks = t.ticks < ticks ? t.ticks : ticks;
		}
		app.paused = true;
		app.budget += ticks;
		for ( const Turn& t : app.turns )
		{
			app.waits.push_back( Waiting{ true, t.id, Clock() + app.budget } );
		}
		app.turns.clear();
	}
	for ( size_t i = 0; i < app.waits.size(); )
	{
		const Waiting& w = app.waits[i];
		bool done = w.everyone && app.lockstep != nullptr ? lpLockstep_GetConfirmed( app.lockstep ) >= w.target - 1 : app.tick >= w.target;
		std::string reply;
		if ( Control_Open( w.id ) == false )
		{
			reply = JsonError( "gone" );
		}
		else if ( done )
		{
			reply = Json().Bool( "ok", true ).Int( "tick", app.tick ).Hex( "hash", lpWorld_Hash( app.world ) ).Done();
		}
		else if ( Stopped() )
		{
			reply = StoppedReply();
		}
		if ( reply.empty() )
		{
			++i;
			continue;
		}
		Control_Reply( w.id, reply );
		app.waits.erase( app.waits.begin() + (long long)i );
	}
}

// Answers the screenshots asked for, of the frame just drawn (a stopped session's too: its report is worth seeing)
void FinishShots()
{
	for ( const Shot& shot : app.shots )
	{
		bool ok = Control_Open( shot.id ) &&
				  ( shot.ui ? Renderer_ScreenshotWindow( shot.path.c_str() ) : Renderer_Screenshot( shot.path.c_str() ) );
		Control_Reply( shot.id, ok ? Json().Bool( "ok", true ).Str( "path", shot.path.c_str() ).Int( "tick", app.tick ).Done()
								   : JsonError( "the screenshot failed (can the path be written?)" ) );
	}
	app.shots.clear();
}

void Frame()
{
	if ( app.quitting )
	{
		return;
	}
	uint64_t frameStart = lpGetTicks();
	float dt = (float)sapp_frame_duration();
	dt = dt > 0.1f ? 0.1f : dt;
	bool automated = app.opt.frames > 0;

	if ( app.control )
	{
		Serve(); // an agent's requests: keys pressed here act before this frame's steps, as a person's would
	}
	else
	{
		UpdateCamera( automated ? 1.0f / 60.0f : dt );
	}

	// Steps: one per frame automated; held, what an agent's step and turn allow (a host's held clock holds everyone);
	// otherwise 60 Hz. A peer steps whatever the host's packets allow, whatever is asked here.
	int64_t tickBefore = app.tick;
	int steps;
	if ( automated )
	{
		steps = 1;
	}
	else if ( app.paused )
	{
		steps = (int)( app.budget < 16 ? app.budget : 16 );
	}
	else
	{
		app.accumulator += dt;
		steps = (int)( app.accumulator * 60.0 );
		steps = steps > 3 ? 3 : steps;
		app.accumulator -= (double)steps / 60.0;
		app.accumulator = app.accumulator > 0.1 ? 0.1 : app.accumulator;
	}
	if ( app.lockstep != nullptr )
	{
		int64_t closed = lpLockstep_GetClosed( app.lockstep );
		NetStep( steps );
		app.budget -= app.paused && app.listener != nullptr ? lpLockstep_GetClosed( app.lockstep ) - closed : 0;
	}
	else
	{
		for ( int i = 0; i < steps; ++i )
		{
			StepSimulation();
		}
		app.budget -= app.paused ? steps : 0;
	}
	if ( app.control )
	{
		FinishWaits();
		if ( app.tick == tickBefore )
		{
			lpNet_Sleep( 4 ); // idle: a window behind others is not held to vsync, and would spin a core
		}
	}
	else
	{
		UpdateParticles( automated ? 1.0f / 60.0f : dt );
	}
	if ( app.titled == false && app.lockstep != nullptr && lpLockstep_GetState( app.lockstep ) == lp_lockstepRunning )
	{
		char title[96]; // which window is whose, side by side
		snprintf( title, sizeof( title ), "lowpoly-fracture sandbox: %s, peer %d", app.listener != nullptr ? "host" : "joined", app.peer );
		sapp_set_window_title( title );
		app.titled = true;
	}

	uint64_t renderStart = lpGetTicks();
	Renderer_Sync( app.world );
	app.drawn = app.particles;
	AppendRopes( app.drawn );
	Renderer_SetParticles( app.drawn.data(), (int)app.drawn.size() );

	int width = sapp_width();
	int height = sapp_height();
	V3 f = Forward();
	lpMat4 view = LookAt( app.camPos, app.camPos + f, V3{ 0.0f, 1.0f, 0.0f } );
	lpMat4 proj = Perspective( 1.05f, (float)width / (float)( height > 0 ? height : 1 ), 0.1f, 400.0f );
	app.viewProj = Mul( proj, view );

	simgui_frame_desc_t fd = {};
	fd.width = width;
	fd.height = height;
	fd.delta_time = sapp_frame_duration();
	fd.dpi_scale = sapp_dpi_scale();
	simgui_new_frame( &fd );
	if ( app.showUi )
	{
		DrawUi();
	}

	Renderer_BeginFrame( view, proj, app.camPos, f, width, height, app.rs );
	simgui_render();
	Renderer_EndFrame();
	app.renderMs = lpGetMilliseconds( renderStart );

	app.frame += 1;
	bool last = automated && app.frame >= app.opt.frames && app.lockstep == nullptr;
	if ( app.lockstep != nullptr && lpLockstep_GetState( app.lockstep ) > lp_lockstepRunning )
	{
		// Co-op: the session ended (the host's "done", a desync, a refusal): an automated run ends with it
		static bool told = false;
		if ( told == false )
		{
			printf( "co-op: %s\n", lpLockstep_GetReport( app.lockstep ) );
			told = true;
		}
		last = last || automated;
	}
	last = last || ( automated && app.frame >= 20 * app.opt.frames + 600 ); // a session that never ends
	bool listed = false;
	for ( int at : app.opt.shotsAt )
	{
		listed = listed || ( automated && at == app.frame );
	}
	bool shoot = app.opt.shotsAt.empty() ? last : listed;
	if ( app.wantScreenshot || ( shoot && !app.opt.screenshot.empty() ) )
	{
		std::string path = app.opt.screenshot;
		if ( app.wantScreenshot || path.empty() )
		{
			char name[64];
			snprintf( name, sizeof( name ), "screenshot_%03d.png", app.screenshotCounter++ );
			path = name;
		}
		else if ( listed )
		{
			// shot.png: shot_0120.png at frame 120
			size_t dot = path.rfind( '.' );
			char number[16];
			snprintf( number, sizeof( number ), "_%04d", app.frame );
			path.insert( dot == std::string::npos ? path.size() : dot, number );
		}
		bool ok = Renderer_Screenshot( path.c_str() );
		printf( "screenshot %s: %s\n", path.c_str(), ok ? "ok" : "FAILED" );
		app.wantScreenshot = false;
	}
	if ( app.control )
	{
		FinishShots();
	}
	app.frameMs = lpGetMilliseconds( frameStart );
	app.sumFrameMs += app.frameMs;
	app.sumStepMs += app.stepMs;
	app.sumRenderMs += app.renderMs;
	app.sumPrepareMs += Renderer_GetStats().prepareMs;
	app.maxFrameMs = app.frameMs > app.maxFrameMs ? app.frameMs : app.maxFrameMs;

	if ( last )
	{
		lpStats st = lpWorld_GetStats( app.world );
		const RenderStats& rs = Renderer_GetStats();
		double n = (double)app.frame;
		printf( "done: %d frames, tick %lld, pieces %d, debris %d, rubble %d, hash %016llx\n", app.frame, (long long)app.tick,
				st.pieceCount, st.debrisBodies, st.rubbleBodies, (unsigned long long)lpWorld_Hash( app.world ) );
		printf( "timing: frame avg %.2f ms (max %.2f), step avg %.2f ms, render+sync avg %.2f ms (sync and uploads %.2f); last frame %d triangles, %d draws, %d vertices drawn\n",
				app.sumFrameMs / n, app.maxFrameMs, app.sumStepMs / n, app.sumRenderMs / n, app.sumPrepareMs / n, rs.triangles,
				rs.drawCalls, rs.drawnVertices );
		app.quitting = true;
		sapp_request_quit();
	}
}

void Event_( const sapp_event* ev )
{
	bool input = ev->type == SAPP_EVENTTYPE_KEY_DOWN || ev->type == SAPP_EVENTTYPE_KEY_UP || ev->type == SAPP_EVENTTYPE_CHAR ||
				 ( ev->type >= SAPP_EVENTTYPE_MOUSE_DOWN && ev->type <= SAPP_EVENTTYPE_MOUSE_LEAVE );
	if ( input && app.control && app.opt.allowInput == false )
	{
		return; // an agent drives this one: nothing typed or clicked here (the UI included) may change its test
	}
	if ( simgui_handle_event( ev ) && ( ev->type == SAPP_EVENTTYPE_MOUSE_DOWN || ev->type == SAPP_EVENTTYPE_MOUSE_SCROLL ||
										ev->type == SAPP_EVENTTYPE_KEY_DOWN || ev->type == SAPP_EVENTTYPE_CHAR ) )
	{
		if ( ImGui::GetIO().WantCaptureMouse || ImGui::GetIO().WantCaptureKeyboard )
		{
			return;
		}
	}
	HandleInput( ev );
}

// A key or a mouse event, a person's (Event_) or an agent's (control.h)
void HandleInput( const sapp_event* ev )
{
	switch ( ev->type )
	{
		case SAPP_EVENTTYPE_KEY_DOWN:
			if ( (int)ev->key_code >= 0 && (int)ev->key_code < 512 ) // as ints: clang assumes a sapp_keycode is below 512
			{
				app.keys[ev->key_code] = true;
			}
			if ( ev->key_code == SAPP_KEYCODE_0 )
			{
				app.tool = ToolBlower;
			}
			if ( ev->key_code >= SAPP_KEYCODE_1 && ev->key_code < SAPP_KEYCODE_1 + (int)ToolCount - 1 )
			{
				app.tool = ev->key_code - SAPP_KEYCODE_1;
			}
			if ( ev->key_code == SAPP_KEYCODE_R && app.lockstep == nullptr ) // the session's world and settings stay in co-op
			{
				LoadScene( app.opt.scene );
			}
			if ( ev->key_code == SAPP_KEYCODE_P && app.lockstep == nullptr )
			{
				app.paused = !app.paused;
			}
			if ( ev->key_code == SAPP_KEYCODE_B && app.lockstep == nullptr )
			{
				app.opt.bombard = app.opt.bombard > 0 ? 0 : 20;
			}
			if ( ev->key_code == SAPP_KEYCODE_F1 )
			{
				app.showUi = !app.showUi;
			}
			if ( ev->key_code == SAPP_KEYCODE_L )
			{
				app.showLinks = !app.showLinks;
			}
			if ( ev->key_code == SAPP_KEYCODE_V && ev->key_repeat == false )
			{
				ToggleDriving();
			}
			if ( ev->key_code == SAPP_KEYCODE_F && ev->key_repeat == false )
			{
				StrikeKey( true );
			}
			if ( ev->key_code == SAPP_KEYCODE_G && ev->key_repeat == false )
			{
				ClawKey();
			}
			if ( ev->key_code == SAPP_KEYCODE_F12 )
			{
				app.wantScreenshot = true;
			}
			if ( ev->key_code == SAPP_KEYCODE_ESCAPE )
			{
				sapp_request_quit();
			}
			break;
		case SAPP_EVENTTYPE_KEY_UP:
			if ( (int)ev->key_code >= 0 && (int)ev->key_code < 512 )
			{
				app.keys[ev->key_code] = false;
			}
			if ( ev->key_code == SAPP_KEYCODE_F )
			{
				StrikeKey( false );
			}
			break;
		case SAPP_EVENTTYPE_MOUSE_DOWN:
			if ( ev->mouse_button == SAPP_MOUSEBUTTON_RIGHT )
			{
				app.looking = true;
				sapp_lock_mouse( true );
			}
			if ( ev->mouse_button == SAPP_MOUSEBUTTON_LEFT )
			{
				app.firing = true;
				if ( app.tool == ToolPull )
				{
					BeginGrab();
				}
				else if ( app.tool == ToolSword )
				{
					app.swordAim = Forward();
				}
				else if ( app.tool == ToolAxe )
				{
					QueueAxe();
				}
				else if ( app.tool != ToolRifle && app.tool != ToolBlower )
				{
					QueueFire();
				}
			}
			break;
		case SAPP_EVENTTYPE_MOUSE_UP:
			if ( ev->mouse_button == SAPP_MOUSEBUTTON_RIGHT )
			{
				app.looking = false;
				sapp_lock_mouse( false );
			}
			if ( ev->mouse_button == SAPP_MOUSEBUTTON_LEFT )
			{
				if ( app.firing && app.tool == ToolSword )
				{
					Submit( lpScriptSwordCommand( ToLp( app.camPos ), ToLp( app.swordAim ), ToLp( Forward() ) ) );
				}
				app.firing = false;
				app.grabPiece = -1;
			}
			break;
		case SAPP_EVENTTYPE_MOUSE_MOVE:
			if ( app.looking || ( app.firing && app.tool == ToolSword ) )
			{
				app.yaw += 0.0025f * ev->mouse_dx;
				app.pitch -= 0.0025f * ev->mouse_dy;
				app.pitch = app.pitch > 1.5f ? 1.5f : ( app.pitch < -1.5f ? -1.5f : app.pitch );
			}
			break;
		case SAPP_EVENTTYPE_MOUSE_SCROLL:
			if ( app.grabPiece >= 0 )
			{
				app.grabDistance *= ev->scroll_y > 0.0f ? 1.1f : 1.0f / 1.1f;
			}
			else
			{
				app.moveSpeed *= ev->scroll_y > 0.0f ? 1.2f : 1.0f / 1.2f;
			}
			break;
		default:
			break;
	}
}

void Cleanup()
{
	if ( app.recordFile != nullptr )
	{
		fclose( app.recordFile );
	}
	if ( app.hashFile != nullptr )
	{
		fclose( app.hashFile );
	}
	lpScriptFree( &app.script );
	lpLockstep_Destroy( app.lockstep );
	lpFault_Destroy( app.fault );
	Control_Stop();
	for ( lpTcp* link : app.links )
	{
		lpTcp_Close( link );
	}
	lpTcp_Close( app.listener );
	DestroyWorld();
	Renderer_Shutdown();
	simgui_shutdown();
	sg_shutdown();
}


} // namespace

int main( int argc, char** argv )
{
	lpUnattended(); // a crash on an unattended test machine exits, never waits at a dialog
	Options& o = app.opt;
	for ( int i = 1; i < argc; ++i )
	{
		const char* a = argv[i];
		const char* v = i + 1 < argc ? argv[i + 1] : "";
		bool takes = true;
		if ( strcmp( a, "--scene" ) == 0 )
			o.scene = lpSceneFromName( v );
		else if ( strcmp( a, "--workers" ) == 0 )
			o.workers = atoi( v );
		else if ( strcmp( a, "--physics" ) == 0 ) // integer: the integer core (milestone 12)
			lpSetDefaultPhysics( strcmp( v, "integer" ) == 0 ? lp_physicsInteger : lp_physicsBox3D );
		else if ( strcmp( a, "--input-delay" ) == 0 )
			o.inputDelay = atoi( v ) < 0 ? 0 : atoi( v );
		else if ( strcmp( a, "--host" ) == 0 )
		{
			const char* colon = strrchr( v, ':' ); // 127.0.0.1:port (or localhost:port) listens on loopback only
			o.hostPort = atoi( colon != nullptr ? colon + 1 : v );
			o.hostLoopback = strncmp( v, "127.0.0.1:", 10 ) == 0 || strncmp( v, "localhost:", 10 ) == 0;
		}
		else if ( strcmp( a, "--join" ) == 0 )
		{
			o.joinHost = v;
			size_t colon = o.joinHost.rfind( ':' );
			if ( colon != std::string::npos )
			{
				o.joinPort = atoi( o.joinHost.c_str() + colon + 1 );
				o.joinHost.resize( colon );
			}
		}
		else if ( strcmp( a, "--peers" ) == 0 )
			o.peers = atoi( v );
		else if ( strcmp( a, "--frames" ) == 0 )
			o.frames = atoi( v );
		else if ( strcmp( a, "--screenshot" ) == 0 )
			o.screenshot = v;
		else if ( strcmp( a, "--screenshot-at" ) == 0 )
		{
			for ( const char* c = v; *c != 0; )
			{
				o.shotsAt.push_back( atoi( c ) );
				const char* comma = strchr( c, ',' );
				c = comma != nullptr ? comma + 1 : c + strlen( c );
			}
		}
		else if ( strcmp( a, "--dump" ) == 0 )
		{
			int64_t tick = 0;
			const char* path = nullptr;
			if ( lpParseDumpArg( v, &tick, &path ) == false )
			{
				printf( "--dump wants tick:path\n" );
				return 1;
			}
			o.dumps.push_back( { tick, path } );
		}
		else if ( strcmp( a, "--script" ) == 0 )
			o.script = v;
		else if ( strcmp( a, "--record" ) == 0 )
			o.record = v;
		else if ( strcmp( a, "--hash-log" ) == 0 )
			o.hashLog = v;
		else if ( strcmp( a, "--bombard" ) == 0 )
			o.bombard = atoi( v );
		else if ( strcmp( a, "--fragment-scale" ) == 0 )
			o.fragmentScale = (float)atof( v );
		else if ( strcmp( a, "--finer" ) == 0 )
			o.finer = (float)atof( v );
		else if ( strcmp( a, "--full-jobs" ) == 0 )
			o.fullJobs = atoi( v );
		else if ( strcmp( a, "--max-debris" ) == 0 )
			o.maxDebris = atoi( v );
		else if ( strcmp( a, "--rest" ) == 0 )
			o.rest = atoi( v );
		else if ( strcmp( a, "--render-scale" ) == 0 )
			o.renderScale = (float)atof( v );
		else if ( strcmp( a, "--vsync" ) == 0 )
			o.vsync = atoi( v ) != 0;
		else if ( strcmp( a, "--width" ) == 0 )
			o.width = atoi( v );
		else if ( strcmp( a, "--height" ) == 0 )
			o.height = atoi( v );
		else if ( strcmp( a, "--camera" ) == 0 )
		{
			o.haveCamera = sscanf( v, "%f,%f,%f,%f,%f", &o.camera[0], &o.camera[1], &o.camera[2], &o.camera[3], &o.camera[4] ) == 5;
		}
		else if ( strcmp( a, "--hide-ui" ) == 0 )
		{
			o.hideUi = true;
			takes = false;
		}
		else if ( strcmp( a, "--follow" ) == 0 )
		{
			o.follow = true;
			takes = false;
		}
		else if ( strcmp( a, "--control" ) == 0 )
			o.controlPort = atoi( v );
		else if ( strcmp( a, "--paused" ) == 0 )
		{
			o.startPaused = true;
			takes = false;
		}
		else if ( strcmp( a, "--allow-input" ) == 0 )
		{
			o.allowInput = true;
			takes = false;
		}
		else if ( strcmp( a, "--background" ) == 0 )
		{
			o.background = true;
			takes = false;
		}
		else if ( strcmp( a, "--window" ) == 0 )
			o.haveWindowPos = sscanf( v, "%d,%d", &o.windowPos[0], &o.windowPos[1] ) == 2;
		else
		{
			printf( "usage: sandbox [--scene walls|house|town|tower|pile|lumber|ruins|yard|keep|track|mech] [--workers N] [--frames N] [--screenshot out.png]\n"
					"               [--screenshot-at f1,f2,...] [--dump tick:path.json] [--physics box3d|integer]\n"
					"               [--script file] [--record file] [--hash-log file] [--bombard period] [--fragment-scale F] [--full-jobs N]\n"
					"               [--max-debris N] [--rest N] [--render-scale F] [--vsync 0|1] [--camera x,y,z,yawDeg,pitchDeg] [--hide-ui] [--follow]\n"
					"               [--input-delay ticks] [--host [127.0.0.1:]port [--peers N] | --join host:port]\n"
					"               [--control port [--paused] [--allow-input]] [--background] [--window x,y] [--width W] [--height H]\n" );
			return 1;
		}
		if ( takes )
		{
			++i;
		}
	}
	if ( o.controlPort >= 0 && o.frames > 0 )
	{
		printf( "--control and --frames each want the clock: give one\n" );
		return 1;
	}
	if ( o.controlPort >= 0 )
	{
		setvbuf( stdout, nullptr, _IONBF, 0 ); // a launcher reads the port and the reports from a log file as they come
	}

	sapp_desc desc = {};
	desc.init_cb = Init;
	desc.frame_cb = Frame;
	desc.cleanup_cb = Cleanup;
	desc.event_cb = Event_;
	desc.width = o.width;
	desc.height = o.height;
	desc.window_title = "lowpoly-fracture sandbox";
	desc.swap_interval = o.vsync ? 1 : 0;
	desc.logger.func = slog_func;
	desc.win32.no_activate = o.background;
	sapp_run( &desc );
	return 0;
}
