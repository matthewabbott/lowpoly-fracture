// SPDX-License-Identifier: MIT
// Rigs: the hexapod kit standing on its servos, kinematics, IK and capability.

#include "test_machines.h"
#include "test_macros.h"

#include <math.h>
#include <stdio.h>

// The hexapod kit at z on flat ground, facing +z, left to settle for some steps
static int Mech( Sim* s, float z, int settle )
{
	int rig = lpAddHexapod( s->world, (lpVec3){ 0.0f, 0.0f, z }, 0.0f, 0 );
	Run( s, settle );
	return rig;
}

static int TorsoOf( const Sim* s, int rig )
{
	return lpWorld_GetRigState( s->world, rig ).body;
}

typedef struct StandReport
{
	float sink;		   // how far the torso settled below where it was built, m
	float tilt;		   // worst tilt over the last half, radians
	float torqueShare; // peak motor torque over its cap after the first second (the landing)
	float gap;		   // worst distance between a hinge's two ends after the first second, m
	float frameError;  // worst angle between the rig state's up or forward and the torso body's, after the first second
	int worstJoint;
	int asleepTick;	   // first tick the torso slept (-1: never)
	float speed;	   // of the torso at the end
	bool valid;
} StandReport;

// The kit dropped `drop` onto flat ground, turned by yaw, and left standing for `ticks` steps
static StandReport Stand( int subSteps, int ticks, float drop, float yaw )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, drop, 0.0f }, yaw, 0 );
	lpPhysBody id = s.world->bodies.data[TorsoOf( &s, rig )].id;
	float built = (float)lpPhys_GetWorldCenter( s.world->phys, id ).y;
	StandReport r = { 0 };
	r.asleepTick = -1;
	r.worstJoint = -1;
	for ( int t = 0; t < ticks; ++t )
	{
		lpWorld_Step( s.world, 1.0f / 60.0f, subSteps );
		bool sleeping = lpPhys_IsAwake( s.world->phys, id ) == false;
		lpQuat q = lpPhys_GetTransform( s.world->phys, id ).q;
		lpVec3 up = lpRotateVector( q, (lpVec3){ 0.0f, 1.0f, 0.0f } );
		if ( t >= ticks / 2 )
		{
			r.tilt = fmaxf( r.tilt, Tilt( up ) );
		}
		if ( t >= 60 )
		{
			// lpRigState's up and forward are the torso's world directions (lpf.h): its body's +y and +z
			lpRigState rs = lpWorld_GetRigState( s.world, rig );
			lpVec3 forward = lpRotateVector( q, (lpVec3){ 0.0f, 0.0f, 1.0f } );
			float upAngle = lpAtan2( lpLength( lpCross( rs.up, up ) ), lpDot( rs.up, up ) );
			float forwardAngle = lpAtan2( lpLength( lpCross( rs.forward, forward ) ), lpDot( rs.forward, forward ) );
			r.frameError = fmaxf( r.frameError, fmaxf( upAngle, forwardAngle ) );
		}
		for ( int i = 0; i < lpWorld_GetLinkCapacity( s.world ); ++i )
		{
			lpLinkState st = lpWorld_GetLinkState( s.world, i );
			if ( t >= 60 && st.alive && st.type == lp_linkHinge )
			{
				// Each end is placed by its own body (link.c), so their distance is the joint's gap
				r.gap = fmaxf( r.gap, lpLength( lpSubPos( st.pointB, st.pointA ) ) );
			}
			float share = st.alive && st.motorCap > 0.0f ? st.motorTorque / st.motorCap : 0.0f;
			if ( t >= 60 && share > r.torqueShare )
			{
				r.torqueShare = share;
				r.worstJoint = (int)( st.userId & 15 );
			}
		}
		if ( r.asleepTick < 0 && sleeping )
		{
			r.asleepTick = t;
		}
	}
	r.speed = lpLength( lpPhys_GetLinearVelocity( s.world->phys, id ) );
	r.sink = built - (float)lpPhys_GetWorldCenter( s.world->phys, id ).y;
	r.valid = lpWorld_Validate( s.world );
	DestroySim( &s );
	return r;
}

// Box3D holds a 3.6 t mech on 18 servos at 4 substeps: built resting on the ground (facing +z or turned) or dropped
// 5 cm, it settles within 3 cm, level, its servos under 70%, no joint gaping over 1 cm, and falls asleep (R1's words).
// And the state it reports is the torso's: lpRigState's up and forward within a degree of its body's (a rig's model
// turned from its body shows here, while the body itself stands level)
static int TestKitStands( void )
{
	int subSteps[4] = { 4, 4, 8, 4 };
	float drops[4] = { 0.0f, 0.05f, 0.05f, 0.0f };
	float yaws[4] = { 0.0f, 0.0f, 0.0f, 0.3f }; // turned: its forward off the world's axes
	for ( int k = 0; k < 4; ++k )
	{
		StandReport r = Stand( subSteps[k], 600, drops[k], yaws[k] );
		printf( "  %d substeps, dropped %.2f m, turned %.1f rad: sag %.3f m, tilt %.2f deg, torque/cap %.2f "
				"(joint %d), worst gap %.4f m after 1 s, asleep at tick %d; reported up and forward off the "
				"torso's by %.3f deg at worst\n",
				subSteps[k], drops[k], yaws[k], r.sink - drops[k], r.tilt * 57.29578f, r.torqueShare,
				r.worstJoint, r.gap, r.asleepTick, r.frameError * 57.29578f );
		ENSURE( r.valid );
		ENSURE( r.sink - drops[k] < 0.03f && r.tilt < 0.0175f && r.speed < 0.001f );
		ENSURE( r.asleepTick >= 0 && r.asleepTick < 240 );
		ENSURE( r.torqueShare < 0.7f && r.gap < 0.01f );
		ENSURE( r.frameError < 0.0175f );
	}
	return 0;
}

// IK finds the angles back from where they put the foot, to a millimetre, for every leg, from a cold start
static int TestRigIKRoundTrip( void )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, lpVec3_zero, 0.0f, 0 );
	const lpRig* r = s.world->rigs.data + rig;
	uint64_t state = 0x1234;
	float worst = 0.0f;
	for ( int trial = 0; trial < 60; ++trial )
	{
		const lpLimb* limb = r->limbs + trial % 6;
		float truth[LP_MAX_LIMB_JOINTS], q[LP_MAX_LIMB_JOINTS] = { 0.0f, 0.0f, 0.0f };
		for ( int k = 0; k < 3; ++k )
		{
			state = lpMix64( state + 1 );
			float u = (float)( state >> 40 ) / 16777216.0f;
			truth[k] = limb->lower[k] + 0.1f + u * ( limb->upper[k] - limb->lower[k] - 0.2f );
		}
		lpVec3 axes[3], origins[3];
		lpVec3 target = lpLimbForward( s.world, limb, 3, truth, limb->foot, axes, origins );
		float residual = lpLimbIK( s.world, limb, 3, limb->foot, target, q );
		// Warm-started from a nearby pose, as each step is
		float near[3] = { truth[0] + 0.05f, truth[1] - 0.05f, truth[2] + 0.05f };
		float warm = lpLimbIK( s.world, limb, 3, limb->foot, target, near );
		worst = fmaxf( worst, warm );
		if ( trial < 3 )
		{
			printf( "  trial %d: cold %.5f m, warm %.6f m\n", trial, residual, warm );
		}
	}
	printf( "  worst warm residual %.6f m over 60 poses\n", worst );
	ENSURE( worst < 0.001f );
	DestroySim( &s );
	return 0;
}

// How far the model (link frames and measured angles) puts a limb's foot from where its body has it
static float ModelFootError( const Sim* s, int rig, int i )
{
	const lpRig* r = s->world->rigs.data + rig;
	const lpLimb* limb = r->limbs + i;
	float q[3];
	for ( int k = 0; k < 3; ++k )
	{
		q[k] = s->world->links.data[limb->def.links[k]].angle;
	}
	lpVec3 axes[3], origins[3];
	lpWorldTransform xf = lpGetTransform( s->world, s->world->bodies.data + r->body );
	lpPos model = lpTransformWorldPoint( xf, lpLimbForward( s->world, limb, 3, q, limb->foot, axes, origins ) );
	return lpLength( lpSubPos( model, lpFootWorld( s->world, limb ) ) );
}

// A leg that loses its tibia has its foot at the end of its femur (too short to stand on, it is held up)
static int TestRigStumpFoot( void )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 0.05f, 0.0f }, 0.0f, 0 );
	Run( &s, 60 );
	const lpLimb* limb = s.world->rigs.data[rig].limbs + 1;
	const lpLink* knee = s.world->links.data + limb->def.links[2];
	int femurEnd = limb->prox[2];
	int femurBody = s.world->pieces.data[knee->ends[femurEnd].piece].body;
	lpVec3 kneeLocal = knee->ends[femurEnd].frame.p; // the femur's end, in its body's frame
	lpDestroyLink( s.world, limb->def.links[2] );
	Run( &s, 1 );
	lpPos kneePoint = lpTransformWorldPoint( lpGetTransform( s.world, s.world->bodies.data + femurBody ), kneeLocal );
	lpLimbState st = lpWorld_GetLimbState( s.world, rig, 1 );
	float off = lpLength( lpSubPos( st.foot, kneePoint ) );
	printf( "  after the knee went: %d joints, foot %.3f m from the femur's end, reach %.2f m, able %d\n", st.joints, off, st.reach,
			st.able );
	ENSURE( st.joints == 2 && st.attached && off < 0.05f && st.footBody == femurBody );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// IK on the stump: what it can reach it reaches, what it cannot it comes as near as it can, inside its limits
static int TestRigStumpIK( void )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 0.05f, 0.0f }, 0.0f, 0 );
	Run( &s, 30 );
	lpDestroyLink( s.world, s.world->rigs.data[rig].limbs[1].def.links[2] );
	Run( &s, 1 );
	const lpLimb* limb = s.world->rigs.data[rig].limbs + 1;
	lpVec3 axes[3], origins[3];
	float truth[2] = { 0.2f, -0.3f };
	lpVec3 target = lpLimbForward( s.world, limb, 2, truth, limb->foot, axes, origins );
	float q[2] = { 0.0f, 0.0f };
	float reached = lpLimbIK( s.world, limb, 2, limb->foot, target, q );
	// Far out along the leg: the best it can do is the femur stretched toward it, at its limit
	lpVec3 far = lpMulAdd( origins[1], 10.0f, lpNormalize( lpSub( target, origins[1] ) ) );
	float q2[2] = { 0.0f, 0.0f };
	float shortfall = lpLimbIK( s.world, limb, 2, limb->foot, far, q2 );
	printf( "  stump IK: reachable %.5f m short, far target %.2f m short, angles %.2f %.2f within [%.2f, %.2f]\n", reached,
			shortfall, q2[0], q2[1], limb->lower[1], limb->upper[1] );
	ENSURE( reached < 0.001f );
	ENSURE( shortfall < 10.0f && shortfall > 8.0f );
	ENSURE( q2[0] >= limb->lower[0] && q2[0] <= limb->upper[0] && q2[1] >= limb->lower[1] && q2[1] <= limb->upper[1] );
	DestroySim( &s );
	return 0;
}

// A crouch lowers the torso by its share of the stand height without moving the feet; then it settles and sleeps
static int TestRigCrouch( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, 0.0f, 120 );
	lpRigState before = lpWorld_GetRigState( s.world, rig );
	lpPos feet[6];
	for ( int i = 0; i < 6; ++i )
	{
		feet[i] = lpWorld_GetLimbState( s.world, rig, i ).foot;
	}
	lpRigControl c = { 0.0f, 0.0f, 0.0f, 0.5f };
	lpWorld_SetRigControl( s.world, rig, &c );
	Run( &s, 180 );
	lpRigState after = lpWorld_GetRigState( s.world, rig );
	float moved = 0.0f;
	for ( int i = 0; i < 6; ++i )
	{
		moved = fmaxf( moved, lpLength( lpSubPos( lpWorld_GetLimbState( s.world, rig, i ).foot, feet[i] ) ) );
	}
	const lpRigDef* def = &s.world->rigs.data[rig].def;
	float want = 0.5f * def->gait.crouchDepth * def->standHeight;
	float drop = before.height - after.height;
	printf( "  crouch: dropped %.3f m (wanted %.3f), feet moved %.3f m, idle %d\n", drop, want, moved, after.idle );
	ENSURE( fabsf( drop - want ) < 0.03f && moved < 0.02f );
	Run( &s, 240 );
	ENSURE( lpWorld_GetRigState( s.world, rig ).idle );
	ENSURE( lpPhys_IsAwake( s.world->phys, s.world->bodies.data[after.body].id ) == false );
	DestroySim( &s );
	return 0;
}

// The same controls at the same ticks give the same world, whatever the worker count
static uint64_t Crouches( int workers )
{
	Sim s = CreateSimWorkers( -1, workers );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 0.05f, 0.0f }, 0.4f, 1 );
	for ( int t = 0; t < 240; ++t )
	{
		if ( t == 60 || t == 150 )
		{
			lpRigControl c = { 0.0f, 0.0f, 0.0f, t == 60 ? 0.8f : 0.2f };
			lpWorld_SetRigControl( s.world, rig, &c );
		}
		Run( &s, 1 );
	}
	uint64_t h = lpWorld_Hash( s.world );
	DestroySim( &s );
	return h;
}

static int TestRigDeterminism( void )
{
	ENSURE( SameAtWorkers( Crouches ) );
	return 0;
}

// ---- walking ----

typedef struct WalkReport
{
	lpVec3 start, end; // the torso's frame
	float tiltRms;	   // radians, after the first second
	float worstTilt;
	float slip;		   // the most a planted foot moved before it lifted, m (after the first second)
	int strides;	   // liftoffs
	float yaw;		   // heading turned, radians (unwrapped, left positive)
	bool valid;
} WalkReport;

static float Heading( const Sim* s, int rig )
{
	lpRigState st = lpWorld_GetRigState( s->world, rig );
	return lpAtan2( st.forward.x, st.forward.z ); // turning left from +z (toward +x) is positive
}

static lpVec3 ToVec( lpPos p )
{
	return (lpVec3){ (float)p.x, (float)p.y, (float)p.z };
}

// Walks the rig with a control for `ticks` steps
static WalkReport Walk( Sim* s, int rig, lpRigControl control, int ticks )
{
	WalkReport r = { 0 };
	lpWorld_SetRigControl( s->world, rig, &control );
	lpRigState st = lpWorld_GetRigState( s->world, rig );
	r.start = ToVec( st.position );
	lpPos plantedAt[LP_MAX_RIG_LIMBS];
	float moved[LP_MAX_RIG_LIMBS] = { 0 };
	bool wasPlanted[LP_MAX_RIG_LIMBS] = { 0 };
	int plantedFor[LP_MAX_RIG_LIMBS] = { 0 }; // steps the foot has been planted
	for ( int i = 0; i < st.limbCount; ++i )
	{
		lpLimbState ls = lpWorld_GetLimbState( s->world, rig, i );
		wasPlanted[i] = ls.planted;
		plantedAt[i] = ls.foot;
	}
	float heading = Heading( s, rig );
	double tiltSum = 0.0;
	int tiltCount = 0;
	for ( int t = 0; t < ticks; ++t )
	{
		Run( s, 1 );
		st = lpWorld_GetRigState( s->world, rig );
		float h = Heading( s, rig );
		float d = h - heading;
		d = d > 3.14159265f ? d - 6.2831853f : ( d < -3.14159265f ? d + 6.2831853f : d );
		r.yaw += d;
		heading = h;
		float tilt = Tilt( st.up );
		if ( t >= 60 )
		{
			tiltSum += (double)( tilt * tilt );
			tiltCount += 1;
			r.worstTilt = fmaxf( r.worstTilt, tilt );
		}
		for ( int i = 0; i < st.limbCount; ++i )
		{
			// Slip: how far a planted foot moves once it has settled, planted 0.3 s (a foot that lands late
			// finishes its landing first)
			lpLimbState ls = lpWorld_GetLimbState( s->world, rig, i );
			plantedFor[i] = ls.planted ? plantedFor[i] + 1 : 0;
			bool settled = plantedFor[i] >= 18;
			if ( settled && wasPlanted[i] == false )
			{
				plantedAt[i] = ls.foot;
				moved[i] = 0.0f;
			}
			else if ( settled )
			{
				lpVec3 d3 = lpSubPos( ls.foot, plantedAt[i] );
				moved[i] = fmaxf( moved[i], sqrtf( d3.x * d3.x + d3.z * d3.z ) );
			}
			else if ( wasPlanted[i] )
			{
				r.strides += 1;
				r.slip = t >= 60 ? fmaxf( r.slip, moved[i] ) : r.slip;
			}
			ls.planted = settled;
			wasPlanted[i] = ls.planted;
		}
	}
	r.end = ToVec( st.position );
	r.tiltRms = tiltCount > 0 ? (float)sqrt( tiltSum / tiltCount ) : 0.0f;
	r.valid = lpWorld_Validate( s->world );
	return r;
}

typedef struct StraightWalk
{
	float speed;	 // along its heading at the start, m/s
	float distance;	 // along that heading, m
	float lateral;	 // across it, m
	float top;		 // the gait's top speed
	int able;
	WalkReport walk;
} StraightWalk;

// The mech built at z facing yaw, settled `settle` steps, brought up to speed, then measured over 10 s at full speed
static StraightWalk WalkStraight( float z, float yaw, int settle )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 0.0f, z }, yaw, 0 );
	Run( &s, settle );
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f };
	Walk( &s, rig, go, 120 ); // up to speed
	lpVec3 f = lpWorld_GetRigState( s.world, rig ).forward;
	lpVec3 heading = lpNormalize( (lpVec3){ f.x, 0.0f, f.z } );
	StraightWalk run = { 0 };
	run.walk = Walk( &s, rig, go, 600 );
	lpVec3 d = lpSub( run.walk.end, run.walk.start );
	run.distance = d.x * heading.x + d.z * heading.z;
	run.lateral = fabsf( d.x * heading.z - d.z * heading.x );
	run.speed = run.distance / 10.0f;
	run.top = s.world->rigs.data[rig].def.gait.maxSpeed;
	run.able = lpWorld_GetRigState( s.world, rig ).able;
	DestroySim( &s );
	return run;
}

// Forward at full speed on flat ground: it keeps most of its top speed, straight (sideways off the heading it had at
// speed) and level, its planted feet gripping
static int TestRigWalksStraight( void )
{
	StraightWalk r = WalkStraight( -18.0f, 0.0f, 30 );
	printf( "  %.2f m/s of %.2f, %.2f m off its heading over %.1f m, tilt rms %.2f deg (worst %.2f), slip %.3f m, "
			"%d strides\n",
			r.speed, r.top, r.lateral, r.distance, r.walk.tiltRms * 57.29578f, r.walk.worstTilt * 57.29578f,
			r.walk.slip, r.walk.strides );
	ENSURE( r.walk.valid && r.able == 6 );
	// Straight: under 0.4 m off over its 22 m (nine neighbours, the start moved and turned up to 1.3 rad: 0.10 to
	// 0.18 m)
	ENSURE( r.speed >= 0.85f * r.top && r.lateral < 0.4f );
	// A toe drags a little as its load goes (the worst of 84 strides a little more)
	ENSURE( r.walk.tiltRms < 0.035f && r.walk.slip < 0.12f );
	return 0;
}

typedef struct FootCastRun
{
	int mostCasts;	  // in one step
	float slowest;	  // the least distance a mech went, m
	float worstTilt;
	int able;		  // legs able, of 12
	bool valid;
} FootCastRun;

// Two mechs side by side walking at full speed on flat ground, `cap` foot casts a step
static FootCastRun WalkTwo( int cap )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.maxFootCastsPerStep = cap;
	Sim s = CreateSimDef( ld, -1 );
	int rigs[2];
	lpPos start[2];
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f };
	for ( int k = 0; k < 2; ++k )
	{
		rigs[k] = lpAddHexapod( s.world, (lpVec3){ k == 0 ? -4.0f : 4.0f, 0.0f, -12.0f }, 0.0f, 0 );
	}
	Run( &s, 30 );
	FootCastRun run = { 0 };
	for ( int k = 0; k < 2; ++k )
	{
		lpWorld_SetRigControl( s.world, rigs[k], &go );
		start[k] = lpWorld_GetRigState( s.world, rigs[k] ).position;
	}
	for ( int t = 0; t < 480; ++t )
	{
		Run( &s, 1 );
		run.mostCasts = lpMaxInt( run.mostCasts, lpWorld_GetStats( s.world ).footCasts );
		for ( int k = 0; k < 2; ++k )
		{
			run.worstTilt = fmaxf( run.worstTilt, Tilt( lpWorld_GetRigState( s.world, rigs[k] ).up ) );
		}
	}
	run.slowest = 1e9f;
	for ( int k = 0; k < 2; ++k )
	{
		lpRigState st = lpWorld_GetRigState( s.world, rigs[k] );
		run.slowest = fminf( run.slowest, (float)( st.position.z - start[k].z ) );
		run.able += st.able;
	}
	run.valid = lpWorld_Validate( s.world );
	DestroySim( &s );
	return run;
}

// maxFootCastsPerStep caps a step's foothold casts; a foot not cast lands where it was planned (lpf.h): on flat
// ground two mechs on one cast a step never cast more, and walk about as far as on the default cap, level and whole
static int TestFootCastsCapped( void )
{
	int cap = lpDefaultWorldDef().maxFootCastsPerStep;
	FootCastRun uncapped = WalkTwo( cap );
	FootCastRun capped = WalkTwo( 1 );
	printf( "  default cap: up to %d casts a step, slowest mech %.1f m; 1 a step: up to %d, slowest %.1f m, "
			"tilt %.1f deg, %d legs able\n",
			uncapped.mostCasts, (double)uncapped.slowest, capped.mostCasts, (double)capped.slowest,
			(double)( capped.worstTilt * 57.29578f ), capped.able );
	ENSURE( uncapped.valid && capped.valid );
	// The case: uncapped, they cast more than once a step
	ENSURE( uncapped.mostCasts > 1 && uncapped.mostCasts <= cap );
	ENSURE( capped.mostCasts <= 1 );
	ENSURE( capped.able == 12 && capped.worstTilt < 0.1f );
	ENSURE( capped.slowest > 0.8f * uncapped.slowest );
	return 0;
}

// Turning in place at full rate
static int TestRigTurns( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, 0.0f, 30 );
	lpRigControl turn = { 0.0f, 0.0f, -1.0f, 0.0f }; // left
	Walk( &s, rig, turn, 60 );
	WalkReport r = Walk( &s, rig, turn, 240 );
	float rate = r.yaw / 4.0f;
	float moved = sqrtf( ( r.end.x - r.start.x ) * ( r.end.x - r.start.x ) + ( r.end.z - r.start.z ) * ( r.end.z - r.start.z ) );
	printf( "  %.2f rad/s of %.2f, moved %.2f m, tilt rms %.2f deg, slip %.3f m, %d strides\n", rate,
			s.world->rigs.data[rig].def.gait.maxTurn, moved, r.tiltRms * 57.29578f, r.slip, r.strides );
	ENSURE( r.valid && rate >= 0.5f && moved < 1.0f );
	DestroySim( &s );
	return 0;
}

// A static concrete ramp rising along +z from z0 to z1 by `rise`, then a flat top to z2
static void AddRamp( Sim* s, float z0, float z1, float z2, float rise )
{
	lpVec3 points[8] = { { -5.0f, 0.0f, z0 }, { 5.0f, 0.0f, z0 }, { -5.0f, 0.0f, z2 }, { 5.0f, 0.0f, z2 },
						 { -5.0f, rise, z1 }, { 5.0f, rise, z1 }, { -5.0f, rise, z2 }, { 5.0f, rise, z2 } };
	lpPartDef part = lpDefaultPartDef();
	part.points = points;
	part.pointCount = 8;
	part.material = lp_concrete;
	part.anchored = true;
	lpObjectDef def = ObjectAt( (lpPos){ 0 }, &part, 1, true );
	lpCreateObject( s->world, &def );
	lpWorld_SettleStructures( s->world );
}

// Up a 15 degree slope at most of its flat speed
static int TestRigClimbsSlope( void )
{
	Sim s = CreateSim( -1 );
	AddRamp( &s, 0.0f, 12.0f, 20.0f, 12.0f * 0.2679f );
	int rig = Mech( &s, -10.0f, 30 );
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f };
	float flatRun = 0.0f, slopeRun = 0.0f, worstTilt = 0.0f;
	int flatTicks = 0, slopeTicks = 0;
	for ( int t = 0; t < 900; ++t )
	{
		lpRigState before = lpWorld_GetRigState( s.world, rig );
		Walk( &s, rig, go, 1 );
		lpRigState st = lpWorld_GetRigState( s.world, rig );
		float z = (float)st.position.z, dz = (float)( st.position.z - before.position.z );
		if ( t > 90 && z > -7.0f && z < -3.0f )
		{
			flatRun += dz;
			flatTicks += 1;
		}
		if ( z > 3.0f && z < 9.0f )
		{
			slopeRun += dz;
			slopeTicks += 1;
			worstTilt = fmaxf( worstTilt, Tilt( st.up ) );
		}
	}
	float flat = flatTicks > 0 ? 60.0f * flatRun / (float)flatTicks : 0.0f;
	float slope = slopeTicks > 0 ? 60.0f * slopeRun / (float)slopeTicks : 0.0f;
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	printf( "  flat %.2f m/s, up the slope %.2f m/s (%.0f%%), worst tilt on it %.1f deg, ended at z %.1f\n", flat, slope,
			100.0f * slope / fmaxf( flat, 1e-3f ), worstTilt * 57.29578f, (float)st.position.z );
	ENSURE( slopeTicks > 0 && slope >= 0.6f * flat && st.able == 6 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// Up onto a 0.4 m step and down off it again
static int TestRigStepsUpAndDown( void )
{
	Sim s = CreateSim( -1 );
	lpPartDef part = BoxPart( (lpVec3){ 0.0f, 0.2f, 4.0f }, (lpVec3){ 5.0f, 0.2f, 4.0f }, lp_concrete );
	part.anchored = true;
	lpObjectDef def = ObjectAt( (lpPos){ 0 }, &part, 1, true );
	lpCreateObject( s.world, &def );
	lpWorld_SettleStructures( s.world );
	int rig = Mech( &s, -6.0f, 30 );
	lpRigControl go = { 0.6f, 0.0f, 0.0f, 0.0f };
	float topHeight = 0.0f, worstTilt = 0.0f;
	for ( int t = 0; t < 1200; ++t )
	{
		Walk( &s, rig, go, 1 );
		lpRigState st = lpWorld_GetRigState( s.world, rig );
		if ( st.position.z > 3.0f && st.position.z < 5.0f )
		{
			topHeight = fmaxf( topHeight, (float)st.position.y );
		}
		worstTilt = fmaxf( worstTilt, Tilt( st.up ) );
	}
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	float stand = s.world->rigs.data[rig].def.standHeight;
	printf( "  on top the torso stood %.2f m up (%.2f over the step), worst tilt %.1f deg, ended at z %.1f\n", topHeight,
			topHeight - 0.4f, worstTilt * 57.29578f, (float)st.position.z );
	ENSURE( topHeight - 0.4f > stand - 0.1f && st.position.z > 10.0f && worstTilt < 0.2f && st.able == 6 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// Stopped from full speed it pulls up within 1.5 m, tidies its feet and falls asleep
static int TestRigStops( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, -10.0f, 30 );
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f }, stop = { 0 };
	Walk( &s, rig, go, 240 );
	WalkReport r = Walk( &s, rig, stop, 60 );
	int asleep = -1;
	for ( int t = 0; t < 300 && asleep < 0; ++t )
	{
		Run( &s, 1 );
		lpPhysBody torso = s.world->bodies.data[lpWorld_GetRigState( s.world, rig ).body].id;
		asleep = lpPhys_IsAwake( s.world->phys, torso ) ? -1 : t + 60;
	}
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	float ran = (float)st.position.z - r.start.z;
	printf( "  ran on %.2f m after the stop, asleep %d steps after it, idle %d\n", ran, asleep, st.idle );
	ENSURE( ran < 1.5f && asleep >= 0 && asleep < 240 );
	DestroySim( &s );
	return 0;
}

// Walking and turning: the same world at 1, 4 and 8 workers
static uint64_t WalksAndTurns( int workers )
{
	Sim s = CreateSimWorkers( -1, workers );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 0.0f, -5.0f }, 0.3f, 2 );
	lpRigControl a = { 1.0f, 0.0f, 0.3f, 0.0f }, b = { 0.4f, 0.5f, -0.6f, 0.3f };
	Walk( &s, rig, a, 150 );
	Walk( &s, rig, b, 150 );
	uint64_t h = lpWorld_Hash( s.world );
	DestroySim( &s );
	return h;
}

static int TestRigWalkDeterminism( void )
{
	ENSURE( SameAtWorkers( WalksAndTurns ) );
	return 0;
}

// The model puts a bent leg's foot where the bodies have it (floating, so nothing loads the joints)
static int TestRigModelBent( void )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 5.0f, 0.0f }, 0.4f, 0 );
	for ( int b = 0; b < s.world->bodies.count; ++b )
	{
		if ( s.world->bodies.data[b].alive && LP_PHYS_NULL( s.world->bodies.data[b].id ) == false &&
			 lpPhys_IsDynamic( s.world->phys, s.world->bodies.data[b].id ) )
		{
			lpWorld_SetGravityScale( s.world, b, 0.0f );
		}
	}
	s.world->rigs.data[rig].alive = false; // hold the targets set here
	float angles[3] = { 0.35f, -0.4f, 0.5f };
	for ( int i = 0; i < 6; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			lpWorld_SetLinkTarget( s.world, s.world->rigs.data[rig].limbs[i].def.links[k], angles[k] * ( i % 2 == 0 ? 1.0f : -0.7f ) );
		}
	}
	Run( &s, 120 );
	float worst = 0.0f;
	for ( int i = 0; i < 6; ++i )
	{
		float off = ModelFootError( &s, rig, i );
		printf( "  leg %d: model foot %.3f m from the body's\n", i, off );
		worst = fmaxf( worst, off );
	}
	ENSURE( worst < 0.02f );
	DestroySim( &s );
	return 0;
}

// The mech yard's patrol: round the loop over the step, the rubble and the hump, past the crates, the wall and the car,
// and back, in order, with every leg on
static int TestRigPatrols( void )
{
	Sim s = CreateSim( lp_sceneMech );
	static const float corners[4][2] = { { 0.0f, 20.0f }, { 16.0f, 20.0f }, { 16.0f, -20.0f }, { 0.0f, -20.0f } };
	int reached = 0, lapTick = -1;
	for ( int t = 0; t < 4800 && reached < 4; ++t )
	{
		lpSceneDrive( s.world, lp_sceneMech, t );
		Run( &s, 1 );
		lpRigState st = lpWorld_GetRigState( s.world, 0 );
		float dx = (float)st.position.x - corners[reached][0], dz = (float)st.position.z - corners[reached][1];
		if ( dx * dx + dz * dz < 16.0f )
		{
			reached += 1;
			lapTick = t;
		}
		if ( t % 300 == 0 )
		{
			ENSURE( lpWorld_Validate( s.world ) );
		}
	}
	lpRigState st = lpWorld_GetRigState( s.world, 0 );
	printf( "  round the yard (about 110 m) in %.1f s, %d legs able, torso %.2f m over its feet\n", (float)lapTick / 60.0f, st.able, st.height );
	ENSURE( reached == 4 && st.able == 6 );
	DestroySim( &s );
	return 0;
}

// ---- damage ----

// A leg off at the hip: its first link goes, and the leg with it
static void LoseLeg( Sim* s, int rig, int limb )
{
	lpDestroyLink( s->world, s->world->rigs.data[rig].limbs[limb].def.links[0] );
}

typedef struct Hobble
{
	float speed; // m/s along where it faced when it set off
	float drift; // m across it
	float tiltRms, worstTilt;
	float height;
	int able;
	bool crawling;
	bool valid;
	float pegDepth; // how far below the torso leg 1 reaches at the end
	float fluid;	// what is left in its hydraulic reservoir, 0 to 1
} Hobble;

// The mech as built, damaged by `harm`, given `wait` steps to find its feet, then walked forward for `ticks`
static Hobble WalkDamagedAfter( void ( *harm )( Sim*, int ), int wait, int ticks )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, -15.0f, 30 );
	harm( &s, rig );
	Run( &s, wait );
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	lpVec3 heading = lpNormalize( (lpVec3){ st.forward.x, 0.0f, st.forward.z } );
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f };
	Walk( &s, rig, go, 60 );
	WalkReport w = Walk( &s, rig, go, ticks );
	lpVec3 moved = lpSub( w.end, w.start );
	Hobble h;
	h.speed = lpDot( moved, heading ) * 60.0f / (float)ticks;
	h.drift = lpAbsFloat( lpDot( moved, lpCross( (lpVec3){ 0.0f, 1.0f, 0.0f }, heading ) ) );
	h.tiltRms = w.tiltRms;
	h.worstTilt = w.worstTilt;
	st = lpWorld_GetRigState( s.world, rig );
	h.height = st.height;
	h.able = st.able;
	h.crawling = st.crawling;
	h.valid = w.valid;
	h.pegDepth = lpWorld_GetLimbState( s.world, rig, 1 ).depth;
	h.fluid = -1.0f;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( s.world ) && h.fluid < 0.0f; ++i )
	{
		lpPieceInfo info = lpWorld_GetPieceInfo( s.world, i );
		h.fluid = info.body >= 0 && info.tag == lp_tagReservoir ? lpWorld_GetPiecePool( s.world, i, NULL ) : -1.0f;
	}
	DestroySim( &s );
	return h;
}

static Hobble WalkDamaged( void ( *harm )( Sim*, int ), int ticks )
{
	return WalkDamagedAfter( harm, 120, ticks );
}

static void HarmNone( Sim* s, int rig )
{
	(void)s;
	(void)rig;
}

static void HarmOneLeg( Sim* s, int rig )
{
	LoseLeg( s, rig, 1 ); // the right middle
}

static void HarmOpposite( Sim* s, int rig )
{
	LoseLeg( s, rig, 1 );
	LoseLeg( s, rig, 4 ); // both middles
}

static void HarmSameSide( Sim* s, int rig )
{
	LoseLeg( s, rig, 0 );
	LoseLeg( s, rig, 2 ); // right front and rear
}

static void HarmThreeLegs( Sim* s, int rig )
{
	LoseLeg( s, rig, 1 );
	LoseLeg( s, rig, 3 );
	LoseLeg( s, rig, 5 );
}

// A heavy shot through the lower tibia: what is left of it below the knee is a peg
static void HarmPeg( Sim* s, int rig )
{
	const lpLimb* limb = s->world->rigs.data[rig].limbs + 1;
	const lpLink* knee = s->world->links.data + limb->def.links[2];
	lpVec3 top = knee->ends[1 - limb->prox[2]].frame.p;
	lpVec3 at = lpLerp( top, limb->foot, 0.6f );
	lpImpactDef impact = { 0 };
	impact.point = lpTransformWorldPoint( lpGetTransform( s->world, s->world->bodies.data + limb->tipBody ), at );
	impact.direction = (lpVec3){ -1.0f, 0.0f, 0.0f };
	impact.radius = 0.25f;
	impact.energy = 40000.0f;
	lpWorld_AddImpact( s->world, &impact );
}

static void HarmStump( Sim* s, int rig )
{
	lpDestroyLink( s->world, s->world->rigs.data[rig].limbs[1].def.links[2] ); // the tibia falls: a femur alone is too short
}

static void HarmWeakLeg( Sim* s, int rig )
{
	for ( int k = 0; k < 3; ++k )
	{
		lpLink* l = s->world->links.data + s->world->rigs.data[rig].limbs[1].def.links[k];
		l->health = 0.4f * l->def.strength; // its servos hold 40% of their torque
	}
}

static void HarmLimpLeg( Sim* s, int rig )
{
	// The hip no longer carries the lines: what lies beyond it goes unfed, and its servos limp
	lpLink* hip = s->world->links.data + s->world->rigs.data[rig].limbs[1].def.links[0];
	hip->def.carries = 0;
	lpCarriersChanged( s->world, 0xFF, -1, -1 );
}

static void PrintHobble( const char* what, Hobble h, float intact )
{
	printf( "  %s: %.2f m/s (%.0f%%), drift %.2f m, tilt rms %.1f deg (worst %.1f), height %.2f m, %d able%s\n", what, h.speed,
			100.0f * h.speed / intact, h.drift, 57.29578f * h.tiltRms, 57.29578f * h.worstTilt, h.height, h.able, h.crawling ? ", crawling" : "" );
}

// It keeps walking on five legs, keeps going on four with two opposite legs off (walking, or on its belly when it
// stalls), and drags itself on three. With two off one side one leg is left there and no foot lifts without tipping
// it over: it stays up and keeps moving, forward on its belly or crabwise on its feet, and which of the two is not
// promised. The floors are set from perturbed runs (docs/catalogue.md, R9, has them and what was tried).
static int TestRigLosesLegs( void )
{
	Hobble intact = WalkDamaged( HarmNone, 600 );
	Hobble one = WalkDamaged( HarmOneLeg, 600 );
	Hobble opposite = WalkDamaged( HarmOpposite, 600 );
	Hobble side = WalkDamaged( HarmSameSide, 600 );
	Hobble three = WalkDamaged( HarmThreeLegs, 600 );
	PrintHobble( "intact", intact, intact.speed );
	PrintHobble( "one leg off", one, intact.speed );
	PrintHobble( "both middles off", opposite, intact.speed );
	PrintHobble( "right front and rear off", side, intact.speed );
	PrintHobble( "three off", three, intact.speed );
	ENSURE( intact.valid && one.valid && opposite.valid && side.valid && three.valid );
	// Fewer legs swing in more turns (on five, half its pace; on four, a third): five legs make 70% of what they are asked
	ENSURE( one.able == 5 && one.speed >= 0.25f * intact.speed && one.drift < 2.0f );
	ENSURE( opposite.able == 4 && opposite.speed >= 0.02f );
	ENSURE( side.able == 4 && side.worstTilt < 0.52f && ( side.speed >= 0.02f || side.drift >= 0.5f ) );
	ENSURE( three.able == 3 && three.crawling && three.speed >= 0.05f && three.worstTilt < 0.52f );
	return 0;
}

// A leg shot through below the knee walks on what is left of its tibia, a peg (it reaches 1.2 m instead of 1.9, still
// enough to stand level at full height). One that lost its whole tibia holds the femur up (too short to reach the ground)
// and the rest walk on
static int TestRigWalksOnAPeg( void )
{
	Hobble intact = WalkDamaged( HarmNone, 300 );
	Hobble peg = WalkDamaged( HarmPeg, 600 );
	Hobble stump = WalkDamaged( HarmStump, 600 );
	PrintHobble( "on a peg", peg, intact.speed );
	PrintHobble( "a femur held up", stump, intact.speed );
	ENSURE( peg.valid && peg.able == 6 && peg.tiltRms < 0.087f && peg.speed >= 0.5f * intact.speed );
	ENSURE( peg.pegDepth < 1.5f );
	ENSURE( stump.valid && stump.able == 5 && stump.tiltRms < 0.087f );
	return 0;
}

static void HarmBleed( Sim* s, int rig )
{
	s->world->pools.data[0].seal = 0.0f; // its valves stuck open: the reservoir bleeds until it is dry
	LoseLeg( s, rig, 1 );
}

// A leg shot off opens a leak in its hydraulics: the valves close it in a few seconds, and it walks on having lost part of
// its fluid. With its valves stuck open it bleeds dry: its servos weaken below 30%, the body sinks, and it slows to a
// stop
static int TestRigBleedsOut( void )
{
	Hobble intact = WalkDamaged( HarmNone, 300 );
	Hobble valved = WalkDamagedAfter( HarmOneLeg, 900, 300 ); // 15 s after the shot, walked for 5
	Hobble bleeding = WalkDamagedAfter( HarmBleed, 900, 300 );
	PrintHobble( "a leg off, valves shut", valved, intact.speed );
	PrintHobble( "a leg off, bleeding", bleeding, intact.speed );
	printf( "  fluid left: %.2f with its valves, %.2f bleeding\n", valved.fluid, bleeding.fluid );
	ENSURE( valved.valid && bleeding.valid );
	// On five legs it makes 70% of the half pace five legs are asked (as in TestRigLosesLegs) when the gait does not
	// stall; the floor is set from perturbed runs, as there
	ENSURE( intact.fluid == 1.0f && valved.fluid > 0.6f && valved.fluid < 1.0f && valved.speed >= 0.15f * intact.speed );
	ENSURE( bleeding.fluid < 0.05f && bleeding.height < intact.height - 0.3f && bleeding.speed < 0.5f * valved.speed );
	return 0;
}

// A leg with 40% of its servos' torque: the body walks lower; a leg whose lines are cut goes limp and the others walk on
static int TestRigWeakAndLimpLegs( void )
{
	Hobble intact = WalkDamaged( HarmNone, 300 );
	Hobble weak = WalkDamaged( HarmWeakLeg, 600 );
	Hobble limp = WalkDamaged( HarmLimpLeg, 600 );
	PrintHobble( "a leg at 40%", weak, intact.speed );
	PrintHobble( "a leg limp", limp, intact.speed );
	// Floors set from perturbed runs, as in TestRigLosesLegs (the height is at one instant of a limp)
	ENSURE( weak.valid && weak.able == 6 && intact.height - weak.height >= 0.04f && weak.speed >= 0.12f * intact.speed );
	ENSURE( limp.valid && limp.able == 5 && limp.speed >= 0.25f * intact.speed );
	return 0;
}

// ---- strikes and grabs ----

static lpPos Offset( lpPos p, float x, float y, float z )
{
	return lpOffsetPos( p, (lpVec3){ x, y, z } );
}

// A front leg reaches up and ahead: out of the gait at once, its foot there within a second, to 5 cm; let go, it steps
// back in and the mech stands on six again
static int TestRigReaches( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, 0.0f, 60 );
	lpPos target = Offset( lpWorld_GetLimbState( s.world, rig, 0 ).foot, -0.4f, 0.8f, 0.5f );
	lpWorld_SetLimbTarget( s.world, rig, 0, true, target );
	int reachingAt = -1;
	for ( int t = 0; t < 60; ++t )
	{
		Run( &s, 1 );
		reachingAt = reachingAt < 0 && lpWorld_GetLimbState( s.world, rig, 0 ).reaching ? t : reachingAt;
	}
	float off = lpLength( lpSubPos( lpWorld_GetLimbState( s.world, rig, 0 ).foot, target ) );
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	float tilt = Tilt( st.up );
	lpWorld_SetLimbTarget( s.world, rig, 0, false, target );
	Run( &s, 120 );
	lpRigState after = lpWorld_GetRigState( s.world, rig );
	printf( "  reaching from step %d, the foot %.3f m from its target after 1 s, tilt %.1f deg; let go: %d planted\n", reachingAt,
			off, 57.29578f * tilt, after.planted );
	ENSURE( reachingAt >= 0 && reachingAt < 10 && off < 0.05f && tilt < 0.05f && after.planted == 6 );
	DestroySim( &s );
	return 0;
}

// Its right middle and rear legs gone, the right front cannot lift without tipping it over: told to reach, it leans,
// waits, and stays on its feet
static int TestRigStrikeWaitsForBalance( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, 0.0f, 30 );
	LoseLeg( &s, rig, 1 );
	LoseLeg( &s, rig, 2 );
	Run( &s, 120 );
	lpWorld_SetLimbTarget( s.world, rig, 0, true, Offset( lpWorld_GetLimbState( s.world, rig, 0 ).foot, 0.0f, 0.8f, 0.5f ) );
	bool reached = false;
	for ( int t = 0; t < 180; ++t )
	{
		Run( &s, 1 );
		reached = reached || lpWorld_GetLimbState( s.world, rig, 0 ).reaching;
	}
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	float tilt = Tilt( st.up );
	printf( "  one right leg left: reaching %d, %d planted, tilt %.1f deg, height %.2f m\n", reached, st.planted, 57.29578f * tilt, st.height );
	ENSURE( reached == false && st.planted >= 3 && tilt < 0.15f ); // a foot may be stepping as it leans
	DestroySim( &s );
	return 0;
}

// A stomp onto a glass pane (a skylight 30 cm up, set on the ground at its edges): raised, then driven down through it.
// Returns the pieces it broke off
static int Stomp( float health )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, 0.0f, 30 );
	lpPos foot = lpWorld_GetLimbState( s.world, rig, 0 ).foot;
	lpVec3 at = { (float)foot.x - 0.3f, 0.3f, (float)foot.z + 1.0f };
	AddBox( &s, at, (lpVec3){ 0.6f, 0.03f, 0.6f }, lp_glass, true );
	lpWorld_SettleStructures( s.world );
	for ( int k = 0; k < 3; ++k )
	{
		lpLink* l = s.world->links.data + s.world->rigs.data[rig].limbs[0].def.links[k];
		l->health = health * l->def.strength;
	}
	Run( &s, 30 );
	int before = lpWorld_GetStats( s.world ).pieceCount;
	lpWorld_SetLimbTarget( s.world, rig, 0, true, (lpPos){ at.x, at.y + 1.3f, at.z } );
	Run( &s, 50 );
	lpWorld_SetLimbTarget( s.world, rig, 0, true, (lpPos){ at.x, at.y - 0.6f, at.z } );
	Run( &s, 40 );
	int broke = lpWorld_GetStats( s.world ).pieceCount - before;
	DestroySim( &s );
	return broke;
}

// At full strength the stomp breaks at least half as much again as with its joints at half health (they jam: the leg
// swings slower and drives with half the torque)
static int TestRigStompsHarderWhole( void )
{
	int whole = Stomp( 1.0f );
	int hurt = Stomp( 0.5f );
	printf( "  a stomp on a glass pane broke off %d pieces whole, %d with its leg at half health\n", whole, hurt );
	ENSURE( whole > 0 && (float)whole >= 1.5f * (float)hurt );
	return 0;
}

// A claw grabs a 200 kg crate, lifts it half a metre, and drops it when the leg's tibia (the claw) is taken off
static int TestRigGrabs( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, 0.0f, 30 );
	lpPos foot = lpWorld_GetLimbState( s.world, rig, 0 ).foot;
	float half = 0.5f * lpCbrt( 200.0f / lpWorld_GetMaterial( s.world, lp_metal )->density );
	lpPartDef box = BoxPart( lpVec3_zero, (lpVec3){ half, half, half }, lp_metal );
	lpObjectDef def = ObjectAt( Offset( foot, 0.0f, half, 0.8f ), &box, 1, false );
	int crate = lpCreateObject( s.world, &def );
	Run( &s, 30 );
	// Reach at the crate's near face, low: the claw comes to rest against it
	lpPos face = Offset( def.transform.p, 0.0f, 0.0f, -half + 0.05f );
	lpWorld_SetLimbTarget( s.world, rig, 0, true, face );
	// Like a player: it grabs the moment the claw touches the crate (it touches the ground first, less than the crate)
	int grip = -1;
	lpLimbState st = { 0 };
	for ( int t = 0; t < 60 && grip < 0; ++t )
	{
		Run( &s, 1 );
		st = lpWorld_GetLimbState( s.world, rig, 0 );
		if ( st.touching >= 0 && lpWorld_GetPieceInfo( s.world, st.touching ).body == crate )
		{
			lpCommand claw = { 0 };
			claw.tick = (int64_t)lpWorld_GetTick( s.world );
			claw.kind = lp_commandClaw;
			claw.claw.rig = rig;
			claw.claw.limb = 0;
			claw.claw.mode = lp_clawGrab;
			claw.claw.maxForce = 40000.0f;
			claw.claw.maxTorque = 15000.0f;
			claw.claw.strength = 5000.0f;
			ENSURE( lpWorld_Submit( s.world, &claw ) );
			Run( &s, 1 ); // it grabs as the step begins
			grip = lpWorld_GetLimbState( s.world, rig, 0 ).grip;
		}
	}
	lpWorldTransform xf;
	lpWorld_GetBodyTransform( s.world, crate, &xf );
	float rest = (float)xf.p.y;
	lpWorld_SetLimbTarget( s.world, rig, 0, true, Offset( st.foot, 0.0f, 0.8f, 0.0f ) );
	Run( &s, 90 );
	lpWorld_GetBodyTransform( s.world, crate, &xf );
	float lifted = (float)xf.p.y;
	lpDestroyLink( s.world, s.world->rigs.data[rig].limbs[0].def.links[2] ); // the claw's knee goes
	Run( &s, 60 );
	lpWorld_GetBodyTransform( s.world, crate, &xf );
	float dropped = (float)xf.p.y;
	printf( "  touching piece %d, grip link %d; the crate at %.2f m, lifted to %.2f, after the claw went %.2f\n", st.touching, grip, rest,
			lifted, dropped );
	ENSURE( st.touching >= 0 && grip >= 0 && lifted - rest > 0.4f && dropped < lifted - 0.3f );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// ---- bones ----

// The body a limb's joint turns (its far end): joint 1 turns the femur
static int JointBody( const Sim* s, int rig, int limb, int joint )
{
	const lpLink* l = s->world->links.data + s->world->rigs.data[rig].limbs[limb].def.links[joint];
	return s->world->pieces.data[l->ends[1].piece].body;
}

// Legs whose femur is whole (its hip and knee hinges on one body)
static int WholeFemurs( const Sim* s, int rig )
{
	int whole = 0;
	for ( int i = 0; i < s->world->rigs.data[rig].limbCount; ++i )
	{
		const lpLink* knee = s->world->links.data + s->world->rigs.data[rig].limbs[i].def.links[2];
		whole += knee->alive && s->world->pieces.data[knee->ends[0].piece].body == JointBody( s, rig, i, 1 ) ? 1 : 0;
	}
	return whole;
}

// What the stress checks of a run did: solves, of the torso, bonds broken, the worst utilization judged and when
typedef struct BoneReport
{
	int solves, torsoSolves, breaks, firstBreak, landed;
	float peak;
	float impact, rebound; // the torso's speed down as it landed, and up after
} BoneReport;

static BoneReport RunBones( Sim* s, int rig, int steps )
{
	BoneReport r = { 0, 0, 0, -1, -1, 0.0f, 0.0f, 0.0f };
	float falling = 0.0f;
	for ( int t = 0; t < steps; ++t )
	{
		Run( s, 1 );
		lpStats st = lpWorld_GetStats( s->world );
		lpRigState rs = lpWorld_GetRigState( s->world, rig );
		r.solves += st.stressSolves;
		r.breaks += st.stressBreaks;
		r.firstBreak = r.firstBreak < 0 && st.stressBreaks > 0 ? t : r.firstBreak;
		for ( int j = 0; j < s->world->stressJobCount && st.stressSolves > 0; ++j )
		{
			r.torsoSolves += s->world->stressJobs[j].body == rs.body ? 1 : 0;
			r.peak = fmaxf( r.peak, s->world->stressJobs[j].peak );
		}
		// Landed: the torso stops falling
		float vy = rs.body >= 0 ? lpPhys_GetLinearVelocity( s->world->phys, s->world->bodies.data[rs.body].id ).y : 0.0f;
		falling = fminf( falling, vy );
		r.landed = r.landed < 0 && falling < -3.0f && vy > -1.0f ? t : r.landed;
		r.impact = -falling;
		r.rebound = r.landed >= 0 ? fmaxf( r.rebound, vy ) : 0.0f;
	}
	return r;
}

// Dropped 1.5 m on its feet: nothing breaks. Its bones are checked as it lands (the feet's hits jolt the legs).
static int TestRigLandsWhole( void )
{
	Sim s = CreateSim( -1 );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 1.5f, 0.0f }, 0.0f, 0 );
	Run( &s, 1 );
	lpStats before = lpWorld_GetStats( s.world );
	BoneReport r = RunBones( &s, rig, 240 );
	lpStats after = lpWorld_GetStats( s.world );
	lpRigState rs = lpWorld_GetRigState( s.world, rig );
	printf( "  dropped 1.5 m, landed at step %d at %.1f m/s (rebounding at %.1f): %d stress solves (%d of the torso), the worst joint "
			"at %.2f of its limit, %d broke; pieces %d -> %d, bonds %d -> %d, links %d -> %d; %d able, %.2f m over its feet\n",
			r.landed, r.impact, r.rebound, r.solves, r.torsoSolves, r.peak, r.breaks, before.pieceCount, after.pieceCount, before.bondCount,
			after.bondCount, before.linkCount, after.linkCount, rs.able, rs.height );
	// Its servos follow it down rather than fling it back up (at 4.4 m/s, before): what rebound is left is Box3D pushing
	// the soles back out of the ground, at up to the physics engine's contact speed (3 m/s)
	ENSURE( r.landed > 0 && r.solves > 0 && r.peak < 1.0f && r.breaks == 0 && r.rebound < 3.5f );
	ENSURE( after.pieceCount == before.pieceCount && after.bondCount == before.bondCount && after.linkCount == before.linkCount );
	ENSURE( rs.able == 6 );
	DestroySim( &s );
	return 0;
}

// The worst of a body's bonds: the least share of its strength left (1 when it has none), and whether any is broken
static float WeakestBond( const Sim* s, int body )
{
	float worst = 1.0f;
	for ( int i = 0; i < lpWorld_GetBondCapacity( s->world ); ++i )
	{
		lpBondInfo b = lpWorld_GetBondInfo( s->world, i );
		if ( b.alive && lpWorld_GetPieceInfo( s->world, b.pieceA ).body == body )
		{
			worst = fminf( worst, b.health / b.strength );
		}
	}
	return worst;
}

// A blow on a femur's weld, too weak to break the sheet metal, cracks it: standing, it holds the mech up; dropped
// 1.5 m, it snaps on landing, and only that one. The same rig dropped the same 1.5 m whole breaks nothing (R17,
// TestRigLandsWhole): the crack is what fails.
static int TestRigCrackedFemurSnaps( void )
{
	BoneReport r[2];
	int whole[2], able[2];
	bool legAble[2];
	float health = 0.0f;
	for ( int drop = 0; drop < 2; ++drop )
	{
		Sim s = CreateSim( -1 );
		int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, drop ? 1.5f : 0.0f, 0.0f }, 0.0f, 0 );
		int femur = JointBody( &s, rig, 1, 1 );
		lpWorldTransform xf;
		lpWorld_GetBodyTransform( s.world, femur, &xf );
		lpImpactDef crack = { 0 };
		crack.point = lpTransformWorldPoint( xf, (lpVec3){ 0.0f, 0.09f, 0.0f } ); // on top of the weld
		crack.direction = lpRotateVector( xf.q, (lpVec3){ 0.0f, -1.0f, 0.0f } );
		crack.radius = 0.3f;
		crack.energy = 4800.0f * LP_PI * crack.radius * crack.radius; // 4.8 kJ/m^2 at the centre: sheet metal takes 6
		lpWorld_AddImpact( s.world, &crack );
		Run( &s, 1 );
		// Cracked, not broken: the femur is still one body, its weld damaged
		bool oneBody = lpWorld_GetBodyInfo( s.world, femur ).pieceCount >= 2;
		health = oneBody ? WeakestBond( &s, femur ) : 0.0f;
		r[drop] = RunBones( &s, rig, 240 );
		whole[drop] = WholeFemurs( &s, rig );
		able[drop] = lpWorld_GetRigState( s.world, rig ).able;
		legAble[drop] = lpWorld_GetLimbState( s.world, rig, 1 ).able;
		ENSURE( lpWorld_Validate( s.world ) );
		DestroySim( &s );
	}
	printf( "  the weld cracked to %.2f of its strength; standing: the worst joint at %.2f, %d femurs whole; dropped: landed at step "
			"%d, the weld snapped at %d (%d broke), %d femurs whole, %d legs able\n",
			health, r[0].peak, whole[0], r[1].landed, r[1].firstBreak, r[1].breaks, whole[1], able[1] );
	ENSURE( health > 0.0f && health < 1.0f );
	ENSURE( r[0].breaks == 0 && whole[0] == 6 && able[0] == 6 && legAble[0] && legAble[1] == false );
	ENSURE( r[1].breaks == 1 && r[1].firstBreak >= r[1].landed - 15 && r[1].firstBreak <= r[1].landed + 15 && whole[1] == 5 &&
			able[1] == 5 ); // within a quarter second of landing (within 5 steps today)
	return 0;
}

// Walking swings its legs' loads every stride, and its bones outlast its servos: in 10 s nothing breaks and the worst
// joint stays under 60% (what the checks cost is the bench's mech rung)
static int TestRigWalkingBones( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, -18.0f, 30 );
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f };
	lpWorld_SetRigControl( s.world, rig, &go );
	Run( &s, 120 );
	BoneReport r = RunBones( &s, rig, 600 );
	printf( "  walking 10 s: %d stress solves (%d of the torso), the worst joint at %.2f of its limit, %d broke\n", r.solves,
			r.torsoSolves, r.peak, r.breaks );
	ENSURE( r.solves > 0 ); // the case: its bones were checked
	ENSURE( r.breaks == 0 && r.peak < 0.6f );
	ENSURE( lpWorld_GetRigState( s.world, rig ).able == 6 );
	DestroySim( &s );
	return 0;
}

// Whether a stress solve of `body` started this step
static bool SolveStarted( const Sim* s, int body )
{
	for ( int j = 0; j < s->world->stressJobCount && lpWorld_GetStats( s->world ).stressSolves > 0; ++j )
	{
		if ( s->world->stressJobs[j].body == body && s->world->stressJobs[j].continuing == false )
		{
			return true;
		}
	}
	return false;
}

// The links' load recheck (link.c, lpRecheckStructures): a walking mech's legs swing their loads every stride, and its
// torso is solved again for them, but no more often than every LP_LOAD_RECHECK_STEPS; a hard hit opens the throttle,
// and the torso is checked within LP_JOLT_STEPS of it
static int TestLoadRecheckThrottle( void )
{
	Sim s = CreateSim( -1 );
	int rig = Mech( &s, -18.0f, 30 );
	lpRigControl go = { 1.0f, 0.0f, 0.0f, 0.0f };
	lpWorld_SetRigControl( s.world, rig, &go );
	Run( &s, 120 );
	int torso = lpWorld_GetRigState( s.world, rig ).body;
	int solves = 0, last = -1, closest = 1 << 30;
	for ( int t = 0; t < 600; ++t )
	{
		Run( &s, 1 );
		if ( SolveStarted( &s, torso ) )
		{
			closest = last >= 0 ? lpMinInt( closest, t - last ) : closest;
			last = t;
			solves += 1;
		}
	}
	// Then a 40 kg block dropped onto the deck at 8 m/s, right after a solve: the throttle is shut when it lands
	bool solved = false;
	for ( int t = 0; t < 2 * LP_LOAD_RECHECK_STEPS && solved == false; ++t )
	{
		Run( &s, 1 );
		solved = SolveStarted( &s, torso );
	}
	ENSURE( solved );
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	lpPartDef part = BoxPart( lpVec3_zero, (lpVec3){ 0.15f, 0.15f, 0.15f }, lp_metal );
	lpObjectDef def = ObjectAt( (lpPos){ st.position.x, st.position.y + 1.2, st.position.z }, &part, 1, false );
	def.linearVelocity = (lpVec3){ 0.0f, -8.0f, 0.0f };
	def.linearVelocity.z += lpWorld_GetBodyInfo( s.world, torso ).linearVelocity.z; // keeping up with it
	int block = lpCreateObject( s.world, &def );
	int landed = -1, checked = -1;
	for ( int t = 1; t <= 60 && checked < 0; ++t )
	{
		Run( &s, 1 );
		landed = landed < 0 && lpWorld_GetBodyInfo( s.world, block ).linearVelocity.y > -4.0f ? t : landed;
		checked = landed >= 0 && SolveStarted( &s, torso ) ? t : checked;
	}
	printf( "  walking 10 s: %d torso solves, at least %d steps apart; a block dropped on it landed %d steps after "
			"a solve, the torso solved again %d steps later\n",
			solves, closest, landed, checked - landed );
	ENSURE( solves >= 600 / ( 2 * LP_LOAD_RECHECK_STEPS ) ); // swinging loads are checked again, not never
	ENSURE( closest >= LP_LOAD_RECHECK_STEPS );
	ENSURE( landed > 0 && landed < LP_LOAD_RECHECK_STEPS ); // the case: it landed with the throttle shut
	ENSURE( checked >= landed && checked <= landed + LP_JOLT_STEPS );
	DestroySim( &s );
	return 0;
}

typedef struct NoWalkerReport
{
	float sink;		// m the torso dropped standing on its targets
	float standing; // m: the worst foot off its target, standing
	float lifted;	// m: the lifted foot off its target
	float others;	// m: the worst other foot off its target meanwhile
	float followed; // m the torso moved when its pose was pushed 0.1 m forward
	uint64_t hash;
} NoWalkerReport;

static float FootOff( const Sim* s, int rig, int limb, lpPos target )
{
	return lpLength( lpSubPos( lpWorld_GetLimbState( s->world, rig, limb ).foot, target ) );
}

static NoWalkerReport NoWalker( int workers )
{
	NoWalkerReport r = { 0 };
	Sim s = CreateSimWorkers( -1, workers );
	int rig = lpAddHexapod( s.world, (lpVec3){ 0.0f, 0.0f, 0.0f }, 0.0f, 0 );
	s.world->rigs.data[rig].def.walker = lp_walkerNone; // the game walks it
	lpFootTarget targets[6];
	for ( int i = 0; i < 6; ++i )
	{
		targets[i] = (lpFootTarget){ true, lpWorld_GetLimbState( s.world, rig, i ).foot, lpVec3_zero };
		lpWorld_SetFootTarget( s.world, rig, i, targets + i );
	}
	// The pose where the torso stands: the legs hold it there (unset, the pose would follow the torso as it sags)
	lpWorldTransform stand;
	lpWorld_GetBodyTransform( s.world, lpWorld_GetRigState( s.world, rig ).body, &stand );
	lpWorld_SetRigPose( s.world, rig, stand, lpVec3_zero, lpVec3_zero );
	float start = (float)lpWorld_GetRigState( s.world, rig ).position.y;
	Run( &s, 120 );
	r.sink = start - (float)lpWorld_GetRigState( s.world, rig ).position.y;
	for ( int i = 0; i < 6; ++i )
	{
		r.standing = fmaxf( r.standing, FootOff( &s, rig, i, targets[i].point ) );
	}

	// One foot up 0.25 m
	targets[0].point.y += 0.25f;
	lpWorld_SetFootTarget( s.world, rig, 0, targets + 0 );
	Run( &s, 60 );
	r.lifted = FootOff( &s, rig, 0, targets[0].point );
	for ( int i = 1; i < 6; ++i )
	{
		r.others = fmaxf( r.others, FootOff( &s, rig, i, targets[i].point ) );
	}
	targets[0].point.y -= 0.25f;
	lpWorld_SetFootTarget( s.world, rig, 0, targets + 0 );
	Run( &s, 60 );

	// The pose pushed 0.1 m forward: the legs push the torso there
	lpRigState st = lpWorld_GetRigState( s.world, rig );
	lpWorldTransform pose;
	lpWorld_GetBodyTransform( s.world, st.body, &pose );
	lpPos before = pose.p;
	pose.p = lpOffsetPos( pose.p, lpMulSV( 0.1f, st.forward ) );
	lpWorld_SetRigPose( s.world, rig, pose, lpVec3_zero, lpVec3_zero );
	Run( &s, 120 );
	lpWorld_GetBodyTransform( s.world, st.body, &pose );
	r.followed = lpDot( lpSubPos( pose.p, before ), st.forward );
	r.hash = lpWorld_Hash( s.world );
	DestroySim( &s );
	return r;
}

// A rig the game walks itself (lp_walkerNone): on foot targets where its feet are it stands, holding its height; a foot
// sent up 0.25 m gets there while the others hold; its pose pushed forward, its legs push the torso after it; and the
// same targets give the same world at 1 and 8 workers
static int TestRigNoWalker( void )
{
	NoWalkerReport one = NoWalker( 1 );
	NoWalkerReport eight = NoWalker( 8 );
	printf( "  standing: sank %.3f m, feet within %.3f m; a foot lifted to %.3f m of its target, the others within %.3f m; "
			"pushed 0.1 m, the torso moved %.3f m\n",
			(double)one.sink, (double)one.standing, (double)one.lifted, (double)one.others, (double)one.followed );
	ENSURE( one.sink < 0.03f && one.standing < 0.03f );
	ENSURE( one.lifted < 0.04f && one.others < 0.03f );
	ENSURE( one.followed > 0.07f && one.followed < 0.13f );
	ENSURE( one.hash == eight.hash );
	return 0;
}

int RigTest( void )
{
	RUN_TEST( TestKitStands, OUTCOME );
	RUN_TEST( TestRigIKRoundTrip, MECHANISM );
	RUN_TEST( TestRigModelBent, MECHANISM );
	RUN_TEST( TestRigStumpFoot, MECHANISM );
	RUN_TEST( TestRigStumpIK, MECHANISM );
	RUN_TEST( TestRigCrouch, OUTCOME );
	RUN_TEST( TestRigDeterminism, DETERMINISM );
	RUN_TEST( TestRigWalksStraight, OUTCOME );
	RUN_TEST( TestRigTurns, OUTCOME );
	RUN_TEST( TestRigClimbsSlope, OUTCOME );
	RUN_TEST( TestRigStepsUpAndDown, OUTCOME );
	RUN_TEST( TestRigStops, OUTCOME );
	RUN_TEST( TestFootCastsCapped, MECHANISM );
	RUN_TEST( TestRigWalkDeterminism, DETERMINISM );
	RUN_TEST( TestRigPatrols, OUTCOME );
	RUN_TEST( TestRigLosesLegs, OUTCOME );
	RUN_TEST( TestRigWalksOnAPeg, OUTCOME );
	RUN_TEST( TestRigWeakAndLimpLegs, OUTCOME );
	RUN_TEST( TestRigBleedsOut, OUTCOME );
	RUN_TEST( TestRigReaches, OUTCOME );
	RUN_TEST( TestRigStrikeWaitsForBalance, OUTCOME );
	RUN_TEST( TestRigStompsHarderWhole, OUTCOME );
	RUN_TEST( TestRigGrabs, OUTCOME );
	RUN_TEST( TestRigNoWalker, OUTCOME );
	RUN_TEST( TestRigLandsWhole, OUTCOME );
	RUN_TEST( TestRigCrackedFemurSnaps, OUTCOME );
	RUN_TEST( TestRigWalkingBones, OUTCOME );
	RUN_TEST( TestLoadRecheckThrottle, MECHANISM );
	return 0;
}
