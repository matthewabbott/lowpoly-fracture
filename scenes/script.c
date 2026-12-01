// SPDX-License-Identifier: MIT
// Replay scripts (see script.h): commands read from text, written back, and submitted as their ticks come

#include "script.h"

#include "scenes.h"

#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

static const char* s_tools[lp_toolCount] = { "rifle", "grenade", "cannon", "hammer", "ball", "flask" };

static bool SameWord( const char* a, const char* b )
{
	for ( ; *a != 0 && *b != 0; ++a, ++b )
	{
		char x = *a >= 'A' && *a <= 'Z' ? (char)( *a - 'A' + 'a' ) : *a;
		char y = *b >= 'A' && *b <= 'Z' ? (char)( *b - 'A' + 'a' ) : *b;
		if ( x != y )
		{
			return false;
		}
	}
	return *a == *b;
}

// The sandbox's normalisation, kept as it was so recorded sessions replay exactly (lpNormalize differs for tiny vectors)
static lpVec3 Normalize( lpVec3 a )
{
	float l = sqrtf( a.x * a.x + a.y * a.y + a.z * a.z );
	if ( l > 0.0f )
	{
		float s = 1.0f / l;
		return ( lpVec3 ){ s * a.x, s * a.y, s * a.z };
	}
	return a;
}

lpCommand lpScriptToolCommand( int tool, lpVec3 origin, lpVec3 dir )
{
	lpCommand c = { 0 };
	lpVec3 d = Normalize( dir );
	if ( tool == lp_toolFlask || tool == lp_toolBall )
	{
		// Thrown from just ahead of the aim: the flask lobbed and spinning, the ball fired at 45 m/s
		bool flask = tool == lp_toolFlask;
		c.kind = lp_commandSpawn;
		c.spawn.templateIndex = flask ? lp_templateFlask : lp_templateBall;
		c.spawn.transform = lpTransform_identity;
		c.spawn.transform.p = lpMulAdd( origin, flask ? 0.8f : 1.0f, d );
		c.spawn.linearVelocity = flask ? lpAdd( lpMulSV( 16.0f, d ), ( lpVec3 ){ 0.0f, 2.5f, 0.0f } ) : lpMulSV( 45.0f, d );
		c.spawn.angularVelocity = flask ? ( lpVec3 ){ 4.0f, 1.0f, 7.0f } : lpVec3_zero;
		return c;
	}
	c.kind = lp_commandImpact;
	c.impact.origin = origin;
	c.impact.range = tool == lp_toolHammer ? 4.0f : 250.0f;
	c.impact.def.direction = d;
	// radius, energy, impulse, explosion: the rifle, the grenade, the cannon, the hammer
	static const float tools[4][4] = { { 0.35f, 4000.0f, 20.0f, 0.0f },
									   { 1.4f, 80000.0f, 12.0f, 1.0f },
									   { 2.3f, 350000.0f, 18.0f, 1.0f },
									   { 0.6f, 14000.0f, 60.0f, 0.0f } };
	const float* k = tools[tool >= 0 && tool < lp_toolHammer ? tool : lp_toolHammer];
	c.impact.def.radius = k[0];
	c.impact.def.energy = k[1];
	c.impact.def.impulse = k[2];
	c.impact.def.explosion = k[3] != 0.0f;
	return c;
}

lpCommand lpScriptSwordCommand( lpVec3 eye, lpVec3 press, lpVec3 release )
{
	lpVec3 a = Normalize( press ), b = Normalize( release );
	lpCommand c = { 0 };
	c.kind = lp_commandCut;
	c.cut.def.start = lpMulAdd( eye, 0.5f, a );
	c.cut.def.edge = lpMulSV( 3.5f, a );
	c.cut.def.sweep = lpMulSV( 4.0f, lpSub( b, a ) );
	c.cut.def.energy = 150.0f;
	c.cut.def.hardness = 5.5f;
	return c;
}

lpCommand lpScriptAxeCommand( lpVec3 at, lpVec3 dir )
{
	// A level blow along the aim's heading (straight ahead when the aim is straight down)
	lpVec3 d = Normalize( ( lpVec3 ){ dir.x, 0.0f, dir.z } );
	d = d.x == 0.0f && d.z == 0.0f ? ( lpVec3 ){ 0.0f, 0.0f, -1.0f } : d;
	lpVec3 e = { -d.z, 0.0f, d.x }; // up x d: the V opens upward
	// The floor 1 cm below the point: the next blow's aim runs into the notch and strikes its floor or its back, where
	// its floor is taken again (within LP_CUT_REUSE, cut.c); the bite as deep as the energy buys
	lpCommand c = { 0 };
	c.kind = lp_commandCut;
	c.cut.def.start = lpMulAdd( lpMulAdd( at, -0.05f, d ), -0.075f, e );
	c.cut.def.start.y -= 0.01f;
	c.cut.def.edge = lpMulSV( 0.15f, e );
	c.cut.def.sweep = lpMulSV( 0.6f, d );
	c.cut.def.energy = 300.0f;
	c.cut.def.hardness = 5.0f;
	c.cut.def.wedge = 0.6f;
	return c;
}

static void Push( lpScript* script, lpCommand* c, long long tick, int peer )
{
	if ( script->count == script->capacity )
	{
		int capacity = script->capacity > 0 ? 2 * script->capacity : 64;
		lpCommand* commands = (lpCommand*)realloc( script->commands, (size_t)capacity * sizeof( lpCommand ) );
		if ( commands == NULL )
		{
			return;
		}
		script->commands = commands;
		script->capacity = capacity;
	}
	c->tick = tick;
	c->peer = (uint8_t)peer;
	c->seq = script->seq[peer]++;
	script->commands[script->count++] = *c;
}

bool lpScriptParseLine( lpScript* script, const char* line )
{
	// The stamp: a tick, or tick:peer
	char* end;
	long long t = strtoll( line, &end, 10 );
	if ( end == line )
	{
		return true; // a comment, a blank line
	}
	int peer = 0;
	if ( *end == ':' )
	{
		char* after;
		long p = strtol( end + 1, &after, 10 );
		if ( after == end + 1 || p < 0 || p >= LP_PEER_SCENE )
		{
			fprintf( stderr, "script: bad peer in '%s'\n", line );
			return false;
		}
		peer = (int)p;
		end = after;
	}
	const char* rest = end;
	char name[32] = { 0 };
	if ( sscanf( rest, "%31s", name ) != 1 )
	{
		return true;
	}

	lpCommand c = { 0 };
	int a = 0, b = 0, m = 0;
	lpVec3 o = { 0 }, d = { 0 };
	for ( int tool = 0; tool < lp_toolCount; ++tool )
	{
		if ( SameWord( name, s_tools[tool] ) )
		{
			if ( sscanf( rest, "%31s %f %f %f %f %f %f", name, &o.x, &o.y, &o.z, &d.x, &d.y, &d.z ) == 7 )
			{
				c = lpScriptToolCommand( tool, o, d );
				Push( script, &c, t, peer );
			}
			return true;
		}
	}
	if ( SameWord( name, "impact" ) )
	{
		c.kind = lp_commandImpact;
		c.impact.range = 250.0f;
		lpImpactDef* def = &c.impact.def;
		if ( sscanf( rest, "%31s %f %f %f %f %f %f %f %f %f", name, &o.x, &o.y, &o.z, &d.x, &d.y, &d.z, &def->radius,
					 &def->energy, &def->impulse ) >= 9 )
		{
			c.impact.origin = o;
			def->direction = Normalize( d );
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "ray" ) || SameWord( name, "point" ) )
	{
		bool ray = SameWord( name, "ray" );
		c.kind = lp_commandImpact;
		lpImpactDef* def = &c.impact.def;
		int only = 0;
		int fields = sscanf( rest, "%31s %f %f %f %f %f %f %f %f %f %d %f %d", name, &o.x, &o.y, &o.z, &def->direction.x,
							 &def->direction.y, &def->direction.z, &def->radius, &def->energy, &def->impulse, &a, &c.impact.range, &only );
		if ( fields == ( ray ? 12 : 11 ) || ( ray && fields == 13 ) )
		{
			def->explosion = a != 0;
			c.impact.piecesOnly = ray && only != 0;
			c.impact.origin = ray ? o : lpVec3_zero;
			def->point = ray ? lpVec3_zero : o;
			c.impact.range = ray ? c.impact.range : 0.0f;
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "pull" ) )
	{
		c.kind = lp_commandPull;
		c.pull.generation = LP_ANY_GENERATION;
		c.pull.maxAccel = 40.0f;
		c.pull.maxMass = 400.0f;
		lpCommandPull* pull = &c.pull;
		if ( sscanf( rest, "%31s %f %f %f %f %f %f %d %u %f %f", name, &pull->target.x, &pull->target.y, &pull->target.z,
					 &pull->localPoint.x, &pull->localPoint.y, &pull->localPoint.z, &pull->piece, &pull->generation,
					 &pull->maxAccel, &pull->maxMass ) >= 8 )
		{
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "spawn" ) )
	{
		c.kind = lp_commandSpawn;
		lpCommandSpawn* s = &c.spawn;
		if ( sscanf( rest, "%31s %d %f %f %f %f %f %f %f %f %f %f %f %f %f", name, &s->templateIndex, &s->transform.p.x,
					 &s->transform.p.y, &s->transform.p.z, &s->transform.q.v.x, &s->transform.q.v.y, &s->transform.q.v.z,
					 &s->transform.q.s, &s->linearVelocity.x, &s->linearVelocity.y, &s->linearVelocity.z, &s->angularVelocity.x,
					 &s->angularVelocity.y, &s->angularVelocity.z ) == 15 )
		{
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "drive" ) )
	{
		c.kind = lp_commandVehicleControl;
		lpVehicleControl* v = &c.vehicleControl.control;
		if ( sscanf( rest, "%31s %d %f %f %f %d", name, &c.vehicleControl.vehicle, &v->throttle, &v->brake, &v->steer, &a ) == 6 )
		{
			v->handbrake = a != 0;
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "walk" ) )
	{
		c.kind = lp_commandRigControl;
		lpRigControl* r = &c.rigControl.control;
		if ( sscanf( rest, "%31s %d %f %f %f %f", name, &c.rigControl.rig, &r->forward, &r->strafe, &r->turn, &r->crouch ) == 6 )
		{
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "reach" ) )
	{
		c.kind = lp_commandLimbTarget;
		lpCommandLimbTarget* r = &c.limbTarget;
		if ( sscanf( rest, "%31s %d %d %d %f %f %f", name, &r->rig, &r->limb, &a, &r->point.x, &r->point.y, &r->point.z ) == 7 )
		{
			r->active = a != 0;
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "grab" ) || SameWord( name, "claw" ) )
	{
		c.kind = lp_commandClaw;
		lpCommandClaw* k = &c.claw;
		int fields = sscanf( rest, "%31s %d %d %d %f %f %f", name, &k->rig, &k->limb, &m, &k->maxForce, &k->maxTorque, &k->strength );
		if ( SameWord( name, "grab" ) && fields >= 3 )
		{
			// The hexapod's claw
			k->mode = lp_clawToggle;
			k->maxForce = 40000.0f;
			k->maxTorque = 15000.0f;
			k->strength = 5000.0f;
			Push( script, &c, t, peer );
		}
		else if ( fields == 7 )
		{
			k->mode = (uint8_t)m;
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "cut" ) )
	{
		c.kind = lp_commandCut;
		lpCutDef* k = &c.cut.def;
		if ( sscanf( rest, "%31s %f %f %f %f %f %f %f %f %f %f %f %f", name, &k->start.x, &k->start.y, &k->start.z,
					 &k->edge.x, &k->edge.y, &k->edge.z, &k->sweep.x, &k->sweep.y, &k->sweep.z, &k->energy, &k->hardness,
					 &k->wedge ) == 13 )
		{
			Push( script, &c, t, peer );
		}
		return true;
	}
	if ( SameWord( name, "blow" ) )
	{
		c.kind = lp_commandBlow;
		lpBlowDef* k = &c.blow;
		*k = lpDefaultBlowDef();
		int n = sscanf( rest, "%31s %f %f %f %f %f %f %f %f %f %f %d %d", name, &k->origin.x, &k->origin.y, &k->origin.z,
						&k->direction.x, &k->direction.y, &k->direction.z, &k->range, &k->halfAngle, &k->airSpeed,
						&k->moveMass, &k->maxWakes, &k->maxBodies );
		int held = n == 8 ? (int)k->range : 1; // the short form's count of ticks
		if ( n == 7 || n == 8 || n == 13 )
		{
			k->range = n == 13 ? k->range : lpDefaultBlowDef().range;
			k->direction = n == 13 ? k->direction : lpNormalize( k->direction );
			for ( int i = 0; i < held; ++i )
			{
				Push( script, &c, t + i, peer );
			}
		}
		return true;
	}
	if ( SameWord( name, "release" ) )
	{
		char which[16] = { 0 };
		c.kind = lp_commandRelease;
		if ( sscanf( rest, "%31s %15s %d", name, which, &b ) == 3 )
		{
			c.release.vehicle = SameWord( which, "vehicle" ) ? b : -1;
			c.release.rig = SameWord( which, "rig" ) ? b : -1;
			Push( script, &c, t, peer );
		}
		return true;
	}
	fprintf( stderr, "script: unknown command '%s' (expected rifle, grenade, cannon, hammer, ball, flask, impact, ray, point, "
					 "pull, spawn, drive, walk, reach, grab, claw, release, cut)\n",
			 name );
	return false;
}

bool lpScriptLoad( lpScript* script, const char* path )
{
	FILE* f = fopen( path, "r" );
	if ( f == NULL )
	{
		fprintf( stderr, "cannot open script %s\n", path );
		return false;
	}
	char line[512];
	while ( fgets( line, sizeof( line ), f ) )
	{
		lpScriptParseLine( script, line );
	}
	fclose( f );
	// By tick, each tick in file order (scripts come nearly sorted: an insertion sort)
	for ( int i = 1; i < script->count; ++i )
	{
		lpCommand c = script->commands[i];
		int j = i;
		while ( j > 0 && script->commands[j - 1].tick > c.tick )
		{
			script->commands[j] = script->commands[j - 1];
			j -= 1;
		}
		script->commands[j] = c;
	}
	return true;
}

void lpScriptFree( lpScript* script )
{
	free( script->commands );
	memset( script, 0, sizeof( *script ) );
}

typedef struct lpLine
{
	char* text;
	int size;
	int length; // needed, which may be more than fits
} lpLine;

static void lpLinePrint( lpLine* line, const char* format, ... )
{
	va_list args;
	va_start( args, format );
	int room = line->size - line->length;
	int n = vsnprintf( room > 0 ? line->text + line->length : NULL, room > 0 ? (size_t)room : 0, format, args );
	va_end( args );
	line->length += n > 0 ? n : 0;
}

int lpScriptFormat( char* text, int size, const lpCommand* c )
{
	lpLine out = { text, size, 0 };
	if ( size > 0 )
	{
		text[0] = 0;
	}
	bool written = c->peer != LP_PEER_SCENE &&
				   ( c->kind == lp_commandImpact || c->kind == lp_commandPull || c->kind == lp_commandSpawn ||
					 c->kind == lp_commandVehicleControl || c->kind == lp_commandRigControl || c->kind == lp_commandLimbTarget ||
					 c->kind == lp_commandClaw || c->kind == lp_commandRelease || c->kind == lp_commandCut ||
					 c->kind == lp_commandBlow );
	if ( written == false )
	{
		return 0;
	}
	lpLinePrint( &out, "%lld", (long long)c->tick );
	if ( c->peer != 0 )
	{
		lpLinePrint( &out, ":%d", c->peer );
	}
	switch ( c->kind )
	{
		case lp_commandImpact:
		{
			const lpImpactDef* def = &c->impact.def;
			lpVec3 at = c->impact.range > 0.0f ? c->impact.origin : def->point;
			lpLinePrint( &out, " %s %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d", c->impact.range > 0.0f ? "ray" : "point",
					 (double)at.x, (double)at.y, (double)at.z, (double)def->direction.x, (double)def->direction.y,
					 (double)def->direction.z, (double)def->radius, (double)def->energy, (double)def->impulse, def->explosion ? 1 : 0 );
			if ( c->impact.range > 0.0f )
			{
				lpLinePrint( &out, c->impact.piecesOnly ? " %.9g 1" : " %.9g", (double)c->impact.range );
			}
			break;
		}
		case lp_commandPull:
		{
			const lpCommandPull* p = &c->pull;
			lpLinePrint( &out, " pull %.9g %.9g %.9g %.9g %.9g %.9g %d %u %.9g %.9g", (double)p->target.x, (double)p->target.y,
					 (double)p->target.z, (double)p->localPoint.x, (double)p->localPoint.y, (double)p->localPoint.z, p->piece,
					 p->generation, (double)p->maxAccel, (double)p->maxMass );
			break;
		}
		case lp_commandSpawn:
		{
			const lpCommandSpawn* s = &c->spawn;
			lpLinePrint( &out, " spawn %d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g", s->templateIndex,
					 (double)s->transform.p.x, (double)s->transform.p.y, (double)s->transform.p.z, (double)s->transform.q.v.x,
					 (double)s->transform.q.v.y, (double)s->transform.q.v.z, (double)s->transform.q.s, (double)s->linearVelocity.x,
					 (double)s->linearVelocity.y, (double)s->linearVelocity.z, (double)s->angularVelocity.x,
					 (double)s->angularVelocity.y, (double)s->angularVelocity.z );
			break;
		}
		case lp_commandVehicleControl:
		{
			const lpVehicleControl* v = &c->vehicleControl.control;
			lpLinePrint( &out, " drive %d %.9g %.9g %.9g %d", c->vehicleControl.vehicle, (double)v->throttle, (double)v->brake,
					 (double)v->steer, v->handbrake ? 1 : 0 );
			break;
		}
		case lp_commandRigControl:
		{
			const lpRigControl* r = &c->rigControl.control;
			lpLinePrint( &out, " walk %d %.9g %.9g %.9g %.9g", c->rigControl.rig, (double)r->forward, (double)r->strafe,
					 (double)r->turn, (double)r->crouch );
			break;
		}
		case lp_commandLimbTarget:
		{
			const lpCommandLimbTarget* r = &c->limbTarget;
			lpLinePrint( &out, " reach %d %d %d %.9g %.9g %.9g", r->rig, r->limb, r->active ? 1 : 0, (double)r->point.x,
					 (double)r->point.y, (double)r->point.z );
			break;
		}
		case lp_commandClaw:
		{
			const lpCommandClaw* k = &c->claw;
			lpLinePrint( &out, " claw %d %d %d %.9g %.9g %.9g", k->rig, k->limb, k->mode, (double)k->maxForce, (double)k->maxTorque,
					 (double)k->strength );
			break;
		}
		case lp_commandBlow:
		{
			const lpBlowDef* k = &c->blow;
			lpLinePrint( &out, " blow %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d %d", (double)k->origin.x,
						 (double)k->origin.y, (double)k->origin.z, (double)k->direction.x, (double)k->direction.y,
						 (double)k->direction.z, (double)k->range, (double)k->halfAngle, (double)k->airSpeed,
						 (double)k->moveMass, k->maxWakes, k->maxBodies );
			break;
		}
		case lp_commandCut:
		{
			const lpCutDef* k = &c->cut.def;
			lpLinePrint( &out, " cut %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g", (double)k->start.x,
					 (double)k->start.y, (double)k->start.z, (double)k->edge.x, (double)k->edge.y, (double)k->edge.z,
					 (double)k->sweep.x, (double)k->sweep.y, (double)k->sweep.z, (double)k->energy, (double)k->hardness,
					 (double)k->wedge );
			break;
		}
		default: // a release
			lpLinePrint( &out, " release %s %d", c->release.vehicle >= 0 ? "vehicle" : "rig",
					 c->release.vehicle >= 0 ? c->release.vehicle : c->release.rig );
			break;
	}
	return out.length;
}

bool lpScriptParseCommand( const char* line, lpCommand* command )
{
	lpScript script = { 0 };
	bool parsed = lpScriptParseLine( &script, line ) && script.count == 1;
	if ( parsed )
	{
		*command = script.commands[0];
		command->seq = 0;
	}
	lpScriptFree( &script );
	return parsed;
}

bool lpScriptWrite( FILE* file, const lpCommand* c )
{
	char line[512];
	int length = lpScriptFormat( line, (int)sizeof( line ), c );
	if ( length <= 0 || length >= (int)sizeof( line ) )
	{
		return false;
	}
	fprintf( file, "%s\n", line );
	fflush( file );
	return true;
}

int lpScriptPlay( lpWorld* world, const lpScript* script, int next )
{
	int64_t tick = (int64_t)lpWorld_GetTick( world );
	while ( next < script->count && script->commands[next].tick <= tick )
	{
		lpWorld_Submit( world, script->commands + next ); // one whose tick has passed is refused
		next += 1;
	}
	return next;
}
