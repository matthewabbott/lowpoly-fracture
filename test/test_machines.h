// SPDX-License-Identifier: MIT
// What the machine suites (links, vehicles, rigs, systems) build and break their worlds with.
#pragma once

#include "test_sim.h"

// An object of parts at a point: dynamic, or static (the default object's)
static inline lpObjectDef ObjectAt( lpPos at, const lpPartDef* parts, int count, bool isStatic )
{
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = isStatic;
	def.transform.p = at;
	def.parts = parts;
	def.partCount = count;
	return def;
}

// A box part of a material
static inline lpPartDef BoxPart( lpVec3 center, lpVec3 half, int material )
{
	lpPartDef part = lpDefaultPartDef();
	part.halfExtents = half;
	part.transform.p = center;
	part.material = (uint8_t)material;
	return part;
}

// A one-part box object; returns its body index. A static one is anchored: a fixed support.
static inline int AddBox( Sim* s, lpVec3 position, lpVec3 half, int material, bool isStatic )
{
	lpPartDef part = BoxPart( lpVec3_zero, half, material );
	part.anchored = isStatic;
	lpObjectDef def = ObjectAt( lpToPos( position ), &part, 1, isStatic );
	return lpCreateObject( s->world, &def );
}

// A link of a type between two bodies (-1: the world) at a world point
static inline lpLinkDef LinkAt( int type, int bodyA, int bodyB, lpPos anchor )
{
	lpLinkDef def = lpDefaultLinkDef( type );
	def.bodyA = bodyA;
	def.bodyB = bodyB;
	def.anchorA = anchor;
	return def;
}

// Breaks every bond of a piece, so it splits off its body at the next step; returns how many it broke
static inline int Unbolt( Sim* s, int piece )
{
	lpPiece* p = s->world->pieces.data + piece;
	int broken = 0;
	while ( p->bonds.count > 0 )
	{
		lpBreakBond( s->world, p->bonds.data[p->bonds.count - 1] );
		broken += 1;
	}
	lpMarkDirty( s->world, p->body );
	return broken;
}

// Breaks the bond between two pieces of a body (it splits at the next step if that cut it in two)
static inline void CutBond( Sim* s, int a, int b )
{
	lpPiece* pa = s->world->pieces.data + a;
	for ( int k = 0; k < pa->bonds.count; ++k )
	{
		const lpBond* bond = s->world->bonds.data + pa->bonds.data[k];
		if ( bond->a == b || bond->b == b )
		{
			lpBreakBond( s->world, pa->bonds.data[k] );
			break;
		}
	}
	lpMarkDirty( s->world, pa->body );
}

// A blast at a point
static inline lpImpactDef Blast( lpPos at, float radius, float energy, float impulse )
{
	lpImpactDef im = { 0 };
	im.point = at;
	im.radius = radius;
	im.energy = energy;
	im.impulse = impulse;
	im.explosion = true;
	return im;
}

// A grenade's blast (the sandbox's), with the impulse it throws things with
static inline void Grenade( Sim* s, lpPos at, float impulse )
{
	lpImpactDef im = Blast( at, 1.4f, 80000.0f, impulse );
	lpWorld_AddImpact( s->world, &im );
}

// Radians off vertical of an up vector
static inline float Tilt( lpVec3 up )
{
	return lpAtan2( sqrtf( up.x * up.x + up.z * up.z ), up.y );
}

// A scenario's final hash at 1, 4 and 8 workers: true when they agree (printed)
static inline bool SameAtWorkers( uint64_t ( *run )( int workers ) )
{
	uint64_t h[3] = { run( 1 ), run( 4 ), run( 8 ) };
	printf( "  hashes %016llx %016llx %016llx\n", (unsigned long long)h[0], (unsigned long long)h[1], (unsigned long long)h[2] );
	return h[0] == h[1] && h[0] == h[2];
}
