// SPDX-License-Identifier: MIT
// What the machine suites (links, vehicles, rigs, systems) build and break their worlds with.
#pragma once

#include "test_sim.h"

// A one-part box object; returns its body index. A static one is anchored: a fixed support.
static inline int AddBox( Sim* s, lpVec3 position, lpVec3 half, int material, bool isStatic )
{
	lpPartDef part = lpDefaultPartDef();
	part.halfExtents = half;
	part.material = (uint8_t)material;
	part.anchored = isStatic;
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = isStatic;
	def.transform.p = (lpPos){ position.x, position.y, position.z };
	def.parts = &part;
	def.partCount = 1;
	return lpCreateObject( s->world, &def );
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
