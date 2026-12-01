// SPDX-License-Identifier: MIT
// The blower (lpWorld_Blow, lp_commandBlow): air in a cone moves loose things, the light first, and breaks nothing.
// Its strength is moveMass, a gameplay number (docs/architecture.md, "Debris tiers"): nothing heavier moves.

#include "world.h"

#include <math.h>
#include <stdlib.h>

lpBlowDef lpDefaultBlowDef( void )
{
	lpBlowDef def = { .direction = { 0.0f, 0.0f, 1.0f }, .range = 8.0f, .halfAngle = 20.0f * ( LP_PI / 180.0f ),
					  .airSpeed = 25.0f, .moveMass = 90.0f, .maxWakes = 32, .maxBodies = 256 };
	return def;
}

// A peer's command: a NaN or infinity fails every check, a zero direction is ignored
void lpWorld_Blow( lpWorld* w, const lpBlowDef* blow )
{
	lpBlowDef b = *blow;
	float length = lpLength( b.direction );
	if ( !( length > 0.0f ) || !( b.range > 0.0f ) || !( b.airSpeed > 0.0f ) || !( b.moveMass > 0.0f ) ||
		 !( b.halfAngle > 0.0f && b.halfAngle < LP_PI ) || !lpIsValidVec3( b.origin ) ||
		 !lpIsValidVec3( b.direction ) || !lpIsValidVec3( (lpVec3){ b.range, b.airSpeed, b.moveMass } ) )
	{
		return;
	}
	b.direction = lpMulSV( 1.0f / length, b.direction );
	lpArray_Push( w->blows, b );
}

// The air: airSpeed x (1 - (d / range)^4) x (1 - t^2), t about (angle / halfAngle)^2; zero outside the cone
static lpVec3 lpBlowAir( const lpBlowDef* blow, float cosHalf, lpPos point )
{
	lpVec3 r = lpSubPos( point, blow->origin );
	float d = lpLength( r );
	float t = d > 1e-4f ? ( 1.0f - lpDot( r, blow->direction ) / d ) / ( 1.0f - cosHalf ) : 0.0f;
	if ( d >= blow->range || t >= 1.0f )
	{
		return lpVec3_zero;
	}
	float x = d / blow->range;
	return lpMulSV( blow->airSpeed * ( 1.0f - x * x * x * x ) * ( 1.0f - t * t ) / lpMaxFloat( d, 1e-4f ), r );
}

typedef struct lpBlowShield
{
	const lpWorld* w;
	int body;
} lpBlowShield;

static bool lpBlowShields( int piece, float fraction, void* context )
{
	(void)fraction;
	const lpBlowShield* s = context;
	int body = piece >= 0 ? s->w->pieces.data[piece].body : -1;
	return body >= 0 && body != s->body &&
		   ( s->w->bodies.data[body].kind == lp_kindStructure || s->w->bodies.data[body].kind == lp_kindRubble );
}

static int lpCompareKeys( const void* a, const void* b )
{
	uint64_t x = *(const uint64_t*)a, y = *(const uint64_t*)b;
	return x < y ? -1 : ( x > y ? 1 : 0 );
}

static void lpBlowOne( lpWorld* w, const lpBlowDef* blow, float timeStep )
{
	float cosHalf = lpComputeCosSin( blow->halfAngle ).cosine;
	float g = lpLength( w->def.gravity );
	lpVec3 down = g > 0.0f ? lpMulSV( 1.0f / g, w->def.gravity ) : lpVec3_zero;
	const lpMaterialDef* stone = lpMaterial( w, lp_stone );
	float side = lpCbrt( blow->moveMass / stone->density );
	float k = stone->friction * blow->moveMass * g / ( side * side * blow->airSpeed * blow->airSpeed );

	// Candidates in the cone's bounds, nearest first: (distance's bits, body)
	lpVec3 tip = lpMulSV( blow->range, blow->direction );
	float spread = blow->range * sqrtf( lpMaxFloat( 1.0f - cosHalf * cosHalf, 0.0f ) );
	lpVec3 o = lpToVec3( blow->origin );
	lpVec3 lo = lpSub( lpMin( o, lpAdd( o, tip ) ), (lpVec3){ spread, spread, spread } );
	lpVec3 hi = lpAdd( lpMax( o, lpAdd( o, tip ) ), (lpVec3){ spread, spread, spread } );
	w->scratchKeys.count = 0;
	lpQueryPieces( w, (lpAABB){ lo, hi } );
	w->stamp += 1;
	for ( int i = 0; i < w->scratchPieces.count; ++i )
	{
		lpBody* b = w->bodies.data + w->pieces.data[w->scratchPieces.data[i]].body;
		bool movable = b->kind == lp_kindDebris || b->kind == lp_kindRubble;
		if ( b->stamp != w->stamp && movable && lpBodyLinked( w, b ) == false )
		{
			b->stamp = w->stamp;
			lpArray_Push( w->scratchKeys, (uint64_t)( b - w->bodies.data ) );
		}
	}
	lpQueryLoose( w, (lpAABB){ lo, hi } );
	for ( int i = 0; i < w->scratchLoose.count; ++i )
	{
		lpArray_Push( w->scratchKeys, (uint64_t)w->scratchLoose.data[i] );
	}
	for ( int i = 0; i < w->scratchKeys.count; ++i )
	{
		lpBody* b = w->bodies.data + w->scratchKeys.data[i];
		bool loose = b->kind == lp_kindGhost || b->kind == lp_kindScrap;
		lpPos c = loose ? b->com : lpPhys_GetWorldCenter( w->phys, b->id );
		uint32_t bits = lpHashFloatBits( lpLength( lpSubPos( c, blow->origin ) ) );
		w->scratchKeys.data[i] |= (uint64_t)bits << 32;
	}
	qsort( w->scratchKeys.data, (size_t)w->scratchKeys.count, sizeof( uint64_t ), lpCompareKeys );

	int wakes = 0, rays = 0;
	for ( int i = 0; i < w->scratchKeys.count && rays < blow->maxBodies; ++i )
	{
		int bodyIndex = (int)( w->scratchKeys.data[i] & 0xFFFFFFFFu );
		lpBody* b = w->bodies.data + bodyIndex;
		bool loose = b->kind == lp_kindGhost || b->kind == lp_kindScrap;
		lpPos c = loose ? b->com : lpPhys_GetWorldCenter( w->phys, b->id );
		lpVec3 u = lpBlowAir( blow, cosHalf, c );
		float mass = lpLooseMass( w, b ); // nothing heavier than moveMass moves, whatever its material
		bool capped = b->kind == lp_kindRubble && wakes >= blow->maxWakes;
		if ( lpLengthSquared( u ) == 0.0f || mass > blow->moveMass || capped )
		{
			continue;
		}
		float area = lpCbrt( b->volume ) * lpCbrt( b->volume );
		// At rest, it moves only if the air beats its friction (a ball's rolling resistance) under its weight
		const lpMaterialDef* m = lpMaterial( w, w->pieces.data[b->pieces.data[0]].material );
		float friction = b->ball == lp_ballFlying ? LP_BALL_ROLLING : m->friction;
		lpVec3 force = lpMulSV( k * area * lpLength( u ), u );
		float press = lpDot( force, down );
		bool slides = lpLength( lpMulAdd( force, -press, down ) ) > friction * ( mass * g * b->gravityScale + press );
		bool awake = b->kind == lp_kindDebris && lpPhys_IsAwake( w->phys, b->id );
		bool moving = loose ? b->kind == lp_kindGhost : awake;
		if ( slides == false && moving == false )
		{
			continue;
		}
		rays += 1;
		lpBlowShield shield = { w, bodyIndex };
		lpVec3 ray = lpSubPos( c, blow->origin );
		if ( lpPhys_CastRay( w->phys, blow->origin, ray, lp_physQueryAll, lpBlowShields, &shield ).hit )
		{
			continue;
		}
		lpHashMark( w, bodyIndex );
		if ( b->kind == lp_kindRubble )
		{
			wakes += 1;
			lpWakeRubble( w, bodyIndex );
		}
		lpVec3 v = loose ? b->v : lpPhys_GetLinearVelocity( w->phys, b->id );
		lpVec3 rel = lpSub( u, v );
		lpVec3 dv = lpMulSV( lpMinFloat( k * area * lpLength( rel ) * timeStep / mass, 1.0f ), rel );
		if ( loose )
		{
			lpLoosen( w, bodyIndex );
			b->v = lpAdd( b->v, dv );
		}
		else
		{
			lpPhys_ApplyImpulse( w->phys, b->id, lpMulSV( mass, dv ), c, true );
		}
	}
}

void lpBlow( lpWorld* w, float timeStep )
{
	for ( int i = 0; i < w->blows.count; ++i )
	{
		lpBlowOne( w, w->blows.data + i, timeStep );
	}
	w->blows.count = 0;
}
