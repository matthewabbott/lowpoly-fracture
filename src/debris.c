// SPDX-License-Identifier: MIT
// Debris tiers: how fragments get cheaper as they get smaller or more numerous.
//
// full   physics body, collides with everything; rests as fragile rubble (static, wakes when approached or hit)
// light  physics body, collides with static geometry only; rests as light rubble that movers shove aside one-way
// ghost  no physics body: flies ballistically through everything, lands by ray cast and becomes scrap
// scrap  no physics body: render-only; over budget it sinks into the ground and goes
//
// Tier changes keep the body index, so references and rendering stay valid, and piece geometry stays in object
// space (a ghost's frame is com - q * localCenter).

#include "world.h"

#include <float.h>
#include <math.h>

#define LP_GRID_CELL 2.0f
#define LP_GHOST_PLAN_TICKS 8

// ---- loose-debris grid ----

void lpGridInit( lpWorld* w )
{
	w->gridSlotCount = 4096;
	w->gridHeads = lpAlloc( sizeof( int ) * (size_t)w->gridSlotCount );
	for ( int i = 0; i < w->gridSlotCount; ++i )
	{
		w->gridHeads[i] = -1;
	}
}

void lpGridFree( lpWorld* w )
{
	lpFree( w->gridHeads );
	w->gridHeads = NULL;
}

static int lpGridCoord( float x )
{
	return lpFloatToInt( floorf( x * ( 1.0f / LP_GRID_CELL ) ) ); // a body flung far away stays in range
}

static int lpGridSlotOfCell( const lpWorld* w, int ix, int iz )
{
	uint32_t h = (uint32_t)ix * 73856093u ^ (uint32_t)iz * 19349663u;
	return (int)( h & (uint32_t)( w->gridSlotCount - 1 ) );
}

static void lpGridInsert( lpWorld* w, int bodyIndex )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	int slot = lpGridSlotOfCell( w, lpGridCoord( (float)b->com.x ), lpGridCoord( (float)b->com.z ) );
	b->gridSlot = slot;
	b->gridPrev = -1;
	b->gridNext = w->gridHeads[slot];
	if ( b->gridNext >= 0 )
	{
		w->bodies.data[b->gridNext].gridPrev = bodyIndex;
	}
	w->gridHeads[slot] = bodyIndex;
}

void lpGridRemove( lpWorld* w, int bodyIndex )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	if ( b->gridSlot < 0 )
	{
		return;
	}
	if ( b->gridPrev >= 0 )
	{
		w->bodies.data[b->gridPrev].gridNext = b->gridNext;
	}
	else
	{
		w->gridHeads[b->gridSlot] = b->gridNext;
	}
	if ( b->gridNext >= 0 )
	{
		w->bodies.data[b->gridNext].gridPrev = b->gridPrev;
	}
	b->gridSlot = -1;
	b->gridPrev = -1;
	b->gridNext = -1;
}

static void lpGridUpdate( lpWorld* w, int bodyIndex )
{
	lpBody* b = w->bodies.data + bodyIndex;
	int slot = lpGridSlotOfCell( w, lpGridCoord( (float)b->com.x ), lpGridCoord( (float)b->com.z ) );
	if ( slot != b->gridSlot )
	{
		lpGridRemove( w, bodyIndex );
		lpGridInsert( w, bodyIndex );
	}
}

void lpQueryLoose( lpWorld* w, lpAABB box )
{
	w->scratchLoose.count = 0;
	int x0 = lpGridCoord( box.lowerBound.x ), x1 = lpGridCoord( box.upperBound.x );
	int z0 = lpGridCoord( box.lowerBound.z ), z1 = lpGridCoord( box.upperBound.z );
	w->stamp += 1;
	int stamp = w->stamp;

	bool everySlot = (int64_t)( x1 - x0 + 1 ) * (int64_t)( z1 - z0 + 1 ) > (int64_t)w->gridSlotCount;
	if ( everySlot )
	{
		// Bigger than the table: walk every slot once instead
		x0 = 0;
		x1 = 0;
		z0 = 0;
		z1 = w->gridSlotCount - 1;
	}

	for ( int ix = x0; ix <= x1; ++ix )
	{
		for ( int iz = z0; iz <= z1; ++iz )
		{
			int slot = everySlot ? iz : lpGridSlotOfCell( w, ix, iz );
			for ( int i = w->gridHeads[slot]; i >= 0; i = w->bodies.data[i].gridNext )
			{
				lpBody* b = w->bodies.data + i;
				if ( b->stamp == stamp )
				{
					continue;
				}
				b->stamp = stamp;
				lpVec3 c = lpToVec3( b->com );
				if ( c.x < box.lowerBound.x || c.x > box.upperBound.x || c.y < box.lowerBound.y || c.y > box.upperBound.y ||
					 c.z < box.lowerBound.z || c.z > box.upperBound.z )
				{
					continue;
				}
				lpArray_Push( w->scratchLoose, i );
			}
		}
	}
	if ( w->scratchLoose.count > 1 )
	{
		qsort( w->scratchLoose.data, (size_t)w->scratchLoose.count, sizeof( int ), lpCompareInt );
	}
}

// ---- loose bodies ----

static lpVec3 lpVolumeCenter( const lpWorld* w, const lpBody* b )
{
	lpVec3 c = lpVec3_zero;
	float v = 0.0f;
	for ( int i = 0; i < b->pieces.count; ++i )
	{
		const lpShape* s = w->pieces.data[b->pieces.data[i]].shape;
		c = lpMulAdd( c, s->volume, s->centroid );
		v += s->volume;
	}
	return v > 0.0f ? lpMulSV( 1.0f / v, c ) : c;
}

int lpBeginGhost( lpWorld* w, lpWorldTransform xf, lpVec3 v, lpVec3 omega, float gravityScale )
{
	int index = lpAllocBody( w );
	lpBody* b = w->bodies.data + index;
	b->id = lp_nullPhysBody;
	b->gravityScale = gravityScale;
	b->kind = lp_kindGhost;
	b->tier = lp_tierLight;
	b->com = xf.p;
	b->q = xf.q;
	b->v = v;
	b->omega = omega;
	b->localCenter = lpVec3_zero;
	b->planTicks = 0;
	b->landIn = -1;
	b->sinkTicks = 0;
	lpFileBody( w, index );
	return index;
}

void lpAddLoosePiece( lpWorld* w, int bodyIndex, int pieceIndex )
{
	lpHashMark( w, bodyIndex );
	lpHashMarkPiece( w, pieceIndex );
	lpBreakPieceLinks( w, pieceIndex ); // a loose piece has no physics body to hold a joint
	lpPiece* p = w->pieces.data + pieceIndex;
	lpBody* b = w->bodies.data + bodyIndex;
	p->body = bodyIndex;
	p->shapeId = lp_nullPhysShape;
	p->anchored = false;
	lpArray_Push( b->pieces, pieceIndex );
	b->volume += p->shape->volume;
	lpFileBody( w, bodyIndex );
}

void lpFinishLoose( lpWorld* w, int bodyIndex, lpWorldTransform xf )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	b->localCenter = lpVolumeCenter( w, b );
	b->q = xf.q;
	b->com = lpTransformWorldPoint( xf, b->localCenter );
	lpGridInsert( w, bodyIndex );
}

// Capture a physics body's motion, destroy the physics body, and keep the pieces as a loose body.
static void lpMakeLoose( lpWorld* w, int bodyIndex, uint8_t kind )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	lpWorldTransform xf = lpPhys_GetTransform( w->phys, b->id );
	lpVec3 lc = lpVolumeCenter( w, b );
	lpPos com = lpTransformWorldPoint( xf, lc );
	lpVec3 v = lpVec3_zero;
	lpVec3 omega = lpVec3_zero;
	if ( kind == lp_kindGhost && lpPhys_IsDynamic( w->phys, b->id ) )
	{
		v = lpPhys_GetPointVelocity( w->phys, b->id, com );
		omega = lpPhys_GetAngularVelocity( w->phys, b->id );
	}
	for ( int i = 0; i < b->pieces.count; ++i )
	{
		lpBreakPieceLinks( w, b->pieces.data[i] );
		w->pieces.data[b->pieces.data[i]].shapeId = lp_nullPhysShape; // destroyed with the body
	}
	lpPhys_DestroyBody( w->phys, b->id );
	b->id = lp_nullPhysBody;
	b->kind = kind;
	b->tier = lp_tierLight;
	b->freezePending = false;
	b->q = xf.q;
	b->com = com;
	b->v = v;
	b->omega = omega;
	b->localCenter = lc;
	b->planTicks = 0;
	b->landIn = -1;
	b->sinkTicks = 0;
	lpFileBody( w, bodyIndex );
	lpGridInsert( w, bodyIndex );
}

void lpConvertToGhost( lpWorld* w, int bodyIndex )
{
	lpBody* b = w->bodies.data + bodyIndex;
	if ( b->kind == lp_kindGhost || b->kind == lp_kindStructure )
	{
		return;
	}
	if ( b->kind == lp_kindScrap )
	{
		b->kind = lp_kindGhost;
		b->planTicks = 0;
		b->landIn = -1;
		b->sinkTicks = 0;
		lpFileBody( w, bodyIndex );
		return;
	}
	lpMakeLoose( w, bodyIndex, lp_kindGhost );
}

void lpMakeBall( lpWorld* w, int bodyIndex )
{
	lpBody* b = w->bodies.data + bodyIndex;
	if ( b->ball != lp_ballNone || b->kind != lp_kindDebris )
	{
		return;
	}
	lpHashMark( w, bodyIndex );
	b->ball = lp_ballFlying;
	b->tier = lp_tierFull;
	for ( int i = 0; i < b->pieces.count; ++i )
	{
		lpDetachPieceShape( w, b->pieces.data[i] );
		lpCreatePieceShape( w, b->pieces.data[i], bodyIndex );
	}
	lpPhys_SetSleepThreshold( w->phys, b->id, 0.05f ); // a full body's (the engine's default); a light body's is higher
	lpApplyMass( w, b );
}

// How deep a ball's hull would lie in what the ball touches: its deepest corner behind the plane of a contact
static float lpHullDepth( const lpWorld* w, const lpBody* b, const lpPhysContact* contacts, int count )
{
	lpWorldTransform xf = lpPhys_GetTransform( w->phys, b->id );
	float depth = 0.0f;
	for ( int k = 0; k < b->pieces.count; ++k )
	{
		const lpShape* s = w->pieces.data[b->pieces.data[k]].shape;
		for ( int m = 0; m < s->vertexCount; ++m )
		{
			lpPos v = lpTransformWorldPoint( xf, s->vertices[m] );
			for ( int c = 0; c < count; ++c )
			{
				depth = lpMaxFloat( depth, -lpDot( lpSubPos( v, contacts[c].point ), contacts[c].normal ) );
			}
		}
	}
	return depth;
}

void lpSettleBalls( lpWorld* w )
{
	int settling = 0;
	for ( int i = lpNextFiled( w, lp_classDebris, 0 ); i >= 0; i = lpNextFiled( w, lp_classDebris, i + 1 ) )
	{
		settling += w->bodies.data[i].ball == lp_ballSettling ? 1 : 0;
	}
	for ( int i = lpNextFiled( w, lp_classDebris, 0 ); i >= 0; i = lpNextFiled( w, lp_classDebris, i + 1 ) )
	{
		lpBody* b = w->bodies.data + i; // settling keeps it debris: the walk is not disturbed
		if ( b->ball != lp_ballFlying || lpPhys_IsAwake( w->phys, b->id ) == false )
		{
			continue;
		}
		const lpPhysContact* contacts;
		bool slow = lpLength( lpPhys_GetLinearVelocity( w->phys, b->id ) ) < LP_BALL_SETTLE_SPEED;
		// past the cap a slow ball only asks whether it touches anything (held), not where: in a heap nearly every ball
		// is slow and touching for as long as the settled hulls take to freeze
		bool full = settling >= LP_MAX_SETTLING_HULLS;
		int count = slow && full == false ? lpPhys_GetBodyContacts( w->phys, b->id, &contacts ) : 0;
		bool held = slow && full && lpPhys_IsTouching( w->phys, b->id );
		if ( count > 0 && held == false && lpHullDepth( w, b, contacts, count ) <= LP_BALL_SETTLE_DEPTH )
		{
			// its own hull, at the same position, velocity and spin: it tumbles or scrapes to a stop
			lpHashMark( w, i );
			b->ball = lp_ballSettling;
			for ( int k = 0; k < b->pieces.count; ++k )
			{
				lpDetachPieceShape( w, b->pieces.data[k] );
				lpCreatePieceShape( w, b->pieces.data[k], i );
			}
			lpApplyMass( w, b );
			settling += 1;
			continue;
		}
		// over the cap, a ball that would settle rolls on resisted harder; a function of this step's state alone
		for ( int k = 0; k < b->pieces.count; ++k )
		{
			lpPhys_SetRollingResistance( w->phys, w->pieces.data[b->pieces.data[k]].shapeId,
										 held ? LP_BALL_ROLLING_HELD : LP_BALL_ROLLING );
		}
	}
}

void lpConvertToScrap( lpWorld* w, int bodyIndex )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	if ( b->kind == lp_kindScrap || b->kind == lp_kindStructure )
	{
		return;
	}
	if ( b->kind == lp_kindGhost )
	{
		b->kind = lp_kindScrap;
		b->v = lpVec3_zero;
		b->omega = lpVec3_zero;
		b->landIn = -1;
		lpFileBody( w, bodyIndex );
		return;
	}
	lpMakeLoose( w, bodyIndex, lp_kindScrap );
}

static void lpRecreateShapes( lpWorld* w, int bodyIndex )
{
	lpBody* b = w->bodies.data + bodyIndex;
	for ( int i = 0; i < b->pieces.count; ++i )
	{
		int pi = b->pieces.data[i];
		lpDetachPieceShape( w, pi );
		lpCreatePieceShape( w, pi, bodyIndex );
	}
}

void lpConvertToLight( lpWorld* w, int bodyIndex )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	if ( ( b->kind != lp_kindDebris && b->kind != lp_kindRubble ) || b->tier == lp_tierLight )
	{
		return;
	}
	b->tier = lp_tierLight;
	lpRecreateShapes( w, bodyIndex );
	lpPhys_SetSleepThreshold( w->phys, b->id, 0.3f );
	if ( b->kind == lp_kindDebris )
	{
		lpApplyMass( w, b );
	}
}

void lpConvertToFull( lpWorld* w, int bodyIndex )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	if ( b->kind == lp_kindStructure )
	{
		return;
	}

	if ( b->kind == lp_kindGhost || b->kind == lp_kindScrap )
	{
		lpPhysBodyDef def = lpPhys_DefaultBodyDef();
		def.dynamic = true;
		def.transform = lpGetTransform( w, b );
		def.linearVelocity = lpOriginVelocity( b->v, b->omega, b->q, b->localCenter ); // b->v is its centre's
		def.angularVelocity = b->omega;
		def.gravityScale = b->gravityScale;
		def.body = bodyIndex;
		lpGridRemove( w, bodyIndex );
		b->id = lpPhys_CreateBody( w->phys, &def );
		b->kind = lp_kindDebris;
		b->tier = lp_tierFull;
		b->createdTick = w->tick;
		lpFileBody( w, bodyIndex );
		for ( int i = 0; i < b->pieces.count; ++i )
		{
			lpCreatePieceShape( w, b->pieces.data[i], bodyIndex );
		}
		lpApplyMass( w, b );
		return;
	}

	if ( b->tier == lp_tierLight )
	{
		b->tier = lp_tierFull;
		lpRecreateShapes( w, bodyIndex );
		lpPhys_SetSleepThreshold( w->phys, b->id, 0.05f );
	}
	lpWakeRubble( w, bodyIndex );
	if ( b->kind == lp_kindDebris )
	{
		lpApplyMass( w, b );
	}
}

// ---- ghosts ----

// Same as Box3D's internal b3IntegrateRotation: q2 = normalize(q1 + 0.5 * omega * q1)
static lpQuat lpIntegrateRotation( lpQuat q1, lpVec3 deltaRotation )
{
	lpQuat qd = { lpMulSV( 0.5f, deltaRotation ), 0.0f };
	qd = lpMulQuat( qd, q1 );
	lpQuat q2 = { lpAdd( q1.v, qd.v ), qd.s + q1.s };
	return lpNormalizeQuat( q2 );
}

// Settle on the landing surface: the lowest vertex along the normal touches it. Steep surfaces (walls) deflect the
// ghost downward instead, so it does not stick to them.
static void lpLand( lpWorld* w, int bodyIndex )
{
	lpHashMark( w, bodyIndex );
	lpBody* b = w->bodies.data + bodyIndex;
	lpVec3 n = b->landNormal;
	if ( n.y < 0.5f )
	{
		float vn = lpDot( b->v, n );
		b->v = lpMulSV( 0.25f, lpMulAdd( b->v, -2.0f * vn, n ) );
		b->com = lpOffsetPos( b->landPoint, lpMulSV( 0.05f, n ) );
		b->planTicks = 0;
		b->landIn = -1;
		lpGridUpdate( w, bodyIndex );
		return;
	}

	float support = 0.0f;
	for ( int i = 0; i < b->pieces.count; ++i )
	{
		const lpShape* s = w->pieces.data[b->pieces.data[i]].shape;
		for ( int k = 0; k < s->vertexCount; ++k )
		{
			lpVec3 r = lpRotateVector( b->q, lpSub( s->vertices[k], b->localCenter ) );
			float d = -lpDot( r, n );
			support = d > support ? d : support;
		}
	}
	b->com = lpOffsetPos( b->landPoint, lpMulSV( support, n ) );
	b->v = lpVec3_zero;
	b->omega = lpVec3_zero;
	b->kind = lp_kindScrap;
	b->planTicks = 0;
	b->landIn = -1;
	lpFileBody( w, bodyIndex );
	lpGridUpdate( w, bodyIndex );
}

void lpStepGhosts( lpWorld* w, float timeStep )
{
	lpVec3 g = w->def.gravity;
	int casts = 0;
	float plan = (float)LP_GHOST_PLAN_TICKS * timeStep;

	for ( int i = lpNextFiled( w, lp_classFlying, 0 ); i >= 0; i = lpNextFiled( w, lp_classFlying, i + 1 ) )
	{
		lpBody* b = w->bodies.data + i;
		lpHashMark( w, i ); // it flies, or sinks

		if ( b->kind == lp_kindScrap )
		{
			if ( b->sinkTicks > 0 )
			{
				b->com.y -= 0.02f;
				b->sinkTicks -= 1;
				if ( b->sinkTicks == 0 )
				{
					lpDestroyBody( w, i, false );
				}
			}
			continue;
		}
		if ( b->kind != lp_kindGhost )
		{
			continue;
		}
		lpVec3 gb = lpMulSV( b->gravityScale, g );

		// Flight plan: cast along the chord of the next few ticks of the ballistic arc. The arc bows off the chord by
		// g T^2 / 8 (about 2 cm for 8 ticks), which is invisible. A hit gives the landing tick. The chord ends where
		// the stepping below really ends (velocity first, then position), a centimetre under the exact parabola, or
		// a ghost skimming the ground would end up inside it.
		if ( b->planTicks <= 0 && casts < w->def.maxGhostCastsPerStep )
		{
			casts += 1;
			float n = (float)LP_GHOST_PLAN_TICKS;
			lpVec3 chord = lpAdd( lpMulSV( plan, b->v ), lpMulSV( 0.5f * timeStep * timeStep * n * ( n + 1.0f ), gb ) );
			// Ghosts land on static things only (structures, rubble, the ground); they fly through moving bodies
			lpPhysCastSkip moving = { NULL, 0, -1, true, false, true };
			lpPhysCastHit ray = lpPhys_CastRay( w->phys, b->com, chord, lp_physQueryAll, &moving );
			b->planTicks = LP_GHOST_PLAN_TICKS;
			b->landIn = -1;
			if ( ray.hit )
			{
				int ticks = (int)ceilf( ray.fraction * (float)LP_GHOST_PLAN_TICKS );
				b->landIn = ticks < 1 ? 1 : ticks;
				b->landPoint = ray.point;
				// A ray that starts inside a shape reports it with no normal: the ghost is already in, so it lands upward
				b->landNormal = lpLengthSquared( ray.normal ) > 0.5f ? ray.normal : (lpVec3){ 0.0f, 1.0f, 0.0f };
			}
		}

		b->v = lpMulAdd( b->v, timeStep, gb );
		b->com = lpOffsetPos( b->com, lpMulSV( timeStep, b->v ) );
		b->q = lpIntegrateRotation( b->q, lpMulSV( timeStep, b->omega ) );
		b->planTicks -= 1;

		if ( b->landIn > 0 )
		{
			b->landIn -= 1;
			if ( b->landIn == 0 )
			{
				lpLand( w, i );
				continue;
			}
		}
		if ( (float)b->com.y < w->def.killDepth )
		{
			lpDestroyBody( w, i, false );
			continue;
		}
		lpGridUpdate( w, i );
	}
	w->stats.ghostCasts = casts;
}

// ---- pushes ----

float lpLooseMass( const lpWorld* w, const lpBody* b )
{
	float mass = 0.0f;
	for ( int i = 0; i < b->pieces.count; ++i )
	{
		const lpPiece* p = w->pieces.data + b->pieces.data[i];
		mass += p->shape->volume * lpMaterial( w, p->material )->density;
	}
	return mass > 0.01f ? mass : 0.01f;
}

void lpLoosen( lpWorld* w, int bodyIndex )
{
	lpBody* b = w->bodies.data + bodyIndex;
	if ( b->kind == lp_kindScrap )
	{
		b->kind = lp_kindGhost;
		b->sinkTicks = 0;
		lpFileBody( w, bodyIndex );
	}
	b->planTicks = 0;
	b->landIn = -1;
}

void lpApplyLooseForce( lpWorld* w, const lpForce* force )
{
	lpVec3 c = lpToVec3( force->point );
	lpVec3 r = { force->radius, force->radius, force->radius };
	lpQueryLoose( w, (lpAABB){ lpSub( c, r ), lpAdd( c, r ) } );
	for ( int k = 0; k < w->scratchLoose.count; ++k )
	{
		lpBody* b = w->bodies.data + w->scratchLoose.data[k];
		lpVec3 rel = lpSubPos( b->com, force->point );
		float d = lpLength( rel );
		if ( d > force->radius )
		{
			continue;
		}
		float f = 1.0f - d / force->radius;
		lpHashMark( w, w->scratchLoose.data[k] );
		lpLoosen( w, w->scratchLoose.data[k] );
		if ( force->explosion )
		{
			lpVec3 away = d > 1e-4f ? lpMulSV( 1.0f / d, rel ) : (lpVec3){ 0.0f, 1.0f, 0.0f };
			away = lpNormalize( lpAdd( lpAdd( away, force->direction ), (lpVec3){ 0.0f, 0.35f, 0.0f } ) );
			b->v = lpMulAdd( b->v, force->impulse * f, away );
		}
		else
		{
			float dv = lpMinFloat( force->impulse * f / lpLooseMass( w, b ), 12.0f );
			b->v = lpMulAdd( b->v, dv, force->direction );
		}
	}
}

// Heavy, fast bodies plough through small rubble: light rubble and scrap in their path are flung aside without
// pushing back (one-way "styrofoam"), and fragile full rubble is woken so real physics handles the collision.
// Light debris has no contacts with a mover, so this stands in for them, and it must not hand out more speed than a
// contact could:
// - the push is the mover's own velocity (its centre of mass's), not its surface's. The spin term (the velocity of
//   the mover's point where the rubble lies) batted rubble away at up to 37 m/s from blocks falling at under 16: a
//   block that lands on an end spins at 10 to 35 rad/s for a moment, and the rubble's centre lies farther from the
//   mover's than the mover reaches (it is found by the mover's swept bounds), so the arm was longer than any contact's.
// - rubble of half the mover's mass or more leaves no faster than the mover (LP_SHOVE_HEAVY); lighter rubble at 1.1
//   times its speed, the little a light thing gains off a heavy one.
// - it leaves tumbling: about the axis its push would roll it on, slower the larger it is, never over
//   LP_SHOVE_TUMBLE.
#define LP_SHOVE_LIGHT 1.1f
#define LP_SHOVE_HEAVY 1.0f
#define LP_SHOVE_TUMBLE 12.0f // rad/s

static lpVec3 lpShovePush( lpVec3 moverV, float moverMass, float mass, lpVec3 out )
{
	float gain = 2.0f * mass >= moverMass ? LP_SHOVE_HEAVY : LP_SHOVE_LIGHT;
	lpVec3 push = lpAdd( lpMulSV( gain, moverV ), lpMulSV( 1.5f, out ) );
	push.y += 1.0f;
	return push;
}

// The spin a shoved body of this volume leaves with: push x out (rolling outward, and turning when the push is not
// straight out) over twice its size
static lpVec3 lpShoveTumble( lpVec3 push, lpVec3 out, float volume )
{
	float size = lpMaxFloat( lpCbrt( volume ), 0.1f );
	lpVec3 spin = lpMulSV( 0.5f / size, lpCross( push, out ) );
	float rate = lpLength( spin );
	return rate > LP_SHOVE_TUMBLE ? lpMulSV( LP_SHOVE_TUMBLE / rate, spin ) : spin;
}

void lpShove( lpWorld* w, float timeStep )
{
	int movers = 0;
	for ( int i = 0; i < w->bodies.count && movers < 32; ++i )
	{
		lpBody* mover = w->bodies.data + i;
		if ( mover->alive == false || mover->kind != lp_kindDebris || mover->tier != lp_tierFull )
		{
			continue;
		}
		lpVec3 v = lpPhys_GetLinearVelocity( w->phys, mover->id );
		float speed = lpLength( v );
		float moverMass = lpPhys_GetMass( w->phys, mover->id );
		if ( speed < 2.0f || moverMass < 60.0f )
		{
			continue;
		}
		movers += 1;

		lpAABB box = lpPhys_GetBounds( w->phys, mover->id );
		lpVec3 ahead = lpMulSV( 2.0f * timeStep, v );
		box.lowerBound = lpMin( box.lowerBound, lpAdd( box.lowerBound, ahead ) );
		box.upperBound = lpMax( box.upperBound, lpAdd( box.upperBound, ahead ) );
		lpVec3 moverCenter = lpToVec3( lpPhys_GetWorldCenter( w->phys, mover->id ) );

		lpQueryPieces( w, box );
		w->stamp += 1;
		int stamp = w->stamp;
		for ( int k = 0; k < w->scratchPieces.count; ++k )
		{
			int bi = w->pieces.data[w->scratchPieces.data[k]].body;
			lpBody* b = w->bodies.data + bi;
			if ( b->kind != lp_kindRubble || b->stamp == stamp )
			{
				continue;
			}
			b->stamp = stamp;
			if ( lpCanKnockLoose( w, b, mover, speed ) == false )
			{
				continue;
			}
			lpWakeRubble( w, bi );
			if ( b->tier == lp_tierLight )
			{
				lpPos c = lpPhys_GetWorldCenter( w->phys, b->id );
				lpVec3 out = lpSub( lpToVec3( c ), moverCenter );
				out.y = 0.0f;
				out = lpNormalize( out );
				lpVec3 push = lpShovePush( v, moverMass, lpPhys_GetMass( w->phys, b->id ), out );
				lpPhys_SetLinearVelocity( w->phys, b->id, push );
				lpPhys_SetAngularVelocity( w->phys, b->id, lpShoveTumble( push, out, b->volume ) );
			}
		}

		lpQueryLoose( w, box );
		for ( int k = 0; k < w->scratchLoose.count; ++k )
		{
			lpBody* b = w->bodies.data + w->scratchLoose.data[k];
			lpVec3 out = lpSub( lpToVec3( b->com ), moverCenter );
			out.y = 0.0f;
			out = lpNormalize( out );
			lpHashMark( w, w->scratchLoose.data[k] );
			lpLoosen( w, w->scratchLoose.data[k] );
			b->v = lpShovePush( v, moverMass, lpLooseMass( w, b ), out );
			b->omega = lpShoveTumble( b->v, out, b->volume );
		}
	}
}

// Debris step 6: what a bounce may give the heavy body, of its momentum; how much faster than the body the light one
// may leave
#define LP_BOUNCE_SHARE 0.05f
#define LP_BOUNCE_KICK 5.0f

// Whether a sphere at c moved by `move` would lie deeper in a static or frozen piece than it does: never placed there
static bool lpBounceSinks( lpWorld* w, lpPos c, float r, lpVec3 move )
{
	lpPos to = lpOffsetPos( c, move );
	lpVec3 lo = lpMin( lpToVec3( c ), lpToVec3( to ) ), hi = lpMax( lpToVec3( c ), lpToVec3( to ) );
	lpAABB box = { lpSub( lo, (lpVec3){ r, r, r } ), lpAdd( hi, (lpVec3){ r, r, r } ) };
	const int* found;
	int n = lpPhys_OverlapBox( w->phys, box, ( lpPhysFilter ){ LP_CAT_ALL, LP_CAT_STATIC | LP_CAT_FULL }, &found );
	for ( int k = 0; k < n; ++k )
	{
		const lpPiece* q = w->pieces.data + found[k];
		const lpBody* b = q->body >= 0 ? w->bodies.data + q->body : NULL;
		if ( b == NULL || ( b->kind != lp_kindStructure && b->kind != lp_kindRubble ) )
		{
			continue;
		}
		lpWorldTransform xf = lpPhys_GetTransform( w->phys, b->id );
		float before = lpShape_SignedDistance( q->shape, lpInvTransformWorldPoint( xf, c ) );
		float after = lpShape_SignedDistance( q->shape, lpInvTransformWorldPoint( xf, to ) );
		if ( after < r && after < before - 0.001f )
		{
			return true;
		}
	}
	return false;
}

// One light body against one heavy body: its bounding sphere swept along its motion relative to the heavy body over
// the step; on a hit it is put back at the hit and leaves as off a wall moving with the heavy body
static void lpBounceOne( lpWorld* w, int li, int hi, float timeStep )
{
	lpBody* light = w->bodies.data + li;
	lpBody* heavy = w->bodies.data + hi;
	lpPos c = lpPhys_GetWorldCenter( w->phys, light->id );
	float r = lpLength( lpPhys_GetMaxExtent( w->phys, light->id ) );
	lpVec3 vh = lpPhys_GetPointVelocity( w->phys, heavy->id, c );
	lpVec3 rel = lpSub( lpPhys_GetLinearVelocity( w->phys, light->id ), vh );
	lpVec3 move = lpMulSV( timeStep, rel );
	if ( lpLengthSquared( move ) < 1.0e-8f )
	{
		return;
	}
	lpPos start = lpOffsetPos( c, lpNeg( move ) );
	lpPhysCastSkip only = { NULL, 0, hi, false, false, true };
	lpVec3 origin = lpVec3_zero;
	lpPhysFilter filter = { LP_CAT_ALL, LP_CAT_FULL };
	lpPhysCastHit cast = lpPhys_CastShape( w->phys, start, &origin, 1, r, move, filter, &only );
	float approach = -lpDot( rel, cast.normal );
	// Missed, started inside (left alone: never pushed out, never stuck), or moving apart
	if ( cast.hit == false || cast.fraction <= 0.0f || approach <= 0.0f )
	{
		return;
	}
	lpVec3 back = lpMulAdd( lpMulSV( cast.fraction - 1.0f, move ), 0.001f, cast.normal );
	if ( lpBounceSinks( w, c, r, back ) )
	{
		return; // it would be pinched: it passes through this step
	}
	const lpPiece* piece = w->pieces.data + light->pieces.data[0];
	float e = lpMaterial( w, piece->material )->restitution;
	lpVec3 v = lpAdd( vh, lpMulAdd( rel, ( 1.0f + e ) * approach, cast.normal ) );
	// never faster than it came or than the body + LP_BOUNCE_KICK: a moving car kicks a stone at rest out, not away
	float most = lpMaxFloat( lpLength( lpAdd( vh, rel ) ), lpLength( vh ) + LP_BOUNCE_KICK );
	v = lpLength( v ) > most ? lpMulSV( most / lpLength( v ), v ) : v;
	lpHashMark( w, li );
	lpWorldTransform xf = lpPhys_GetTransform( w->phys, light->id );
	xf.p = lpOffsetPos( xf.p, back );
	lpPhys_SetTransform( w->phys, light->id, xf );
	lpPhys_SetLinearVelocity( w->phys, light->id, v );
	lpBounce bounce = { li, hi };
	lpArray_Push( w->bounces, bounce );
	// The heavy body's event: past the damage speed a capped impulse, and a hit at the next tick
	if ( approach < w->def.hitSpeed )
	{
		return;
	}
	float m = lpPhys_GetMass( w->phys, light->id );
	float impulse = lpMinFloat( m * ( 1.0f + e ) * approach,
								LP_BOUNCE_SHARE * lpPhys_GetMass( w->phys, heavy->id ) * lpLength( vh ) );
	lpHashMark( w, hi );
	lpPhys_ApplyImpulse( w->phys, heavy->id, lpMulSV( -impulse, cast.normal ), cast.point, true );
	// the hit the solver would report for the pair, in the step's one list of hits (lpEmitHits caps it)
	int lower = lpMinInt( light->pieces.data[0], cast.piece ), higher = lpMaxInt( light->pieces.data[0], cast.piece );
	float crush;
	lpHitCandidate hit = { lpHitEnergy( w, light->pieces.data[0], cast.piece, approach, &crush ), cast.point,
						   ( (uint64_t)( lower + 1 ) << 32 ) | (uint64_t)( higher + 1 ) };
	if ( hit.energy >= w->def.hitEnergy )
	{
		lpArray_Push( w->scratchHits, hit );
	}
}

void lpBounceLight( lpWorld* w, float timeStep )
{
	w->bounces.count = 0;
	for ( int hi = lpNextFiled( w, lp_classDebris, 0 ); hi >= 0 && w->bounces.count < LP_MAX_LIGHT_BOUNCES;
		  hi = lpNextFiled( w, lp_classDebris, hi + 1 ) )
	{
		const lpBody* heavy = w->bodies.data + hi;
		int heavyClass = lpPairClassOf( w, hi );
		if ( ( w->oneWayHeavy >> heavyClass & 1 ) == 0 ) // asleep too: a parked car
		{
			continue;
		}
		// Light bodies near it now: where they went this step, a sweep through it ends at most this far past it
		lpAABB box = lpPhys_GetBounds( w->phys, heavy->id );
		float grow = lpLength( lpPhys_GetLinearVelocity( w->phys, heavy->id ) ) * timeStep + 0.5f;
		box.lowerBound = lpSub( box.lowerBound, (lpVec3){ grow, grow, grow } );
		box.upperBound = lpAdd( box.upperBound, (lpVec3){ grow, grow, grow } );
		lpQueryPieces( w, box );
		w->scratchQueue.count = 0;
		for ( int k = 0; k < w->scratchPieces.count; ++k )
		{
			int li = w->pieces.data[w->scratchPieces.data[k]].body;
			const lpBody* b = w->bodies.data + li;
			if ( b->kind == lp_kindDebris && w->def.pairModes[lpPairClassOf( w, li )][heavyClass] == lp_modeOneWay )
			{
				lpArray_Push( w->scratchQueue, li );
			}
		}
		if ( w->scratchQueue.count > 1 )
		{
			qsort( w->scratchQueue.data, (size_t)w->scratchQueue.count, sizeof( int ), lpCompareInt );
		}
		for ( int k = 0; k < w->scratchQueue.count && w->bounces.count < LP_MAX_LIGHT_BOUNCES; ++k )
		{
			int li = w->scratchQueue.data[k];
			if ( k == 0 || li != w->scratchQueue.data[k - 1] )
			{
				lpBounceOne( w, li, hi, timeStep );
			}
		}
	}
}

void lpWorld_PromoteBody( lpWorld* w, int body )
{
	if ( body >= 0 && body < w->bodies.count && w->bodies.data[body].alive )
	{
		lpConvertToFull( w, body );
	}
}

void lpWorld_SetGravityScale( lpWorld* w, int body, float scale )
{
	lpHashMark( w, body );
	if ( body < 0 || body >= w->bodies.count || w->bodies.data[body].alive == false )
	{
		return;
	}
	lpBody* b = w->bodies.data + body;
	b->gravityScale = scale;
	if ( LP_PHYS_NULL( b->id ) == false )
	{
		lpPhys_SetGravityScale( w->phys, b->id, scale );
		if ( lpPhys_IsDynamic( w->phys, b->id ) )
		{
			lpPhys_SetAwake( w->phys, b->id, true );
		}
	}
	if ( b->kind == lp_kindStructure )
	{
		b->topology += 1; // its weight changed: solve it again
		lpMarkDirty( w, body );
	}
}

// ---- budgets ----

typedef struct lpBudgetEntry
{
	float volume;
	uint64_t tick;
	int body;
} lpBudgetEntry;

static int lpCompareBudget( const void* a, const void* b )
{
	const lpBudgetEntry* x = a;
	const lpBudgetEntry* y = b;
	if ( x->volume != y->volume )
	{
		return x->volume < y->volume ? -1 : 1;
	}
	if ( x->tick != y->tick )
	{
		return x->tick < y->tick ? -1 : 1;
	}
	return ( x->body > y->body ) - ( x->body < y->body );
}

// ---- freezing ----

// A resting debris body becomes static rubble: it costs nothing to simulate, and wakes when struck (lpWakeRubble)
static void lpFreezeBody( lpWorld* w, lpBody* b, bool onLink )
{
	b->freezePending = false;
	b->frozenOnLink = onLink;
	b->restTick = w->tick + 1;
	b->kind = lp_kindRubble;
	lpFileBody( w, (int)( b - w->bodies.data ) );
	lpPhys_SetDynamic( w->phys, b->id, false );
	w->freezesThisStep += 1;
}

// A body moving at speed can knock rubble loose only if a plastic hit would leave the rubble faster than its sleep
// threshold, the masses taken as volumes: a stone landing on a fallen deck leaves the deck frozen
bool lpCanKnockLoose( lpWorld* w, const lpBody* rubble, const lpBody* mover, float speed )
{
	return speed * mover->volume >= lpPhys_GetSleepThreshold( w->phys, rubble->id ) * ( mover->volume + rubble->volume );
}

// Rubble frozen on a linked body lies within the body's bounds (grown by the contact gap): by bounds, not contacts, for
// the engine drops a body's contacts when it turns static and makes none between a static body and a sleeping one
static void lpWakeRubbleOnBody( lpWorld* w, int bodyIndex )
{
	lpAABB box = lpPhys_GetBounds( w->phys, w->bodies.data[bodyIndex].id );
	lpVec3 margin = { LP_LINK_RUBBLE_MARGIN, LP_LINK_RUBBLE_MARGIN, LP_LINK_RUBBLE_MARGIN };
	box.lowerBound = lpSub( box.lowerBound, margin );
	box.upperBound = lpAdd( box.upperBound, margin );
	// the caller may be walking scratchPieces: the query fills the other array
	LP_ARRAY( int ) walked = { w->scratchPieces.data, w->scratchPieces.count, w->scratchPieces.capacity };
	w->scratchPieces.data = w->linkScratch.data;
	w->scratchPieces.count = w->linkScratch.count;
	w->scratchPieces.capacity = w->linkScratch.capacity;
	lpQueryPieces( w, box );
	for ( int k = 0; k < w->scratchPieces.count; ++k )
	{
		int other = w->pieces.data[w->scratchPieces.data[k]].body;
		if ( other >= 0 && w->bodies.data[other].kind == lp_kindRubble && w->bodies.data[other].frozenOnLink )
		{
			lpWakeRubble( w, other );
			lpHashMark( w, other );
		}
	}
	w->linkScratch.data = w->scratchPieces.data;
	w->linkScratch.count = w->scratchPieces.count;
	w->linkScratch.capacity = w->scratchPieces.capacity;
	w->scratchPieces.data = walked.data;
	w->scratchPieces.count = walked.count;
	w->scratchPieces.capacity = walked.capacity;
}

// A linked body woken or pushed wakes the rubble frozen on its assembly (every moving body its links reach; frozen by
// lpFreezeOrKill): told to move (a vehicle's controls, a motor's target: a car under a fallen deck drives off, a crane
// slews out of the heap; asked, not measured, for a jammed body does not move), struck (a hit, a blast's push),
// pulled, or woken by its wheels' ground or a joint. At most LP_ASSEMBLY_BODIES bodies, nearest first through links.
void lpWakeRubbleOnLink( lpWorld* w, int bodyIndex )
{
	if ( w->rubbleOnLinks == 0 || bodyIndex < 0 || w->bodies.data[bodyIndex].kind != lp_kindDebris ||
		 lpBodyLinked( w, w->bodies.data + bodyIndex ) == false )
	{
		return;
	}
	int assembly[LP_ASSEMBLY_BODIES] = { bodyIndex };
	int count = 1;
	for ( int n = 0; n < count; ++n )
	{
		const lpBody* b = w->bodies.data + assembly[n];
		lpWakeRubbleOnBody( w, assembly[n] );
		for ( int i = 0; i < b->pieces.count; ++i )
		{
			const lpPiece* p = w->pieces.data + b->pieces.data[i];
			for ( int k = 0; k < p->links.count; ++k )
			{
				const lpLink* l = w->links.data + p->links.data[k];
				for ( int e = 0; e < 2 && l->alive; ++e )
				{
					int other = l->ends[e].piece >= 0 ? w->pieces.data[l->ends[e].piece].body : -1;
					bool seen = other < 0 || w->bodies.data[other].kind != lp_kindDebris;
					for ( int m = 0; m < count && seen == false; ++m )
					{
						seen = assembly[m] == other;
					}
					if ( seen == false && count < LP_ASSEMBLY_BODIES )
					{
						assembly[count++] = other;
					}
				}
			}
		}
	}
}

// What a freeze candidate touches decides whether it may freeze now (lpFreezeOrKill)
enum
{
	lp_restFree,		// nothing below
	lp_restOnLink,		// linked bodies, all at rest (asleep, or still: lpPhys_IsStill): it may freeze, and wakes when one moves
	lp_restLinkMoves,	// a linked body that moves: frozen, it would jam the assembly
	lp_restUnderHeavier // pinched, against a heavier awake debris body: that one freezes first, or a static piece in it
						// would shove it (a stone under a fallen deck)
};

static int lpRestContacts( lpWorld* w, const lpBody* b, bool pinched )
{
	if ( w->linkCount == 0 && pinched == false )
	{
		return lp_restFree;
	}
	const lpPhysContact* contacts;
	int count = lpPhys_GetBodyContacts( w->phys, b->id, &contacts );
	float mass = pinched ? lpPhys_GetMass( w->phys, b->id ) : 0.0f;
	int rest = lp_restFree;
	for ( int k = 0; k < count; ++k )
	{
		int body = contacts[k].other >= 0 ? w->pieces.data[contacts[k].other].body : -1;
		const lpBody* o = body >= 0 ? w->bodies.data + body : NULL;
		if ( o == NULL || o == b || o->kind != lp_kindDebris )
		{
			continue;
		}
		bool awake = lpPhys_IsAwake( w->phys, o->id );
		if ( lpBodyLinked( w, o ) )
		{
			if ( awake && lpPhys_IsStill( w->phys, o->id ) == false )
			{
				return lp_restLinkMoves;
			}
			rest = rest == lp_restFree ? lp_restOnLink : rest;
		}
		else if ( pinched && awake && lpPhys_GetMass( w->phys, o->id ) > mass )
		{
			rest = lp_restUnderHeavier;
		}
	}
	return rest;
}

void lpFreezeOrKill( lpWorld* w )
{
	const lpPhysMove* moves;
	int moveCount = lpPhys_GetMoves( w->phys, &moves );
	w->scratchBodies.count = 0;
	for ( int i = 0; i < moveCount; ++i ) // in body order, so this step's new candidates and the kill list are too
	{
		const lpPhysMove* e = moves + i;
		int bodyIndex = e->body;
		lpBody* b = w->bodies.data + bodyIndex;
		if ( b->alive == false || b->kind != lp_kindDebris )
		{
			continue;
		}
		if ( (float)e->transform.p.y < w->def.killDepth )
		{
			lpArray_Push( w->scratchBodies, bodyIndex );
		}
		else if ( w->def.freezeRubble == false || lpBodyLinked( w, b ) )
		{
			continue;
		}
		else if ( e->fellAsleep )
		{
			if ( b->freezePending )
			{
				continue;
			}
			b->freezePending = true;
			lpHashMark( w, bodyIndex );
			lpArray_Push( w->freezeCandidates, bodyIndex );
		}
		else if ( lpPhys_IsStill( w->phys, b->id ) == false ) // kept for candidates too: one woken moves again
		{
			if ( b->restTick != 0 )
			{
				b->restTick = 0;
				lpHashMark( w, bodyIndex );
			}
		}
		else if ( b->restTick == 0 )
		{
			b->restTick = w->tick + 1;
			lpHashMark( w, bodyIndex );
		}
		else if ( w->tick + 1 - b->restTick >= LP_STILL_STEPS && b->freezePending == false )
		{
			// Still as long as the engine waits before sleep, yet awake: pinched (lpPhys_IsStill). It counts as asleep;
			// left awake it would keep its whole island awake (a fallen deck on the stones it crushes)
			b->freezePending = true;
			lpHashMark( w, bodyIndex );
			lpArray_Push( w->freezeCandidates, bodyIndex );
		}
	}

	// Freeze sleepers that are old enough. Fresh debris wedged in its hole can fall asleep before anything pushed
	// it out; freezing it at once would glue it back into the wall.
	// Once the step's freezes are spent the rest wait, unexamined, in their order: a backlog (a heap landing at once) is
	// not walked, with its contacts, every step
	int kept = 0;
	for ( int i = 0; i < w->freezeCandidates.count; ++i )
	{
		int bodyIndex = w->freezeCandidates.data[i];
		if ( w->freezesThisStep >= w->def.maxFreezesPerStep )
		{
			w->freezeCandidates.data[kept++] = bodyIndex;
			continue;
		}
		lpBody* b = w->bodies.data + bodyIndex;
		if ( b->alive == false || b->kind != lp_kindDebris || b->freezePending == false )
		{
			continue;
		}
		bool pinched = b->restTick != 0 && w->tick + 1 - b->restTick >= LP_STILL_STEPS;
		bool awake = lpPhys_IsAwake( w->phys, b->id );
		int rest = lpBodyLinked( w, b ) ? lp_restLinkMoves : lpRestContacts( w, b, awake );
		// a settling hull still that long freezes under moving ones too: ghost-sized, it cannot jam them, and a shard
		// wedged under a wall shook the shards on it for good
		bool under = rest == lp_restUnderHeavier && ( b->ball != lp_ballSettling || pinched == false );
		if ( ( awake && pinched == false ) || rest == lp_restLinkMoves || under )
		{
			// linked bodies and what rests on moving ones sleep instead: frozen, they would jam. What rests on linked
			// bodies at rest freezes, and wakes when one of them moves
			b->freezePending = false;
			lpHashMark( w, bodyIndex );
			continue;
		}
		uint64_t minAge = (uint64_t)( b->tier == lp_tierLight ? w->def.freezeAgeLight : w->def.freezeAgeFull );
		if ( w->tick - b->createdTick >= minAge && w->freezesThisStep < w->def.maxFreezesPerStep )
		{
			lpFreezeBody( w, b, rest == lp_restOnLink );
			continue;
		}
		w->freezeCandidates.data[kept++] = bodyIndex;
	}
	w->freezeCandidates.count = kept;

	for ( int i = 0; i < w->scratchBodies.count; ++i )
	{
		int bodyIndex = w->scratchBodies.data[i];
		if ( w->bodies.data[bodyIndex].alive )
		{
			lpDestroyBody( w, bodyIndex, false );
		}
	}
}

static bool lpIsFullDebris( const lpBody* b )
{
	return b->kind == lp_kindDebris && b->tier == lp_tierFull && b->ball != lp_ballFlying;
}

static bool lpIsLightDebris( const lpBody* b )
{
	return b->kind == lp_kindDebris && b->tier == lp_tierLight;
}

static bool lpIsGhost( const lpBody* b )
{
	return b->kind == lp_kindGhost;
}

static bool lpIsRubble( const lpBody* b )
{
	return b->kind == lp_kindRubble;
}

static bool lpIsStandingScrap( const lpBody* b )
{
	return b->kind == lp_kindScrap && b->sinkTicks == 0;
}

// The bodies a budget may move down (unlinked debris, ghosts, rubble and scrap), smallest and oldest first, ranked once.
// Each rung below walks it for the bodies of its tier as they are then, so one demoted by a rung above is ranked again
// in the next: the order is the same as ranking each tier's bodies alone (a total order on one key). Only the classes of
// the rungs that run are ranked (`classes`, a bit a class): a rung's bodies are its own class's, or come from a rung
// above it, which runs and ranked them.
// The ranked bodies, sorted only as far as the rungs read: a binary heap on lpCompareBudget (a total order), popped in
// order, so a rung that converts a few of 40,000 resting bodies pays for those few, not a sort (the order is qsort's)
typedef struct lpRanking
{
	lpBudgetEntry* heap;   // [0, n - sorted): what is not ranked yet
	lpBudgetEntry* ranked; // [0, sorted): the smallest, in order
	int n, sorted;
} lpRanking;

static void lpSiftDown( lpBudgetEntry* h, int n, int i )
{
	for ( int c = 2 * i + 1; c < n; i = c, c = 2 * i + 1 )
	{
		c += c + 1 < n && lpCompareBudget( h + c + 1, h + c ) < 0 ? 1 : 0;
		if ( lpCompareBudget( h + c, h + i ) >= 0 )
		{
			break;
		}
		lpBudgetEntry t = h[i];
		h[i] = h[c];
		h[c] = t;
	}
}

// The body ranked i-th (i < n)
static int lpRanked( lpRanking* r, int i )
{
	while ( r->sorted <= i )
	{
		int m = r->n - r->sorted; // the heap's root, the smallest left, is ranked next
		r->ranked[r->sorted++] = r->heap[0];
		r->heap[0] = r->heap[m - 1];
		lpSiftDown( r->heap, m - 1, 0 );
	}
	return r->ranked[i].body;
}

static lpRanking lpRankBodies( lpWorld* w, int classes )
{
	int n = 0;
	for ( int c = lp_classDebris; c < lp_classCount; ++c )
	{
		n += ( classes >> c & 1 ) != 0 ? w->classBodies[c] : 0;
	}
	lpBudgetEntry* entries = lpAlloc( sizeof( lpBudgetEntry ) * (size_t)( n > 0 ? 2 * n : 1 ) );
	int k = 0;
	for ( int c = lp_classDebris; c < lp_classCount; ++c )
	{
		for ( int i = ( classes >> c & 1 ) != 0 ? lpNextFiled( w, c, 0 ) : -1; i >= 0; i = lpNextFiled( w, c, i + 1 ) )
		{
			lpBody* b = w->bodies.data + i;
			if ( lpBodyLinked( w, b ) == false )
			{
				entries[k++] = (lpBudgetEntry){ b->volume, b->createdTick, i };
			}
		}
	}
	for ( int i = k / 2 - 1; i >= 0; --i )
	{
		lpSiftDown( entries, k, i );
	}
	return (lpRanking){ entries, entries + n, k, 0 };
}

// Over budget, bodies move down a tier instead of popping: full -> light -> ghost -> particles, rubble -> scrap,
// scrap sinks away. Per-step caps spread the cost of bursts.
void lpEnforceBudgets( lpWorld* w )
{
	// Linked bodies are in use (a cart, a hanging sign): outside every budget. Rubble and standing scrap are counted by
	// their classes' kept counts less what is linked; ghosts and debris walked
	int full = 0, light = 0, ghosts = 0;
	int rubblePieces = w->classPieces[lp_classRubble], scrapPieces = w->classPieces[lp_classScrap];
	int onLinks = w->classOnLinks;
	for ( int k = 0; k < w->linkedBodies.count; ++k )
	{
		const lpBody* b = w->bodies.data + w->linkedBodies.data[k];
		if ( lpBodyLinked( w, b ) )
		{
			rubblePieces -= b->filedClass == lp_classRubble ? b->filedPieces : 0;
			scrapPieces -= b->filedClass == lp_classScrap ? b->filedPieces : 0;
			onLinks -= b->filedOnLink ? 1 : 0;
		}
	}
	for ( int i = lpNextFiled( w, lp_classFlying, 0 ); i >= 0; i = lpNextFiled( w, lp_classFlying, i + 1 ) )
	{
		ghosts += w->bodies.data[i].kind == lp_kindGhost && lpBodyLinked( w, w->bodies.data + i ) == false ? 1 : 0;
	}
	for ( int i = lpNextFiled( w, lp_classDebris, 0 ); i >= 0; i = lpNextFiled( w, lp_classDebris, i + 1 ) )
	{
		lpBody* b = w->bodies.data + i;
		if ( lpBodyLinked( w, b ) )
		{
			continue;
		}
		bool flying = b->ball == lp_ballFlying;
		if ( flying || b->tier == lp_tierFull )
		{
			ghosts += flying ? 1 : 0; // balls are in the ghosts' budget
			full += flying ? 0 : 1;
			continue;
		}
		// Light debris still moving long after it was made (rolling, jittering) is frozen once slow: the sleep events
		// lpFreezeOrKill acts on never come for it
		if ( w->def.freezeRubble && w->tick - b->createdTick >= (uint64_t)w->def.freezeDriftAge &&
			 w->freezesThisStep < w->def.maxFreezesPerStep &&
			 lpLength( lpPhys_GetLinearVelocity( w->phys, b->id ) ) < w->def.freezeDriftSpeed &&
			 lpBodyLinked( w, b ) == false && lpTouchesLinked( w, b ) == false )
		{
			lpFreezeBody( w, b, false );
			rubblePieces += b->pieces.count;
			continue;
		}
		light += 1;
	}
	w->rubbleOnLinks = onLinks;

	if ( full <= w->def.maxFullDebris && light <= w->def.maxLightDebris && ghosts <= w->def.maxGhosts &&
		 rubblePieces <= w->def.maxRubblePieces && scrapPieces <= w->def.maxScrapPieces )
	{
		return;
	}
	// The rungs that may run, in order: what a rung demotes adds to the next (at most 32 and 128 a step); rubble made
	// scrap adds to scrap
	int lightAfter = light + lpMinInt( full - w->def.maxFullDebris > 0 ? full - w->def.maxFullDebris : 0, 32 );
	int ghostsAfter = ghosts + lpMinInt( lightAfter - w->def.maxLightDebris > 0 ? lightAfter - w->def.maxLightDebris : 0, 128 );
	int classes = 0;
	classes |= full > w->def.maxFullDebris || lightAfter > w->def.maxLightDebris || ghostsAfter > w->def.maxGhosts
				   ? 1 << lp_classDebris
				   : 0;
	classes |= ghostsAfter > w->def.maxGhosts ? 1 << lp_classFlying : 0;
	classes |= rubblePieces > w->def.maxRubblePieces ? 1 << lp_classRubble | 1 << lp_classScrap : 0;
	classes |= scrapPieces > w->def.maxScrapPieces ? 1 << lp_classScrap : 0;
	lpRanking ranking = lpRankBodies( w, classes );
	int n = ranking.n;
	if ( full > w->def.maxFullDebris )
	{
		int excess = full - w->def.maxFullDebris;
		for ( int i = 0, done = 0; i < n && done < excess && done < 32; ++i )
		{
			if ( lpIsFullDebris( w->bodies.data + lpRanked( &ranking, i ) ) )
			{
				lpConvertToLight( w, lpRanked( &ranking, i ) );
				w->stats.demotionsThisStep += 1;
				w->stats.shedThisStep[0] += 1;
				light += 1;
				done += 1;
			}
		}
	}
	if ( light > w->def.maxLightDebris )
	{
		int excess = light - w->def.maxLightDebris;
		for ( int i = 0, done = 0; i < n && done < excess && done < 128; ++i )
		{
			if ( lpIsLightDebris( w->bodies.data + lpRanked( &ranking, i ) ) )
			{
				lpConvertToGhost( w, lpRanked( &ranking, i ) );
				w->stats.demotionsThisStep += 1;
				w->stats.shedThisStep[1] += 1;
				ghosts += 1;
				done += 1;
			}
		}
	}
	if ( ghosts > w->def.maxGhosts )
	{
		int excess = ghosts - w->def.maxGhosts;
		for ( int i = 0, done = 0; i < n && done < excess; ++i )
		{
			const lpBody* b = w->bodies.data + lpRanked( &ranking, i );
			if ( b->alive && ( lpIsGhost( b ) || ( b->kind == lp_kindDebris && b->ball == lp_ballFlying ) ) )
			{
				lpDestroyBody( w, lpRanked( &ranking, i ), true );
				w->stats.demotionsThisStep += 1;
				w->stats.shedThisStep[2] += 1;
				done += 1;
			}
		}
	}
	if ( rubblePieces > w->def.maxRubblePieces )
	{
		for ( int i = 0, done = 0; i < n && rubblePieces > w->def.maxRubblePieces && done < 64; ++i )
		{
			const lpBody* b = w->bodies.data + lpRanked( &ranking, i );
			if ( b->alive == false || lpIsRubble( b ) == false )
			{
				continue;
			}
			int pieces = b->pieces.count;
			rubblePieces -= pieces;
			scrapPieces += pieces; // counted now, so the scrap cap below holds in this same step
			lpConvertToScrap( w, lpRanked( &ranking, i ) );
			w->stats.demotionsThisStep += 1;
			w->stats.shedThisStep[3] += 1;
			done += 1;
		}
	}
	if ( scrapPieces > w->def.maxScrapPieces )
	{
		for ( int i = 0; i < n && scrapPieces > w->def.maxScrapPieces; ++i )
		{
			lpBody* b = w->bodies.data + lpRanked( &ranking, i );
			if ( b->alive && lpIsStandingScrap( b ) )
			{
				scrapPieces -= b->pieces.count;
				w->stats.shedThisStep[4] += 1;
				b->sinkTicks = 20;
				lpFileBody( w, lpRanked( &ranking, i ) );
				lpHashMark( w, lpRanked( &ranking, i ) );
			}
		}
	}
	lpFree( ranking.heap );
}

// ---- collision filter ----

// A linked body's class: a vehicle's chassis carries a wheel's link, a rig's torso and limbs are its own
static int lpLinkedClass( const lpWorld* w, int bodyIndex )
{
	for ( int i = 0; i < w->rigs.count; ++i )
	{
		const lpRig* r = w->rigs.data + i;
		for ( int k = 0; r->alive && k < r->limbCount; ++k )
		{
			for ( int j = 0; j < r->limbs[k].joints; ++j )
			{
				const lpLink* l = w->links.data + r->limbs[k].def.links[j];
				int piece = l->ends[1 - r->limbs[k].prox[j]].piece;
				if ( l->alive && piece >= 0 && w->pieces.data[piece].body == bodyIndex )
				{
					return lp_pairLimb;
				}
			}
		}
		if ( r->alive && r->body == bodyIndex )
		{
			return lp_pairLimb;
		}
	}
	for ( int i = 0; i < w->vehicles.count; ++i )
	{
		const lpVehicle* v = w->vehicles.data + i;
		for ( int k = 0; v->alive && k < v->wheelCount; ++k )
		{
			const lpLink* l = v->links[k] >= 0 ? w->links.data + v->links[k] : NULL;
			if ( l != NULL && l->alive && l->ends[0].piece >= 0 && w->pieces.data[l->ends[0].piece].body == bodyIndex )
			{
				return lp_pairChassis;
			}
		}
	}
	return lp_pairFree;
}

int lpPairClassOf( const lpWorld* w, int bodyIndex )
{
	const lpBody* b = w->bodies.data + bodyIndex;
	if ( b->kind == lp_kindStructure )
	{
		bool ground = b->pieces.count > 0 && w->pieces.data[b->pieces.data[0]].material == lp_ground;
		return ground ? lp_pairGround : lp_pairStructure;
	}
	if ( b->kind == lp_kindGhost || b->kind == lp_kindScrap )
	{
		return lp_pairScrap;
	}
	if ( b->tier == lp_tierLight )
	{
		return lp_pairLight;
	}
	if ( b->kind == lp_kindRubble )
	{
		return lp_pairRubble;
	}
	if ( lpBodyLinked( w, b ) )
	{
		return lpLinkedClass( w, bodyIndex );
	}
	return b->ball == lp_ballFlying ? lp_pairBall : lp_pairFull;
}

// Runs on the physics engine's worker threads when a pair is created; reads only our own arrays, which do not change
// during a step. Asked for pairs with a light shape, or for every pair when the table is not the default's shape
// (lpWorld.pairFiltersAll); the category masks decide the rest. One-way pairs are not the engine's: lpBounceLight.
bool lpPairFilter( int pieceA, int pieceB, void* context )
{
	const lpWorld* w = context;
	if ( pieceA < 0 || pieceB < 0 )
	{
		return true;
	}
	int a = lpPairClassOf( w, w->pieces.data[pieceA].body );
	int b = lpPairClassOf( w, w->pieces.data[pieceB].body );
	return w->def.pairModes[a][b] == lp_modeSolve;
}

int lpPairClassFor( int body, void* context )
{
	return lpPairClassOf( context, body );
}
