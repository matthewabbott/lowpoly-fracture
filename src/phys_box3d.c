// SPDX-License-Identifier: MIT
// The physics interface (phys.h) on Box3D: the only file that sees Box3D's headers (the build gives no other file
// their path). Box3D's ids pack into the handles (b3Store*Id), values cross by copy (same layouts, so exact), user
// data is index + 1 (0 for none), and reports are re-ordered here into our own total order.

#include "phys.h"
#include "phys_extra.h"

#include "core.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

typedef struct lpPhysOrder
{
	uint64_t key;
	int index;
} lpPhysOrder;

typedef struct lpHitRecord
{
	lpPhysHit hit;
	int event; // in Box3D's report
} lpHitRecord;

struct lpPhys
{
	b3WorldId world;
	lpPhysPairFcn* pairFilter;
	void* context;
	b3ContactEvents events; // of the last lpPhys_GetHits, valid until the next step
	LP_ARRAY( b3ContactData ) contactData;
	LP_ARRAY( lpPhysOrder ) order;
	LP_ARRAY( lpPhysContact ) contacts;
	LP_ARRAY( lpHitRecord ) hitRecords;
	LP_ARRAY( lpPhysHit ) hits;
	LP_ARRAY( int ) hitEvents; // per hit, its event in Box3D's report
	LP_ARRAY( lpPhysMove ) moves;
	LP_ARRAY( uint64_t ) keys;
	LP_ARRAY( uint64_t ) keyScratch;
	LP_ARRAY( int ) pieces;
	LP_ARRAY( int ) touched; // bodies a call changed (lpPhys_GetTouched)
	LP_ARRAY( b3BodyId ) island; // a sleeping island, gathered before a call wakes it (lpPhys_SetDynamic)
	LP_ARRAY( uint32_t ) islandStamp; // per body index: the gathering that saw it
	LP_ARRAY( b3JointId ) joints;
	LP_ARRAY( int ) woken;
	uint32_t stamp;
};

// ---- crossing the boundary ----

static inline b3Vec3 lpB3Vec( lpVec3 v )
{
	b3Vec3 out = { v.x, v.y, v.z };
	return out;
}

static inline lpVec3 lpVec( b3Vec3 v )
{
	lpVec3 out = { v.x, v.y, v.z };
	return out;
}

static inline b3Quat lpB3Quat( lpQuat q )
{
	b3Quat out = { lpB3Vec( q.v ), q.s };
	return out;
}

static inline lpQuat lpQuatOf( b3Quat q )
{
	lpQuat out = { lpVec( q.v ), q.s };
	return out;
}

static inline b3Transform lpB3Transform( lpTransform t )
{
	b3Transform out = { lpB3Vec( t.p ), lpB3Quat( t.q ) };
	return out;
}

static inline lpTransform lpTransformOf( b3Transform t )
{
	lpTransform out = { lpVec( t.p ), lpQuatOf( t.q ) };
	return out;
}

static inline lpMatrix3 lpMatrixOf( b3Matrix3 m )
{
	lpMatrix3 out = { lpVec( m.cx ), lpVec( m.cy ), lpVec( m.cz ) };
	return out;
}

static inline lpAABB lpAABBOf( b3AABB a )
{
	lpAABB out = { lpVec( a.lowerBound ), lpVec( a.upperBound ) };
	return out;
}

static inline b3AABB lpB3AABB( lpAABB a )
{
	b3AABB out = { lpB3Vec( a.lowerBound ), lpB3Vec( a.upperBound ) };
	return out;
}

static inline b3BodyId lpB3Body( lpPhysBody b )
{
	return b3LoadBodyId( b.handle );
}

static inline lpPhysBody lpPhysBodyOf( b3BodyId id )
{
	lpPhysBody b = { b3StoreBodyId( id ) };
	return b;
}

static inline b3ShapeId lpB3Shape( lpPhysShape s )
{
	return b3LoadShapeId( s.handle );
}

static inline lpPhysShape lpPhysShapeOf( b3ShapeId id )
{
	lpPhysShape s = { b3StoreShapeId( id ) };
	return s;
}

static inline b3JointId lpB3Joint( lpPhysJoint j )
{
	return b3LoadJointId( j.handle );
}

static inline lpPhysJoint lpPhysJointOf( b3JointId id )
{
	lpPhysJoint j = { b3StoreJointId( id ) };
	return j;
}

static inline void* lpUserData( int index )
{
	return index >= 0 ? (void*)(intptr_t)( index + 1 ) : NULL;
}

static inline int lpShapeIndex( b3ShapeId shape )
{
	intptr_t data = (intptr_t)b3Shape_GetUserData( shape );
	return data > 0 ? (int)( data - 1 ) : -1;
}

// ---- the world ----

static bool lpPairFilterB3( b3ShapeId shapeA, b3ShapeId shapeB, void* context )
{
	const lpPhys* p = context;
	return p->pairFilter( lpShapeIndex( shapeA ), lpShapeIndex( shapeB ), p->context );
}

// Box3D's own assertion handler prints to stdout, which is lost when it breaks; ours says it on stderr first
static int lpBox3dAssert( const char* condition, const char* fileName, int lineNumber )
{
	fprintf( stderr, "BOX3D ASSERTION: %s, %s, line %d\n", condition, fileName, lineNumber );
	fflush( stderr );
	return 1;
}

// A call changed the body's engine state: noted for the incremental hash
static void lpTouch( lpPhys* p, b3BodyId id )
{
	intptr_t data = (intptr_t)b3Body_GetUserData( id );
	if ( data > 0 )
	{
		lpArray_Push( p->touched, (int)( data - 1 ) );
	}
}

int lpPhys_GetTouched( const lpPhys* p, const int** bodies )
{
	*bodies = p->touched.data;
	return p->touched.count;
}

void lpPhys_ClearTouched( lpPhys* p )
{
	p->touched.count = 0;
}

lpPhys* lpPhys_Create( const lpPhysDef* def )
{
	b3SetAssertFcn( lpBox3dAssert );
	lpPhys* p = lpAlloc( sizeof( lpPhys ) );
	memset( p, 0, sizeof( lpPhys ) );
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity = lpB3Vec( def->gravity );
	wd.workerCount = (uint32_t)( def->workerCount > 1 ? def->workerCount : 1 );
	p->world = b3CreateWorld( &wd );
	b3World_SetHitEventThreshold( p->world, def->hitSpeed );
	p->pairFilter = def->pairFilter;
	p->context = def->context;
	if ( def->pairFilter != NULL )
	{
		b3World_SetCustomFilterCallback( p->world, lpPairFilterB3, p );
	}
	return p;
}

void lpPhys_Destroy( lpPhys* p )
{
	b3DestroyWorld( p->world );
	lpArray_Free( p->contactData );
	lpArray_Free( p->order );
	lpArray_Free( p->contacts );
	lpArray_Free( p->hitRecords );
	lpArray_Free( p->hits );
	lpArray_Free( p->hitEvents );
	lpArray_Free( p->moves );
	lpArray_Free( p->keys );
	lpArray_Free( p->keyScratch );
	lpArray_Free( p->pieces );
	lpArray_Free( p->touched );
	lpArray_Free( p->island );
	lpArray_Free( p->islandStamp );
	lpArray_Free( p->joints );
	lpArray_Free( p->woken );
	lpFree( p );
}

void lpPhys_Step( lpPhys* p, float timeStep, int subStepCount )
{
	p->events = ( b3ContactEvents ){ 0 };
	b3World_Step( p->world, timeStep, subStepCount );
}

lpPhysCounters lpPhys_GetCounters( const lpPhys* p )
{
	b3Counters c = b3World_GetCounters( p->world );
	lpPhysCounters out = { c.shapeCount, c.contactCount, c.awakeContactCount };
	return out;
}

lpPhysProfile lpPhys_GetProfile( const lpPhys* p )
{
	b3Profile f = b3World_GetProfile( p->world );
	b3Counters c = b3World_GetCounters( p->world );
	return (lpPhysProfile){ f.step,			 f.pairs,		 f.collide,	  f.solve,
							f.constraints, f.sleepIslands, c.bodyCount, c.islandCount };
}

typedef struct lpContactVisit
{
	lpPhysContactVisitFcn* fcn;
	void* context;
} lpContactVisit;

static void lpVisitContactState( void* shapeA, void* shapeB, void* bodyA, void* bodyB, const b3ContactState* s,
								 void* context )
{
	(void)bodyA;
	(void)bodyB;
	const lpContactVisit* v = context;
	int points = 0;
	for ( int m = 0; m < s->manifoldCount; ++m )
	{
		points += s->manifolds[m].pointCount;
	}
	v->fcn( (int)(intptr_t)shapeA - 1, (int)(intptr_t)shapeB - 1, s->staticA, s->staticB, points, s->satType,
			v->context );
}

void lpPhys_VisitContacts( const lpPhys* p, lpPhysContactVisitFcn* fcn, void* context )
{
	lpContactVisit v = { fcn, context };
	b3World_VisitContactState( p->world, false, lpVisitContactState, &v );
}

void lpPhys_SetContactCaches( lpPhys* p, bool recycle, bool warmStart )
{
	b3World_SetContactRecycleDistance( p->world, recycle ? B3_CONTACT_RECYCLE_DISTANCE : 0.0f );
	b3World_EnableWarmStarting( p->world, warmStart );
}

// ---- bodies ----

lpPhysBodyDef lpPhys_DefaultBodyDef( void )
{
	lpPhysBodyDef def = { 0 };
	def.transform = lpTransform_identity;
	def.gravityScale = 1.0f;
	def.body = -1;
	return def;
}

lpPhysBody lpPhys_CreateBody( lpPhys* p, const lpPhysBodyDef* def )
{
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = def->dynamic ? b3_dynamicBody : b3_staticBody;
	bd.position = lpB3Vec( def->transform.p );
	bd.rotation = lpB3Quat( def->transform.q );
	bd.linearVelocity = lpB3Vec( def->linearVelocity );
	bd.angularVelocity = lpB3Vec( def->angularVelocity );
	bd.gravityScale = def->gravityScale;
	if ( def->sleepThreshold > 0.0f )
	{
		bd.sleepThreshold = def->sleepThreshold;
	}
	bd.userData = lpUserData( def->body );
	return lpPhysBodyOf( b3CreateBody( p->world, &bd ) );
}

void lpPhys_DestroyBody( lpPhys* p, lpPhysBody body )
{
	b3DestroyBody( lpB3Body( body ) );
}

bool lpPhys_IsValidBody( const lpPhys* p, lpPhysBody body )
{
	return b3Body_IsValid( lpB3Body( body ) );
}

int lpPhys_GetShapeCount( const lpPhys* p, lpPhysBody body )
{
	return b3Body_GetShapeCount( lpB3Body( body ) );
}

bool lpPhys_IsDynamic( const lpPhys* p, lpPhysBody body )
{
	return b3Body_GetType( lpB3Body( body ) ) == b3_dynamicBody;
}

// Adds a sleeping dynamic body to the island being gathered, once
static void lpIslandVisit( lpPhys* p, b3BodyId id )
{
	intptr_t data = (intptr_t)b3Body_GetUserData( id );
	if ( data <= 0 || b3Body_GetType( id ) == b3_staticBody || b3Body_IsAwake( id ) )
	{
		return;
	}
	int index = (int)( data - 1 );
	while ( p->islandStamp.count <= index )
	{
		lpArray_Push( p->islandStamp, 0u );
	}
	if ( p->islandStamp.data[index] != p->stamp )
	{
		p->islandStamp.data[index] = p->stamp;
		lpArray_Push( p->island, id );
	}
}

static int lpCompareInts( const void* a, const void* b )
{
	int x = *(const int*)a, y = *(const int*)b;
	return ( x > y ) - ( x < y );
}

// A body changing type loses all its contacts, and turned static it wakes its whole sleeping island (b3Body_SetType
// wakes the body's solver set: PATCHES.md). Its contact partners and the island (connected by touching contacts and
// joints: Box3D splits one before it sleeps) are gathered first, and those it changed are reported as touched, in
// body-index order, for the state hash: every partner, and the island's bodies it woke
void lpPhys_SetDynamic( lpPhys* p, lpPhysBody body, bool dynamic )
{
	b3BodyId id = lpB3Body( body );
	p->stamp += 1;
	p->island.count = 0;
	p->woken.count = 0;
	int capacity = b3Body_GetContactCapacity( id );
	lpArray_Reserve( p->contactData, capacity );
	int count = capacity > 0 ? b3Body_GetContactData( id, p->contactData.data, capacity ) : 0;
	for ( int k = 0; k < count; ++k )
	{
		b3BodyId a = b3Shape_GetBody( p->contactData.data[k].shapeIdA );
		b3BodyId other = B3_ID_EQUALS( a, id ) ? b3Shape_GetBody( p->contactData.data[k].shapeIdB ) : a;
		intptr_t data = (intptr_t)b3Body_GetUserData( other );
		if ( data > 0 )
		{
			lpArray_Push( p->woken, (int)( data - 1 ) );
		}
	}
	if ( dynamic == false )
	{
		lpIslandVisit( p, id );
		for ( int i = 0; i < p->island.count; ++i )
		{
			b3BodyId at = p->island.data[i];
			capacity = b3Body_GetContactCapacity( at );
			lpArray_Reserve( p->contactData, capacity );
			count = capacity > 0 ? b3Body_GetContactData( at, p->contactData.data, capacity ) : 0;
			for ( int k = 0; k < count; ++k )
			{
				lpIslandVisit( p, b3Shape_GetBody( p->contactData.data[k].shapeIdA ) );
				lpIslandVisit( p, b3Shape_GetBody( p->contactData.data[k].shapeIdB ) );
			}
			int jointCount = b3Body_GetJointCount( at );
			lpArray_Reserve( p->joints, jointCount );
			jointCount = b3Body_GetJoints( at, p->joints.data, jointCount );
			for ( int k = 0; k < jointCount; ++k )
			{
				lpIslandVisit( p, b3Joint_GetBodyA( p->joints.data[k] ) );
				lpIslandVisit( p, b3Joint_GetBodyB( p->joints.data[k] ) );
			}
		}
	}
	b3Body_SetType( id, dynamic ? b3_dynamicBody : b3_staticBody );
	lpTouch( p, id );
	for ( int i = 0; i < p->island.count; ++i )
	{
		if ( B3_ID_EQUALS( p->island.data[i], id ) == false && b3Body_IsAwake( p->island.data[i] ) )
		{
			lpArray_Push( p->woken, (int)( (intptr_t)b3Body_GetUserData( p->island.data[i] ) - 1 ) );
		}
	}
	if ( p->woken.count > 1 )
	{
		qsort( p->woken.data, (size_t)p->woken.count, sizeof( int ), lpCompareInts );
	}
	for ( int i = 0; i < p->woken.count; ++i )
	{
		if ( i == 0 || p->woken.data[i] != p->woken.data[i - 1] )
		{
			lpArray_Push( p->touched, p->woken.data[i] );
		}
	}
}

lpWorldTransform lpPhys_GetTransform( const lpPhys* p, lpPhysBody body )
{
	return lpTransformOf( b3Body_GetTransform( lpB3Body( body ) ) );
}

lpPos lpPhys_GetWorldCenter( const lpPhys* p, lpPhysBody body )
{
	return lpVec( b3Body_GetWorldCenter( lpB3Body( body ) ) );
}

lpVec3 lpPhys_GetLocalCenter( const lpPhys* p, lpPhysBody body )
{
	return lpVec( b3Body_GetLocalCenter( lpB3Body( body ) ) );
}

lpVec3 lpPhys_GetLinearVelocity( const lpPhys* p, lpPhysBody body )
{
	return lpVec( b3Body_GetLinearVelocity( lpB3Body( body ) ) );
}

lpVec3 lpPhys_GetAngularVelocity( const lpPhys* p, lpPhysBody body )
{
	return lpVec( b3Body_GetAngularVelocity( lpB3Body( body ) ) );
}

lpVec3 lpPhys_GetPointVelocity( const lpPhys* p, lpPhysBody body, lpPos point )
{
	return lpVec( b3Body_GetWorldPointVelocity( lpB3Body( body ), lpB3Vec( point ) ) );
}

void lpPhys_SetLinearVelocity( lpPhys* p, lpPhysBody body, lpVec3 v )
{
	b3Body_SetLinearVelocity( lpB3Body( body ), lpB3Vec( v ) );
	lpTouch( p, lpB3Body( body ) );
}

void lpPhys_SetAngularVelocity( lpPhys* p, lpPhysBody body, lpVec3 omega )
{
	b3Body_SetAngularVelocity( lpB3Body( body ), lpB3Vec( omega ) );
	lpTouch( p, lpB3Body( body ) );
}

float lpPhys_GetMass( const lpPhys* p, lpPhysBody body )
{
	return b3Body_GetMass( lpB3Body( body ) );
}

lpMatrix3 lpPhys_GetInvInertia( const lpPhys* p, lpPhysBody body )
{
	return lpMatrixOf( b3Body_GetWorldInverseRotationalInertia( lpB3Body( body ) ) );
}

void lpPhys_UpdateMass( lpPhys* p, lpPhysBody body, float inertiaRadius )
{
	b3BodyId id = lpB3Body( body );
	b3Body_ApplyMassFromShapes( id );
	lpTouch( p, id );
	if ( inertiaRadius > 0.0f )
	{
		b3MassData md = b3Body_GetMassData( id );
		float add = md.mass * inertiaRadius * inertiaRadius;
		md.inertia.cx.x += add;
		md.inertia.cy.y += add;
		md.inertia.cz.z += add;
		b3Body_SetMassData( id, md );
	}
}

void lpPhys_ApplyForce( lpPhys* p, lpPhysBody body, lpVec3 force, lpPos point, bool wake )
{
	b3Body_ApplyForce( lpB3Body( body ), lpB3Vec( force ), lpB3Vec( point ), wake );
	lpTouch( p, lpB3Body( body ) );
}

void lpPhys_ApplyImpulse( lpPhys* p, lpPhysBody body, lpVec3 impulse, lpPos point, bool wake )
{
	b3Body_ApplyLinearImpulse( lpB3Body( body ), lpB3Vec( impulse ), lpB3Vec( point ), wake );
	lpTouch( p, lpB3Body( body ) );
}

void lpPhys_GetMotion( const lpPhys* p, lpPhysBody body, lpWorldTransform* transform, lpVec3* linear, lpVec3* angular )
{
	(void)p;
	b3WorldTransform xf;
	b3Vec3 v, w;
	b3Body_GetMotion( lpB3Body( body ), &xf, &v, &w );
	*transform = lpTransformOf( xf );
	*linear = lpVec( v );
	*angular = lpVec( w );
}

float lpPhys_GetSleepTime( const lpPhys* p, lpPhysBody body )
{
	(void)p;
	return b3Body_GetSleepTime( lpB3Body( body ) );
}

// ---- the two-world lab ----

void lpPhys_SetTransform( lpPhys* p, lpPhysBody body, lpWorldTransform transform )
{
	b3Body_SetTransform( lpB3Body( body ), lpB3Vec( transform.p ), lpB3Quat( transform.q ) );
	lpTouch( p, lpB3Body( body ) );
}

void lpPhys_SetSleepTime( lpPhys* p, lpPhysBody body, float seconds )
{
	b3Body_SetSleepTime( lpB3Body( body ), seconds );
	lpTouch( p, lpB3Body( body ) );
}

typedef struct lpNudge
{
	b3WorldId world;
	int body;
	int ulps;
	bool done;
	int other; // the contact's other body (-1: static)
} lpNudge;

static void lpNudgeContact( void* shapeA, void* shapeB, void* bodyA, void* bodyB, const b3ContactState* s, void* context )
{
	lpNudge* nudge = context;
	int a = (int)(intptr_t)bodyA - 1, b = (int)(intptr_t)bodyB - 1;
	if ( nudge->done || ( a != nudge->body && b != nudge->body ) || s->manifoldCount == 0 || s->manifoldCount > 2 ||
		 s->manifolds[0].pointCount == 0 )
	{
		return;
	}
	b3Manifold manifolds[2];
	memcpy( manifolds, s->manifolds, sizeof( b3Manifold ) * (size_t)s->manifoldCount );
	uint32_t bits;
	memcpy( &bits, &manifolds[0].points[0].normalImpulse, 4 );
	bits += (uint32_t)nudge->ulps;
	memcpy( &manifolds[0].points[0].normalImpulse, &bits, 4 );
	b3ContactState state = *s;
	state.manifolds = manifolds;
	nudge->done = b3World_RestoreContactState( nudge->world, s->slot, &state );
	nudge->other = a == nudge->body ? ( s->staticB ? -1 : b ) : ( s->staticA ? -1 : a );
}

bool lpPhys_NudgeContact( lpPhys* p, int body, int ulps, int* other )
{
	lpNudge nudge = { p->world, body, ulps, false, -1 };
	b3World_VisitContactState( p->world, false, lpNudgeContact, &nudge );
	*other = nudge.other;
	return nudge.done;
}

// A contact's manifolds and caches, keyed by its two shapes
typedef struct lpContactCopy
{
	uint64_t key;
	b3ContactState state; // its manifolds point at the copy's own
	b3Manifold manifolds[2];
} lpContactCopy;

typedef struct lpCopyContacts
{
	const uint8_t* bodies;
	int bodyCount;
	LP_ARRAY( lpContactCopy ) copies;
	b3WorldId world; // written to
	int bytes;
} lpCopyContacts;

static uint64_t lpShapePairKey( void* shapeA, void* shapeB )
{
	return ( (uint64_t)(uint32_t)(intptr_t)shapeA << 32 ) | (uint32_t)(intptr_t)shapeB;
}

static void lpTakeContact( void* shapeA, void* shapeB, void* bodyA, void* bodyB, const b3ContactState* s, void* context )
{
	lpCopyContacts* c = context;
	int a = (int)(intptr_t)bodyA - 1, b = (int)(intptr_t)bodyB - 1;
	bool wanted = ( a >= 0 && a < c->bodyCount && c->bodies[a] ) || ( b >= 0 && b < c->bodyCount && c->bodies[b] );
	if ( wanted == false || s->manifoldCount > 2 )
	{
		return;
	}
	lpContactCopy copy = { lpShapePairKey( shapeA, shapeB ), *s };
	memcpy( copy.manifolds, s->manifolds, sizeof( b3Manifold ) * (size_t)s->manifoldCount );
	lpArray_Push( c->copies, copy );
}

static int lpCompareCopy( const void* x, const void* y )
{
	uint64_t a = ( (const lpContactCopy*)x )->key, b = ( (const lpContactCopy*)y )->key;
	return ( a > b ) - ( a < b );
}

static void lpPutContact( void* shapeA, void* shapeB, void* bodyA, void* bodyB, const b3ContactState* s, void* context )
{
	lpCopyContacts* c = context;
	lpContactCopy probe = { lpShapePairKey( shapeA, shapeB ) };
	const lpContactCopy* found = bsearch( &probe, c->copies.data, (size_t)c->copies.count, sizeof( lpContactCopy ), lpCompareCopy );
	if ( found == NULL )
	{
		return;
	}
	b3ContactState state = found->state;
	state.manifolds = found->manifolds;
	if ( b3World_RestoreContactState( c->world, s->slot, &state ) )
	{
		// What carries into the next step, as the state hash counts it: the caches, and per manifold its impulses and
		// per point its impulses, feature id and persistence (the geometry is found anew each step)
		c->bytes += 4 * 15;
		for ( int m = 0; m < state.manifoldCount; ++m )
		{
			c->bytes += 4 * 8 + 4 * 4 * state.manifolds[m].pointCount;
		}
	}
}

int lpPhys_CopyContacts( lpPhys* dst, const lpPhys* src, const uint8_t* bodies, int bodyCount )
{
	lpCopyContacts c = { bodies, bodyCount };
	c.world = dst->world;
	b3World_VisitContactState( src->world, false, lpTakeContact, &c );
	if ( c.copies.count > 0 )
	{
		qsort( c.copies.data, (size_t)c.copies.count, sizeof( lpContactCopy ), lpCompareCopy ); // keys are unique
		b3World_VisitContactState( dst->world, false, lpPutContact, &c );
	}
	lpArray_Free( c.copies );
	return c.bytes;
}

typedef struct lpContactSums
{
	const uint8_t* only;
	uint8_t onlyBits;
	uint64_t* sums;		   // added into (lpPhys_HashContacts), or
	lpPhysContactHash* out; // one record per slot (lpPhys_HashContactRange), from slot `base`
	int base;
	int bodyCount;
} lpContactSums;

// One touching contact's state, field by field (manifold points have padding), keyed by its two pieces, for its
// non-static bodies
static void lpHashContactState( void* shapeA, void* shapeB, void* bodyA, void* bodyB, const b3ContactState* s, void* context )
{
	lpContactSums* out = context;
	int a = s->staticA ? -1 : (int)(intptr_t)bodyA - 1, b = s->staticB ? -1 : (int)(intptr_t)bodyB - 1;
	bool wantA = a >= 0 && a < out->bodyCount && ( out->only == NULL || ( out->only[a] & out->onlyBits ) != 0 );
	bool wantB = b >= 0 && b < out->bodyCount && ( out->only == NULL || ( out->only[b] & out->onlyBits ) != 0 );
	if ( wantA == false && wantB == false )
	{
		return;
	}
	int32_t head[4] = { (int32_t)(intptr_t)shapeA, (int32_t)(intptr_t)shapeB, s->manifoldCount, (int32_t)s->flags };
	uint64_t h = lpHashWords( LP_HASH_INIT, head, sizeof( head ) );
	// Floats by value, -0 as +0 (lpHashFloatBits): the SIMD solver's twist clamp left -0 on ARM64 where x64 left +0
	float cache[15] = { s->cachedRotationA.v.x, s->cachedRotationA.v.y, s->cachedRotationA.v.z, s->cachedRotationA.s,
						s->cachedRotationB.v.x, s->cachedRotationB.v.y, s->cachedRotationB.v.z, s->cachedRotationB.s,
						s->cachedRelativePose.p.x, s->cachedRelativePose.p.y, s->cachedRelativePose.p.z, s->cachedRelativePose.q.v.x,
						s->cachedRelativePose.q.v.y, s->cachedRelativePose.q.v.z, s->cachedRelativePose.q.s };
	h = lpHashFloats( h, cache, sizeof( cache ) );
	for ( int m = 0; m < s->manifoldCount; ++m )
	{
		const b3Manifold* manifold = s->manifolds + m;
		// What carries into the next step: the impulses, and the feature ids that match them up again (the geometry is
		// found anew each step)
		uint32_t packed[8 + 4 * B3_MAX_MANIFOLD_POINTS];
		float impulses[7] = { manifold->twistImpulse,		 manifold->frictionImpulse.x, manifold->frictionImpulse.y,
							  manifold->frictionImpulse.z, manifold->rollingImpulse.x,	manifold->rollingImpulse.y,
							  manifold->rollingImpulse.z };
		for ( int i = 0; i < 7; ++i )
		{
			packed[i] = lpHashFloatBits( impulses[i] );
		}
		packed[7] = (uint32_t)manifold->pointCount;
		int words = 8;
		for ( int k = 0; k < manifold->pointCount; ++k )
		{
			const b3ManifoldPoint* mp = manifold->points + k;
			packed[words] = lpHashFloatBits( mp->normalImpulse );
			packed[words + 1] = lpHashFloatBits( mp->totalNormalImpulse );
			packed[words + 2] = mp->featureId;
			packed[words + 3] = mp->persisted ? 1u : 0u;
			words += 4;
		}
		h = lpHashWords( h, packed, sizeof( uint32_t ) * (size_t)words );
	}
	h = lpMix64( h );
	if ( out->out != NULL )
	{
		lpPhysContactHash* r = out->out + ( s->slot - out->base );
		r->a = wantA ? a : -1;
		r->b = wantB ? b : -1;
		r->hash = h;
		return;
	}
	if ( wantA )
	{
		out->sums[a] += h;
	}
	if ( wantB )
	{
		out->sums[b] += h;
	}
}

void lpPhys_HashContacts( lpPhys* p, uint64_t* sums, int bodyCount )
{
	lpContactSums out = { NULL, 0, sums, NULL, 0, bodyCount };
	b3World_VisitContactState( p->world, false, lpHashContactState, &out );
}

int lpPhys_GetContactSlotCount( const lpPhys* p )
{
	return b3World_GetContactSlotCount( p->world );
}

void lpPhys_HashContactRange( const lpPhys* p, int begin, int end, const uint8_t* only, uint8_t onlyBits, int bodyCount,
							  lpPhysContactHash* records )
{
	for ( int i = begin; i < end; ++i )
	{
		records[i - begin] = (lpPhysContactHash){ -1, -1, 0 };
	}
	lpContactSums out = { only, onlyBits, NULL, records, begin, bodyCount };
	b3World_VisitContactStateRange( p->world, false, begin, end, lpHashContactState, &out );
}

bool lpPhys_IsAwake( const lpPhys* p, lpPhysBody body )
{
	return b3Body_IsAwake( lpB3Body( body ) );
}

bool lpPhys_IsStill( const lpPhys* p, lpPhysBody body )
{
	b3BodyId id = lpB3Body( body );
	float speed = b3Length( b3Body_GetLinearVelocity( id ) ) +
				  b3Length( b3Body_GetAngularVelocity( id ) ) * b3Length( b3Body_GetMaxExtent( id ) );
	return speed <= b3Body_GetSleepThreshold( id );
}

float lpPhys_GetSleepThreshold( const lpPhys* p, lpPhysBody body )
{
	return b3Body_GetSleepThreshold( lpB3Body( body ) );
}

void lpPhys_SetAwake( lpPhys* p, lpPhysBody body, bool awake )
{
	b3Body_SetAwake( lpB3Body( body ), awake );
	lpTouch( p, lpB3Body( body ) );
}

void lpPhys_SetSleepThreshold( lpPhys* p, lpPhysBody body, float speed )
{
	b3Body_SetSleepThreshold( lpB3Body( body ), speed );
	lpTouch( p, lpB3Body( body ) );
}

void lpPhys_SetGravityScale( lpPhys* p, lpPhysBody body, float scale )
{
	b3Body_SetGravityScale( lpB3Body( body ), scale );
	lpTouch( p, lpB3Body( body ) );
}

lpAABB lpPhys_GetBounds( const lpPhys* p, lpPhysBody body )
{
	return lpAABBOf( b3Body_ComputeAABB( lpB3Body( body ) ) );
}

lpVec3 lpPhys_GetMaxExtent( const lpPhys* p, lpPhysBody body )
{
	return lpVec( b3Body_GetMaxExtent( lpB3Body( body ) ) );
}

// ---- hulls and shapes ----

_Static_assert( LP_PHYS_MAX_POINTS == B3_MAX_HULL_VERTICES, "the hull vertex limit is Box3D's" );
_Static_assert( LP_PHYS_MAX_HULL_FACES == B3_MAX_HULL_FACES, "the hull face limit is Box3D's" );
_Static_assert( LP_PHYS_MAX_HULL_EDGES == B3_MAX_HULL_EDGES, "the hull edge limit is Box3D's" );

lpPhysHull* lpPhys_CreateHullFromFaces( const lpVec3* points, int pointCount, const lpPlane* planes,
										const uint8_t* faceSizes, int faceCount, const uint8_t* indices )
{
	if ( pointCount > LP_PHYS_MAX_POINTS || faceCount > LP_PHYS_MAX_HULL_FACES )
	{
		return NULL;
	}
	b3Vec3 b3Points[LP_PHYS_MAX_POINTS];
	b3Plane b3Planes[LP_PHYS_MAX_HULL_FACES];
	for ( int i = 0; i < pointCount; ++i )
	{
		b3Points[i] = lpB3Vec( points[i] );
	}
	for ( int i = 0; i < faceCount; ++i )
	{
		b3Planes[i] = ( b3Plane ){ lpB3Vec( planes[i].normal ), planes[i].offset };
	}
	return (lpPhysHull*)b3CreateHullFromFaces( b3Points, pointCount, b3Planes, faceSizes, faceCount, indices );
}

void lpPhys_DestroyHull( lpPhysHull* hull )
{
	b3DestroyHull( (b3HullData*)hull );
}

bool lpPhys_IsValidHull( const lpPhysHull* hull )
{
	return b3ValidateHull( (const b3HullData*)hull );
}

float lpPhys_GetHullVolume( const lpPhysHull* hull, lpVec3* centroid )
{
	const b3HullData* h = (const b3HullData*)hull;
	if ( centroid != NULL )
	{
		*centroid = lpVec( h->center );
	}
	return h->volume;
}

int lpPhys_GetHullVertexCount( const lpPhysHull* hull )
{
	return ( (const b3HullData*)hull )->vertexCount;
}

int lpPhys_GetHullFaceCount( const lpPhysHull* hull )
{
	return ( (const b3HullData*)hull )->faceCount;
}

lpVec3 lpPhys_GetHullPoint( const lpPhysHull* hull, int vertex )
{
	return lpVec( b3GetHullPoints( (const b3HullData*)hull )[vertex] );
}

lpPlane lpPhys_GetHullPlane( const lpPhysHull* hull, int face )
{
	b3Plane plane = b3GetHullPlanes( (const b3HullData*)hull )[face];
	lpPlane out = { lpVec( plane.normal ), plane.offset };
	return out;
}

int lpPhys_GetHullFace( const lpPhysHull* hull, int face, uint8_t* indices, int capacity )
{
	const b3HullData* h = (const b3HullData*)hull;
	const b3HullFace* faces = b3GetHullFaces( h );
	const b3HullHalfEdge* edges = b3GetHullEdges( h );
	int first = faces[face].edge;
	int edge = first;
	int count = 0;
	do
	{
		if ( count >= capacity )
		{
			return -1;
		}
		indices[count++] = edges[edge].origin;
		edge = edges[edge].next;
	}
	while ( edge != first );
	return count;
}

float lpPhys_HullDistance( const lpVec3* a, int countA, const lpVec3* b, int countB )
{
	LP_ASSERT( countA <= LP_PHYS_MAX_POINTS && countB <= LP_PHYS_MAX_POINTS );
	b3Vec3 pointsA[LP_PHYS_MAX_POINTS];
	b3Vec3 pointsB[LP_PHYS_MAX_POINTS];
	for ( int i = 0; i < countA; ++i )
	{
		pointsA[i] = lpB3Vec( a[i] );
	}
	for ( int i = 0; i < countB; ++i )
	{
		pointsB[i] = lpB3Vec( b[i] );
	}
	b3DistanceInput input = { 0 };
	input.proxyA = ( b3ShapeProxy ){ pointsA, countA, 0.0f };
	input.proxyB = ( b3ShapeProxy ){ pointsB, countB, 0.0f };
	input.transform = b3Transform_identity;
	input.useRadii = false;
	b3SimplexCache cache = { 0 };
	return b3ShapeDistance( &input, &cache, NULL, 0 ).distance;
}

float lpPhys_HullSeparation( const lpVec3* a, int countA, const lpVec3* b, int countB )
{
	LP_ASSERT( countA <= LP_PHYS_MAX_POINTS && countB <= LP_PHYS_MAX_POINTS );
	b3Vec3 points[2][LP_PHYS_MAX_POINTS];
	for ( int i = 0; i < countA + countB; ++i )
	{
		points[i >= countA][i < countA ? i : i - countA] = lpB3Vec( i < countA ? a[i] : b[i - countA] );
	}
	b3HullData* hull[2] = { b3CreateHull( points[0], countA, LP_PHYS_MAX_POINTS ),
							b3CreateHull( points[1], countB, LP_PHYS_MAX_POINTS ) };
	bool same = hull[0] && hull[1] && hull[0]->vertexCount == countA && hull[1]->vertexCount == countB;
	b3LocalManifoldPoint buffer[B3_MAX_MANIFOLD_POINTS];
	b3LocalManifold manifold = { .points = buffer };
	b3SATCache cache = { 0 };
	if ( same )
	{
		b3CollideHulls( &manifold, B3_MAX_MANIFOLD_POINTS, hull[0], hull[1], b3Transform_identity, &cache );
	}
	float separation = same ? FLT_MAX : NAN;
	for ( int i = 0; i < manifold.pointCount; ++i )
	{
		separation = fminf( separation, buffer[i].separation );
	}
	for ( int k = 0; k < 2; ++k )
	{
		if ( hull[k] != NULL )
		{
			b3DestroyHull( hull[k] );
		}
	}
	return separation;
}

static b3ShapeDef lpB3ShapeDef( const lpPhysShapeDef* def )
{
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.density = def->density;
	sd.baseMaterial.friction = def->friction;
	sd.baseMaterial.restitution = def->restitution;
	sd.baseMaterial.rollingResistance = def->rollingResistance;
	sd.baseMaterial.userMaterialId = (uint64_t)def->material;
	sd.updateBodyMass = false;
	sd.userData = lpUserData( def->piece );
	sd.filter.categoryBits = def->filter.category;
	sd.filter.maskBits = def->filter.mask;
	sd.enableHitEvents = def->hitEvents;
	sd.enableCustomFiltering = def->customFilter;
	return sd;
}

void lpPhys_SetRollingResistance( lpPhys* p, lpPhysShape shape, float rollingResistance )
{
	b3SurfaceMaterial m = b3Shape_GetSurfaceMaterial( lpB3Shape( shape ) );
	if ( m.rollingResistance != rollingResistance )
	{
		m.rollingResistance = rollingResistance;
		b3Shape_SetSurfaceMaterial( lpB3Shape( shape ), m );
	}
}

lpPhysShape lpPhys_CreateSphereShape( lpPhys* p, lpPhysBody body, const lpPhysShapeDef* def, lpVec3 center, float radius )
{
	b3ShapeDef sd = lpB3ShapeDef( def );
	b3Sphere sphere = { lpB3Vec( center ), radius };
	lpTouch( p, lpB3Body( body ) );
	return lpPhysShapeOf( b3CreateSphereShape( lpB3Body( body ), &sd, &sphere ) );
}

lpPhysShape lpPhys_CreateHullShape( lpPhys* p, lpPhysBody body, const lpPhysShapeDef* def, const lpPhysHull* hull )
{
	b3ShapeDef sd = lpB3ShapeDef( def );
	lpTouch( p, lpB3Body( body ) );
	return lpPhysShapeOf( b3CreateHullShape( lpB3Body( body ), &sd, (const b3HullData*)hull ) );
}

void lpPhys_DestroyShape( lpPhys* p, lpPhysShape shape )
{
	lpTouch( p, b3Shape_GetBody( lpB3Shape( shape ) ) );
	b3DestroyShape( lpB3Shape( shape ), false );
}

bool lpPhys_IsValidShape( const lpPhys* p, lpPhysShape shape )
{
	return b3Shape_IsValid( lpB3Shape( shape ) );
}

lpPhysBody lpPhys_GetShapeBody( const lpPhys* p, lpPhysShape shape )
{
	return lpPhysBodyOf( b3Shape_GetBody( lpB3Shape( shape ) ) );
}

// ---- joints ----

lpPhysJoint lpPhys_CreateJoint( lpPhys* p, const lpPhysJointDef* def )
{
	b3JointDef base = b3DefaultWeldJointDef().base; // the common part is the same for every type
	base.bodyIdA = lpB3Body( def->bodyA );
	base.bodyIdB = lpB3Body( def->bodyB );
	lpTouch( p, base.bodyIdA );
	lpTouch( p, base.bodyIdB );
	base.localFrameA = lpB3Transform( def->frameA );
	base.localFrameB = lpB3Transform( def->frameB );
	base.collideConnected = def->collideConnected;

	b3JointId id;
	switch ( def->type )
	{
		case lp_physWeld:
		{
			b3WeldJointDef jd = b3DefaultWeldJointDef();
			jd.base = base;
			jd.linearHertz = def->hertz;
			jd.angularHertz = def->hertz;
			jd.linearDampingRatio = def->dampingRatio;
			jd.angularDampingRatio = def->dampingRatio;
			id = b3CreateWeldJoint( p->world, &jd );
			break;
		}
		case lp_physHinge:
		{
			b3RevoluteJointDef jd = b3DefaultRevoluteJointDef();
			jd.base = base;
			jd.enableLimit = def->lowerAngle < def->upperAngle;
			jd.lowerAngle = def->lowerAngle;
			jd.upperAngle = def->upperAngle;
			jd.enableMotor = def->enableMotor;
			id = b3CreateRevoluteJoint( p->world, &jd );
			break;
		}
		case lp_physBall:
		{
			b3SphericalJointDef jd = b3DefaultSphericalJointDef();
			jd.base = base;
			jd.enableConeLimit = def->coneAngle > 0.0f;
			jd.coneAngle = def->coneAngle;
			jd.enableMotor = def->enableMotor;
			id = b3CreateSphericalJoint( p->world, &jd );
			break;
		}
		default:
		{
			// No spring force, only the upper length limit, so it goes slack when pushed together
			b3DistanceJointDef jd = b3DefaultDistanceJointDef();
			jd.base = base;
			jd.length = def->length;
			jd.enableSpring = true;
			jd.hertz = 0.0f;
			jd.enableLimit = true;
			jd.minLength = 0.0f;
			jd.maxLength = def->length;
			id = b3CreateDistanceJoint( p->world, &jd );
			break;
		}
	}
	return lpPhysJointOf( id );
}

void lpPhys_DestroyJoint( lpPhys* p, lpPhysJoint joint, bool wakeBodies )
{
	lpTouch( p, b3Joint_GetBodyA( lpB3Joint( joint ) ) );
	lpTouch( p, b3Joint_GetBodyB( lpB3Joint( joint ) ) );
	b3DestroyJoint( lpB3Joint( joint ), wakeBodies );
}

bool lpPhys_IsValidJoint( const lpPhys* p, lpPhysJoint joint )
{
	return b3Joint_IsValid( lpB3Joint( joint ) );
}

void lpPhys_GetJointBodies( const lpPhys* p, lpPhysJoint joint, lpPhysBody* a, lpPhysBody* b )
{
	*a = lpPhysBodyOf( b3Joint_GetBodyA( lpB3Joint( joint ) ) );
	*b = lpPhysBodyOf( b3Joint_GetBodyB( lpB3Joint( joint ) ) );
}

void lpPhys_WakeJoint( lpPhys* p, lpPhysJoint joint )
{
	b3Joint_WakeBodies( lpB3Joint( joint ) );
	lpTouch( p, b3Joint_GetBodyA( lpB3Joint( joint ) ) );
	lpTouch( p, b3Joint_GetBodyB( lpB3Joint( joint ) ) );
}

void lpPhys_GetJointLoad( const lpPhys* p, lpPhysJoint joint, lpVec3* force, lpVec3* torque )
{
	*force = lpVec( b3Joint_GetConstraintForce( lpB3Joint( joint ) ) );
	*torque = lpVec( b3Joint_GetConstraintTorque( lpB3Joint( joint ) ) );
}

int lpPhys_GetJointImpulses( const lpPhys* p, lpPhysJoint joint, float* impulses, int capacity )
{
	(void)p;
	return b3Joint_GetImpulses( lpB3Joint( joint ), impulses, capacity );
}

float lpPhys_GetHingeAngle( const lpPhys* p, lpPhysJoint joint )
{
	return b3RevoluteJoint_GetAngle( lpB3Joint( joint ) );
}

void lpPhys_SetHingeMotor( lpPhys* p, lpPhysJoint joint, float speed )
{
	b3RevoluteJoint_SetMotorSpeed( lpB3Joint( joint ), speed );
}

void lpPhys_SetBallMotor( lpPhys* p, lpPhysJoint joint, lpVec3 omega )
{
	b3SphericalJoint_SetMotorVelocity( lpB3Joint( joint ), lpB3Vec( omega ) );
}

void lpPhys_SetMotorMaxTorque( lpPhys* p, lpPhysJoint joint, float torque )
{
	b3JointId id = lpB3Joint( joint );
	if ( b3Joint_GetType( id ) == b3_revoluteJoint )
	{
		b3RevoluteJoint_SetMaxMotorTorque( id, torque );
	}
	else
	{
		b3SphericalJoint_SetMaxMotorTorque( id, torque );
	}
}

float lpPhys_GetHingeMotorTorque( const lpPhys* p, lpPhysJoint joint )
{
	return b3RevoluteJoint_GetMotorTorque( lpB3Joint( joint ) );
}

lpVec3 lpPhys_GetBallMotorTorque( const lpPhys* p, lpPhysJoint joint )
{
	return lpVec( b3SphericalJoint_GetMotorTorque( lpB3Joint( joint ) ) );
}

void lpPhys_SetRopeLength( lpPhys* p, lpPhysJoint joint, float length )
{
	b3DistanceJoint_SetLengthRange( lpB3Joint( joint ), 0.0f, length );
}

// ---- reports ----

static int lpComparePhysOrder( const void* a, const void* b )
{
	const lpPhysOrder* x = a;
	const lpPhysOrder* y = b;
	if ( x->key != y->key )
	{
		return ( x->key > y->key ) - ( x->key < y->key );
	}
	return ( x->index > y->index ) - ( x->index < y->index );
}

int lpPhys_GetBodyContacts( lpPhys* p, lpPhysBody body, const lpPhysContact** contacts )
{
	b3BodyId id = lpB3Body( body );
	p->contacts.count = 0;
	*contacts = p->contacts.data;
	int capacity = b3Body_GetContactCapacity( id );
	if ( capacity == 0 )
	{
		return 0;
	}
	lpArray_Reserve( p->contactData, capacity );
	int count = b3Body_GetContactData( id, p->contactData.data, capacity );

	// Ordered by (own piece, other piece): one contact per pair of shapes, every shape a piece
	p->order.count = 0;
	for ( int k = 0; k < count; ++k )
	{
		const b3ContactData* c = p->contactData.data + k;
		bool mineA = B3_ID_EQUALS( b3Shape_GetBody( c->shapeIdA ), id );
		int piece = lpShapeIndex( mineA ? c->shapeIdA : c->shapeIdB );
		int otherPiece = lpShapeIndex( mineA ? c->shapeIdB : c->shapeIdA );
		if ( piece < 0 )
		{
			continue;
		}
		lpPhysOrder order = { ( (uint64_t)( piece + 1 ) << 32 ) | (uint64_t)( otherPiece + 1 ), k };
		lpArray_Push( p->order, order );
	}
	if ( p->order.count > 1 )
	{
		qsort( p->order.data, (size_t)p->order.count, sizeof( lpPhysOrder ), lpComparePhysOrder );
	}

	for ( int o = 0; o < p->order.count; ++o )
	{
		const b3ContactData* c = p->contactData.data + p->order.data[o].index;
		bool mineA = B3_ID_EQUALS( b3Shape_GetBody( c->shapeIdA ), id );
		int piece = (int)( p->order.data[o].key >> 32 ) - 1;
		int otherPiece = (int)( p->order.data[o].key & 0xFFFFFFFFu ) - 1;
		lpPos centerA = lpVec( b3Body_GetWorldCenter( b3Shape_GetBody( c->shapeIdA ) ) );
		for ( int mi = 0; mi < c->manifoldCount; ++mi )
		{
			const b3Manifold* manifold = c->manifolds + mi;
			lpVec3 push = mineA ? lpNeg( lpVec( manifold->normal ) ) : lpVec( manifold->normal ); // Box3D's runs A to B
			for ( int pi = 0; pi < manifold->pointCount; ++pi )
			{
				const b3ManifoldPoint* mp = manifold->points + pi;
				lpPos point = lpOffsetPos( centerA, lpVec( mp->anchorA ) );
				lpPhysContact contact = { piece, otherPiece, push, point, mp->separation, mp->totalNormalImpulse };
				lpArray_Push( p->contacts, contact );
			}
		}
	}
	*contacts = p->contacts.data;
	return p->contacts.count;
}

bool lpPhys_IsTouching( lpPhys* p, lpPhysBody body )
{
	// Box3D lists touching contacts only: the first, if it is one of a piece's with points, answers; else the full search
	b3BodyId id = lpB3Body( body );
	b3ContactData first;
	if ( b3Body_GetContactCapacity( id ) == 0 || b3Body_GetContactData( id, &first, 1 ) == 0 )
	{
		return false;
	}
	bool mineA = B3_ID_EQUALS( b3Shape_GetBody( first.shapeIdA ), id );
	int points = 0;
	for ( int mi = 0; mi < first.manifoldCount; ++mi )
	{
		points += first.manifolds[mi].pointCount;
	}
	if ( lpShapeIndex( mineA ? first.shapeIdA : first.shapeIdB ) >= 0 && points > 0 )
	{
		return true;
	}
	const lpPhysContact* contacts;
	return lpPhys_GetBodyContacts( p, body, &contacts ) > 0;
}

static int lpCompareHits( const void* a, const void* b )
{
	const lpHitRecord* rx = a;
	const lpHitRecord* ry = b;
	const lpPhysHit* x = &rx->hit;
	const lpPhysHit* y = &ry->hit;
	if ( x->pair != y->pair )
	{
		return ( x->pair > y->pair ) - ( x->pair < y->pair );
	}
	if ( x->speed != y->speed )
	{
		return x->speed > y->speed ? -1 : 1; // the fastest first
	}
	if ( x->point.x != y->point.x )
	{
		return x->point.x < y->point.x ? -1 : 1;
	}
	if ( x->point.y != y->point.y )
	{
		return x->point.y < y->point.y ? -1 : 1;
	}
	if ( x->point.z != y->point.z )
	{
		return x->point.z < y->point.z ? -1 : 1;
	}
	return ( rx->event > ry->event ) - ( rx->event < ry->event ); // identical hits: either order acts the same
}

int lpPhys_GetHits( lpPhys* p, const lpPhysHit** hits )
{
	p->events = b3World_GetContactEvents( p->world );
	p->hitRecords.count = 0;
	for ( int i = 0; i < p->events.hitCount; ++i )
	{
		const b3ContactHitEvent* e = p->events.hitEvents + i;
		int a = lpShapeIndex( e->shapeIdA );
		int b = lpShapeIndex( e->shapeIdB );
		uint64_t lo = (uint64_t)( a + 1 );
		uint64_t hi = (uint64_t)( b + 1 );
		uint64_t pair = lo < hi ? ( lo << 32 ) | hi : ( hi << 32 ) | lo;
		lpHitRecord record = { { pair, a, b, e->approachSpeed, lpVec( e->point ) }, i };
		lpArray_Push( p->hitRecords, record );
	}
	int count = p->hitRecords.count;
	if ( count > 1 )
	{
		qsort( p->hitRecords.data, (size_t)count, sizeof( lpHitRecord ), lpCompareHits );
	}
	lpArray_Reserve( p->hits, count );
	lpArray_Reserve( p->hitEvents, count );
	for ( int i = 0; i < count; ++i )
	{
		p->hits.data[i] = p->hitRecords.data[i].hit;
		p->hitEvents.data[i] = p->hitRecords.data[i].event;
	}
	p->hits.count = count;
	p->hitEvents.count = count;
	*hits = p->hits.data;
	return count;
}

bool lpPhys_GetContactCentroid( const lpPhys* p, int hit, lpPos* point )
{
	if ( hit < 0 || hit >= p->hitEvents.count || p->hitEvents.data[hit] >= p->events.hitCount )
	{
		return false;
	}
	b3ContactId id = p->events.hitEvents[p->hitEvents.data[hit]].contactId;
	if ( b3Contact_IsValid( id ) == false )
	{
		return false;
	}
	b3ContactData c = b3Contact_GetData( id );
	lpPos centerA = lpVec( b3Body_GetWorldCenter( b3Shape_GetBody( c.shapeIdA ) ) );
	lpVec3 sum = lpVec3_zero;
	int count = 0;
	for ( int mi = 0; mi < c.manifoldCount; ++mi )
	{
		for ( int pi = 0; pi < c.manifolds[mi].pointCount; ++pi )
		{
			sum = lpAdd( sum, lpVec( c.manifolds[mi].points[pi].anchorA ) );
			count += 1;
		}
	}
	if ( count == 0 )
	{
		return false;
	}
	*point = lpOffsetPos( centerA, lpMulSV( 1.0f / (float)count, sum ) );
	return true;
}

int lpPhys_GetMoves( lpPhys* p, const lpPhysMove** moves )
{
	b3BodyEvents events = b3World_GetBodyEvents( p->world );
	lpArray_Reserve( p->keys, events.moveCount );
	lpArray_Reserve( p->keyScratch, events.moveCount );
	int count = 0;
	for ( int i = 0; i < events.moveCount; ++i )
	{
		intptr_t data = (intptr_t)events.moveEvents[i].userData;
		if ( data > 0 )
		{
			p->keys.data[count++] = ( (uint64_t)data << 32 ) | (uint64_t)i; // body index + 1, then report order
		}
	}
	lpRadixSort64( p->keys.data, p->keyScratch.data, count, 32 ); // one move per body, so the high halves differ
	for ( int k = 1; k < count; ++k )
	{
		LP_ASSERT( ( p->keys.data[k] >> 32 ) != ( p->keys.data[k - 1] >> 32 ) );
	}
	lpArray_Reserve( p->moves, count );
	for ( int k = 0; k < count; ++k )
	{
		const b3BodyMoveEvent* e = events.moveEvents + ( p->keys.data[k] & 0xFFFFFFFFu );
		lpPhysMove move = { (int)( p->keys.data[k] >> 32 ) - 1, lpTransformOf( e->transform ), e->fellAsleep };
		p->moves.data[k] = move;
	}
	p->moves.count = count;
	*moves = p->moves.data;
	return count;
}

// ---- queries ----

static b3QueryFilter lpQueryFilter( lpPhysFilter filter )
{
	b3QueryFilter qf = b3DefaultQueryFilter();
	qf.categoryBits = filter.category;
	qf.maskBits = filter.mask;
	return qf;
}

static int lpCompareIndex( const void* a, const void* b )
{
	int x = *(const int*)a;
	int y = *(const int*)b;
	return ( x > y ) - ( x < y );
}

static bool lpCollectPieceFcn( b3ShapeId shapeId, void* context )
{
	lpPhys* p = context;
	int piece = lpShapeIndex( shapeId );
	if ( piece >= 0 )
	{
		lpArray_Push( p->pieces, piece );
	}
	return true;
}

int lpPhys_OverlapBox( lpPhys* p, lpAABB box, lpPhysFilter filter, const int** pieces )
{
	p->pieces.count = 0;
	b3World_OverlapAABB( p->world, lpB3AABB( box ), lpQueryFilter( filter ), lpCollectPieceFcn, p );
	if ( p->pieces.count > 1 )
	{
		qsort( p->pieces.data, (size_t)p->pieces.count, sizeof( int ), lpCompareIndex );
		for ( int i = 1; i < p->pieces.count; ++i )
		{
			LP_ASSERT( p->pieces.data[i] != p->pieces.data[i - 1] ); // one shape per piece
		}
	}
	*pieces = p->pieces.data;
	return p->pieces.count;
}

typedef struct lpCastState
{
	const lpPhysCastSkip* skip;
	lpPhysCastHit hit;
} lpCastState;

// Whether the skip list passes through this shape
static bool lpCastSkips( const lpPhysCastSkip* skip, b3ShapeId shapeId, int piece, float fraction )
{
	if ( ( piece < 0 && skip->noPieces == false ) || ( fraction == 0.0f && skip->startInside == false ) )
	{
		return true;
	}
	if ( skip->bodyCount == 0 && skip->only < 0 && skip->staticOnly == false )
	{
		return false;
	}
	b3BodyId bodyId = b3Shape_GetBody( shapeId );
	int body = (int)( (intptr_t)b3Body_GetUserData( bodyId ) - 1 );
	bool moving = b3Body_GetType( bodyId ) != b3_staticBody;
	if ( ( skip->only >= 0 && body != skip->only ) || ( skip->staticOnly && moving ) )
	{
		return true;
	}
	for ( int k = 0; k < skip->bodyCount; ++k )
	{
		if ( skip->bodies[k] == body )
		{
			return true;
		}
	}
	return false;
}

static float lpCastFcn( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t userMaterialId,
						int triangleIndex, int childIndex, void* context )
{
	(void)triangleIndex;
	(void)childIndex;
	lpCastState* s = context;
	int piece = lpShapeIndex( shapeId );
	if ( lpCastSkips( s->skip, shapeId, piece, fraction ) )
	{
		return -1.0f;
	}
	lpPhysCastHit* h = &s->hit;
	if ( fraction < h->fraction || ( h->hit && fraction == h->fraction && piece < h->piece ) )
	{
		h->fraction = fraction;
		h->point = lpVec( point );
		h->normal = lpVec( normal );
		h->piece = piece;
		h->material = (int)userMaterialId;
		h->hit = true;
	}
	return lpNextUp( h->fraction ); // equal fractions still come in, so the tie rule sees them
}

lpPhysCastHit lpPhys_CastRay( const lpPhys* p, lpPos origin, lpVec3 translation, lpPhysFilter filter,
							  const lpPhysCastSkip* skip )
{
	lpCastState s = { skip, { false, FLT_MAX, { 0 }, { 0 }, -1, -1 } };
	b3World_CastRay( p->world, lpB3Vec( origin ), lpB3Vec( translation ), lpQueryFilter( filter ), lpCastFcn, &s );
	return s.hit;
}

lpPhysCastHit lpPhys_CastShape( const lpPhys* p, lpPos origin, const lpVec3* points, int count, float radius,
								lpVec3 translation, lpPhysFilter filter, const lpPhysCastSkip* skip )
{
	LP_ASSERT( count <= LP_PHYS_MAX_POINTS );
	b3Vec3 copy[LP_PHYS_MAX_POINTS];
	for ( int i = 0; i < count; ++i )
	{
		copy[i] = lpB3Vec( points[i] );
	}
	lpCastState s = { skip, { false, FLT_MAX, { 0 }, { 0 }, -1, -1 } };
	b3ShapeProxy proxy = { copy, count, radius };
	b3QueryFilter qf = lpQueryFilter( filter );
	b3World_CastShape( p->world, lpB3Vec( origin ), &proxy, lpB3Vec( translation ), qf, lpCastFcn, &s );
	return s.hit;
}
