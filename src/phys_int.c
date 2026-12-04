// SPDX-License-Identifier: MIT
// phys.h on the integer core (iworld.h): milestone 12's step 5a1 (docs/research/m12-integer-core.md §13 [h]). Bodies
// and shapes are kept here as the engine makes them, and a body whose shapes changed is built into the core at the next
// step, read or query (lpIw_AddBody, or lpIw_Remake at its index); reads and reports come from the core's integers,
// in our own order. What the core cannot do yet is refused by name (lpPhys_Refuse): never a silent difference.
#include "phys_table.h"

#include "core.h"
#include "iworld_int.h"

#include <math.h>
#include <string.h>

typedef struct lpPiBody
{
	lpPhysBodyDef def; // as made, its settings kept as set (gravity scale, sleep threshold, type)
	float inertiaRadius;
	int iw;		   // the core's body, -1 until built
	int head, shapes;
	bool dirty, live, cold;
	int joints; // live joints on it: a static body with none but joints is built empty (link.c's anchors)
} lpPiBody;

typedef struct lpPiShape
{
	lpPhysShapeDef def;
	const lpPhysHull* hull; // NULL: a sphere
	lpVec3 center;			// a sphere's, in the body's frame
	float radius;
	int body, next;
	bool live, fresh; // fresh: added to a body already built, until built again (lpIwShapeDef.fresh)
} lpPiShape;

typedef struct lpPiJoint
{
	lpPhysJointDef def;
	int iw;			 // the core's
	float speed;	 // a hinge motor's (lpPhys_SetHingeMotor: the servo at gain 0)
	float maxTorque; // either motor's
	lpVec3 omega;	 // a ball motor's
	bool live;
} lpPiJoint;

typedef struct lpPiHullData
{
	double points[3 * LP_PHYS_MAX_POINTS], planes[4 * LP_PHYS_MAX_HULL_FACES];
	uint8_t sizes[LP_PHYS_MAX_HULL_FACES], indices[2 * LP_PHYS_MAX_HULL_EDGES];
} lpPiHullData;

struct lpPiWorld
{
	lpIWorld* w;
	lpPhysDef def;
	LP_ARRAY( lpPiBody ) bodies;
	LP_ARRAY( lpPiShape ) shapes;
	LP_ARRAY( lpPiJoint ) joints;
	LP_ARRAY( int ) dirty, ofIw, ofBody, ofPiece, touched, pieces, skip; // ofX: an X's (core body, body, piece) ours + 1
	LP_ARRAY( uint64_t ) keys, scratch;
	LP_ARRAY( lpPhysMove ) moves;
	LP_ARRAY( lpPhysOrder ) order;
	LP_ARRAY( lpPhysContact ) contacts;
	LP_ARRAY( lpHitRecord ) hitRecords;
	LP_ARRAY( lpPhysHit ) hits;
	LP_ARRAY( lpIwShapeDef ) defs;
	LP_ARRAY( lpPiHullData ) hullData;
	int shapeCount;
};

static lpVec3 lpPiV( const double v[3] )
{
	return (lpVec3){ (float)v[0], (float)v[1], (float)v[2] };
}

static lpVec3 lpPiVelocity( const lpIWorld* w, int iw, bool angular )
{
	double v[3], omega[3];
	lpIw_GetVelocity( w, iw, v, omega );
	return lpPiV( angular ? omega : v );
}

static lpVec3 lpPiPosition( const lpIWorld* w, int iw )
{
	double c[3];
	lpIw_GetPosition( w, iw, c );
	return lpPiV( c );
}

static void lpPiBuild( lpPiWorld* p, int b );

// What changed, built (building is caching: the core's state is what the engine made). One rule: every call that reads
// or writes the core builds first (lpPiGet's, the step, the queries, the hash, hits, moves, counters, a body
// destroyed), so the core sees the calls in their order whether or not anything read between them; the calls that
// only make or read our own records (bodies and shapes made, valid, dynamic, counted) do not. Then our body of a handle
static void lpPiFlush( const lpPiWorld* cp )
{
	lpPiWorld* p = (lpPiWorld*)cp;
	for ( int k = 0; k < p->dirty.count; ++k )
	{
		lpPiBuild( p, p->dirty.data[k] );
	}
	p->dirty.count = 0;
}

static lpPiBody* lpPiGet( const lpPiWorld* p, lpPhysBody body, int* iw )
{
	lpPiFlush( p );
	lpPiBody* r = p->bodies.data + ( body.handle - 1 );
	if ( r->iw < 0 )
	{
		lpPhys_Refuse( "a body read before it has a shape", r->def.body, 0 );
	}
	*iw = r->iw;
	return r;
}

lpIWorld* lpPi_IntegerWorld( const lpPiWorld* p, lpPhysBody body, int* index )
{
	lpPiGet( p, body, index );
	return p->w;
}

static void lpPiTouch( lpPiWorld* p, const lpPiBody* r )
{
	if ( r->def.body >= 0 )
	{
		lpArray_Push( p->touched, r->def.body );
	}
}

static void lpPiDirty( lpPiWorld* p, int b )
{
	if ( p->bodies.data[b].dirty == false )
	{
		p->bodies.data[b].dirty = true;
		lpArray_Push( p->dirty, b );
	}
}

// A read of a built body, one line: its type, full name and value (r: our body, iw: the core's, w: the core)
#define LP_PI_READ( type, name, value )                                                                               \
	type name( const lpPiWorld* p, lpPhysBody body )                                                                  \
	{                                                                                                                 \
		int iw;                                                                                                       \
		const lpPiBody* r = lpPiGet( p, body, &iw );                                                                  \
		const lpIWorld* w = p->w;                                                                                     \
		(void)r, (void)w;                                                                                             \
		return value;                                                                                                 \
	}
// A write to a built body that reports it touched, one line: its full name, its parameters, what it does
#define LP_PI_WRITE( name, params, ... )                                                                              \
	void name params                                                                                                  \
	{                                                                                                                 \
		int iw;                                                                                                       \
		lpPiBody* r = lpPiGet( p, body, &iw );                                                                        \
		lpIWorld* w = p->w;                                                                                           \
		__VA_ARGS__;                                                                                                  \
		lpPiTouch( p, r );                                                                                            \
	}
// The core's body from our shapes: added, or made again at its index (its state kept, lpIw_Remake)
static void lpPiBuild( lpPiWorld* p, int b )
{
	lpPiBody* r = p->bodies.data + b;
	r->dirty = false;
	bool empty = r->shapes == 0 && r->joints > 0 && r->def.dynamic == false && r->iw < 0;
	if ( r->live == false || ( r->shapes == 0 && !empty ) )
	{
		return;
	}
	if ( r->shapes > LP_IW_MAX_SHAPES )
	{
		lpPhys_Refuse( "a body of more than 64 shapes (milestone 12's step 5d)", r->def.body, r->shapes );
	}
	lpIwBodyDef d = lpIw_DefaultBodyDef();
	d.dynamic = r->def.dynamic, d.inertiaRadius = r->inertiaRadius, d.shape = LPK_SHAPE_BOX, d.empty = empty;
	lpArray_Reserve( p->defs, r->shapes );
	lpArray_Reserve( p->hullData, r->shapes );
	lpPiShape* ball = NULL; // a ball (world.c's): one sphere, the body's one shape
	for ( int s = r->head; s >= 0; s = p->shapes.data[s].next )
	{
		ball = p->shapes.data[s].hull == NULL ? p->shapes.data + s : ball;
	}
	if ( ball != NULL && r->shapes > 1 )
	{
		lpPhys_Refuse( "a ball of several pieces (a sphere with other shapes: ruled after milestone 12's step 5d)",
					   r->def.body, r->shapes );
	}
	if ( ball != NULL )
	{
		const lpPhysShapeDef* sd = &ball->def;
		d.shape = LPK_SHAPE_SPHERE, d.radius = ball->radius;
		d.c[0] = ball->center.x, d.c[1] = ball->center.y, d.c[2] = ball->center.z;
		d.density = sd->density, d.friction = sd->friction, d.restitution = sd->restitution, d.key = sd->piece;
		d.rolling = sd->rollingResistance, d.fresh = ball->fresh, ball->fresh = false;
		d.category = sd->filter.category, d.mask = sd->filter.mask, d.classed = sd->customFilter;
	}
	int n = 0;
	for ( int s = ball != NULL ? -1 : r->head; s >= 0; s = p->shapes.data[s].next )
	{
		lpPiShape* sh = p->shapes.data + s;
		lpIwShapeDef* c = p->defs.data + n;
		lpPiHullData* h = p->hullData.data + n++;
		memset( c, 0, sizeof( *c ) );
		c->q[3] = 1, c->density = sh->def.density, c->friction = sh->def.friction;
		c->restitution = sh->def.restitution, c->key = sh->def.piece, c->rolling = sh->def.rollingResistance;
		c->category = sh->def.filter.category, c->mask = sh->def.filter.mask, c->classed = sh->def.customFilter;
		c->fresh = sh->fresh, sh->fresh = false;
		c->pointCount = lpPhys_GetHullVertexCount( sh->hull ), c->faceCount = lpPhys_GetHullFaceCount( sh->hull );
		for ( int v = 0; v < c->pointCount; ++v )
		{
			lpVec3 x = lpPhys_GetHullPoint( sh->hull, v );
			h->points[3 * v] = x.x, h->points[3 * v + 1] = x.y, h->points[3 * v + 2] = x.z;
		}
		for ( int f = 0, at = 0; f < c->faceCount; ++f )
		{
			lpPlane pl = lpPhys_GetHullPlane( sh->hull, f );
			h->planes[4 * f] = pl.normal.x, h->planes[4 * f + 1] = pl.normal.y, h->planes[4 * f + 2] = pl.normal.z;
			h->planes[4 * f + 3] = pl.offset;
			h->sizes[f] = (uint8_t)lpPhys_GetHullFace( sh->hull, f, h->indices + at, (int)sizeof( h->indices ) - at );
			at += h->sizes[f];
		}
		c->points = h->points, c->planes = h->planes, c->faceSizes = h->sizes, c->indices = h->indices;
	}
	lpQuat rq = r->def.transform.q;
	double q[4] = { rq.v.x, rq.v.y, rq.v.z, rq.s };
	d.shapes = p->defs.data, d.shapeCount = ball != NULL ? 0 : r->shapes;
	lpWorldTransform t = r->def.transform;
	d.p[0] = t.p.x, d.p[1] = t.p.y, d.p[2] = t.p.z;
	memcpy( d.q, q, sizeof( q ) );
	d.v[0] = r->def.linearVelocity.x, d.v[1] = r->def.linearVelocity.y, d.v[2] = r->def.linearVelocity.z;
	d.w[0] = r->def.angularVelocity.x, d.w[1] = r->def.angularVelocity.y, d.w[2] = r->def.angularVelocity.z;
	int iw = r->iw < 0 ? lpIw_AddBody( p->w, &d ) : lpIw_Remake( p->w, r->iw, &d, r->cold );
	if ( iw < 0 )
	{
		lpPhys_Refuse( "a body the core cannot make (a hull it cannot take)", r->def.body, r->shapes );
	}
	if ( r->iw < 0 )
	{
		lpIw_SetGravityScale( p->w, iw, r->def.gravityScale );
		p->w->sleepSpeed[iw] = r->def.sleepThreshold > 0 ? Q32( r->def.sleepThreshold, LPK_S_V ) : p->w->sleepSpeed[iw];
		lpArray_GrowZeroed( p->ofIw, iw + 1 );
		p->ofIw.data[iw] = b + 1;
	}
	r->iw = iw, r->cold = false;
}

// ---- the world ----

lpPiWorld* lpPi_Create( const lpPhysDef* def )
{
	if ( def->gravity.x != 0.0f || def->gravity.z != 0.0f )
	{
		lpPhys_Refuse( "gravity off -y (the core's is along y)", -1, 0 );
	}
	lpPiWorld* p = lpAlloc( sizeof( lpPiWorld ) );
	memset( p, 0, sizeof( lpPiWorld ) );
	p->def = *def;
	lpIwDef d = lpIw_DefaultDef();
	d.gravity = -def->gravity.y;
	for ( int k = 0; k < LP_PHYS_CLASSES && def->pairClass != NULL; ++k )
	{
		d.meets[k] = def->pairSolve[k];
	}
	p->w = lpIw_Create( &d );
	return p;
}

void lpPi_Destroy( lpPiWorld* p )
{
	lpIw_Destroy( p->w );
	void* arrays[] = { p->bodies.data, p->shapes.data,	  p->joints.data,	  p->dirty.data,	p->ofIw.data,		p->ofBody.data,
					   p->ofPiece.data, p->touched.data,  p->pieces.data,	p->skip.data,		p->keys.data,
					   p->scratch.data, p->moves.data,	  p->order.data,	p->contacts.data, p->hitRecords.data,
					   p->hits.data,	p->defs.data,	  p->hullData.data };
	for ( int k = 0; k < (int)( sizeof( arrays ) / sizeof( arrays[0] ) ); ++k )
	{
		lpFree( arrays[k] );
	}
	lpFree( p );
}

void lpPi_Step( lpPiWorld* p, float timeStep, int subStepCount )
{
	if ( timeStep * 60.0f != 1.0f || subStepCount != 4 )
	{
		lpPhys_Refuse( "a step other than 1/60 s in 4 substeps (the core's def)", -1, subStepCount );
	}
	lpPiFlush( p );
	for ( int b = 0; b < p->bodies.count && p->def.pairClass != NULL; ++b ) // the classes at the step's start
	{
		const lpPiBody* r = p->bodies.data + b;
		if ( r->live && r->iw >= 0 && r->def.body >= 0 )
		{
			p->w->pairClass[r->iw] = (uint8_t)p->def.pairClass( r->def.body, p->def.context );
		}
	}
	lpIw_Step( p->w );
}

lpPhysCounters lpPi_GetCounters( const lpPiWorld* p )
{
	lpPiFlush( p );
	lpPhysCounters c = { p->shapeCount, p->w->pairCount, p->w->rowCount };
	return c;
}

// ---- bodies ----

lpPhysBody lpPi_CreateBody( lpPiWorld* p, const lpPhysBodyDef* def )
{
	lpPiBody r = { *def, 0.0f, -1, -1, 0, false, true, false };
	lpArray_Push( p->bodies, r );
	if ( def->body >= 0 )
	{
		lpArray_GrowZeroed( p->ofBody, def->body + 1 );
		p->ofBody.data[def->body] = p->bodies.count;
	}
	return (lpPhysBody){ (uint64_t)p->bodies.count };
}

void lpPi_DestroyBody( lpPiWorld* p, lpPhysBody body )
{
	lpPiFlush( p ); // what calls left to build, built first: the core sees the calls in their order
	lpPiBody* r = p->bodies.data + ( body.handle - 1 );
	for ( int k = 0; k < p->joints.count; ++k ) // b3DestroyBody: its joints destroyed, their bodies woken
	{
		lpPiJoint* j = p->joints.data + k;
		if ( j->live && ( j->def.bodyA.handle == body.handle || j->def.bodyB.handle == body.handle ) )
		{
			lpPi_DestroyJoint( p, (lpPhysJoint){ (uint64_t)k + 1 }, true );
		}
	}
	for ( int s = r->head; s >= 0; s = p->shapes.data[s].next )
	{
		p->shapes.data[s].live = false, p->ofPiece.data[p->shapes.data[s].def.piece] = 0, p->shapeCount -= 1;
	}
	if ( r->iw >= 0 )
	{
		lpIw_RemoveBody( p->w, r->iw );
	}
	if ( r->def.body >= 0 && p->ofBody.data[r->def.body] == (int)body.handle )
	{
		p->ofBody.data[r->def.body] = 0;
	}
	r->live = false, r->head = -1, r->shapes = 0;
}

bool lpPi_IsValidBody( const lpPiWorld* p, lpPhysBody body )
{
	return body.handle > 0 && body.handle <= (uint64_t)p->bodies.count && p->bodies.data[body.handle - 1].live;
}

int lpPi_GetShapeCount( const lpPiWorld* p, lpPhysBody body )
{
	return p->bodies.data[body.handle - 1].shapes;
}

bool lpPi_IsDynamic( const lpPiWorld* p, lpPhysBody body )
{
	return p->bodies.data[body.handle - 1].def.dynamic;
}

// Box3D's b3Body_SetType: the body's contacts dropped (made again cold), turned static its sleeping island woken; its
// partners and the island's bodies reported touched
void lpPi_SetDynamic( lpPiWorld* p, lpPhysBody body, bool dynamic )
{
	int iw;
	lpPiBody* r = lpPiGet( p, body, &iw );
	lpIWorld* w = p->w;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		int a = (int)w->prev[k].bodyA, b = (int)w->prev[k].bodyB;
		if ( a == iw || b == iw )
		{
			lpPiTouch( p, p->bodies.data + p->ofIw.data[a == iw ? b : a] - 1 );
		}
	}
	for ( int i = 0; i < w->count && dynamic == false && !( w->flags[iw] & LP_IW_AWAKE ); ++i )
	{
		if ( i != iw && w->island[i] == w->island[iw] && w->island[i] >= 0 )
		{
			lpIw_Wake( w, i ), lpPiTouch( p, p->bodies.data + p->ofIw.data[i] - 1 );
		}
	}
	r->def.dynamic = dynamic, r->cold = true;
	lpPiDirty( p, (int)body.handle - 1 );
	lpPiTouch( p, r );
}

// ---- reads and writes ----

// The engine's origin from the centre of mass, the body's frame
static void lpPiLocal( const lpPiWorld* p, const lpPiBody* r, int iw, double l[3] )
{
	int s = LPK_S_R - p->w->masses[iw].eR;
	l[0] = ldexp( p->w->center[iw].x, -s ), l[1] = ldexp( p->w->center[iw].y, -s ), l[2] = ldexp( p->w->center[iw].z, -s );
}

static void lpPiLever( const lpPiWorld* p, const lpPiBody* r, int iw, const double q[4], double out[3] ) // world frame
{
	double l[3];
	lpPiLocal( p, r, iw, l );
	Turn3( q, l, out );
}

lpWorldTransform lpPi_GetTransform( const lpPiWorld* p, lpPhysBody body )
{
	int iw;
	const lpPiBody* r = lpPiGet( p, body, &iw );
	double c[3], q[4], l[3];
	lpIw_GetPosition( p->w, iw, c );
	lpIw_GetRotation( p->w, iw, q );
	lpPiLever( p, r, iw, q, l );
	lpWorldTransform t = { { (float)( c[0] - l[0] ), (float)( c[1] - l[1] ), (float)( c[2] - l[2] ) },
						   { { (float)q[0], (float)q[1], (float)q[2] }, (float)q[3] } };
	return t;
}

static lpVec3 lpPiLocalCenter( const lpPiWorld* p, const lpPiBody* r, int iw )
{
	double l[3];
	lpPiLocal( p, r, iw, l );
	return lpPiV( l );
}

LP_PI_READ( lpPos, lpPi_GetWorldCenter, lpPiPosition( w, iw ) )
LP_PI_READ( lpVec3, lpPi_GetLocalCenter, lpPiLocalCenter( p, r, iw ) )
LP_PI_READ( lpVec3, lpPi_GetLinearVelocity, lpPiVelocity( w, iw, false ) )
LP_PI_READ( lpVec3, lpPi_GetAngularVelocity, lpPiVelocity( w, iw, true ) )
LP_PI_READ( float, lpPi_GetMass, (float)lpIw_GetMass( w, iw ) )
LP_PI_READ( bool, lpPi_IsAwake, lpIw_IsAwake( w, iw ) )
LP_PI_READ( float, lpPi_GetSleepThreshold, (float)ldexp( w->sleepSpeed[iw], -LPK_S_V ) )
LP_PI_READ( float, lpPi_GetSleepTime, (float)w->still[iw] / (float)w->def.hz )
LP_PI_READ( lpVec3, lpPi_GetMaxExtent, ( (lpVec3){ (float)ldexp( w->extent[iw], -LPK_S_S ), 0.0f, 0.0f } ) ) // length
LP_PI_READ( bool, lpPi_IsStill, !lpIw_IsAwake( w, iw ) || lpIw_Speed( w, iw ) <= w->sleepSpeed[iw] )

lpVec3 lpPi_GetPointVelocity( const lpPiWorld* p, lpPhysBody body, lpPos point )
{
	int iw;
	lpPiGet( p, body, &iw );
	double v[3], w[3], c[3];
	lpIw_GetVelocity( p->w, iw, v, w );
	lpIw_GetPosition( p->w, iw, c );
	double r[3] = { point.x - c[0], point.y - c[1], point.z - c[2] };
	double out[3] = { v[0] + w[1] * r[2] - w[2] * r[1], v[1] + w[2] * r[0] - w[0] * r[2],
					  v[2] + w[0] * r[1] - w[1] * r[0] };
	return lpPiV( out );
}

lpAABB lpPi_GetBounds( const lpPiWorld* p, lpPhysBody body )
{
	int iw;
	lpPiGet( p, body, &iw );
	double lo[3], hi[3];
	lpIw_GetBounds( p->w, iw, lo, hi );
	return (lpAABB){ lpPiV( lo ), lpPiV( hi ) };
}

LP_PI_WRITE( lpPi_SetLinearVelocity, ( lpPiWorld* p, lpPhysBody body, lpVec3 v ),
			 double x[3] = { v.x, v.y, v.z }; lpIw_SetVelocity( w, iw, x, NULL ) )
LP_PI_WRITE( lpPi_SetAngularVelocity, ( lpPiWorld* p, lpPhysBody body, lpVec3 omega ),
			 double x[3] = { omega.x, omega.y, omega.z }; lpIw_SetVelocity( w, iw, NULL, x ) )
LP_PI_WRITE( lpPi_ApplyForce, ( lpPiWorld* p, lpPhysBody body, lpVec3 f, lpPos at, bool wake ),
			 double x[3] = { f.x, f.y, f.z }, y[3] = { at.x, at.y, at.z }; lpIw_ApplyForce( w, iw, x, y, wake ) )
LP_PI_WRITE( lpPi_ApplyImpulse, ( lpPiWorld* p, lpPhysBody body, lpVec3 j, lpPos at, bool wake ),
			 double x[3] = { j.x, j.y, j.z }, y[3] = { at.x, at.y, at.z }; lpIw_ApplyImpulse( w, iw, x, y, wake ) )
LP_PI_WRITE( lpPi_SetSleepThreshold, ( lpPiWorld* p, lpPhysBody body, float speed ),
			 r->def.sleepThreshold = speed, w->sleepSpeed[iw] = Q32( speed, LPK_S_V ) )
LP_PI_WRITE( lpPi_SetGravityScale, ( lpPiWorld* p, lpPhysBody body, float scale ),
			 r->def.gravityScale = scale, lpIw_SetGravityScale( w, iw, scale ) )

void lpPi_UpdateMass( lpPiWorld* p, lpPhysBody body, float inertiaRadius )
{
	lpPiBody* r = p->bodies.data + ( body.handle - 1 );
	r->inertiaRadius = inertiaRadius;
	lpPiDirty( p, (int)body.handle - 1 );
	lpPiTouch( p, r );
}

void lpPi_GetMotion( const lpPiWorld* p, lpPhysBody body, lpWorldTransform* transform, lpVec3* linear,
					 lpVec3* angular )
{
	*transform = lpPi_GetTransform( p, body );
	*linear = lpPi_GetLinearVelocity( p, body );
	*angular = lpPi_GetAngularVelocity( p, body );
}

void lpPi_SetTransform( lpPiWorld* p, lpPhysBody body, lpWorldTransform transform )
{
	int iw;
	const lpPiBody* r = lpPiGet( p, body, &iw );
	double q[4] = { transform.q.v.x, transform.q.v.y, transform.q.v.z, transform.q.s }, l[3];
	lpPiLever( p, r, iw, q, l );
	l[0] += transform.p.x, l[1] += transform.p.y, l[2] += transform.p.z;
	lpIw_SetTransform( p->w, iw, l, q );
	lpPiTouch( p, r );
}

void lpPi_SetAwake( lpPiWorld* p, lpPhysBody body, bool awake )
{
	int iw;
	lpPiTouch( p, lpPiGet( p, body, &iw ) );
	if ( awake == false )
	{
		lpPhys_Refuse( "putting a body to sleep (the two-world lab: milestone 12's step 5a2)", -1, 0 );
	}
	lpIw_Wake( p->w, iw );
}


// ---- shapes ----

// A shape, appended to its body's (a sphere: hull NULL)
static lpPhysShape lpPiAddShape( lpPiWorld* p, lpPhysBody body, const lpPhysShapeDef* def, const lpPhysHull* hull,
								 lpVec3 center, float radius )
{
	if ( def->piece < 0 )
	{
		lpPhys_Refuse( "a shape that is no piece", def->piece, 0 );
	}
	int b = (int)body.handle - 1;
	lpPiBody* r = p->bodies.data + b;
	lpPiShape s = { *def, hull, center, radius, b, -1, true, r->iw >= 0 };
	lpArray_Push( p->shapes, s );
	int at = p->shapes.count - 1, *link = &r->head; // appended last: the body's shapes in the order made
	while ( *link >= 0 )
	{
		link = &p->shapes.data[*link].next;
	}
	*link = at, r->shapes += 1, p->shapeCount += 1;
	lpArray_GrowZeroed( p->ofPiece, def->piece + 1 );
	p->ofPiece.data[def->piece] = at + 1;
	lpPiDirty( p, b );
	lpPiTouch( p, r );
	return (lpPhysShape){ (uint64_t)( at + 1 ) };
}

lpPhysShape lpPi_CreateHullShape( lpPiWorld* p, lpPhysBody body, const lpPhysShapeDef* def, const lpPhysHull* hull )
{
	return lpPiAddShape( p, body, def, hull, lpVec3_zero, 0.0f );
}

// A ball (world.c's): the body's one shape, built as the core's sphere at its centre (lpPiBuild)
lpPhysShape lpPi_CreateSphereShape( lpPiWorld* p, lpPhysBody body, const lpPhysShapeDef* def, lpVec3 center,
									float radius )
{
	return lpPiAddShape( p, body, def, NULL, center, radius );
}

void lpPi_DestroyShape( lpPiWorld* p, lpPhysShape shape )
{
	lpPiShape* s = p->shapes.data + ( shape.handle - 1 );
	lpPiBody* r = p->bodies.data + s->body;
	int* link = &r->head;
	while ( *link != (int)shape.handle - 1 )
	{
		link = &p->shapes.data[*link].next;
	}
	*link = s->next, s->live = false, r->shapes -= 1, p->shapeCount -= 1;
	p->ofPiece.data[s->def.piece] = 0;
	lpPiDirty( p, s->body );
	lpPiTouch( p, r );
}

bool lpPi_IsValidShape( const lpPiWorld* p, lpPhysShape shape )
{
	return shape.handle > 0 && shape.handle <= (uint64_t)p->shapes.count && p->shapes.data[shape.handle - 1].live;
}

lpPhysBody lpPi_GetShapeBody( const lpPiWorld* p, lpPhysShape shape )
{
	return (lpPhysBody){ (uint64_t)p->shapes.data[shape.handle - 1].body + 1 };
}

// b3Shape_SetSurfaceMaterial: kept for a rebuild, and the core's collider's (its place among the body's shapes) set
// after a flush; the rows take it at the next step (Rolling, iworld.c), and nothing is touched (as phys_box3d.c's)
void lpPi_SetRollingResistance( lpPiWorld* p, lpPhysShape shape, float rollingResistance )
{
	lpPiShape* s = p->shapes.data + ( shape.handle - 1 );
	s->def.rollingResistance = rollingResistance;
	int iw, k = 0;
	const lpPiBody* r = lpPiGet( p, (lpPhysBody){ (uint64_t)s->body + 1 }, &iw );
	for ( int at = r->head; at != (int)shape.handle - 1; at = p->shapes.data[at].next )
	{
		k += 1;
	}
	lpIw_SetRolling( p->w, iw, k, rollingResistance );
}

// ---- reports ----

// A row's point in the world: A's centre plus its anchor (B's too, averaged, for a hit)
static void lpPiPoint( const lpIWorld* w, const lpkManifold* m, int j, bool mid, double out[3] )
{
	double a[3], b[3];
	lpIw_GetPosition( w, (int)m->bodyA, a ), lpIw_GetPosition( w, (int)m->bodyB, b );
	const lpkContactPoint* cp = m->points + j;
	double sa = ldexp( 1.0, w->masses[m->bodyA].eR - LPK_S_R ), sb = ldexp( 1.0, w->masses[m->bodyB].eR - LPK_S_R );
	double x[3] = { a[0] + sa * cp->anchorA.x, a[1] + sa * cp->anchorA.y, a[2] + sa * cp->anchorA.z };
	double y[3] = { b[0] + sb * cp->anchorB.x, b[1] + sb * cp->anchorB.y, b[2] + sb * cp->anchorB.z };
	for ( int k = 0; k < 3; ++k )
	{
		out[k] = mid ? 0.5 * ( x[k] + y[k] ) : x[k];
	}
}

// A body's touching contacts, one per point, ordered by (its piece, the other's), then row and side: the rows the next
// step carries (a sleeper's kept ones too, as Box3D's b3Body_GetContactData reads a sleeping set's)
int lpPi_GetBodyContacts( lpPiWorld* p, lpPhysBody body, const lpPhysContact** contacts )
{
	int iw;
	lpPiGet( p, body, &iw );
	const lpIWorld* w = p->w;
	p->contacts.count = 0, p->order.count = 0;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		for ( int side = 0; side < 2; ++side )
		{
			int c = side ? (int)( w->prevKeys[k] & 0xFFFFFFFFu ) : (int)( w->prevKeys[k] >> 32 ), o = (int)w->prevKeys[k];
			o = side ? (int)( w->prevKeys[k] >> 32 ) : o;
			lpPhysOrder order = { (uint64_t)( w->key[c] + 1 ) << 32 | (uint64_t)( w->key[o] + 1 ), 2 * k + side };
			if ( (int)w->owner[c] == iw )
			{
				lpArray_Push( p->order, order );
			}
		}
	}
	lpPhys_SortOrder( p->order.data, p->order.count );
	for ( int k = 0; k < p->order.count; ++k )
	{
		const lpkManifold* m = w->prev + p->order.data[k].index / 2;
		double n = ldexp( p->order.data[k].index % 2 ? 1.0 : -1.0, -LPK_S_Q ), e = ldexp( 1.0, -m->eP ), x[3];
		lpVec3 normal = { (float)( n * m->normal.x ), (float)( n * m->normal.y ), (float)( n * m->normal.z ) };
		for ( uint32_t j = 0; j < m->pointCount; ++j )
		{
			lpPiPoint( w, m, (int)j, false, x );
			lpPhysContact c = { (int)( p->order.data[k].key >> 32 ) - 1, (int)( p->order.data[k].key & 0xFFFFFFFFu ) - 1,
								normal, lpPiV( x ), (float)ldexp( m->points[j].separation, -LPK_S_S ),
								(float)( e * m->points[j].totalNormalImpulse ) };
			lpArray_Push( p->contacts, c );
		}
	}
	*contacts = p->contacts.data;
	return p->contacts.count;
}

bool lpPi_IsTouching( lpPiWorld* p, lpPhysBody body )
{
	const lpPhysContact* contacts;
	return lpPi_GetBodyContacts( p, body, &contacts ) > 0;
}

// The hidden contact state of a row: its pieces, its carried impulses and feature ids, its pair's recycling cache. The
// slots are the rows the next step carries (prev: the last step's and those kept for sleepers, W1), as Box3D's slots
// are every contact, a sleeping set's too
static uint64_t lpPiRowHash( const lpIWorld* w, int row )
{
	const lpkManifold* m = w->prev + row;
	uint64_t key = w->prevKeys[row];
	int32_t head[8] = { w->key[key >> 32], w->key[key & 0xFFFFFFFFu], (int32_t)m->pointCount, m->eP,
						m->frictionImpulse.x, m->frictionImpulse.y, m->frictionImpulse.z, m->twistImpulse };
	uint64_t h = lpHashWords( LP_HASH_INIT, head, sizeof( head ) );
	bool rolls = m->rollingImpulse.x != 0 || m->rollingImpulse.y != 0 || m->rollingImpulse.z != 0;
	h = rolls ? lpHashWords( h, &m->rollingImpulse, sizeof( lpkV3 ) ) : h; // only when held
	// a body made again this tick (not recycled next: b3UpdateBodyMassData's b3_relativeTransformValid, body.c:1043)
	uint32_t remade = ( w->flags[w->owner[key >> 32]] | w->flags[w->owner[key & 0xFFFFFFFFu]] ) & LP_IW_REMADE;
	h = remade != 0u ? lpHashWords( h, &remade, sizeof( remade ) ) : h; // only when set
	for ( uint32_t j = 0; j < m->pointCount; ++j )
	{
		int32_t point[3] = { m->points[j].normalImpulse, m->points[j].totalNormalImpulse, (int32_t)m->points[j].id };
		h = lpHashWords( h, point, sizeof( point ) );
	}
	int at = lpIw_FindLast( w, key ); // the pair's contact, -1 none
	return at >= 0 ? lpHashWords( h, w->lastContacts + at, sizeof( lpkContactOut ) ) : lpMix64( h );
}

int lpPi_GetContactSlotCount( const lpPiWorld* p )
{
	lpPiFlush( p ); // a body made again cold drops its rows when built, as b3Body_SetType at once
	return p->w->prevCount;
}

void lpPi_HashContactRange( const lpPiWorld* p, int begin, int end, const uint8_t* only, uint8_t onlyBits,
							int bodyCount, lpPhysContactHash* records )
{
	const lpIWorld* w = p->w;
	LP_ASSERT( p->dirty.count == 0 ); // built by lpPi_GetContactSlotCount, asked first (and on the jobs' threads)
	for ( int k = begin; k < end; ++k )
	{
		int body[2] = { (int)w->prev[k].bodyA, (int)w->prev[k].bodyB }, want[2];
		for ( int s = 0; s < 2; ++s )
		{
			int e = p->bodies.data[p->ofIw.data[body[s]] - 1].def.body;
			bool dynamic = ( w->flags[body[s]] & LP_IW_DYNAMIC ) && e >= 0 && e < bodyCount;
			want[s] = dynamic && ( only == NULL || ( only[e] & onlyBits ) != 0 ) ? e : -1;
		}
		uint64_t h = want[0] >= 0 || want[1] >= 0 ? lpPiRowHash( w, k ) : 0;
		records[k - begin] = (lpPhysContactHash){ want[0], want[1], h };
	}
}

void lpPi_HashContacts( lpPiWorld* p, uint64_t* sums, int bodyCount )
{
	lpPhysContactHash r;
	lpPiFlush( p );
	for ( int k = 0; k < p->w->prevCount; ++k )
	{
		lpPi_HashContactRange( p, k, k + 1, NULL, 0, bodyCount, &r );
		sums[r.a >= 0 ? r.a : 0] += r.a >= 0 ? r.hash : 0;
		sums[r.b >= 0 ? r.b : 0] += r.b >= 0 ? r.hash : 0;
	}
}

int lpPi_GetTouched( const lpPiWorld* p, const int** bodies )
{
	lpPiFlush( p ); // what building changes is in the list too
	*bodies = p->touched.data;
	return p->touched.count;
}

void lpPi_ClearTouched( lpPiWorld* p )
{
	p->touched.count = 0;
}

// Box3D's hit events (solver.c:2000-2045, contact_solver.c:913): a row with hit events whose point approached faster
// than hitSpeed and pushed, at its fastest such point; ordered as Box3D's backend orders them (lpPhys_SortHits)
int lpPi_GetHits( lpPiWorld* p, const lpPhysHit** hits )
{
	lpPiFlush( p );
	const lpIWorld* w = p->w;
	p->hitRecords.count = 0;
	for ( int k = 0; k < w->rowCount; ++k )
	{
		const lpkManifold* m = w->rows + k;
		int a = w->key[w->rowKeys[k] >> 32], b = w->key[w->rowKeys[k] & 0xFFFFFFFFu], best = -1;
		bool events = p->shapes.data[p->ofPiece.data[a] - 1].def.hitEvents ||
					  p->shapes.data[p->ofPiece.data[b] - 1].def.hitEvents;
		double speed = p->def.hitSpeed, x[3];
		for ( uint32_t j = 0; events && j < m->pointCount; ++j )
		{
			double s = -ldexp( m->points[j].relativeVelocity, -LPK_S_V );
			best = s > speed && m->points[j].totalNormalImpulse > 0 ? (int)j : best, speed = best == (int)j ? s : speed;
		}
		if ( best >= 0 )
		{
			lpPiPoint( w, m, best, true, x );
			uint64_t lo = (uint64_t)( a < b ? a : b ) + 1, hi = (uint64_t)( a < b ? b : a ) + 1;
			lpHitRecord h = { { lo << 32 | hi, a, b, (float)speed, lpPiV( x ) }, k };
			lpArray_Push( p->hitRecords, h );
		}
	}
	lpPhys_SortHits( p->hitRecords.data, p->hitRecords.count );
	lpArray_Reserve( p->hits, p->hitRecords.count );
	for ( int k = 0; k < p->hitRecords.count; ++k )
	{
		p->hits.data[k] = p->hitRecords.data[k].hit;
	}
	*hits = p->hits.data;
	return p->hitRecords.count;
}

bool lpPi_GetContactCentroid( const lpPiWorld* p, int hit, lpPos* point )
{
	lpPiFlush( p );
	if ( hit < 0 || hit >= p->hitRecords.count )
	{
		return false;
	}
	const lpkManifold* m = p->w->rows + p->hitRecords.data[hit].event;
	double sum[3] = { 0, 0, 0 }, x[3];
	for ( uint32_t j = 0; j < m->pointCount; ++j )
	{
		lpPiPoint( p->w, m, (int)j, false, x );
		sum[0] += x[0] / m->pointCount, sum[1] += x[1] / m->pointCount, sum[2] += x[2] / m->pointCount;
	}
	*point = lpPiV( sum );
	return m->pointCount > 0;
}

// The bodies the step moved (awake at its start), by body index
int lpPi_GetMoves( lpPiWorld* p, const lpPhysMove** moves )
{
	lpPiFlush( p );
	const lpIWorld* w = p->w;
	p->keys.count = 0;
	for ( int k = 0; k < w->awakeCount; ++k )
	{
		int e = p->bodies.data[p->ofIw.data[w->awake[k]] - 1].def.body;
		if ( e >= 0 )
		{
			lpArray_Push( p->keys, (uint64_t)e << 32 );
		}
	}
	lpArray_Reserve( p->scratch, p->keys.count );
	lpRadixSort64( p->keys.data, p->scratch.data, p->keys.count, 32 );
	lpArray_Reserve( p->moves, p->keys.count );
	for ( int k = 0; k < p->keys.count; ++k )
	{
		int e = (int)( p->keys.data[k] >> 32 );
		lpPhysBody b = { (uint64_t)p->ofBody.data[e] };
		lpPhysMove m = { e, lpPi_GetTransform( p, b ), !lpIw_IsAwake( w, p->bodies.data[b.handle - 1].iw ) };
		p->moves.data[k] = m;
	}
	p->moves.count = p->keys.count;
	*moves = p->moves.data;
	return p->moves.count;
}

// ---- queries ----

int lpPi_OverlapBox( lpPiWorld* p, lpAABB box, lpPhysFilter filter, const int** pieces )
{
	lpPiFlush( p );
	const lpIwShapeRef* refs;
	double lo[3] = { box.lowerBound.x, box.lowerBound.y, box.lowerBound.z };
	double hi[3] = { box.upperBound.x, box.upperBound.y, box.upperBound.z };
	int n = lpIw_OverlapBox( p->w, lo, hi, (lpIwFilter){ filter.category, filter.mask }, &refs );
	p->pieces.count = 0;
	for ( int k = 0; k < n; ++k ) // sorted by key: the pieces in order, once each
	{
		lpArray_Push( p->pieces, refs[k].key );
	}
	*pieces = p->pieces.data;
	return n;
}

// The skip in the core's bodies (an engine body not built: none), and a hit in ours
static lpIwSkip lpPiSkip( lpPiWorld* p, const lpPhysCastSkip* skip )
{
	int only = skip->only >= 0 && skip->only < p->ofBody.count ? p->ofBody.data[skip->only] : 0;
	lpPiFlush( p );
	p->skip.count = 0;
	for ( int k = 0; k < skip->bodyCount; ++k )
	{
		int b = skip->bodies[k] < p->ofBody.count ? p->ofBody.data[skip->bodies[k]] : 0;
		if ( b > 0 && p->bodies.data[b - 1].iw >= 0 )
		{
			lpArray_Push( p->skip, p->bodies.data[b - 1].iw );
		}
	}
	only = only > 0 && p->bodies.data[only - 1].iw >= 0 ? p->bodies.data[only - 1].iw : INT32_MAX;
	lpIwSkip s = { p->skip.data, p->skip.count, skip->only >= 0 ? only : -1, skip->staticOnly, skip->startInside };
	return s;
}

static lpPhysCastHit lpPiCastHit( const lpPiWorld* p, lpIwHit h )
{
	lpPhysCastHit c = { h.hit, h.hit ? (float)h.fraction : FLT_MAX, lpPiV( h.point ), lpPiV( h.normal ),
						h.hit ? h.shape.key : -1, h.hit ? p->shapes.data[p->ofPiece.data[h.shape.key] - 1].def.material : -1 };
	return c;
}

lpPhysCastHit lpPi_CastRay( const lpPiWorld* cp, lpPos origin, lpVec3 translation, lpPhysFilter filter,
							const lpPhysCastSkip* skip )
{
	lpPiWorld* p = (lpPiWorld*)cp;
	lpIwSkip s = lpPiSkip( p, skip );
	double o[3] = { origin.x, origin.y, origin.z }, t[3] = { translation.x, translation.y, translation.z };
	return lpPiCastHit( p, lpIw_CastRay( p->w, o, t, (lpIwFilter){ filter.category, filter.mask }, &s ) );
}

lpPhysCastHit lpPi_CastShape( const lpPiWorld* cp, lpPos origin, const lpVec3* points, int count, float radius,
							  lpVec3 translation, lpPhysFilter filter, const lpPhysCastSkip* skip )
{
	lpPiWorld* p = (lpPiWorld*)cp;
	if ( count != 1 )
	{
		lpPhys_Refuse( "a cast of more than one point (a wheel: milestone 12's step 5c)", -1, count );
	}
	lpIwSkip s = lpPiSkip( p, skip );
	double o[3] = { origin.x + points[0].x, origin.y + points[0].y, origin.z + points[0].z };
	double t[3] = { translation.x, translation.y, translation.z };
	return lpPiCastHit( p, lpIw_CastShape( p->w, o, radius, t, (lpIwFilter){ filter.category, filter.mask }, &s ) );
}

// ---- joints (5a2's J: step 3b's joints on phys.h, Box3D's joint.c and its types' setters and reads) ----

static lpPiJoint* lpPiJointOf( const lpPiWorld* p, lpPhysJoint joint )
{
	lpPiFlush( p );
	return p->joints.data + ( joint.handle - 1 );
}

static lpPiBody* lpPiJointBody( const lpPiWorld* p, const lpPiJoint* j, int side )
{
	return p->bodies.data + ( ( side ? j->def.bodyB : j->def.bodyA ).handle - 1 );
}

// b3CreateJoint: its bodies touched; an awake body's joint wakes the other's island (lpIw_AddJoint); a static anchor
// with no shapes is built empty; a built body is not made again (its pairs recycle, as b3CreateJoint leaves them)
lpPhysJoint lpPi_CreateJoint( lpPiWorld* p, const lpPhysJointDef* def )
{
	static const int types[4] = { LPK_JOINT_WELD, LPK_JOINT_HINGE, LPK_JOINT_BALL, LPK_JOINT_ROPE };
	lpPhysBody ends[2] = { def->bodyA, def->bodyB };
	const lpTransform frames[2] = { def->frameA, def->frameB };
	lpIwJointDef d = lpIw_DefaultJointDef();
	for ( int k = 0; k < 2; ++k )
	{
		lpPiBody* r = p->bodies.data + ( ends[k].handle - 1 );
		r->joints += 1;
		r->iw < 0 ? lpPiDirty( p, (int)ends[k].handle - 1 ) : (void)0; // built once only: a shapeless anchor, empty
		int iw;
		lpPiGet( p, ends[k], &iw );
		double* at = k ? d.pB : d.pA;
		double* q = k ? d.qB : d.qA;
		at[0] = frames[k].p.x, at[1] = frames[k].p.y, at[2] = frames[k].p.z;
		q[0] = frames[k].q.v.x, q[1] = frames[k].q.v.y, q[2] = frames[k].q.v.z, q[3] = frames[k].q.s;
		*( k ? &d.bodyB : &d.bodyA ) = iw;
	}
	d.type = types[def->type], d.hertz = def->hertz, d.dampingRatio = def->dampingRatio;
	d.lower = def->lowerAngle, d.upper = def->upperAngle, d.cone = def->coneAngle, d.length = def->length;
	d.motor = def->enableMotor, d.collide = def->collideConnected;
	lpPiJoint j = { *def, lpIw_AddJoint( p->w, &d ), 0.0f, 0.0f, { 0.0f, 0.0f, 0.0f }, true };
	lpArray_Push( p->joints, j );
	lpPiTouch( p, p->bodies.data + ( ends[0].handle - 1 ) );
	lpPiTouch( p, p->bodies.data + ( ends[1].handle - 1 ) );
	return (lpPhysJoint){ (uint64_t)p->joints.count };
}

// b3DestroyJointInternal: its bodies touched, and woken when asked
void lpPi_DestroyJoint( lpPiWorld* p, lpPhysJoint joint, bool wakeBodies )
{
	lpPiJoint* j = lpPiJointOf( p, joint );
	lpIw_RemoveJoint( p->w, j->iw );
	j->live = false;
	for ( int k = 0; k < 2; ++k )
	{
		lpPiBody* r = lpPiJointBody( p, j, k );
		r->joints -= 1;
		lpPiTouch( p, r );
		if ( wakeBodies && r->live && r->iw >= 0 )
		{
			lpIw_Wake( p->w, r->iw );
		}
	}
}

bool lpPi_IsValidJoint( const lpPiWorld* p, lpPhysJoint joint )
{
	return joint.handle > 0 && joint.handle <= (uint64_t)p->joints.count && p->joints.data[joint.handle - 1].live;
}

void lpPi_GetJointBodies( const lpPiWorld* p, lpPhysJoint joint, lpPhysBody* a, lpPhysBody* b )
{
	const lpPiJoint* j = p->joints.data + ( joint.handle - 1 );
	*a = j->def.bodyA, *b = j->def.bodyB;
}

void lpPi_WakeJoint( lpPiWorld* p, lpPhysJoint joint ) // b3Joint_WakeBodies
{
	const lpPiJoint* j = lpPiJointOf( p, joint );
	for ( int k = 0; k < 2; ++k )
	{
		lpPiBody* r = lpPiJointBody( p, j, k );
		if ( r->live && r->iw >= 0 )
		{
			lpIw_Wake( p->w, r->iw );
		}
		lpPiTouch( p, r );
	}
}

void lpPi_GetJointLoad( const lpPiWorld* p, lpPhysJoint joint, lpVec3* force, lpVec3* torque )
{
	double f[3], t[3];
	lpIw_GetJointLoad( p->w, lpPiJointOf( p, joint )->iw, f, t );
	*force = lpPiV( f ), *torque = lpPiV( t );
}

// Its carried words bit for bit, in float slots (the state hash hashes them as bytes)
int lpPi_GetJointImpulses( const lpPiWorld* p, lpPhysJoint joint, float* impulses, int capacity )
{
	int32_t words[12];
	int n = lpIw_GetJointWords( p->w, lpPiJointOf( p, joint )->iw, words );
	memcpy( impulses, words, sizeof( float ) * (size_t)( n < capacity ? n : capacity ) );
	return n;
}

float lpPi_GetHingeAngle( const lpPiWorld* p, lpPhysJoint joint )
{
	return (float)lpIw_GetHingeAngle( p->w, lpPiJointOf( p, joint )->iw );
}

// A hinge's motor at a speed (b3RevoluteJoint_SetMotorSpeed): the servo at gain 0, its feed the speed
static void lpPiMotor( lpPiWorld* p, const lpPiJoint* j )
{
	double omega[3] = { j->omega.x, j->omega.y, j->omega.z };
	if ( j->def.type == lp_physHinge )
	{
		lpIw_SetServo( p->w, j->iw, 0.0, 0.0, j->speed, fabs( (double)j->speed ), j->maxTorque );
	}
	else
	{
		lpIw_SetBallMotor( p->w, j->iw, omega, j->maxTorque );
	}
}

void lpPi_SetHingeMotor( lpPiWorld* p, lpPhysJoint joint, float speed )
{
	lpPiJoint* j = lpPiJointOf( p, joint );
	j->speed = speed;
	lpPiMotor( p, j );
}

void lpPi_SetBallMotor( lpPiWorld* p, lpPhysJoint joint, lpVec3 omega )
{
	lpPiJoint* j = lpPiJointOf( p, joint );
	j->omega = omega;
	lpPiMotor( p, j );
}

void lpPi_SetMotorMaxTorque( lpPiWorld* p, lpPhysJoint joint, float torque )
{
	lpPiJoint* j = lpPiJointOf( p, joint );
	j->maxTorque = torque;
	lpPiMotor( p, j );
}

float lpPi_GetHingeMotorTorque( const lpPiWorld* p, lpPhysJoint joint )
{
	return (float)lpIw_GetMotorTorque( p->w, lpPiJointOf( p, joint )->iw );
}

lpVec3 lpPi_GetBallMotorTorque( const lpPiWorld* p, lpPhysJoint joint )
{
	double t[3];
	lpIw_GetBallMotorTorque( p->w, lpPiJointOf( p, joint )->iw, t );
	return lpPiV( t );
}

void lpPi_SetRopeLength( lpPiWorld* p, lpPhysJoint joint, float length )
{
	lpIw_SetRopeLength( p->w, lpPiJointOf( p, joint )->iw, length );
}
