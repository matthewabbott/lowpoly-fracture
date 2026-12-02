// SPDX-License-Identifier: MIT
// ictwin.c: one scene on either backend (ictwin.h). Box3D's boxes are hulls from their eight corners (phys.h has no
// box), its masses from the shapes' density.
#include "ictwin.h"

#include "core.h"
#include "phys.h"
#include "phys_extra.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

struct lpIcTwin
{
	lpIwDef def;
	lpIWorld* world;
	lpPhys* phys;
	lpPhysBody* bodies;
	lpIwBodyDef* defs;
	int count, capacity;
};

lpIcTwin* lpIcTwin_Create( bool box3d, const lpIwDef* def )
{
	lpIcTwin* t = (lpIcTwin*)calloc( 1, sizeof( lpIcTwin ) );
	t->def = *def;
	if ( box3d )
	{
		lpPhysDef pd = { { 0.0f, (float)-def->gravity, 0.0f }, 1, 1000.0f, NULL, NULL };
		t->phys = lpPhys_Create( &pd );
		lpPhys_SetContactCaches( t->phys, def->recycle, def->carry ); // off in both, for the range gauge
	}
	else
	{
		t->world = lpIw_Create( def );
	}
	return t;
}

void lpIcTwin_Destroy( lpIcTwin* t )
{
	if ( t->phys )
	{
		lpPhys_Destroy( t->phys );
	}
	if ( t->world )
	{
		lpIw_Destroy( t->world );
	}
	free( t->bodies );
	free( t->defs );
	free( t );
}

lpIwBodyDef lpIcBox( double hx, double hy, double hz, double x, double y, double z, double density )
{
	lpIwBodyDef b = lpIw_DefaultBodyDef();
	b.half[0] = hx;
	b.half[1] = hy;
	b.half[2] = hz;
	b.p[0] = x;
	b.p[1] = y;
	b.p[2] = z;
	b.density = density;
	b.dynamic = density > 0.0;
	return b;
}

lpIwBodyDef lpIcBall( double r, double x, double y, double z, double density )
{
	lpIwBodyDef b = lpIcBox( 0.5, 0.5, 0.5, x, y, z, density ); // the default halves, unused
	b.shape = LPK_SHAPE_SPHERE;
	b.radius = r;
	return b;
}

lpIcTwin* lpIcTwin_Ground( bool box3d, double half, double gravity )
{
	return lpIcTwin_GroundOn( box3d, half, gravity, NULL );
}

lpIcTwin* lpIcTwin_GroundOn( bool box3d, double half, double gravity, lpTaskPool* pool )
{
	lpIwDef d = lpIw_DefaultDef();
	d.sleep = false;
	d.gravity = gravity;
	d.pool = pool;
	lpIcTwin* t = lpIcTwin_Create( box3d, &d );
	lpIwBodyDef ground = lpIcBox( half, 0.5, half, 0, -0.5, 0, 0 );
	lpIcTwin_Add( t, &ground );
	return t;
}

void lpIcStack10( lpIcTwin* t )
{
	lpIwBodyDef b = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
	lpIcTwin_Add( t, &b );
	for ( int i = 0; i < 10; ++i )
	{
		b = lpIcBox( 0.25, 0.25, 0.25, 0, 0.25 + 0.5 * i, 0, 1000 );
		lpIcTwin_Add( t, &b );
	}
}

void lpIcPile200( lpIcTwin* t, uint64_t seed, lpIwBodyDef* defs )
{
	lpIwBodyDef pit[5] = { lpIcBox( 6, 0.5, 6, 0, -0.5, 0, 0 ), lpIcBox( 0.25, 1.25, 2.5, 2.25, 1.25, 0, 0 ),
						   lpIcBox( 0.25, 1.25, 2.5, -2.25, 1.25, 0, 0 ), lpIcBox( 2.5, 1.25, 0.25, 0, 1.25, 2.25, 0 ),
						   lpIcBox( 2.5, 1.25, 0.25, 0, 1.25, -2.25, 0 ) };
	lpRandom r;
	lpRandom_Seed( &r, seed, 1 );
	for ( int k = 0; k < 205; ++k )
	{
		lpIwBodyDef b = k < 5 ? pit[k] : lpIcBox( 0, 0, 0, 0, 0, 0, 1000 );
		if ( k >= 5 )
		{
			int layer = ( k - 5 ) / 25, cell = ( k - 5 ) % 25;
			for ( int i = 0; i < 3; ++i )
			{
				b.half[i] = 0.1 + 0.1 * lpRandom_Float( &r );
			}
			b.p[0] = -1.4 + 0.7 * ( cell % 5 );
			b.p[1] = 3.0 + 0.7 * layer;
			b.p[2] = -1.4 + 0.7 * ( cell / 5 );
			double l = 0.0;
			for ( int i = 0; i < 4; ++i )
			{
				b.q[i] = lpRandom_Float( &r ) - 0.5;
				l += b.q[i] * b.q[i];
			}
			for ( int i = 0; i < 4; ++i )
			{
				b.q[i] /= sqrt( l );
			}
		}
		if ( defs )
		{
			defs[k] = b;
		}
		lpIcTwin_Add( t, &b );
	}
}

static lpVec3 V( const double v[3] )
{
	return ( lpVec3 ){ (float)v[0], (float)v[1], (float)v[2] };
}

// A box of half extents h on body b, at p turned by q in the body's frame (a compound's; NULL: at its origin)
static void AddBox( lpIcTwin* t, lpPhysBody b, const lpPhysShapeDef* sd, const double* h, const double* p,
					const double* q )
{
	lpTransform x = lpTransform_identity;
	if ( p )
	{
		x.p = V( p );
		x.q = lpNormalizeQuat( ( lpQuat ){ { (float)q[0], (float)q[1], (float)q[2] }, (float)q[3] } );
	}
	// corner k has +x for bit 0, +y for bit 1, +z for bit 2; each face's loop counter-clockwise from outside
	lpVec3 points[8];
	for ( int k = 0; k < 8; ++k )
	{
		points[k] = lpTransformPoint( x, ( lpVec3 ){ (float)( k & 1 ? h[0] : -h[0] ), (float)( k & 2 ? h[1] : -h[1] ),
													 (float)( k & 4 ? h[2] : -h[2] ) } );
	}
	static const uint8_t loops[24] = { 1, 3, 7, 5, 0, 4, 6, 2, 2, 6, 7, 3, 0, 1, 5, 4, 4, 5, 7, 6, 0, 2, 3, 1 };
	static const uint8_t sizes[6] = { 4, 4, 4, 4, 4, 4 };
	lpPlane planes[6];
	for ( int f = 0; f < 6; ++f )
	{
		lpVec3 n = { 0.0f, 0.0f, 0.0f };
		( &n.x )[f / 2] = f & 1 ? -1.0f : 1.0f;
		n = lpRotateVector( x.q, n );
		planes[f] = ( lpPlane ){ n, (float)h[f / 2] + lpDot( n, x.p ) };
	}
	lpPhysHull* hull = lpPhys_CreateHullFromFaces( points, 8, planes, sizes, 6, loops );
	LP_ASSERT( hull != NULL );
	lpPhys_CreateHullShape( t->phys, b, sd, hull );
	lpPhys_DestroyHull( hull );
}

int lpIcTwin_Add( lpIcTwin* t, const lpIwBodyDef* d )
{
	if ( t->count == t->capacity )
	{
		t->capacity = t->capacity ? 2 * t->capacity : 64;
		t->bodies = (lpPhysBody*)realloc( t->bodies, (size_t)t->capacity * sizeof( lpPhysBody ) );
		t->defs = (lpIwBodyDef*)realloc( t->defs, (size_t)t->capacity * sizeof( lpIwBodyDef ) );
	}
	int i = t->count++;
	t->defs[i] = *d;
	if ( t->world )
	{
		return lpIw_AddBody( t->world, d ); // the same index: bodies are added to both in order
	}
	lpPhysBodyDef bd = lpPhys_DefaultBodyDef();
	bd.dynamic = d->dynamic;
	bd.transform.p = V( d->p );
	bd.transform.q = ( lpQuat ){ { (float)d->q[0], (float)d->q[1], (float)d->q[2] }, (float)d->q[3] };
	bd.linearVelocity = V( d->v );
	bd.angularVelocity = V( d->w );
	bd.body = i;
	lpPhysBody b = t->bodies[i] = lpPhys_CreateBody( t->phys, &bd );
	int n = d->shapeCount > 0 ? d->shapeCount : 1;
	for ( int k = 0; k < n; ++k )
	{
		const lpIwShapeDef* c = d->shapeCount > 0 ? d->shapes + k : NULL;
		lpPhysShapeDef sd = { (float)( c ? c->density : d->density ), (float)( c ? c->friction : d->friction ),
							  (float)( c ? c->restitution : d->restitution ), 0, i, lp_physQueryAll, false, false, 0.0f };
		if ( d->shape == LPK_SHAPE_SPHERE )
		{
			lpPhys_CreateSphereShape( t->phys, b, &sd, lpVec3_zero, (float)d->radius );
		}
		else
		{
			AddBox( t, b, &sd, c ? c->half : d->half, c ? c->p : NULL, c ? c->q : NULL );
		}
	}
	if ( d->dynamic )
	{
		lpPhys_UpdateMass( t->phys, b, 0.0f );
		if ( !t->def.sleep )
		{
			lpPhys_SetSleepThreshold( t->phys, b, 0.0f );
		}
	}
	return i;
}

void lpIcTwin_Remove( lpIcTwin* t, int body )
{
	if ( t->world )
	{
		lpIw_RemoveBody( t->world, body );
		return;
	}
	lpPhys_DestroyBody( t->phys, t->bodies[body] );
}

void lpIcTwin_SetVelocity( lpIcTwin* t, int body, const double v[3], const double w[3] )
{
	if ( t->world )
	{
		lpIw_SetVelocity( t->world, body, v, w );
		return;
	}
	lpPhys_SetLinearVelocity( t->phys, t->bodies[body], V( v ) );
	lpPhys_SetAngularVelocity( t->phys, t->bodies[body], V( w ) );
	lpPhys_SetAwake( t->phys, t->bodies[body], true );
}

void lpIcTwin_Step( lpIcTwin* t )
{
	if ( t->world )
	{
		lpIw_Step( t->world );
		return;
	}
	lpPhys_Step( t->phys, 1.0f / (float)t->def.hz, t->def.substeps );
}

lpIcBodyRead lpIcTwin_Read( const lpIcTwin* t, int body )
{
	lpIcBodyRead r;
	if ( t->world )
	{
		lpIw_GetPosition( t->world, body, r.p );
		lpIw_GetRotation( t->world, body, r.q );
		lpIw_GetVelocity( t->world, body, r.v, r.w );
		r.awake = lpIw_IsAwake( t->world, body );
		return r;
	}
	lpWorldTransform x;
	lpVec3 v, w;
	lpPhys_GetMotion( t->phys, t->bodies[body], &x, &v, &w );
	lpPos c = lpPhys_GetWorldCenter( t->phys, t->bodies[body] );
	const float* f[4] = { &c.x, &x.q.v.x, &v.x, &w.x };
	double* out[4] = { r.p, r.q, r.v, r.w };
	for ( int k = 0; k < 12; ++k )
	{
		out[k / 3][k % 3] = f[k / 3][k % 3];
	}
	r.q[3] = x.q.s;
	r.awake = lpPhys_IsAwake( t->phys, t->bodies[body] );
	return r;
}

double lpIcTwin_Mass( const lpIcTwin* t, int body )
{
	return t->world ? lpIw_GetMass( t->world, body ) : lpPhys_GetMass( t->phys, t->bodies[body] );
}

lpIWorld* lpIcTwin_World( lpIcTwin* t )
{
	return t->world;
}

static void IcReference( int pieceA, int pieceB, bool staticA, bool staticB, int points, int feature, void* context )
{
	(void)pieceA, (void)pieceB, (void)staticA, (void)staticB, (void)points;
	int* r = (int*)context;
	*r = *r > feature ? *r : feature;
}

int lpIcTwin_Reference( const lpIcTwin* t, bool* tie )
{
	int r = 0;
	*tie = false;
	if ( t->phys )
	{
		lpPhys_VisitContacts( t->phys, IcReference, &r );
		return r;
	}
	lpIwStats s = lpIw_GetStats( t->world );
	for ( int k = 2; k <= 4; ++k )
	{
		r = s.reference[k] > 0 ? k : r;
	}
	*tie = s.ties > 0;
	return r;
}

double lpIcTwin_Energy( const lpIcTwin* t )
{
	double e = 0.0;
	for ( int i = 0; i < t->count; ++i )
	{
		const lpIwBodyDef* d = t->defs + i;
		if ( !d->dynamic || ( t->world == NULL && !lpPhys_IsValidBody( t->phys, t->bodies[i] ) ) )
		{
			continue;
		}
		lpIcBodyRead r = lpIcTwin_Read( t, i );
		double m = lpIcTwin_Mass( t, i );
		double x = d->half[0], y = d->half[1], z = d->half[2], rr = d->radius;
		bool box = d->shape == LPK_SHAPE_BOX;
		double inertia[3] = { box ? m / 3.0 * ( y * y + z * z ) : 0.4 * m * rr * rr,
							  box ? m / 3.0 * ( x * x + z * z ) : 0.4 * m * rr * rr,
							  box ? m / 3.0 * ( x * x + y * y ) : 0.4 * m * rr * rr };
		// w in the body's frame: q* w q
		double qv[3] = { -r.q[0], -r.q[1], -r.q[2] }, s = r.q[3];
		double t1[3] = { 2.0 * ( qv[1] * r.w[2] - qv[2] * r.w[1] ), 2.0 * ( qv[2] * r.w[0] - qv[0] * r.w[2] ),
						 2.0 * ( qv[0] * r.w[1] - qv[1] * r.w[0] ) };
		double wl[3] = { r.w[0] + s * t1[0] + ( qv[1] * t1[2] - qv[2] * t1[1] ),
						 r.w[1] + s * t1[1] + ( qv[2] * t1[0] - qv[0] * t1[2] ),
						 r.w[2] + s * t1[2] + ( qv[0] * t1[1] - qv[1] * t1[0] ) };
		e += 0.5 * m * ( r.v[0] * r.v[0] + r.v[1] * r.v[1] + r.v[2] * r.v[2] );
		e += 0.5 * ( inertia[0] * wl[0] * wl[0] + inertia[1] * wl[1] * wl[1] + inertia[2] * wl[2] * wl[2] );
	}
	return e;
}
