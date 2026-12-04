// SPDX-License-Identifier: MIT
// ictwin.c: one scene on either backend (ictwin.h). Box3D's boxes are hulls from their eight corners (phys.h has no
// box), its masses from the shapes' density.
#include "ictwin.h"

#include "core.h"
#include "phys.h"
#include "phys_extra.h"
#include "whull.h"
#include "xhull.h"
#include "xpoly.h"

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
	lpPhysJoint* joints;
	double ( *servos )[5]; // Box3D's: target, gain, feed, top, maxTorque (top < 0: none)
	int jointCount;
	bool hits; // shapes with hit events (lpIcTwin_CreatePhys, _CreateHits)
	lpPhysHull** hulls; // kept while their shapes live (phys.h)
	int hullCount;
	const uint8_t* classOf; // the bodies' collision classes (lpIcTwin_CreateClassed), the caller's
	uint32_t solve[LP_PHYS_CLASSES], asks;
	lpPhysShape* shapes; // by body: its first shape (phys.h)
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

lpIcTwin* lpIcTwin_CreatePhys( const lpIwDef* def, bool integer, float hitSpeed )
{
	lpIcTwin* t = (lpIcTwin*)calloc( 1, sizeof( lpIcTwin ) );
	t->def = *def;
	lpPhysDef pd = { { 0.0f, (float)-def->gravity, 0.0f }, 1, hitSpeed, NULL, NULL, integer };
	t->phys = lpPhys_Create( &pd );
	t->hits = true;
	return t;
}

static bool TwinPair( int pieceA, int pieceB, void* context ) // Box3D's: a piece is its body here
{
	const lpIcTwin* t = (const lpIcTwin*)context;
	return t->solve[t->classOf[pieceA]] >> t->classOf[pieceB] & 1u;
}

static int TwinClass( int body, void* context ) // the integer backend's
{
	return ( (const lpIcTwin*)context )->classOf[body];
}

lpIcTwin* lpIcTwin_CreateClassed( const lpIwDef* def, bool integer, const uint8_t* classOf,
								  const uint32_t solve[LP_PHYS_CLASSES], uint32_t asks )
{
	lpIcTwin* t = (lpIcTwin*)calloc( 1, sizeof( lpIcTwin ) );
	t->def = *def;
	t->classOf = classOf, t->asks = asks;
	memcpy( t->solve, solve, sizeof( t->solve ) );
	lpPhysDef pd = { { 0.0f, (float)-def->gravity, 0.0f }, 1, 1000.0f, TwinPair, t, integer, TwinClass };
	memcpy( pd.pairSolve, solve, sizeof( pd.pairSolve ) );
	t->phys = lpPhys_Create( &pd );
	t->hits = true;
	return t;
}

lpIcTwin* lpIcTwin_CreateHits( const lpIwDef* def, float hitSpeed )
{
	return lpIcTwin_CreatePhys( def, false, hitSpeed );
}

int lpIcTwin_Hits( const lpIcTwin* t, uint64_t* pairs, float* speeds, int capacity )
{
	const lpPhysHit* h;
	int n = lpPhys_GetHits( t->phys, &h );
	for ( int k = 0; k < n && k < capacity; ++k )
	{
		pairs[k] = h[k].pair, speeds[k] = h[k].speed;
	}
	return n;
}

void lpIcTwin_SetHits( lpIcTwin* t, bool hits )
{
	t->hits = hits;
}

lpPhys* lpIcTwin_Phys( const lpIcTwin* t, const lpPhysBody** bodies )
{
	*bodies = t->bodies;
	return t->phys;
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
	for ( int k = 0; k < t->hullCount; ++k )
	{
		lpPhys_DestroyHull( t->hulls[k] );
	}
	free( t->hulls );
	free( t->bodies );
	free( t->defs );
	free( t->joints );
	free( t->servos );
	free( t->shapes );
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

void lpIcPile200( lpIcTwin* t, uint64_t seed, lpIwBodyDef* defs, lpIcHull* rocks )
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
		b = rocks && k >= 5 ? lpIcRock( b, rocks + k - 5, k == 5 ? 42 : 0 ) : b; // the first a 42-sided prism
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

// A box of half extents h on body b, or a compound's child (c: a box or a hull), at its pose in the body's frame
static lpPhysShape AddBox( lpIcTwin* t, lpPhysBody b, const lpPhysShapeDef* sd, const double* h,
						   const lpIwShapeDef* c )
{
	lpTransform x = lpTransform_identity;
	bool hull = c && c->pointCount > 0;
	if ( c )
	{
		x.p = V( c->p );
		x.q = lpNormalizeQuat( ( lpQuat ){ { (float)c->q[0], (float)c->q[1], (float)c->q[2] }, (float)c->q[3] } );
	}
	// a box's corner k has +x for bit 0, +y for bit 1, +z for bit 2; each face's loop counter-clockwise from outside
	static const uint8_t loops[24] = { 1, 3, 7, 5, 0, 4, 6, 2, 2, 6, 7, 3, 0, 1, 5, 4, 4, 5, 7, 6, 0, 2, 3, 1 };
	static const uint8_t sizes[6] = { 4, 4, 4, 4, 4, 4 };
	int n = hull ? c->pointCount : 8, faces = hull ? c->faceCount : 6;
	lpVec3 points[LP_PHYS_MAX_POINTS];
	lpPlane planes[LP_PHYS_MAX_HULL_FACES];
	for ( int k = 0; k < n; ++k )
	{
		lpVec3 corner = { (float)( k & 1 ? h[0] : -h[0] ), (float)( k & 2 ? h[1] : -h[1] ), (float)( k & 4 ? h[2] : -h[2] ) };
		points[k] = lpTransformPoint( x, hull ? V( c->points + 3 * k ) : corner );
	}
	for ( int f = 0; f < faces; ++f )
	{
		lpVec3 e = { 0.0f, 0.0f, 0.0f };
		( &e.x )[f / 2 % 3] = f & 1 ? -1.0f : 1.0f;
		lpVec3 m = lpRotateVector( x.q, hull ? V( c->planes + 4 * f ) : e );
		planes[f] = ( lpPlane ){ m, (float)( hull ? c->planes[4 * f + 3] : h[f / 2 % 3] ) + lpDot( m, x.p ) };
	}
	lpPhysHull* made = lpPhys_CreateHullFromFaces( points, n, planes, hull ? c->faceSizes : sizes, faces,
												   hull ? c->indices : loops );
	LP_ASSERT( made != NULL );
	t->hulls = (lpPhysHull**)realloc( t->hulls, (size_t)( t->hullCount + 1 ) * sizeof( lpPhysHull* ) );
	t->hulls[t->hullCount++] = made;
	return lpPhys_CreateHullShape( t->phys, b, sd, made );
}

// A hull of points as the engine makes a piece's (their exact hull, as an authored part's, then lpShape_CreateHull)
static bool HullOf( lpIcHull* h, const double* points, int count, double density )
{
	lpVec3 p[LP_PHYS_MAX_POINTS];
	for ( int k = 0; k < count && k < LP_PHYS_MAX_POINTS; ++k )
	{
		p[k] = V( points + 3 * k );
	}
	lpXPoly* exact = malloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpShape* shape = count <= LP_PHYS_MAX_POINTS &&
							 lpXPoly_FromPoints( p, count, 0, exact, (lpXWork*)( exact + 1 ) ) == lp_xBuilt
						 ? lpShape_CreateExact( exact )
						 : NULL;
	lpPhysHull* hull = shape ? lpShape_CreateHull( shape, NULL, NULL ) : NULL;
	free( exact );
	lpShape_Destroy( shape );
	if ( hull == NULL )
	{
		return false;
	}
	memset( h, 0, sizeof( *h ) );
	h->def.q[3] = 1.0, h->def.density = density, h->def.friction = 0.6;
	h->def.pointCount = lpPhys_GetHullVertexCount( hull ), h->def.faceCount = lpPhys_GetHullFaceCount( hull );
	for ( int k = 0; k < h->def.pointCount; ++k )
	{
		lpVec3 v = lpPhys_GetHullPoint( hull, k );
		h->points[3 * k] = v.x, h->points[3 * k + 1] = v.y, h->points[3 * k + 2] = v.z;
	}
	for ( int f = 0, at = 0; f < h->def.faceCount; ++f )
	{
		lpPlane plane = lpPhys_GetHullPlane( hull, f );
		double e[4] = { plane.normal.x, plane.normal.y, plane.normal.z, plane.offset };
		memcpy( h->planes + 4 * f, e, sizeof( e ) );
		h->sizes[f] = (uint8_t)lpPhys_GetHullFace( hull, f, h->indices + at, (int)sizeof( h->indices ) - at );
		at += h->sizes[f];
	}
	lpPhys_DestroyHull( hull );
	h->def.points = h->points, h->def.planes = h->planes, h->def.faceSizes = h->sizes, h->def.indices = h->indices;
	return true;
}

lpIwBodyDef lpIcRock( lpIwBodyDef box, lpIcHull* h, int sides )
{
	double p[3 * 128];
	for ( int k = 0; k < 24 && sides == 0; ++k ) // corner k / 3 moved in along axis k % 3 by 15 to 75% of the half
	{
		for ( int a = 0; a < 3; ++a ) // extent
		{
			double in = a == k % 3 ? 0.15 + 0.1 * ( ( 5 * k + 3 ) % 7 ) : 0.0;
			p[3 * k + a] = ( k / 3 >> a & 1 ? 1.0 : -1.0 ) * box.half[a] * ( 1.0 - in );
		}
	}
	for ( int j = 0; j < 24 && sides < 0; ++j ) // the box's own corners
	{
		p[j] = ( j / 3 >> j % 3 & 1 ? 1.0 : -1.0 ) * box.half[j % 3];
	}
	for ( int k = 0; k < 2 * sides; ++k ) // the prism's
	{
		lpCosSin cs = lpComputeCosSin( 2.0f * LP_PI * (float)( k / 2 ) / (float)sides );
		double v[3] = { box.half[0] * cs.cosine, k & 1 ? box.half[1] : -box.half[1], box.half[0] * cs.sine };
		memcpy( p + 3 * k, v, sizeof( v ) );
	}
	bool made = HullOf( h, p, sides > 0 ? 2 * sides : sides < 0 ? 8 : 24, box.density );
	LP_ASSERT( made );
	h->def.friction = box.friction, h->def.restitution = box.restitution;
	box.shapes = &h->def, box.shapeCount = made ? 1 : 0;
	return box;
}

// Body i's shapes through phys.h, its mass from them; a classed twin's shapes ask the table when its class does
static void AddShapes( lpIcTwin* t, int i )
{
	const lpIwBodyDef* d = t->defs + i;
	lpPhysBody b = t->bodies[i];
	int n = d->empty ? 0 : d->shapeCount > 0 ? d->shapeCount : 1; // empty: no shape (a joint's anchor)
	for ( int k = 0; k < n; ++k )
	{
		const lpIwShapeDef* c = d->shapeCount > 0 ? d->shapes + k : NULL;
		bool asks = t->classOf != NULL && ( t->asks >> t->classOf[i] & 1u );
		uint64_t category = c ? c->category : d->category, mask = c ? c->mask : d->mask; // 0: phys.h's query all
		lpPhysFilter filter = category != 0 ? ( lpPhysFilter ){ category, mask } : lp_physQueryAll;
		lpPhysShapeDef sd = { (float)( c ? c->density : d->density ), (float)( c ? c->friction : d->friction ),
							  (float)( c ? c->restitution : d->restitution ), 0, i, filter, t->hits, asks,
							  (float)( c ? c->rolling : d->rolling ) };
		lpPhysShape s = d->shape == LPK_SHAPE_SPHERE
							? lpPhys_CreateSphereShape( t->phys, b, &sd, ( lpVec3 ){ (float)d->c[0], (float)d->c[1], (float)d->c[2] },
														(float)d->radius )
							: AddBox( t, b, &sd, c ? c->half : d->half, c );
		t->shapes[i] = k == 0 ? s : t->shapes[i];
	}
	if ( d->dynamic )
	{
		lpPhys_UpdateMass( t->phys, b, (float)d->inertiaRadius );
	}
}

int lpIcTwin_Add( lpIcTwin* t, const lpIwBodyDef* d )
{
	if ( t->count == t->capacity )
	{
		t->capacity = t->capacity ? 2 * t->capacity : 64;
		t->bodies = (lpPhysBody*)realloc( t->bodies, (size_t)t->capacity * sizeof( lpPhysBody ) );
		t->defs = (lpIwBodyDef*)realloc( t->defs, (size_t)t->capacity * sizeof( lpIwBodyDef ) );
		t->shapes = (lpPhysShape*)realloc( t->shapes, (size_t)t->capacity * sizeof( lpPhysShape ) );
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
	t->bodies[i] = lpPhys_CreateBody( t->phys, &bd );
	AddShapes( t, i );
	if ( d->dynamic && !t->def.sleep )
	{
		lpPhys_SetSleepThreshold( t->phys, t->bodies[i], 0.0f );
	}
	return i;
}

void lpIcTwin_Recreate( lpIcTwin* t, int body )
{
	LP_ASSERT( t->phys != NULL && t->defs[body].shapeCount <= 1 );
	lpPhys_DestroyShape( t->phys, t->shapes[body] );
	AddShapes( t, body );
}

void lpIcTwin_Reshape( lpIcTwin* t, int body, const lpIwBodyDef* d )
{
	LP_ASSERT( t->phys != NULL && t->defs[body].shapeCount <= 1 && d->shapeCount <= 1 );
	lpPhys_DestroyShape( t->phys, t->shapes[body] );
	t->defs[body] = *d;
	AddShapes( t, body );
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

void lpIcTwin_SetGravityScale( lpIcTwin* t, int body, double scale )
{
	if ( t->world )
	{
		lpIw_SetGravityScale( t->world, body, scale );
		return;
	}
	lpPhys_SetGravityScale( t->phys, t->bodies[body], (float)scale );
}

void lpIcTwin_SetRolling( lpIcTwin* t, int body, double rolling )
{
	if ( t->world )
	{
		lpIw_SetRolling( t->world, body, 0, rolling );
		return;
	}
	lpPhys_SetRollingResistance( t->phys, t->shapes[body], (float)rolling );
}

void lpIcTwin_ApplyForce( lpIcTwin* t, int body, const double f[3], const double point[3] )
{
	if ( t->world )
	{
		lpIw_ApplyForce( t->world, body, f, point, true );
		return;
	}
	lpPhys_ApplyForce( t->phys, t->bodies[body], V( f ), lpToPos( V( point ) ), true );
}

void lpIcTwin_Step( lpIcTwin* t )
{
	if ( t->world )
	{
		lpIw_Step( t->world );
		return;
	}
	for ( int k = 0; k < t->jointCount; ++k ) // link.c's servo: the motor's speed from the angle at the step's start
	{
		const double* m = t->servos[k];
		if ( m[3] < 0 ) // no servo (a hinge's alone has an angle)
		{
			continue;
		}
		double speed = m[1] * ( m[0] - lpPhys_GetHingeAngle( t->phys, t->joints[k] ) ) + m[2];
		speed = speed > m[3] ? m[3] : ( speed < -m[3] ? -m[3] : speed );
		if ( m[3] >= 0 )
		{
			lpPhys_SetHingeMotor( t->phys, t->joints[k], (float)speed );
			lpPhys_SetMotorMaxTorque( t->phys, t->joints[k], (float)m[4] );
		}
	}
	lpPhys_Step( t->phys, 1.0f / (float)t->def.hz, t->def.substeps );
}

double lpIcTwin_MotorTorque( const lpIcTwin* t, int joint )
{
	return t->world ? lpIw_GetMotorTorque( t->world, joint ) : lpPhys_GetHingeMotorTorque( t->phys, t->joints[joint] );
}

void lpIcTwin_JointLoad( const lpIcTwin* t, int joint, double force[3], double torque[3] )
{
	if ( t->world )
	{
		lpIw_GetJointLoad( t->world, joint, force, torque );
		return;
	}
	lpVec3 f, m;
	lpPhys_GetJointLoad( t->phys, t->joints[joint], &f, &m );
	force[0] = f.x, force[1] = f.y, force[2] = f.z, torque[0] = m.x, torque[1] = m.y, torque[2] = m.z;
}

void lpIcTwin_SetBallMotor( lpIcTwin* t, int joint, const double omega[3], double torque )
{
	if ( t->world )
	{
		lpIw_SetBallMotor( t->world, joint, omega, torque );
		return;
	}
	lpPhys_SetBallMotor( t->phys, t->joints[joint], V( omega ) );
	lpPhys_SetMotorMaxTorque( t->phys, t->joints[joint], (float)torque );
}

void lpIcTwin_SetServo( lpIcTwin* t, int joint, double target, double gain, double feed, double top, double torque )
{
	if ( t->world )
	{
		lpIw_SetServo( t->world, joint, target, gain, feed, top, torque );
		return;
	}
	double* m = t->servos[joint];
	m[0] = target, m[1] = gain, m[2] = feed, m[3] = top, m[4] = torque;
}

static lpTransform Frame( const double* p, const double* q )
{
	return ( lpTransform ){ V( p ), { { (float)q[0], (float)q[1], (float)q[2] }, (float)q[3] } };
}

int lpIcTwin_AddJoint( lpIcTwin* t, const lpIwJointDef* d )
{
	if ( t->world )
	{
		return lpIw_AddJoint( t->world, d );
	}
	static const lpPhysJointType types[4] = { lp_physWeld, lp_physHinge, lp_physBall, lp_physRope };
	lpPhysJointDef jd;
	memset( &jd, 0, sizeof( jd ) );
	jd.type = types[d->type], jd.bodyA = t->bodies[d->bodyA], jd.bodyB = t->bodies[d->bodyB];
	jd.frameA = Frame( d->pA, d->qA ), jd.frameB = Frame( d->pB, d->qB );
	jd.hertz = (float)d->hertz, jd.dampingRatio = (float)d->dampingRatio;
	jd.lowerAngle = (float)d->lower, jd.upperAngle = (float)d->upper, jd.enableMotor = d->motor;
	jd.coneAngle = (float)d->cone, jd.length = (float)d->length, jd.collideConnected = d->collide;
	t->joints = (lpPhysJoint*)realloc( t->joints, (size_t)( t->jointCount + 1 ) * sizeof( lpPhysJoint ) );
	t->servos = (double( * )[5])realloc( t->servos, (size_t)( t->jointCount + 1 ) * sizeof( t->servos[0] ) );
	t->servos[t->jointCount][3] = -1;
	t->joints[t->jointCount] = lpPhys_CreateJoint( t->phys, &jd );
	return t->jointCount++;
}

void lpIcTwin_DropShape( lpIcTwin* t, int body )
{
	LP_ASSERT( t->phys != NULL );
	lpPhys_DestroyShape( t->phys, t->shapes[body] );
	lpPhys_UpdateMass( t->phys, t->bodies[body], (float)t->defs[body].inertiaRadius );
}

void lpIcTwin_Joint( const lpIcTwin* t, int joint, lpPhysJoint* out )
{
	*out = t->joints[joint];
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

const lpPhysHull* lpIcTwin_Hull( const lpIcTwin* t, int k )
{
	return k < t->hullCount ? t->hulls[k] : NULL;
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
