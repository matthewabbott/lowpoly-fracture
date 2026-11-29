// SPDX-License-Identifier: MIT

#include "hull_cells.h"
#include "phys_extra.h"
#include "poly.h"
#include "test_geomfuzz.h"
#include "test_macros.h"
#include "test_pattern.h"
#include "whull.h"
#include "xhull.h"
#include "xpoly.h"

#include <float.h>
#include <stdlib.h>

// The face test's tolerance is the gap between two faces where they overlap, wherever the pair lies (not the gap at
// the frame's origin, which for faces 2 degrees from parallel is off by 3.5 cm for every metre to it)
static int TestContactAtOverlap( void )
{
	const lpVec3 at[3] = { { 0.0f, 0.0f, 0.0f }, { 2.0f, 2.0f, 2.0f }, { 100.0f, 50.0f, -100.0f } };
	const float gaps[4] = { 0.0f, 1e-3f, 5e-3f, 0.068f };
	const lpVec3 half = { 0.5f, 0.5f, 0.5f };
	lpQuat tilt = lpMakeQuatFromAxisAngle( (lpVec3){ 0.0f, 0.0f, 1.0f }, 2.0f * LP_PI / 180.0f );
	lpVec3 up = lpRotateVector( tilt, (lpVec3){ 0.0f, 1.0f, 0.0f } );
	for ( int k = 0; k < 3; ++k )
	{
		for ( int g = 0; g < 4; ++g )
		{
			// B's lower face, tilted 2 degrees, with its middle `gap` above the middle of A's upper face
			lpPoly a, b;
			lpPoly_MakeBox( &a, half, (lpTransform){ at[k], lpQuat_identity }, 0 );
			lpVec3 centre = lpAdd( lpAdd( at[k], (lpVec3){ 0.0f, 0.5f + gaps[g], 0.0f } ), lpMulSV( 0.5f, up ) );
			lpPoly_MakeBox( &b, half, (lpTransform){ centre, tilt }, 0 );
			lpShape* sa = lpShape_Create( &a );
			lpShape* sb = lpShape_Create( &b );
			lpContact contact;
			bool shares = lpShape_Contact( sa, sb, 2e-3f, &contact );
			lpShape_Destroy( sa );
			lpShape_Destroy( sb );
			if ( shares != ( gaps[g] <= 1e-3f ) )
			{
				printf( "  faces %.1f mm apart where they overlap, at (%g, %g, %g): shared face %d\n", 1000.0 * (double)gaps[g],
						(double)at[k].x, (double)at[k].y, (double)at[k].z, (int)shares );
				return 1;
			}
		}
	}
	return 0;
}

// ---- physics hulls ----

typedef struct HullTally
{
	int built;
	int refusedOver;   // over the edge limit
	int refusedWithin; // within it
	int maxEdges;
} HullTally;

// The hull from a shape's faces passes Box3D's checks, keeps the shape's vertices, planes and loops in their order, and
// has the shape's own volume and centroid (lpPoly_ComputeMass of the same floats), to what rounding leaves open: float
// vertices lie off their face's plane by about an ulp of the farthest coordinate L, so two triangulations of the same
// faces differ by up to FLT_EPSILON * area * L
static int CheckHullFromFaces( const lpShape* shape, HullTally* tally )
{
	lpPhysHull* hull = lpShape_CreateHullFromFaces( shape );
	int edges = shape->vertexCount + shape->faceCount - 2;
	tally->maxEdges = edges > tally->maxEdges ? edges : tally->maxEdges;
	if ( hull == NULL )
	{
		tally->refusedOver += edges > LP_PHYS_MAX_HULL_EDGES ? 1 : 0;
		tally->refusedWithin += edges > LP_PHYS_MAX_HULL_EDGES ? 0 : 1;
		return 0;
	}
	ENSURE( lpPhys_IsValidHull( hull ) );
	ENSURE( lpPhys_GetHullVertexCount( hull ) == shape->vertexCount );
	ENSURE( lpPhys_GetHullFaceCount( hull ) == shape->faceCount );
	for ( int i = 0; i < shape->vertexCount; ++i )
	{
		lpVec3 p = lpPhys_GetHullPoint( hull, i );
		ENSURE( memcmp( &p, shape->vertices + i, sizeof( p ) ) == 0 );
	}
	double area = 0.0;
	for ( int i = 0; i < shape->faceCount; ++i )
	{
		const lpFace* face = shape->faces + i;
		lpPlane plane = lpPhys_GetHullPlane( hull, i );
		ENSURE( memcmp( &plane, &face->plane, sizeof( plane ) ) == 0 );
		uint8_t loop[LP_POLY_MAX_VERTICES];
		ENSURE( lpPhys_GetHullFace( hull, i, loop, LP_POLY_MAX_VERTICES ) == face->count );
		ENSURE( memcmp( loop, shape->indices + face->first, face->count ) == 0 );
		area += lpShape_FaceArea( shape, i, NULL );
	}
	lpVec3 c;
	double volume = lpPhys_GetHullVolume( hull, &c );
	lpVec3 far = lpMax( lpAbs( shape->bounds.lowerBound ), lpAbs( shape->bounds.upperBound ) );
	double rounding = FLT_EPSILON * area * lpMaxFloat( far.x, lpMaxFloat( far.y, far.z ) );
	ENSURE_NEAR( volume, shape->volume, 1e-5 * shape->volume + rounding );
	ENSURE_NEAR( lpDistance( c, shape->centroid ), 0.0, 1e-5 * ( shape->radius + lpLength( c ) ) );
	tally->built += 1;
	lpPhys_DestroyHull( hull );
	return 0;
}

// A prism of n sides round the y axis: 2n vertices, n + 2 faces, 3n edges
static void MakePrism( lpPoly* poly, int n, float radius, float height )
{
	for ( int i = 0; i < n; ++i )
	{
		lpCosSin cs = lpComputeCosSin( 2.0f * LP_PI * (float)i / (float)n );
		poly->vertices[i] = (lpVec3){ radius * cs.cosine, -0.5f * height, radius * cs.sine };
		poly->vertices[n + i] = (lpVec3){ radius * cs.cosine, 0.5f * height, radius * cs.sine };
	}
	poly->vertexCount = 2 * n;
	int count = 0;
	for ( int f = 0; f < n + 2; ++f )
	{
		lpFace* face = poly->faces + f;
		face->first = (uint16_t)count;
		face->material = 0;
		face->tag = LP_TAG_EXTERIOR;
		if ( f < n ) // side f, from angle f to f + 1, outward
		{
			int g = ( f + 1 ) % n;
			poly->indices[count + 0] = (uint8_t)f;
			poly->indices[count + 1] = (uint8_t)( n + f );
			poly->indices[count + 2] = (uint8_t)( n + g );
			poly->indices[count + 3] = (uint8_t)g;
			face->count = 4;
			lpVec3 a = poly->vertices[f], b = poly->vertices[g];
			lpVec3 normal = lpNormalize( (lpVec3){ a.x + b.x, 0.0f, a.z + b.z } );
			face->plane = (lpPlane){ normal, lpDot( normal, a ) };
		}
		else // the bottom runs with the angle seen from below, the top against it seen from above
		{
			bool top = f == n + 1;
			for ( int k = 0; k < n; ++k )
			{
				poly->indices[count + k] = (uint8_t)( top ? n + ( n - 1 - k ) : k );
			}
			face->count = (uint8_t)n;
			face->plane = (lpPlane){ { 0.0f, top ? 1.0f : -1.0f, 0.0f }, 0.5f * height };
		}
		count += face->count;
	}
	poly->faceCount = n + 2;
	poly->indexCount = count;
}

// lpPhys_CreateHullFromFaces's input, the loops back to back
typedef struct FaceArrays
{
	lpVec3 points[LP_POLY_MAX_VERTICES];
	lpPlane planes[LP_POLY_MAX_FACES];
	uint8_t sizes[LP_POLY_MAX_FACES];
	uint8_t indices[LP_POLY_MAX_INDICES];
	int pointCount, faceCount;
} FaceArrays;

static void GetFaceArrays( const lpPoly* poly, FaceArrays* a )
{
	memcpy( a->points, poly->vertices, sizeof( lpVec3 ) * (size_t)poly->vertexCount );
	a->pointCount = poly->vertexCount;
	a->faceCount = poly->faceCount;
	int count = 0;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		a->planes[f] = poly->faces[f].plane;
		a->sizes[f] = poly->faces[f].count;
		memcpy( a->indices + count, poly->indices + poly->faces[f].first, poly->faces[f].count );
		count += poly->faces[f].count;
	}
}

// True if the backend builds a hull from the arrays (which it then destroys)
static bool BuildsHull( const FaceArrays* a )
{
	lpPhysHull* hull =
		lpPhys_CreateHullFromFaces( a->points, a->pointCount, a->planes, a->sizes, a->faceCount, a->indices );
	bool valid = hull != NULL && lpPhys_IsValidHull( hull );
	if ( hull != NULL )
	{
		lpPhys_DestroyHull( hull );
	}
	return valid;
}

static void ReverseLoop( uint8_t* loop, int count )
{
	for ( int i = 0; i < count / 2; ++i )
	{
		uint8_t t = loop[i];
		loop[i] = loop[count - 1 - i];
		loop[count - 1 - i] = t;
	}
}

// The physics hull built from a shape's faces (the Box3D patch b3CreateHullFromFaces): on boxes, prisms, random point
// clouds made exact and boxes cut by random planes (as fracture cells are) it passes Box3D's own checks, keeps the
// shape's vertices, planes and loops, and has its volume and centroid; bad input (open, a flipped face, inside out, a
// plane facing in, an index out of range, a point on no face, two cones meeting at points, over the edge limit) is
// refused
static int TestHullFromFaces( void )
{
	HullTally tally = { 0 };
	lpRandom rng;
	lpRandom_Seed( &rng, 0xC4ull, 1 );
	lpPoly* polys = malloc( 2 * sizeof( lpPoly ) );

	// Boxes, turned and moved
	for ( int trial = 0; trial < 50; ++trial )
	{
		lpVec3 h, axis;
		lpTransform t;
		h.x = lpRandom_Range( &rng, 0.01f, 2.0f ); // one draw per statement (determinism rule 13)
		h.y = lpRandom_Range( &rng, 0.01f, 2.0f );
		h.z = lpRandom_Range( &rng, 0.01f, 2.0f );
		t.p.x = lpRandom_Range( &rng, -30.0f, 30.0f );
		t.p.y = lpRandom_Range( &rng, 0.0f, 20.0f );
		t.p.z = lpRandom_Range( &rng, -30.0f, 30.0f );
		axis.x = lpRandom_Range( &rng, -1.0f, 1.0f );
		axis.y = lpRandom_Range( &rng, -1.0f, 1.0f );
		axis.z = 0.5f;
		t.q = lpMakeQuatFromAxisAngle( lpNormalize( axis ), lpRandom_Range( &rng, -LP_PI, LP_PI ) );
		lpPoly_MakeBox( polys, h, t, 0 );
		lpShape* shape = lpShape_Create( polys );
		ENSURE( CheckHullFromFaces( shape, &tally ) == 0 );
		lpShape_Destroy( shape );
	}
	ENSURE( tally.built == 50 );

	// Prisms up to the edge limit, and one over it
	memset( &tally, 0, sizeof( tally ) );
	for ( int n = 3; n <= 43; ++n )
	{
		MakePrism( polys, n, 0.5f, 0.3f );
		lpShape* shape = lpShape_Create( polys );
		ENSURE( CheckHullFromFaces( shape, &tally ) == 0 );
		lpShape_Destroy( shape );
	}
	ENSURE( tally.built == 40 && tally.refusedOver == 1 && tally.maxEdges == 129 );

	// Random point clouds, made exact as authored parts are
	memset( &tally, 0, sizeof( tally ) );
	for ( int trial = 0; trial < 400; ++trial )
	{
		lpVec3 points[64];
		int count = 4 + (int)( lpRandom_Next( &rng ) % 60u );
		float scale = lpRandom_Range( &rng, 0.02f, 3.0f );
		for ( int i = 0; i < count; ++i )
		{
			points[i].x = scale * lpRandom_Range( &rng, -1.0f, 1.0f );
			points[i].y = scale * lpRandom_Range( &rng, -0.5f, 0.5f );
			points[i].z = scale * lpRandom_Range( &rng, -0.8f, 0.8f );
		}
		lpShape* shape = ExactShape( points, count, 0 );
		ENSURE( shape == NULL || CheckHullFromFaces( shape, &tally ) == 0 );
		if ( shape != NULL )
		{
			lpShape_Destroy( shape );
		}
	}
	ENSURE( tally.built > 300 && tally.refusedWithin == 0 );

	// Boxes cut by random planes (the exact clip's topology and planes, as fracture cells have them)
	memset( &tally, 0, sizeof( tally ) );
	lpXPoly* cut = malloc( 2 * sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpXWork* cutWork = (lpXWork*)( cut + 2 );
	for ( int trial = 0; trial < 400; ++trial )
	{
		lpVec3 h;
		h.x = lpRandom_Range( &rng, 0.05f, 1.0f );
		h.y = lpRandom_Range( &rng, 0.05f, 1.0f );
		h.z = lpRandom_Range( &rng, 0.05f, 1.0f );
		lpTransform t = { { lpRandom_Range( &rng, -20.0f, 20.0f ), 0.0f, 0.0f }, lpQuat_identity };
		lpXPoly* box = cut;
		lpXPoly* next = cut + 1;
		ENSURE( lpXPoly_MakeBox( h, t, 0, box, cutWork ) == lp_xBuilt );
		int cuts = 1 + trial % 24;
		for ( int k = 0; k < cuts; ++k )
		{
			lpVec3 n = lpNormalize( FuzzBox( &rng ) );
			float reach = 0.6f * lpRandom_Range( &rng, 0.0f, 1.0f ) * lpMinFloat( h.x, lpMinFloat( h.y, h.z ) );
			lpVec3 on = lpAdd( t.p, lpMulSV( reach, n ) );
			int32_t g[3];
			lpIPlane plane;
			if ( lpGeom_GridPoint( on.x, on.y, on.z, g ) && lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, g, &plane, NULL ) &&
				 lpXPoly_Clip( box, &plane, 1, k, next ) == lp_clipCut )
			{
				lpXPoly* swap = box;
				box = next;
				next = swap;
			}
		}
		lpShape* shape = lpShape_CreateExact( box );
		ENSURE( shape != NULL && CheckHullFromFaces( shape, &tally ) == 0 );
		lpShape_Destroy( shape );
	}
	free( cut );
	ENSURE( tally.built > 350 && tally.refusedWithin == 0 );

	// Bad input is refused: a box's arrays, spoilt one way at a time
	FaceArrays* good = malloc( 2 * sizeof( FaceArrays ) );
	FaceArrays* bad = good + 1;
	lpVec3 axis = lpNormalize( (lpVec3){ 1.0f, 2.0f, 3.0f } );
	lpTransform t = { { 1.0f, 2.0f, 3.0f }, lpMakeQuatFromAxisAngle( axis, 0.7f ) };
	lpPoly_MakeBox( polys, (lpVec3){ 0.5f, 0.4f, 0.3f }, t, 0 );
	GetFaceArrays( polys, good );
	ENSURE( BuildsHull( good ) );

	*bad = *good; // open: a face missing
	bad->faceCount = 5;
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // a face flipped
	ReverseLoop( bad->indices, 4 );
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // inside out: every loop reversed
	for ( int f = 0; f < 6; ++f )
	{
		ReverseLoop( bad->indices + 4 * f, 4 );
	}
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // a plane facing in: the centroid is in front of it
	bad->planes[2] = (lpPlane){ lpNeg( good->planes[2].normal ), -good->planes[2].offset };
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // an index out of range
	bad->indices[5] = 8;
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // a point on no face
	bad->points[8] = (lpVec3){ 1.0f, 2.0f, 3.0f };
	bad->pointCount = 9;
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // a loop that comes back to a point (an edge of no length)
	bad->indices[1] = bad->indices[0];
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // a point that is not a number
	bad->points[3].y = NAN;
	ENSURE( BuildsHull( bad ) == false );

	*bad = *good; // a plane that is not of unit length
	bad->planes[0].normal = lpMulSV( 1.01f, bad->planes[0].normal );
	ENSURE( BuildsHull( bad ) == false );

	// Two copies of the box sharing two opposite corners and nothing else: closed, oriented, Euler's formula holds (14
	// points, 24 edges, 12 faces), and the geometry passes (twice the volume, the same centroid), but two fans meet at
	// each shared corner
	*bad = *good;
	for ( int i = 1; i < 7; ++i )
	{
		bad->points[7 + i] = good->points[i];
	}
	for ( int k = 0; k < 24; ++k )
	{
		uint8_t i = good->indices[k];
		bad->indices[24 + k] = i == 0 || i == 7 ? i : (uint8_t)( 7 + i );
	}
	for ( int f = 0; f < 6; ++f )
	{
		bad->planes[6 + f] = good->planes[f];
		bad->sizes[6 + f] = 4;
	}
	bad->pointCount = 14;
	bad->faceCount = 12;
	ENSURE( BuildsHull( bad ) == false );

	// Over the edge limit: a prism of 43 sides has 129 edges (quickhull refuses it too); 42 sides, 126 edges, is built
	MakePrism( polys, 43, 0.5f, 0.3f );
	GetFaceArrays( polys, bad );
	ENSURE( BuildsHull( bad ) == false );
	MakePrism( polys, 42, 0.5f, 0.3f );
	GetFaceArrays( polys, bad );
	ENSURE( BuildsHull( bad ) );

	free( good );
	free( polys );
	return 0;
}

// 10^x for x <= 0 (1 for x > 0), by repeated multiplication (no libm: the same shapes everywhere)
static float ThinPow10( float x )
{
	float r = 1.0f;
	float steps = -x * 32.0f; // 10^(-1/32) a step
	int n = (int)steps;
	for ( int i = 0; i < n; ++i )
	{
		r *= 0.93057204f;
	}
	return r;
}

static lpQuat ThinRandomQuat( lpRandom* rng )
{
	float x = lpRandom_Range( rng, -1.0f, 1.0f );
	float y = lpRandom_Range( rng, -1.0f, 1.0f );
	float z = lpRandom_Range( rng, -1.0f, 1.0f );
	float a = lpRandom_Range( rng, 0.0f, 3.1f );
	lpVec3 axis = { x, y, z };
	if ( lpLength( axis ) < 0.1f )
	{
		axis = (lpVec3){ 0.0f, 1.0f, 0.0f };
	}
	return lpMakeQuatFromAxisAngle( lpNormalize( axis ), a );
}

// ---- a piece's physics hull from its own faces (whull.h) ----

static bool HullHasPoint( const lpPhysHull* hull, lpVec3 p, float tolerance )
{
	for ( int v = 0; v < lpPhys_GetHullVertexCount( hull ); ++v )
	{
		if ( lpDistance( lpPhys_GetHullPoint( hull, v ), p ) <= tolerance )
		{
			return true;
		}
	}
	return false;
}

// How many of a cube's 26 directions (faces, edges, corners) have points[index] as their support point
static int SupportsOf( const lpVec3* points, int count, int index )
{
	int supports = 0;
	for ( int direction = 0; direction < 27; ++direction )
	{
		lpVec3 d = { (float)( direction % 3 - 1 ), (float)( direction / 3 % 3 - 1 ), (float)( direction / 9 - 1 ) };
		int best = 0;
		for ( int i = 1; i < count; ++i )
		{
			best = lpDot( d, points[i] ) > lpDot( d, points[best] ) ? i : best;
		}
		supports += direction != 13 && best == index ? 1 : 0;
	}
	return supports;
}

// Whether a tetrahedron's corners, in some order a, b, c, d, span the shape's vertices: each within |ab| of a, within
// c's distance of the line ab, and within d's distance of the plane abc (slack: a millionth of |ab|, for the floats)
static bool SpannedBySimplex( const lpPhysHull* hull, const lpShape* shape )
{
	for ( int order = 0; order < 24; ++order )
	{
		int rest[4] = { 0, 1, 2, 3 }, pick[4];
		for ( int k = 0, code = order; k < 4; ++k )
		{
			int slot = code % ( 4 - k );
			code /= 4 - k;
			pick[k] = rest[slot];
			rest[slot] = rest[3 - k];
		}
		lpVec3 a = lpPhys_GetHullPoint( hull, pick[0] );
		lpVec3 edge = lpSub( lpPhys_GetHullPoint( hull, pick[1] ), a );
		lpVec3 normal = lpCross( edge, lpSub( lpPhys_GetHullPoint( hull, pick[2] ), a ) );
		float slack = 1e-6f * lpLength( edge );
		float line = lpLength( normal ) / lpLength( edge );
		float plane = fabsf( lpDot( lpNormalize( normal ), lpSub( lpPhys_GetHullPoint( hull, pick[3] ), a ) ) );
		bool spans = true;
		for ( int v = 0; v < shape->vertexCount && spans; ++v )
		{
			lpVec3 offset = lpSub( shape->vertices[v], a );
			spans = lpLength( offset ) <= lpLength( edge ) + slack &&
					lpLength( lpCross( edge, offset ) ) / lpLength( edge ) <= line + slack &&
					fabsf( lpDot( lpNormalize( normal ), offset ) ) <= plane + slack;
		}
		if ( spans )
		{
			return true;
		}
	}
	return false;
}

// lpShape_CreateHullWelded. From its own faces when they fit: a box as it is, and a box with a corner cut 4 um deep
// (three vertices where one was) with those welded into one, and a corner cut by a sliver whose welded face goes and
// takes the vertex it leaves on two faces; a needle within the losses allowed, and a flat box no shape. The reduced
// hull when they do not: cells that once had no hull (hull_cells.h) each get one of at most 128 edges holding all but
// a thousandth of the cell, and a prism of 43 sides too. And the reduced hull keeps what a fixed set of directions
// would miss: the apex of a low pyramid, and of a shallow cap on a block, which none of a cube's 26 directions reaches.
// With room for four points only, the reduced hull is its starting simplex, which spans the vertices
// (SpannedBySimplex) of clouds of every aspect, turn and place
static int TestWeldedHull( void )
{
	lpXPoly* exact = malloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpXWork* work = (lpXWork*)( exact + 1 );
	lpPoly* poly = malloc( sizeof( lpPoly ) );
	lpHullReport r;

	// A box
	lpVec3 axis = lpNormalize( (lpVec3){ 1.0f, 2.0f, 3.0f } );
	lpTransform t = { { 1.0f, 2.0f, 3.0f }, lpMakeQuatFromAxisAngle( axis, 0.7f ) };
	lpPoly_MakeBox( poly, (lpVec3){ 0.5f, 0.4f, 0.3f }, t, 0 );
	lpShape* shape = lpShape_Create( poly );
	lpPhysHull* hull = lpShape_CreateHullWelded( shape, &r );
	ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
	ENSURE( r.path == lp_hullPathFaces && r.welded == false && r.vertexCount == 8 && r.faceCount == 6 && r.edgeCount == 12 );
	ENSURE_REL( r.volume, shape->volume, 1e-5 );
	lpPhys_DestroyHull( hull );
	lpShape_Destroy( shape );

	// A box with one corner cut off a quarter of a grid unit deep (4 um)
	const int32_t h = 32768;
	lpIPlane cut[7] = { { { 1, 0, 0 }, h }, { { -1, 0, 0 }, h }, { { 0, 1, 0 }, h },		  { { 0, -1, 0 }, h },
						{ { 0, 0, 1 }, h }, { { 0, 0, -1 }, h }, { { 4, 4, 5 }, 13 * h - 1 } };
	ENSURE( lpXPoly_FromPlanes( cut, NULL, NULL, 7, exact, work ) == lp_xBuilt );
	shape = lpShape_CreateExact( exact );
	ENSURE( shape != NULL && shape->vertexCount == 10 && shape->faceCount == 7 );
	bool welded = true;
	hull = lpShape_CreateHullFaces( shape, 0.0f, &welded ); // as they are: the cluster goes in
	ENSURE( hull != NULL && welded == false && lpPhys_GetHullVertexCount( hull ) == 10 && lpPhys_GetHullFaceCount( hull ) == 7 );
	lpPhys_DestroyHull( hull );
	hull = lpShape_CreateHullWelded( shape, &r );
	ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
	ENSURE( r.path == lp_hullPathFaces && r.welded && r.vertexCount == 8 && r.faceCount == 6 && r.edgeCount == 12 );
	// the vertex that stands for the three is a quarter of a unit off the faces the other two were on
	ENSURE( r.offPlane > 2e-6f && r.offPlane < LP_HULL_WELD_PLANE );
	ENSURE( r.outside < 1e-6f && r.cut < LP_HULL_WELD_PLANE );
	ENSURE_REL( r.volume, shape->volume, 1e-5 );
	lpPhys_DestroyHull( hull );
	lpShape_Destroy( shape );

	// A corner cut by a sliver, half a unit along x and y and 1000 down z, and the opposite corner cut off square (a
	// triangle that stays): the weld drops the sliver's triangle, and its far vertex, left on two faces only, goes too
	lpIPlane sliver[8];
	memcpy( sliver, cut, 6 * sizeof( lpIPlane ) );
	sliver[6] = (lpIPlane){ { 2000, 2000, 1 }, 2 * 2000 * (int64_t)h - 1000 + h };
	sliver[7] = (lpIPlane){ { -1, -1, -1 }, 3 * h - 16384 };
	ENSURE( lpXPoly_FromPlanes( sliver, NULL, NULL, 8, exact, work ) == lp_xBuilt );
	shape = lpShape_CreateExact( exact );
	ENSURE( shape != NULL && shape->vertexCount == 12 && shape->faceCount == 8 );
	hull = lpShape_CreateHullFaces( shape, 0.0f, &welded ); // as they are
	ENSURE( hull != NULL && welded == false );
	ENSURE( lpPhys_GetHullVertexCount( hull ) == 12 && lpPhys_GetHullFaceCount( hull ) == 8 );
	lpPhys_DestroyHull( hull );
	hull = lpShape_CreateHullWelded( shape, &r );
	ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
	ENSURE( r.path == lp_hullPathFaces && r.welded && r.vertexCount == 10 && r.faceCount == 7 && r.edgeCount == 15 );
	ENSURE_REL( r.volume, shape->volume, 1e-5 );
	lpPhys_DestroyHull( hull );
	lpShape_Destroy( shape );

	// A needle of 12 sides, 0.4 mm across and half a metre long, turned: a hull within LP_HULL_WELD_LOSS of it, and its
	// reduced hull within LP_HULL_REDUCED_LOSS (where welding its ends, or joining faces, would cost more)
	lpVec3 needle[24];
	for ( int i = 0; i < 12; ++i )
	{
		lpCosSin cs = lpComputeCosSin( 2.0f * LP_PI * (float)i / 12.0f );
		needle[2 * i] = lpRotateVector( t.q, (lpVec3){ 2e-4f * cs.cosine, -0.25f, 2e-4f * cs.sine } );
		needle[2 * i + 1] = lpRotateVector( t.q, (lpVec3){ 2e-4f * cs.cosine, 0.25f, 2e-4f * cs.sine } );
	}
	shape = ExactShape( needle, 24, 0 );
	ENSURE( shape != NULL && lpShape_IsThin( shape ) == false );
	hull = lpShape_CreateHullWelded( shape, &r );
	ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
	ENSURE( fabsf( r.volume - shape->volume ) <= LP_HULL_WELD_LOSS * shape->volume );
	lpPhys_DestroyHull( hull );
	hull = lpShape_CreateHullReduced( shape, LP_HULL_MAX_POINTS );
	ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
	ENSURE( fabsf( lpPhys_GetHullVolume( hull, NULL ) - shape->volume ) <= LP_HULL_REDUCED_LOSS * shape->volume );
	lpPhys_DestroyHull( hull );
	lpShape_Destroy( shape );

	// A flat box has no volume: no shape
	lpPoly_MakeBox( poly, (lpVec3){ 0.5f, 0.4f, 0.0f }, lpTransform_identity, 0 );
	ENSURE( lpShape_Create( poly ) == NULL );

	// The five cells that had no hull
	for ( int k = 0; k < (int)( sizeof( s_hullCells ) / sizeof( s_hullCells[0] ) ); ++k )
	{
		const HullCell* cell = s_hullCells + k;
		ENSURE( lpXPoly_FromPlanes( cell->planes, NULL, NULL, cell->faceCount, exact, work ) == lp_xBuilt );
		shape = lpShape_CreateExact( exact );
		ENSURE( shape != NULL && shape->vertexCount == cell->vertexCount && shape->faceCount == cell->faceCount );
		ENSURE_REL( shape->volume, cell->volume, 1e-5 );
		int edges = shape->vertexCount + shape->faceCount - 2;
		ENSURE( edges > LP_PHYS_MAX_HULL_EDGES );
		ENSURE( lpShape_CreateHullFaces( shape, LP_HULL_WELD, NULL ) == NULL ); // welded they are still too many
		hull = lpShape_CreateHullWelded( shape, &r );
		ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
		ENSURE( r.path == lp_hullPathReduced && r.edgeCount <= LP_PHYS_MAX_HULL_EDGES );
		ENSURE( r.volume <= shape->volume * 1.00001f && r.volume > 0.999f * shape->volume );
		ENSURE( r.cut < 2.5e-3f && r.offPlane <= LP_HULL_WELD && r.outside < 1e-5f );
		// The first forty points by themselves: what always fits
		lpHullReport floor;
		lpPhysHull* least = lpShape_CreateHullReduced( shape, LP_HULL_REDUCED_POINTS );
		ENSURE( least != NULL && lpPhys_IsValidHull( least ) );
		lpPhysHull_Measure( least, shape, &floor );
		ENSURE( floor.vertexCount <= LP_HULL_REDUCED_POINTS && floor.edgeCount <= 3 * LP_HULL_REDUCED_POINTS - 6 );
		ENSURE( floor.volume <= r.volume * 1.00001f && floor.volume > 0.99f * shape->volume );
		lpPhys_DestroyHull( least );
		lpPhys_DestroyHull( hull );
		lpShape_Destroy( shape );
	}

	// A prism of 43 sides: 129 edges
	MakePrism( poly, 43, 0.5f, 0.3f );
	shape = lpShape_Create( poly );
	ENSURE( lpShape_CreateHullFaces( shape, LP_HULL_WELD, NULL ) == NULL );
	hull = lpShape_CreateHullWelded( shape, &r );
	ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
	ENSURE( r.path == lp_hullPathReduced && r.edgeCount <= LP_PHYS_MAX_HULL_EDGES );
	ENSURE( r.volume <= shape->volume * 1.00001f && r.volume > 0.99f * shape->volume );
	lpPhys_DestroyHull( hull );
	lpShape_Destroy( shape );

	// A low pyramid (base 1 m, 1 cm high), its base's normal 18.8 degrees from the nearest of the 26 directions, and
	// the same apex over the top of a block
	lpVec3 normal = lpNormalize( (lpVec3){ 0.36f, 0.48f, 0.8f } );
	lpVec3 u = lpNormalize( lpCross( normal, (lpVec3){ 0.0f, 1.0f, 0.0f } ) );
	lpVec3 v = lpCross( normal, u );
	lpVec3 centre = { 2.0f, 1.0f, -3.0f };
	for ( int block = 0; block < 2; ++block )
	{
		lpVec3 points[9];
		int count = 0;
		for ( int corner = 0; corner < 4; ++corner )
		{
			lpVec3 p = lpAdd( centre, lpAdd( lpMulSV( corner & 1 ? 0.5f : -0.5f, u ), lpMulSV( corner & 2 ? 0.5f : -0.5f, v ) ) );
			points[count++] = p;
			if ( block == 1 )
			{
				points[count++] = lpSub( p, normal ); // the block's far side, a metre down
			}
		}
		int apex = count;
		points[count++] = lpAdd( centre, lpMulSV( 0.01f, normal ) );
		ENSURE( SupportsOf( points, count, apex ) == 0 ); // no fixed direction finds it
		shape = ExactShape( points, count, 0 );
		ENSURE( shape != NULL && lpShape_IsThin( shape ) == false );
		hull = lpShape_CreateHullReduced( shape, LP_HULL_MAX_POINTS );
		ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
		lpPhysHull_Measure( hull, shape, &r );
		ENSURE( r.vertexCount == count && r.edgeCount == ( block == 1 ? 16 : 8 ) && r.edgeCount <= LP_PHYS_MAX_HULL_EDGES );
		ENSURE( HullHasPoint( hull, points[apex], 3e-5f ) );
		ENSURE_REL( r.volume, shape->volume, 1e-3 );
		lpPhys_DestroyHull( hull );
		lpShape_Destroy( shape );
	}

	lpRandom rng;
	lpRandom_Seed( &rng, 0x5EED5ull, 4 );
	for ( int cloud = 0; cloud < 400; ++cloud )
	{
		lpVec3 extent, points[12];
		extent.x = ThinPow10( lpRandom_Range( &rng, -2.0f, 0.5f ) ); // one draw per statement
		extent.y = ThinPow10( lpRandom_Range( &rng, -2.0f, 0.5f ) );
		extent.z = ThinPow10( lpRandom_Range( &rng, -2.0f, 0.5f ) );
		lpQuat turn = ThinRandomQuat( &rng );
		float distance = lpRandom_Range( &rng, 0.0f, 60.0f );
		lpVec3 place = lpMulSV( distance, FuzzDirection( &rng ) );
		for ( int k = 0; k < 12; ++k )
		{
			lpVec3 p = FuzzBox( &rng );
			p = (lpVec3){ p.x * extent.x, p.y * extent.y, p.z * extent.z };
			points[k] = lpAdd( place, lpRotateVector( turn, p ) );
		}
		shape = ExactShape( points, 12, 0 );
		ENSURE( shape != NULL );
		hull = lpShape_CreateHullReduced( shape, 4 );
		ENSURE( hull != NULL && lpPhys_GetHullVertexCount( hull ) == 4 && SpannedBySimplex( hull, shape ) );
		lpPhys_DestroyHull( hull );
		lpShape_Destroy( shape );
	}

	// Plates: a 40-gon 0.3 mm thick, square to the axes (its rim faces have no z), keeps by the reduced step alone every
	// vertex farther out than the weld; one 0.05 mm thick is thin, so it gets no hull and says so
	for ( int plate = 0; plate < 2; ++plate )
	{
		lpVec3 rim[80];
		for ( int i = 0; i < 40; ++i )
		{
			lpCosSin cs = lpComputeCosSin( 2.0f * LP_PI * (float)i / 40.0f );
			rim[2 * i] = (lpVec3){ 3.0f + 0.4f * cs.cosine, 1.0f + 0.4f * cs.sine, 2.0f };
			rim[2 * i + 1] = (lpVec3){ rim[2 * i].x, rim[2 * i].y, 2.0f + ( plate == 0 ? 3e-4f : 5e-5f ) };
		}
		shape = ExactShape( rim, 80, 0 );
		ENSURE( shape != NULL && lpShape_IsThin( shape ) == ( plate == 1 ) );
		if ( plate == 0 )
		{
			hull = lpShape_CreateHullReduced( shape, LP_HULL_MAX_POINTS );
			ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
			lpPhysHull_Measure( hull, shape, &r );
			ENSURE( r.edgeCount <= LP_PHYS_MAX_HULL_EDGES && r.cut <= 2.0f * LP_HULL_WELD );
			lpPhys_DestroyHull( hull );
		}
		else
		{
			ENSURE( lpShape_CreateHullWelded( shape, &r ) == NULL && r.path == lp_hullPathNone );
		}
		lpShape_Destroy( shape );
	}

	free( poly );
	free( exact );
	return 0;
}

// Box3D's GJK on two solids 0.75 m apart whose Minkowski difference has a flat face (a parallelogram): it returned 0
// in one order (a flat tetrahedron taken as holding the origin) and 0.748 in the other (extern/box3d/PATCHES.md).
// Found by the weld test's fuzz, one pair in four million; both orders and both moved to the origin give the gap.
static int TestGjkFlatTetrahedron( void )
{
	static const lpVec3 a[8] = {
		{ 48.1461945f, -5.39223099f, 5.56448364f }, { 48.1461945f, -5.48885012f, 5.37347412f },
		{ 48.2319832f, -5.21495056f, 5.56448364f }, { 48.2972221f, -5.21495056f, 5.29795933f },
		{ 48.1461945f, -5.4249773f, 5.56448364f },	{ 48.1461945f, -5.52048206f, 5.37347412f },
		{ 48.2479248f, -5.21495056f, 5.56448364f }, { 48.3145752f, -5.21495056f, 5.28928328f } };
	static const lpVec3 b[8] = {
		{ 48.9903717f, -5.92553711f, 4.7203064f }, { 48.9903717f, -5.92553711f, 4.9513855f },
		{ 48.9903717f, -5.83724976f, 4.7203064f }, { 48.9903717f, -5.83724976f, 4.9513855f },
		{ 48.5924873f, -5.92553711f, 4.7203064f }, { 48.7644958f, -5.92553711f, 5.06432343f },
		{ 48.5842094f, -5.83724976f, 4.7203064f }, { 48.7578735f, -5.83724976f, 5.06763411f } };
	lpVec3 a0[8], b0[8];
	for ( int i = 0; i < 8; ++i )
	{
		a0[i] = lpSub( a[i], a[0] );
		b0[i] = lpSub( b[i], a[0] );
	}
	float d[4] = { lpPhys_HullDistance( a, 8, b, 8 ), lpPhys_HullDistance( b, 8, a, 8 ), lpPhys_HullDistance( a0, 8, b0, 8 ),
				   lpPhys_HullDistance( b0, 8, a0, 8 ) };
	for ( int i = 0; i < 4; ++i )
	{
		ENSURE_NEAR( d[i], 0.7484, 1e-3 );
	}
	return 0;
}

int PolyTest( void )
{
	RUN_TEST( TestContactAtOverlap, MECHANISM );
	RUN_TEST( TestHullFromFaces, MECHANISM );
	RUN_TEST( TestWeldedHull, MECHANISM );
	RUN_TEST( TestGjkFlatTetrahedron, MECHANISM );
	return 0;
}
