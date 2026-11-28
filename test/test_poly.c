// SPDX-License-Identifier: MIT

#include "hull_cells.h"
#include "poly.h"
#include "test_macros.h"
#include "test_quick.h"
#include "test_sim.h"
#include "whull.h"
#include "xhull.h"
#include "xpoly.h"

#include <float.h>
#include <stdlib.h>

static int TestBox( void )
{
	lpPoly poly;
	lpPoly_MakeBox( &poly, (lpVec3){ 1.0f, 0.5f, 0.25f }, lpTransform_identity, 0 );
	ENSURE( lpPoly_IsValid( &poly, 1e-4f ) );
	float volume;
	lpVec3 centroid;
	lpPoly_ComputeMass( &poly, &volume, &centroid );
	ENSURE_NEAR( volume, 1.0f, 1e-5f );
	ENSURE_NEAR( lpLength( centroid ), 0.0f, 1e-5f );
	return 0;
}

static int TestContactArea( void )
{
	lpPoly a, b;
	lpPoly_MakeBox( &a, (lpVec3){ 0.5f, 0.5f, 0.5f }, lpTransform_identity, 0 );
	lpPoly_MakeBox( &b, (lpVec3){ 0.5f, 0.25f, 0.5f }, (lpTransform){ { 1.0f, 0.1f, 0.0f }, lpQuat_identity }, 0 );
	lpShape* sa = lpShape_Create( &a );
	lpShape* sb = lpShape_Create( &b );
	lpContact contact;
	ENSURE( lpShape_Contact( sa, sb, 1e-3f, &contact ) );
	ENSURE_NEAR( contact.area, 0.5f, 1e-4f );
	ENSURE_NEAR( contact.centroid.x, 0.5f, 1e-5f );
	ENSURE_NEAR( contact.centroid.y, 0.1f, 1e-5f );
	ENSURE_NEAR( contact.normal.x, 1.0f, 1e-5f );
	// the patch is 0.5 tall (y) and 1 deep (z): half-extents 0.25 and 0.5 in some order
	ENSURE_NEAR( contact.h1 + contact.h2, 0.75f, 1e-4f );
	ENSURE_NEAR( contact.h1 * contact.h2, 0.125f, 1e-4f );

	// Not touching
	lpShape_Destroy( sb );
	lpPoly_MakeBox( &b, (lpVec3){ 0.5f, 0.25f, 0.5f }, (lpTransform){ { 1.1f, 0.1f, 0.0f }, lpQuat_identity }, 0 );
	sb = lpShape_Create( &b );
	ENSURE( lpShape_Contact( sa, sb, 1e-3f, &contact ) == false );
	lpShape_Destroy( sa );
	lpShape_Destroy( sb );
	return 0;
}

// The face test's tolerance is the gap between two faces where they overlap, wherever the pair lies. The review of
// 11a: it was the gap at the frame's origin (the planes' offsets compared), which for faces 2 degrees from parallel
// is off by 3.5 cm for every metre to the origin: a pair 6.8 cm apart passed at (2, 2, 2), and one that touched was
// refused 100 m out.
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

// A shape's digest is its geometry's: two shapes of one polyhedron agree, the same polyhedron somewhere else does not,
// and a different polyhedron does not
static int TestShapeDigest( void )
{
	lpPoly a, b, c;
	lpPoly_MakeBox( &a, (lpVec3){ 0.5f, 0.25f, 0.75f }, lpTransform_identity, 0 );
	lpPoly_MakeBox( &b, (lpVec3){ 0.5f, 0.25f, 0.7f }, lpTransform_identity, 0 );
	lpPoly_MakeBox( &c, (lpVec3){ 0.5f, 0.25f, 0.75f }, (lpTransform){ { 0.0f, 1.0f, 0.0f }, lpQuat_identity }, 0 );
	lpShape* s1 = lpShape_Create( &a );
	lpShape* s2 = lpShape_Create( &a );
	lpShape* s3 = lpShape_Create( &b );
	lpShape* s4 = lpShape_Create( &c );
	ENSURE( s1->digest == s2->digest && s1->digest != s3->digest && s1->digest != s4->digest );
	lpShape_Destroy( s1 );
	lpShape_Destroy( s2 );
	lpShape_Destroy( s3 );
	lpShape_Destroy( s4 );
	return 0;
}

// ---- physics hulls from known topology (milestone 11a, C4) ----

typedef struct HullTally
{
	int shapes;
	int built;		  // by both builders
	int refusedLarge; // quickhull built it, the faces were refused: over the edge limit
	int refusedOther; // quickhull built it, the faces were refused within the limits
	int onlyFaces;	  // the faces built it, quickhull did not
	int neither;
	int quickMerged; // built by both, quickhull with fewer faces than the shape has (near-coplanar ones merged)
	int quickSplit;	 // built by both, quickhull with more (a face a little off its plane split)
	int maxEdges;
	double worstVolume;	  // relative difference from quickhull's
	double worstAllowed;  // the volume's difference over what is allowed
	double worstCentroid; // distance from quickhull's, relative to the shape's radius plus its distance from the origin
	int welded;			  // built by both, quickhull with fewer vertices than the shape has (close ones welded)
	double worstShaved;	  // the furthest a shape's vertex lies outside quickhull's hull, m
} HullTally;

// The hull from a shape's faces passes Box3D's checks, keeps the shape's vertices, planes and loops in their order, and
// has the volume and centroid quickhull finds for the same points
static int CheckHullFromFaces( const lpShape* shape, HullTally* tally )
{
	lpPhysHull* quick = QuickHull( shape );
	lpPhysHull* hull = lpShape_CreateHullFromFaces( shape );
	int edges = shape->vertexCount + shape->faceCount - 2;
	tally->shapes += 1;
	tally->maxEdges = edges > tally->maxEdges ? edges : tally->maxEdges;
	if ( hull == NULL )
	{
		bool large = edges > LP_PHYS_MAX_HULL_EDGES;
		tally->refusedLarge += quick != NULL && large ? 1 : 0;
		tally->refusedOther += quick != NULL && large == false ? 1 : 0;
		tally->neither += quick == NULL ? 1 : 0;
	}
	else
	{
		ENSURE( lpPhys_IsValidHull( hull ) );
		ENSURE( lpPhys_GetHullVertexCount( hull ) == shape->vertexCount );
		ENSURE( lpPhys_GetHullFaceCount( hull ) == shape->faceCount );
		for ( int i = 0; i < shape->vertexCount; ++i )
		{
			lpVec3 p = lpPhys_GetHullPoint( hull, i );
			ENSURE( memcmp( &p, shape->vertices + i, sizeof( p ) ) == 0 );
		}
		for ( int i = 0; i < shape->faceCount; ++i )
		{
			const lpFace* face = shape->faces + i;
			lpPlane plane = lpPhys_GetHullPlane( hull, i );
			ENSURE( memcmp( &plane, &face->plane, sizeof( plane ) ) == 0 );
			uint8_t loop[LP_POLY_MAX_VERTICES];
			ENSURE( lpPhys_GetHullFace( hull, i, loop, LP_POLY_MAX_VERTICES ) == face->count );
			ENSURE( memcmp( loop, shape->indices + face->first, face->count ) == 0 );
		}
		if ( quick == NULL )
		{
			tally->onlyFaces += 1;
		}
		else
		{
			// The volumes agree to 1e-6 up to what rounding leaves open: float vertices lie off their face's plane by
			// about an ulp of the farthest coordinate L, so two triangulations of the same faces (quickhull's from its
			// own first vertex and edges, ours from each loop's first point) differ by up to FLT_EPSILON * area * L
			lpVec3 c, qc;
			double volume = lpPhys_GetHullVolume( hull, &c );
			double quickVolume = lpPhys_GetHullVolume( quick, &qc );
			lpVec3 far = lpMax( lpAbs( shape->bounds.lowerBound ), lpAbs( shape->bounds.upperBound ) );
			double area = 0.0;
			for ( int f = 0; f < shape->faceCount; ++f )
			{
				area += lpShape_FaceArea( shape, f, NULL );
			}
			double allowed = 1e-6 * quickVolume + FLT_EPSILON * area * lpMaxFloat( far.x, lpMaxFloat( far.y, far.z ) );
			// Quickhull welds vertices that lie close together (an exact merged piece has clusters where a bridge meets
			// its faces: milestone 11a, C3 and C5), so its hull is the shape's less a shaving: no thicker than the
			// shape's vertices reach outside it, which is measured, held under 0.1 mm, and allowed for
			double shaved = 0.0;
			int quickFaces = lpPhys_GetHullFaceCount( quick );
			for ( int i = 0; i < shape->vertexCount && lpPhys_GetHullVertexCount( quick ) < shape->vertexCount; ++i )
			{
				double out = -1.0;
				for ( int f = 0; f < quickFaces; ++f )
				{
					lpPlane plane = lpPhys_GetHullPlane( quick, f );
					double d = (double)lpDot( plane.normal, shape->vertices[i] ) - (double)plane.offset;
					out = d > out ? d : out;
				}
				shaved = out > shaved ? out : shaved;
			}
			ENSURE( shaved < 1e-4 );
			tally->welded += lpPhys_GetHullVertexCount( quick ) < shape->vertexCount ? 1 : 0;
			tally->worstShaved = shaved > tally->worstShaved ? shaved : tally->worstShaved;
			allowed += area * shaved;
			double dv = fabs( volume - quickVolume );
			double dc = (double)lpLength( lpSub( c, qc ) ) / (double)( shape->radius + lpLength( qc ) );
			tally->worstVolume = dv / quickVolume > tally->worstVolume ? dv / quickVolume : tally->worstVolume;
			tally->worstAllowed = dv / allowed > tally->worstAllowed ? dv / allowed : tally->worstAllowed;
			tally->worstCentroid = dc > tally->worstCentroid ? dc : tally->worstCentroid;
			ENSURE_NEAR( volume, quickVolume, allowed );
			ENSURE_NEAR( dc, 0.0, 1e-6 + area * shaved / quickVolume );
			tally->built += 1;
			tally->quickMerged += lpPhys_GetHullFaceCount( quick ) < shape->faceCount ? 1 : 0;
			tally->quickSplit += lpPhys_GetHullFaceCount( quick ) > shape->faceCount ? 1 : 0;
		}
	}
	if ( hull != NULL )
	{
		lpPhys_DestroyHull( hull );
	}
	if ( quick != NULL )
	{
		lpPhys_DestroyHull( quick );
	}
	return 0;
}

static void PrintTally( const char* what, const HullTally* t )
{
	printf( "  %-26s %5d shapes, %5d built by both (quickhull merged faces in %d, split in %d); refused %d over the "
			"edge limit, %d within it; %d by faces only, %d by neither; most edges %d; worst volume %.2g (%.2g of "
			"allowed), centroid %.2g; quickhull welded vertices in %d (a shape's vertex up to %.2g m outside its hull)\n",
			what, t->shapes, t->built, t->quickMerged, t->quickSplit, t->refusedLarge, t->refusedOther, t->onlyFaces,
			t->neither, t->maxEdges, t->worstVolume, t->worstAllowed, t->worstCentroid, t->welded, t->worstShaved );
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

// The physics hull built from a shape's faces (the Box3D patch b3CreateHullFromFaces) instead of quickhull: on boxes,
// prisms, random convex hulls, boxes cut by random planes, and the authored parts and fracture cells of real scenes it
// passes Box3D's own checks, keeps the shape's vertices, planes and loops, and has quickhull's volume and centroid to
// 1e-6; bad input (open, a flipped face, inside out, a plane facing in, an index out of range, a point on no face, two
// cones meeting at points, over the edge limit) is refused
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
	ENSURE( tally.built == 50 && tally.quickMerged == 0 );
	PrintTally( "boxes", &tally );

	// Prisms up to the edge limit, and one over it, which quickhull refuses too
	memset( &tally, 0, sizeof( tally ) );
	for ( int n = 3; n <= 43; ++n )
	{
		MakePrism( polys, n, 0.5f, 0.3f );
		lpShape* shape = lpShape_Create( polys );
		ENSURE( CheckHullFromFaces( shape, &tally ) == 0 );
		lpShape_Destroy( shape );
	}
	ENSURE( tally.built == 40 && tally.neither == 1 && tally.maxEdges == 129 );
	PrintTally( "prisms of 3 to 43 sides", &tally );

	// Random convex hulls (quickhull's topology, Newell's planes)
	memset( &tally, 0, sizeof( tally ) );
	for ( int trial = 0; trial < 400; ++trial )
	{
		lpVec3 points[64];
		int count = 4 + (int)( lpRandom_Next( &rng ) % 60u );
		float scale = lpRandom_Range( &rng, 0.02f, 3.0f );
		for ( int i = 0; i < count; ++i )
		{
			points[i].x = scale * lpRandom_Range( &rng, -1.0f, 1.0f ); // one draw per statement
			points[i].y = scale * lpRandom_Range( &rng, -0.5f, 0.5f );
			points[i].z = scale * lpRandom_Range( &rng, -0.8f, 0.8f );
		}
		if ( QuickPoly( polys, points, count, 0 ) == false )
		{
			continue;
		}
		lpShape* shape = lpShape_Create( polys );
		ENSURE( CheckHullFromFaces( shape, &tally ) == 0 );
		lpShape_Destroy( shape );
	}
	ENSURE( tally.built > 350 && tally.refusedOther == 0 && tally.onlyFaces == 0 );
	PrintTally( "random convex hulls", &tally );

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
			lpVec3 n;
			n.x = lpRandom_Range( &rng, -1.0f, 1.0f );
			n.y = lpRandom_Range( &rng, -1.0f, 1.0f );
			n.z = lpRandom_Range( &rng, -1.0f, 1.0f );
			n = lpNormalize( n );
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
	PrintTally( "boxes cut by random planes", &tally );
	ENSURE( tally.built > 350 && tally.onlyFaces == 0 );

	// The authored parts of real scenes, then their fracture cells and survivors after a bombardment
	const int scenes[5][2] = {
		{ lp_sceneWall, 12 }, { lp_sceneLumber, 12 }, { lp_sceneTown, 3 }, { lp_sceneRuins, 6 }, { lp_sceneKeep, 4 },
	};
	for ( int k = 0; k < 5; ++k )
	{
		Sim s = CreateSimWorkers( scenes[k][0], 4 );
		memset( &tally, 0, sizeof( tally ) );
		for ( int i = 0; i < s.world->pieces.count; ++i )
		{
			const lpShape* shape = s.world->pieces.data[i].shape;
			ENSURE( shape == NULL || CheckHullFromFaces( shape, &tally ) == 0 );
		}
		char what[64];
		snprintf( what, sizeof( what ), "%s, authored", lpSceneName( scenes[k][0] ) );
		PrintTally( what, &tally );
		ENSURE( tally.refusedOther == 0 && tally.onlyFaces == 0 );

		for ( int tick = 0; tick < 150; ++tick )
		{
			lpSceneBombard( s.world, scenes[k][0], tick, scenes[k][1] );
			lpWorld_Step( s.world, 1.0f / 60.0f, 4 );
		}
		memset( &tally, 0, sizeof( tally ) );
		for ( int i = 0; i < s.world->pieces.count; ++i )
		{
			const lpShape* shape = s.world->pieces.data[i].shape;
			ENSURE( shape == NULL || CheckHullFromFaces( shape, &tally ) == 0 );
		}
		snprintf( what, sizeof( what ), "%s, after 150 ticks", lpSceneName( scenes[k][0] ) );
		PrintTally( what, &tally );
		ENSURE( tally.refusedOther == 0 && tally.onlyFaces == 0 );
		DestroySim( &s );
	}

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

// 10^x for x in [-7.2, -2.8], by repeated multiplication (no libm: the same shapes everywhere)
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

// the least reach behind any face (the shape's width)
static float ThinWidthOf( const lpPoly* poly )
{
	float width = 1e30f;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		float reach = 0.0f;
		for ( int v = 0; v < poly->vertexCount; ++v )
		{
			float d = poly->faces[f].plane.offset - lpDot( poly->faces[f].plane.normal, poly->vertices[v] );
			reach = d > reach ? d : reach;
		}
		width = reach < width ? reach : width;
	}
	return width;
}

// a shape's longest span over its width
static float SlendernessOf( const lpShape* shape )
{
	float width = 1e30f, span = 0.0f;
	for ( int f = 0; f < shape->faceCount; ++f )
	{
		float reach = 0.0f;
		for ( int v = 0; v < shape->vertexCount; ++v )
		{
			float d = shape->faces[f].plane.offset - lpDot( shape->faces[f].plane.normal, shape->vertices[v] );
			reach = d > reach ? d : reach;
		}
		width = reach < width ? reach : width;
	}
	for ( int v = 0; v < shape->vertexCount; ++v )
	{
		for ( int u = 0; u < v; ++u )
		{
			span = lpMaxFloat( span, lpDistance( shape->vertices[u], shape->vertices[v] ) );
		}
	}
	return width > 0.0f ? span / width : 1e30f;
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

// A thin shape from a seed: its points (the count is returned, 0 for none), its kind and its width. Plates (0), plates
// cut by up to five planes (1) and wedges (2) are convex solids a given thickness through; the clouds are points on a
// plane (3), on a line (4), or a box's corners several times over (5), each moved by up to the width. A quarter are
// axis-aligned, half lie out to 120 m.
static int ThinShape( uint64_t seed, lpVec3* points, int* kindOut, float* widthOut )
{
	lpRandom rng;
	lpRandom_Seed( &rng, seed, 77 );
	float t = ThinPow10( lpRandom_Range( &rng, -7.2f, -2.8f ) );
	float hx = lpRandom_Range( &rng, 0.02f, 2.0f );
	float hy = lpRandom_Range( &rng, 0.02f, 2.0f );
	float aligned = lpRandom_Float( &rng );
	lpQuat q = ThinRandomQuat( &rng );
	if ( aligned < 0.25f )
	{
		q = lpQuat_identity;
	}
	float range = lpRandom_Float( &rng ) < 0.5f ? 4.0f : 120.0f;
	float px = lpRandom_Range( &rng, -range, range );
	float py = lpRandom_Range( &rng, 0.0f, 0.25f * range );
	float pz = lpRandom_Range( &rng, -range, range );
	lpVec3 p = { px, py, pz };
	int kind = (int)( lpRandom_Float( &rng ) * 10.0f );
	kind = kind < 3 ? 0 : kind < 6 ? 1 : kind < 7 ? 2 : kind - 4; // 30% plates, 30% cut, 10% wedges, 10% each cloud

	int count = 0;
	float width = t;

	if ( kind <= 2 )
	{
		// The plate is cut by the engine's own exact clip, in its own frame with its thickness scaled up by a power of
		// two to a quarter of a metre or more (the grid is 15 um and a plate is down to 60 nm through), then scaled
		// back, turned and placed in floats
		static lpXPoly* room = NULL; // two polyhedra and the clip's work, made once
		if ( room == NULL )
		{
			room = malloc( 2 * sizeof( lpXPoly ) + sizeof( lpXWork ) );
		}
		lpXPoly* plate = room;
		lpXPoly* next = room + 1;
		float scale = 1.0f;
		while ( t * scale < 0.25f )
		{
			scale *= 2.0f;
		}
		if ( lpXPoly_MakeBox( (lpVec3){ hx, hy, 0.5f * t * scale }, lpTransform_identity, 0, plate, (lpXWork*)( room + 2 ) ) !=
			 lp_xBuilt )
		{
			return 0;
		}
		int cuts = kind == 0 ? 0 : 1 + (int)( lpRandom_Float( &rng ) * 5.0f );
		for ( int c = 0; c < cuts; ++c )
		{
			float nx = lpRandom_Range( &rng, -1.0f, 1.0f );
			float ny = lpRandom_Range( &rng, -1.0f, 1.0f );
			float nz = lpRandom_Range( &rng, -1.0f, 1.0f );
			float tilt = lpRandom_Float( &rng );
			float depth = lpRandom_Range( &rng, 0.0f, 0.6f );
			lpVec3 local;
			float off;
			if ( kind == 2 )
			{
				// a wedge: a plane almost along the plate, through it, so the thickness tapers to nothing
				float slope = t / ( hx + hy ) * lpRandom_Range( &rng, 0.2f, 3.0f );
				local = lpNormalize( (lpVec3){ nx * slope, ny * slope, 1.0f } );
				off = lpRandom_Range( &rng, -0.5f, 0.5f ) * t;
			}
			else
			{
				nz *= tilt < 0.4f ? 0.0f : tilt < 0.7f ? 1e-3f : 1.0f;
				local = (lpVec3){ nx, ny, nz };
				local = lpLength( local ) < 1e-3f ? (lpVec3){ 1.0f, 0.0f, 0.0f } : lpNormalize( local );
				off = depth * ( hx < hy ? hx : hy );
			}
			// The plane local . x <= off in the scaled frame, through the grid point nearest its own nearest point
			lpVec3 n = { local.x, local.y, local.z / scale };
			float along = off / lpDot( n, n );
			int32_t g[3];
			lpIPlane plane;
			if ( lpGeom_GridPoint( along * n.x, along * n.y, along * n.z, g ) &&
				 lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, g, &plane, NULL ) &&
				 lpXPoly_Clip( plate, &plane, 0, LP_TAG_CUT, next ) == lp_clipCut )
			{
				lpXPoly* swap = plate;
				plate = next;
				next = swap;
			}
		}
		if ( plate->vertexCount > LP_PHYS_MAX_POINTS )
		{
			return 0;
		}
		lpPoly poly;
		lpXPoly_Round( plate, poly.vertices );
		lpXPoly_ToPoly( plate, poly.vertices, &poly );
		count = poly.vertexCount;
		for ( int i = 0; i < count; ++i )
		{
			poly.vertices[i].z /= scale;
			points[i] = lpAdd( p, lpRotateVector( q, poly.vertices[i] ) );
		}
		for ( int f = 0; f < poly.faceCount; ++f )
		{
			// the face's plane in the plate's own frame, the thickness as it is
			lpPlane* plane = &poly.faces[f].plane;
			lpVec3 m = { plane->normal.x, plane->normal.y, plane->normal.z * scale };
			float length = lpLength( m );
			plane->normal = lpMulSV( 1.0f / length, m );
			plane->offset /= length;
		}
		width = ThinWidthOf( &poly );
	}
	else
	{
		// clouds: points on a plane, on a line, or a box's corners several times over, each off by up to t
		count = 6 + (int)( lpRandom_Float( &rng ) * 40.0f );
		float exact = lpRandom_Float( &rng ); // a third of the clouds have no jitter at all
		for ( int i = 0; i < count; ++i )
		{
			float u = lpRandom_Range( &rng, -1.0f, 1.0f );
			float v = lpRandom_Range( &rng, -1.0f, 1.0f );
			float jx = lpRandom_Range( &rng, -0.5f, 0.5f );
			float jy = lpRandom_Range( &rng, -0.5f, 0.5f );
			float jz = lpRandom_Range( &rng, -0.5f, 0.5f );
			float pick = lpRandom_Float( &rng );
			lpVec3 local;
			if ( kind == 3 )
			{
				local = (lpVec3){ u * hx, v * hy, 0.0f };
			}
			else if ( kind == 4 )
			{
				local = (lpVec3){ u * hx, 0.0f, 0.0f };
			}
			else
			{
				int corner = (int)( pick * 8.0f ) & 7;
				local = (lpVec3){ ( corner & 1 ) ? hx : -hx, ( corner & 2 ) ? hy : -hy, ( corner & 4 ) ? 0.3f : -0.3f };
			}
			if ( exact >= 0.33f )
			{
				local = lpAdd( local, (lpVec3){ jx * t, jy * t, jz * t } );
			}
			points[i] = lpAdd( p, lpRotateVector( q, local ) );
		}
		width = exact < 0.33f && kind != 5 ? 0.0f : t;
	}

	*kindOut = kind;
	*widthOut = width;
	return count;
}

// Quickhull must return for any points: a hull, or NULL (which fracture counts as a failed hull). Box3D's went round
// for ever, or walked into freed edges, on hulls that collapse as they are built (extern/box3d/PATCHES.md): slabs
// micrometres thick, needles, flat clouds. The plate here is the one exact fracture met (milestone 11a's C5), and of
// the first 1600 seeds 196 never returned and 5 crashed before the patch. Those 1600 are this test; the whole fuzz is
// the same test with more seeds (lpf_test --fuzz 4000000 poly TestQuickhullThin, on a build with asserts and ASan).
static int TestQuickhullThin( void )
{
	float t = 1.953125e-06f;
	lpVec3 plate[8] = { { 3.98670959f, 0.600006104f, 0.600006104f }, { 3.68670654f, 0.600006104f, 0.600006104f },
						{ 3.98670959f, 0.75f, 0.600006104f },		 { 3.68670654f, 0.75f, 0.600006104f },
						{ 3.68670654f, 0.75f, 0.600006104f - t },	 { 3.68670654f, 0.600006104f, 0.600006104f - t },
						{ 3.98670959f, 0.75f, 0.600006104f - t },	 { 3.98670959f, 0.600006104f, 0.600006104f - t } };
	ENSURE( lpPhys_CreateHull( plate, 8, LP_PHYS_MAX_POINTS ) == NULL );

	static const char* names[6] = { "plates", "cut plates", "wedges", "coplanar clouds", "collinear clouds", "duplicated points" };
	static const char* bands[9] = { "under 0.1 um", "0.1 to 0.32 um", "0.32 to 1 um",	"1 to 3.2 um",	 "3.2 to 10 um",
									"10 to 32 um",	"32 um to 0.1 mm", "0.1 to 0.32 mm", "0.32 mm and over" };
	static const float edges[8] = { 1e-7f, 3.1622777e-7f, 1e-6f, 3.1622777e-6f, 1e-5f, 3.1622777e-5f, 1e-4f, 3.1622777e-4f };
	int shapes[6] = { 0 }, hulls[6] = { 0 };
	int bandShapes[9][2] = { { 0 } }, bandHulls[9][2] = { { 0 } }; // solids, clouds
	int solidWide = 0, solidWideHulls = 0;
	int seeds = lp_testFuzz > 0 ? lp_testFuzz : 1600;
	for ( int seed = 0; seed < seeds; ++seed )
	{
		lpVec3 points[LP_PHYS_MAX_POINTS];
		int kind = 0;
		float width = 0.0f;
		int count = ThinShape( (uint64_t)seed, points, &kind, &width );
		if ( count == 0 )
		{
			continue;
		}
		lpPhysHull* hull = lpPhys_CreateHull( points, count, LP_PHYS_MAX_POINTS );
		shapes[kind] += 1;
		hulls[kind] += hull != NULL ? 1 : 0;
		int band = 0;
		while ( band < 8 && width >= edges[band] )
		{
			band += 1;
		}
		bandShapes[band][kind <= 2 ? 0 : 1] += 1;
		bandHulls[band][kind <= 2 ? 0 : 1] += hull != NULL ? 1 : 0;
		bool solidAndWide = kind <= 2 && width >= LP_HULL_MIN_WIDTH;
		solidWide += solidAndWide ? 1 : 0;
		solidWideHulls += solidAndWide && hull != NULL ? 1 : 0;
		if ( hull != NULL )
		{
			ENSURE( lpPhys_IsValidHull( hull ) );
			lpPhys_DestroyHull( hull );
		}
	}
	for ( int k = 0; k < 6; ++k )
	{
		printf( "  %-18s %3d, %3d with a hull\n", names[k], shapes[k], hulls[k] );
	}
	for ( int b = 0; b < 9; ++b )
	{
		printf( "  %-17s solids %d, %d with no hull; clouds %d, %d with no hull\n", bands[b], bandShapes[b][0],
				bandShapes[b][0] - bandHulls[b][0], bandShapes[b][1], bandShapes[b][1] - bandHulls[b][1] );
	}
	printf( "  solids %.1f mm wide or more: %d, %d with a hull\n", (double)LP_HULL_MIN_WIDTH * 1e3, solidWide, solidWideHulls );
	// what lpShape_CreateHull's guard leaves to quickhull (LP_HULL_MIN_WIDTH), quickhull builds
	ENSURE( solidWide > 200 && solidWideHulls == solidWide );
	return 0;
}

// ---- milestone 11a, C6: a piece's physics hull from its own faces (whull.h) ----

// The shape of some points: exact as an authored part is made (clusters and all) when that builds, else quickhull's
// float one; NULL when neither does
static lpShape* ShapeFromPoints( const lpVec3* points, int count, bool* exactOut )
{
	lpXPoly* exact = malloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpPoly* poly = malloc( sizeof( lpPoly ) );
	lpShape* shape = NULL;
	*exactOut = lpXPoly_FromPoints( points, count, 0, exact, (lpXWork*)( exact + 1 ), NULL ) == lp_xBuilt;
	if ( *exactOut )
	{
		shape = lpShape_CreateExact( exact );
	}
	if ( shape == NULL && QuickPoly( poly, points, count, 0 ) )
	{
		*exactOut = false;
		shape = lpShape_Create( poly );
	}
	free( poly );
	free( exact );
	return shape;
}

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

// A piece's physics hull without quickhull (lpShape_CreateHullWelded). From its own faces when they fit: a box as it
// is, and a box with a corner cut 4 um deep (three vertices where one was) with those welded into one. The reduced
// hull when they do not: the five cells that once had no hull at all (hull_cells.h: 168 to 183 edges; one of them a
// cubic metre of stone that turned to dust) each get one of at most 128 edges holding all but a thousandth of the
// cell, and a prism of 43 sides too. And the reduced hull keeps what a fixed set of directions would miss: the apex
// of a low pyramid, and of a shallow cap on a block, which none of a cube's 26 directions reaches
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
		printf( "    %-50s %3d vertices %3d edges, %.4f m^3: a hull of %d vertices %3d edges, %.1e of the volume lost, "
				"%.2f mm cut off at most (of 40 points: %d edges, %.1e, %.1f mm)\n",
				cell->name, shape->vertexCount, edges, (double)shape->volume, r.vertexCount, r.edgeCount,
				(double)( ( shape->volume - r.volume ) / shape->volume ), 1e3 * (double)r.cut, floor.edgeCount,
				(double)( ( shape->volume - floor.volume ) / shape->volume ), 1e3 * (double)floor.cut );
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
	printf( "    a prism of 43 sides (86 vertices, 129 edges): a hull of %d vertices %d edges, %.1e of the volume lost\n",
			r.vertexCount, r.edgeCount, (double)( ( shape->volume - r.volume ) / shape->volume ) );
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
		bool isExact;
		shape = ShapeFromPoints( points, count, &isExact );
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

	free( poly );
	free( exact );
	return 0;
}

// Any solid that is not thin gets a hull, by the whole of lpShape_CreateHullWelded and by its reduced step alone (as
// if the first had refused): TestQuickhullThin's plates, cut plates and wedges, exact where the authoring path builds
// them, and needles (prisms of 3 to 12 sides, 40 um to 1 cm across). A thin one gets none, by rule. Shapes a tenth of
// a millimetre thick are where a weld of that width could take a real edge for a cluster: only vertices within 10 um
// of each other's planes are joined (LP_HULL_WELD_PLANE), so none of these loses its thickness.
// The needles are up to 32 m long, and judged up to LP_NEEDLE_JUDGED times as long as wide. Box3D weighs a hull
// (volume, centre, inner radius) and refuses one whose volume or radius is not positive; with those sums in floats
// a needle past 4000 to 1 was refused now and then, whoever built its faces (the error goes with the square of the
// ratio). They are in double now (extern/box3d/PATCHES.md) and no needle the grid holds is refused: none up to
// 512,000 to 1 was found, and half of that is judged here. The few past it are counted.
// The first 1600 seeds; lpf_test --fuzz n poly TestWeldedHullThin runs more.
#define LP_NEEDLE_JUDGED 256000.0f

static int TestWeldedHullThin( void )
{
	int seeds = lp_testFuzz > 0 ? lp_testFuzz : 1600;
	int solids = 0, exactSolids = 0, thin = 0, byFaces = 0, welded = 0, reduced = 0, needles = 0, slender = 0, slenderNone = 0;
	float worstCut = 0.0f;
	for ( int seed = 0; seed < 2 * seeds; ++seed )
	{
		lpVec3 points[LP_PHYS_MAX_POINTS];
		int count = 0;
		if ( seed < seeds )
		{
			int kind = 0;
			float width = 0.0f;
			count = ThinShape( (uint64_t)seed, points, &kind, &width );
			count = kind <= 2 ? count : 0;
		}
		else if ( seed % 4 == 0 )
		{
			lpRandom rng;
			lpRandom_Seed( &rng, (uint64_t)seed, 78 );
			int sides = 3 + (int)( lpRandom_Float( &rng ) * 9.99f );
			float radius = ThinPow10( lpRandom_Range( &rng, -4.7f, -2.3f ) );
			float half = 16.0f * ThinPow10( lpRandom_Range( &rng, -2.9f, 0.0f ) ); // 2 cm to 16 m
			lpQuat q = ThinRandomQuat( &rng );
			float range = lpRandom_Float( &rng ) < 0.5f ? 4.0f : 100.0f;
			float px = lpRandom_Range( &rng, -range, range );
			float py = lpRandom_Range( &rng, 0.0f, 0.25f * range );
			float pz = lpRandom_Range( &rng, -range, range );
			for ( int i = 0; i < sides; ++i )
			{
				lpCosSin cs = lpComputeCosSin( 2.0f * LP_PI * (float)i / (float)sides );
				lpVec3 a = { radius * cs.cosine, -half, radius * cs.sine }, b = { radius * cs.cosine, half, radius * cs.sine };
				points[count++] = lpAdd( (lpVec3){ px, py, pz }, lpRotateVector( q, a ) );
				points[count++] = lpAdd( (lpVec3){ px, py, pz }, lpRotateVector( q, b ) );
			}
			needles += 1;
		}
		if ( count == 0 )
		{
			continue;
		}
		bool isExact;
		lpShape* shape = ShapeFromPoints( points, count, &isExact );
		if ( shape == NULL )
		{
			continue;
		}
		lpHullReport r;
		lpPhysHull* hull = lpShape_CreateHullWelded( shape, &r );
		if ( lpShape_IsThin( shape ) )
		{
			thin += 1;
			ENSURE( hull == NULL && r.path == lp_hullPathNone );
			lpShape_Destroy( shape );
			continue;
		}
		if ( seed >= seeds && SlendernessOf( shape ) > LP_NEEDLE_JUDGED )
		{
			// A needle past the ratio that is judged (see the comment above): counted
			slender += 1;
			slenderNone += hull == NULL ? 1 : 0;
			if ( hull != NULL )
			{
				lpPhys_DestroyHull( hull );
			}
			lpShape_Destroy( shape );
			continue;
		}
		solids += 1;
		exactSolids += isExact ? 1 : 0;
		if ( hull == NULL || lpPhys_IsValidHull( hull ) == false )
		{
			printf( "    seed %d: %s hull (%d vertices, %d faces, %.3e m^3)\n", seed, hull == NULL ? "no" : "an invalid",
					shape->vertexCount, shape->faceCount, (double)shape->volume );
		}
		ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
		ENSURE( r.edgeCount <= LP_PHYS_MAX_HULL_EDGES );
		byFaces += r.path == lp_hullPathFaces ? 1 : 0;
		welded += r.welded ? 1 : 0;
		reduced += r.path == lp_hullPathReduced ? 1 : 0;
		// From its faces, and the weld (when one was used) took no real edge for a cluster: no plane farther from its
		// vertices than the weld allows (with room for floats 120 m out), nothing of the shape outside the hull, and the
		// volume Box3D has for the faces as they are or the shape's own (on a needle either can be a percent out)
		ENSURE( r.path == lp_hullPathFaces );
		// (an exact shape's planes, that is: the few needles the grid cannot build come from quickhull, whose float
		// planes of a sliver face are centimetres off its far vertices before any hull is made of them)
		ENSURE( isExact == false || ( r.offPlane <= LP_HULL_WELD_PLANE + 4e-5f && r.cut <= LP_HULL_WELD_PLANE + 4e-5f ) );
		lpPhysHull* plain = lpShape_CreateHullFaces( shape, 0.0f, NULL );
		ENSURE( plain != NULL );
		float plainVolume = lpPhys_GetHullVolume( plain, NULL );
		ENSURE( fabsf( r.volume - plainVolume ) <= 0.01f * plainVolume || fabsf( r.volume - shape->volume ) <= 0.01f * shape->volume );
		lpPhys_DestroyHull( plain );
		lpPhys_DestroyHull( hull );

		hull = lpShape_CreateHullReduced( shape, LP_HULL_MAX_POINTS );
		if ( hull == NULL || lpPhys_IsValidHull( hull ) == false )
		{
			printf( "    seed %d: %s reduced hull (%d vertices, %d faces, %.3e m^3)\n", seed, hull == NULL ? "no" : "an invalid",
					shape->vertexCount, shape->faceCount, (double)shape->volume );
		}
		ENSURE( hull != NULL && lpPhys_IsValidHull( hull ) );
		lpPhysHull_Measure( hull, shape, &r );
		ENSURE( r.edgeCount <= LP_PHYS_MAX_HULL_EDGES );
		// These have few vertices, so the reduced hull takes every one that is outside the rest by the weld's width:
		// it leaves out nothing farther than that (and the slab its faces are joined in)
		ENSURE( r.cut <= 2.0f * LP_HULL_WELD );
		worstCut = r.cut > worstCut ? r.cut : worstCut;
		lpPhys_DestroyHull( hull );
		lpShape_Destroy( shape );
	}
	printf( "    %d solids not thin (%d exact, %d needles tried): %d hulls from their faces (%d welded), %d reduced; %d thin, "
			"no hull; the reduced step alone leaves a vertex %.3f mm outside at most; %d needles more slender than 256,000 to "
			"1, %d of them with no hull\n",
			solids, exactSolids, needles, byFaces, welded, reduced, thin, 1e3 * (double)worstCut, slender, slenderNone );
	ENSURE( solids > 300 && thin > 100 );
	return 0;
}

// What C6 is for: building physics hulls from the faces costs less than quickhull on the same shapes (printed)
static int TestHullFromFacesCost( void )
{
	Sim s = CreateSimWorkers( lp_sceneTown, 4 );
	for ( int tick = 0; tick < 150; ++tick )
	{
		lpSceneBombard( s.world, lp_sceneTown, tick, 3 );
		lpWorld_Step( s.world, 1.0f / 60.0f, 4 );
	}
	const lpShape** shapes = malloc( sizeof( lpShape* ) * (size_t)s.world->pieces.count );
	int count = 0, vertices = 0, faces = 0;
	for ( int i = 0; i < s.world->pieces.count; ++i )
	{
		const lpShape* shape = s.world->pieces.data[i].shape;
		if ( shape != NULL && shape->vertexCount + shape->faceCount - 2 <= LP_PHYS_MAX_HULL_EDGES )
		{
			shapes[count++] = shape;
			vertices += shape->vertexCount;
			faces += shape->faceCount;
		}
	}
	ENSURE( count > 1000 );

	enum
	{
		lp_rounds = 5
	};
	float best[2] = { 1e9f, 1e9f };
	int built[2] = { 0, 0 };
	for ( int round = 0; round < lp_rounds; ++round )
	{
		for ( int builder = 0; builder < 2; ++builder )
		{
			built[builder] = 0;
			uint64_t ticks = lpGetTicks();
			for ( int i = 0; i < count; ++i )
			{
				lpPhysHull* hull =
					builder == 0 ? QuickHull( shapes[i] ) : lpShape_CreateHullFromFaces( shapes[i] );
				if ( hull != NULL )
				{
					built[builder] += 1;
					lpPhys_DestroyHull( hull );
				}
			}
			float ms = lpGetMilliseconds( ticks );
			best[builder] = ms < best[builder] ? ms : best[builder];
		}
	}
	ENSURE( built[1] > 0 );
	printf( "  %d town pieces after a barrage (%.1f vertices, %.1f faces each): quickhull %.2f us a hull (%d built), "
			"from faces %.2f us (%d built): %.2fx faster, best of %d\n",
			count, (double)vertices / count, (double)faces / count, 1000.0 * best[0] / count, built[0],
			1000.0 * best[1] / count, built[1], (double)( best[0] / best[1] ), lp_rounds );
	free( (void*)shapes );
	DestroySim( &s );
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
	RUN_TEST( TestBox, MECHANISM );
	RUN_TEST( TestShapeDigest, MECHANISM );
	RUN_TEST( TestContactArea, MECHANISM );
	RUN_TEST( TestContactAtOverlap, MECHANISM );
	RUN_TEST( TestHullFromFaces, MECHANISM );
	RUN_TEST( TestQuickhullThin, MECHANISM );
	RUN_TEST( TestWeldedHull, MECHANISM );
	RUN_TEST( TestWeldedHullThin, MECHANISM );
	RUN_TEST( TestGjkFlatTetrahedron, MECHANISM );
	RUN_TEST( TestHullFromFacesCost, TIMING );
	return 0;
}
