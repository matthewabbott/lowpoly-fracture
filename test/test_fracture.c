// SPDX-License-Identifier: MIT

#include "fcheck.h"
#include "fracture.h"
#include "test_macros.h"
#include "test_pattern.h"
#include "test_quick.h"
#include "test_sim.h"
#include "wcensus.h"
#include "whull.h"
#include "xmerge.h"
#include "xpattern.h"

#include <limits.h>
#include <string.h>

// Cells must be valid convex polyhedra that tile the parent: volumes sum to the parent volume.
static int CheckTiling( const lpPoly* parent, lpShape** cells, int count, float relativeTolerance )
{
	float parentVolume;
	lpVec3 c;
	lpPoly_ComputeMass( parent, &parentVolume, &c );

	lpPoly poly;
	float sum = 0.0f;
	for ( int i = 0; i < count; ++i )
	{
		lpShape_ToPoly( cells[i], &poly );
		ENSURE( lpPoly_IsValid( &poly, 1e-3f ) );
		sum += cells[i]->volume;
	}
	ENSURE_NEAR( sum, parentVolume, relativeTolerance * parentVolume );
	return 0;
}

static void FreeCells( lpShape** cells, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		lpShape_Destroy( cells[i] );
	}
}

static lpFractureInput SlabInput( lpPoly* slab, int pattern )
{
	lpPoly_MakeBox( slab, (lpVec3){ 1.5f, 1.0f, 0.15f }, lpTransform_identity, 0 );
	lpFractureInput input = { 0 };
	input.parent = slab;
	input.impact = (lpVec3){ 0.3f, 0.2f, 0.15f };
	input.radius = 0.8f;
	input.fragmentSize = 0.14f;
	input.maxCells = 64;
	input.pattern = pattern;
	input.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
	input.stretch = 5.0f;
	input.interiorMaterial = 3;
	input.seed = 99;
	return input;
}

static int TestImpactPattern( void )
{
	lpPoly slab;
	lpFractureInput input = SlabInput( &slab, lp_breakImpact );
	lpShape* cells[LP_MAX_SITES];
	lpFractureStats stats = { 0 };
	lpPoly made;
	int count = PatternCells( &input, cells, NULL, &stats, &made );
	ENSURE( count >= 8 );
	ENSURE( stats.failureCount == 0 );
	ENSURE( CheckTiling( &made, cells, count, 1e-5f ) == 0 );

	// Fragments near the impact are smaller than far ones
	float nearVolume = 0.0f, farVolume = 0.0f;
	int nearCount = 0, farCount = 0;
	for ( int i = 0; i < count; ++i )
	{
		float d = lpDistance( cells[i]->centroid, input.impact );
		if ( d < 0.4f )
		{
			nearVolume += cells[i]->volume;
			nearCount += 1;
		}
		else if ( d > 1.2f )
		{
			farVolume += cells[i]->volume;
			farCount += 1;
		}
	}
	ENSURE( nearCount > 0 && farCount > 0 );
	ENSURE( nearVolume / (float)nearCount < farVolume / (float)farCount );
	FreeCells( cells, count );
	return 0;
}

static int TestGrainPattern( void )
{
	lpPoly slab;
	lpFractureInput input = SlabInput( &slab, lp_breakGrain );
	lpShape* cells[LP_MAX_SITES];
	lpFractureStats stats = { 0 };
	lpPoly made;
	int count = PatternCells( &input, cells, NULL, &stats, &made );
	ENSURE( count >= 4 );
	ENSURE( CheckTiling( &made, cells, count, 1e-5f ) == 0 );

	// Splinters: cells are longer along the grain (x) than across it (y)
	float along = 0.0f, across = 0.0f;
	for ( int i = 0; i < count; ++i )
	{
		lpAABB b = cells[i]->bounds;
		along += b.upperBound.x - b.lowerBound.x;
		across += b.upperBound.y - b.lowerBound.y;
	}
	ENSURE( along > 1.5f * across );
	FreeCells( cells, count );
	return 0;
}

static int TestRadialPattern( void )
{
	lpPoly pane;
	lpPoly_MakeBox( &pane, (lpVec3){ 1.0f, 0.8f, 0.02f }, lpTransform_identity, 0 );
	lpFractureInput input = { 0 };
	input.parent = &pane;
	input.impact = (lpVec3){ 0.2f, -0.1f, 0.02f };
	input.radius = 0.9f;
	input.fragmentSize = 0.07f;
	input.maxCells = 128;
	input.pattern = lp_breakRadial;
	input.axis = (lpVec3){ 0.0f, 0.0f, 1.0f };
	input.seed = 5;

	lpShape* cells[LP_MAX_SITES];
	lpPoly made;
	int count = PatternCells( &input, cells, NULL, NULL, &made );
	ENSURE( count >= 12 );
	ENSURE( CheckTiling( &made, cells, count, 1e-5f ) == 0 );
	FreeCells( cells, count );
	return 0;
}

// Glass struck on its edge. The sides of the radial pattern all hold one line through the impact, and when that line lies
// a grid unit inside an edge face, the wedges that face out of the pane are slivers under a unit thick: cells with a
// volume and none once rounded to floats, which the pattern once dropped (a gap in the tiling, and faces of their
// neighbours with no twin; the milestone 11a review). The pattern loses nothing now: every cell tiles, twins and can be
// made, near the origin and 100 m from it.
static int TestRadialOnEdge( void )
{
	int jobs = 0, trees = 0, refused = 0, dropped = 0, cellsOut = 0;
	lpFractureCheck check;
	lpFractureCheck_Init( &check );
	lpXPoly* exact = malloc( sizeof( lpXPoly ) );
	for ( int k = 0; k < 240; ++k )
	{
		lpRandom rng;
		lpRandom_Seed( &rng, 0x61A55u + (uint64_t)k, 3 );
		lpVec3 half = { lpRandom_Range( &rng, 0.4f, 1.5f ), lpRandom_Range( &rng, 0.3f, 1.4f ), lpRandom_Range( &rng, 0.01f, 0.15f ) };
		float far = ( k & 1 ) ? 100.0f : 0.0f;
		lpVec3 at = { far + lpRandom_Range( &rng, -2.0f, 2.0f ), lpRandom_Range( &rng, -2.0f, 2.0f ) - far, far };
		// Turned about its own normal (two in three: its edge faces then lie between grid points) or any way (one in three)
		lpVec3 about = k % 3 == 2 ? lpRandomUnitVector( &rng ) : (lpVec3){ 0.0f, 0.0f, 1.0f };
		lpQuat q = lpMakeQuatFromAxisAngle( about, lpRandom_Range( &rng, 0.0f, 3.0f ) );
		lpPoly pane;
		lpPoly_MakeBox( &pane, half, (lpTransform){ at, q }, 0 );
		// On the +x edge face, anywhere along it
		lpVec3 on = { half.x, half.y * lpRandom_Range( &rng, -0.9f, 0.9f ), half.z * lpRandom_Range( &rng, -0.9f, 0.9f ) };
		lpFractureInput input = { 0 };
		input.parent = &pane;
		input.impact = lpAdd( at, lpRotateVector( q, on ) );
		input.radius = lpRandom_Range( &rng, 0.5f, 1.3f );
		input.fragmentSize = 0.07f;
		input.maxCells = 128;
		input.pattern = lp_breakRadial;
		input.axis = lpRotateVector( q, (lpVec3){ 0.0f, 0.0f, 1.0f } );
		input.seed = (uint64_t)k + 1u;

		lpShape* cells[LP_MAX_SITES];
		int sites[LP_MAX_SITES];
		lpPoly made;
		lpFractureStats stats = { 0 };
		lpFractureJob* job = PatternJob( &input, &made );
		ENSURE( job != NULL );
		lpFractureWork* work = lpFractureWork_Create();
		int count = lpFracture_RunPattern( job, work, cells, sites, &stats, NULL );
		lpXPoly_FromForm( job->poly.faces, job->poly.faceCount, job->poly.indices, job->poly.indexCount, job->poly.vertexCount,
						  job->planes, (const uint8_t( * )[3])job->triples, exact );
		lpIPlane planes[LP_POLY_MAX_FACES];
		memcpy( planes, job->planes, sizeof( lpIPlane ) * (size_t)made.faceCount );
		lpFractureWork_Destroy( work );
		lpFractureJob_Destroy( job );
		ENSURE( count >= 2 );
		jobs += 1;
		trees += stats.radialTrees;
		refused += stats.cutsRefused;
		dropped += stats.cellsDropped;
		cellsOut += count;
		lpFractureCheck_Tiling( &check, exact, cells, count );
		lpFractureCheck_Overlap( &check, cells, count );
		lpFractureCheck_Siblings( &check, planes, made.faceCount, cells, count );
		lpFractureCheck_Cells( &check, cells, count );
		FreeCells( cells, count );
	}
	free( exact );
	printf( "  %d panes struck on an edge, half of them 100 m out: %d cells, %d cut as trees (%d cuts refused for a part that "
			"is no cell), %d cells dropped, %d violations (tiling within %.2g, %d sibling faces, %d without a twin)\n",
			jobs, cellsOut, trees, refused, dropped, lpFractureCheck_Violations( &check ), check.tilingMaxError, check.siblingFaces,
			check.siblingUnmatched );
	ENSURE( dropped == 0 && lpFractureCheck_Violations( &check ) == 0 && check.validatorOverflows == 0 );
	ENSURE( trees > 20 && check.siblingFaces > 1000 );
	return 0;
}

// Same input, same bytes
static int TestFractureDeterminism( void )
{
	for ( int pattern = 0; pattern < 3; ++pattern )
	{
		lpPoly slab;
		lpFractureInput input = SlabInput( &slab, pattern );
		if ( pattern == lp_breakRadial )
		{
			input.axis = (lpVec3){ 0.0f, 0.0f, 1.0f };
		}
		lpShape* a[LP_MAX_SITES];
		lpShape* b[LP_MAX_SITES];
		int na = PatternCells( &input, a, NULL, NULL, NULL );
		int nb = PatternCells( &input, b, NULL, NULL, NULL );
		ENSURE( na == nb && na >= 2 );
		uint64_t ha = LP_HASH_INIT, hb = LP_HASH_INIT;
		for ( int i = 0; i < na; ++i )
		{
			ha = lpHashBytes( ha, a[i]->vertices, sizeof( lpVec3 ) * (size_t)a[i]->vertexCount );
			hb = lpHashBytes( hb, b[i]->vertices, sizeof( lpVec3 ) * (size_t)b[i]->vertexCount );
		}
		ENSURE( ha == hb );
		FreeCells( a, na );
		FreeCells( b, nb );
	}
	return 0;
}

// Many seeds and impact points: no cut left unmade, always a valid tiling (in floats here, to their rounding: the
// exact checks are fcheck.h's)
static int TestFractureFuzz( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 77, 3 );
	int failures = 0, broken = 0;
	float maxError = 0.0f;
	for ( int trial = 0; trial < 60; ++trial )
	{
		lpPoly parent;
		lpVec3 points[16];
		for ( int i = 0; i < 16; ++i )
		{
			// The draws as statements (rule 13: an initializer's order is unspecified)
			points[i].x = lpRandom_Range( &rng, -1.0f, 1.0f );
			points[i].y = lpRandom_Range( &rng, -0.6f, 0.6f );
			points[i].z = lpRandom_Range( &rng, -0.4f, 0.4f );
		}
		if ( QuickPoly( &parent, points, 16, 0 ) == false )
		{
			continue;
		}
		lpFractureInput input = { 0 };
		input.parent = &parent;
		input.impact = parent.vertices[trial % parent.vertexCount];
		input.radius = lpRandom_Range( &rng, 0.3f, 1.2f );
		input.fragmentSize = lpRandom_Range( &rng, 0.08f, 0.2f );
		input.maxCells = 64;
		input.pattern = trial % 3;
		input.axis = lpNormalize( (lpVec3){ 1.0f, lpRandom_Range( &rng, -0.3f, 0.3f ), 0.0f } );
		input.stretch = 4.0f;
		input.seed = (uint64_t)trial;

		lpShape* cells[LP_MAX_SITES];
		lpFractureStats stats = { 0 };
		lpPoly made;
		int count = PatternCells( &input, cells, NULL, &stats, &made );
		ENSURE( count >= 0 ); // the parent was made exact
		failures += stats.failureCount;
		broken += count >= 2 ? 1 : 0;
		if ( count > 0 )
		{
			float pv, sum = 0.0f;
			lpVec3 pc;
			lpPoly_ComputeMass( &made, &pv, &pc );
			for ( int i = 0; i < count; ++i )
			{
				sum += cells[i]->volume;
			}
			float err = fabsf( sum - pv ) / pv;
			maxError = err > maxError ? err : maxError;
			if ( err > 1e-5f )
			{
				printf( "  trial %d pattern %d cells %d failures %d error %.7f\n", trial, trial % 3, count, stats.failureCount,
						(double)err );
			}
			ENSURE( CheckTiling( &made, cells, count, 1e-5f ) == 0 );
		}
		FreeCells( cells, count );
	}
	printf( "  %d parents broken, max tiling error %.2g, cuts not made %d\n", broken, (double)maxError, failures );
	ENSURE( failures == 0 && broken >= 40 );
	return 0;
}

// Chips tile the cell they came from, and with a grain axis every chip cut contains the axis (splinters stay long)
// Masonry cuts lie on the course grid: every cut face of a run or plate is a bed joint (horizontal, at a course line)
// or a head joint (across the run, at a brick line of that course). Volume is conserved.
static int TestMasonryGrid( void )
{
	// The course grid starts at the origin of the frame the wall is in (its body's): the slab's lower corner here
	lpPoly slab;
	lpPoly_MakeBox( &slab, (lpVec3){ 1.6f, 0.8f, 0.15f }, (lpTransform){ { 1.6f, 0.8f, 0.0f }, lpQuat_identity }, 0 );
	float h = 0.15f, l = 0.3f;
	lpVec3 origin = lpVec3_zero;
	lpFractureInput input = { 0 };
	input.parent = &slab;
	input.impact = (lpVec3){ 1.7f, 0.85f, 0.15f };
	input.radius = 0.7f;
	input.fragmentSize = 0.16f;
	input.maxCells = 80;
	input.pattern = lp_breakMasonry;
	input.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
	input.courseHeight = h;
	input.brickLength = l;
	input.seed = 3;

	lpShape* cells[LP_MAX_SITES];
	int sites[LP_MAX_SITES];
	lpFractureStats stats = { 0 };
	lpPoly made;
	int count = PatternCells( &input, cells, sites, &stats, &made );
	printf( "  %d masonry cells\n", count );
	ENSURE( count > 10 && count <= LP_MAX_SITES ); // the plan fits the job's room, not the material's maxCells
	ENSURE( stats.failureCount == 0 );
	ENSURE( CheckTiling( &made, cells, count, 1e-5f ) == 0 );
	float brick = h * l * 0.3f;
	for ( int i = 0; i < count; ++i )
	{
		if ( cells[i]->volume <= 1.01f * brick )
		{
			continue; // a loose brick or a chip of one
		}
		for ( int f = 0; f < cells[i]->faceCount; ++f )
		{
			const lpFace* face = cells[i]->faces + f;
			if ( face->tag != LP_TAG_CUT )
			{
				continue;
			}
			lpVec3 n = face->plane.normal;
			float d = face->plane.offset - lpDot( n, origin );
			if ( fabsf( n.y ) > 0.999f )
			{
				float k = d / ( h * n.y );
				ENSURE( fabsf( k - roundf( k ) ) < 1e-2f ); // on a course line
			}
			else
			{
				ENSURE( fabsf( n.x ) > 0.999f );
				float u = d / n.x; // the head joint's position along the run
				float inOdd = ( u - 0.5f * l ) / l, inEven = u / l;
				ENSURE( fabsf( inEven - roundf( inEven ) ) < 1e-2f || fabsf( inOdd - roundf( inOdd ) ) < 1e-2f );
			}
		}
	}
	FreeCells( cells, count );
	return 0;
}

static int TestChipCell( void )
{
	lpPoly box;
	lpXPoly* exact = malloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	ENSURE( lpXPoly_MakeBox( (lpVec3){ 0.3f, 0.05f, 0.08f }, lpTransform_identity, 0, exact, (lpXWork*)( exact + 1 ) ) == lp_xBuilt );
	lpShape* cell = lpShape_CreateExact( exact );
	free( exact );
	ENSURE( cell != NULL );
	lpShape_ToPoly( cell, &box );
	lpVec3 grain = { 1.0f, 0.0f, 0.0f };
	const int8_t snapped[3] = { 1, 0, 0 };
	int total = 0;
	for ( int trial = 0; trial < 40; ++trial )
	{
		lpRandom rng;
		lpRandom_Seed( &rng, (uint64_t)trial, 5 );
		int splits = 1 + trial % 3;
		lpVec3 axis = trial % 2 == 0 ? grain : lpVec3_zero;
		lpShape* chips[8];
		lpFractureStats stats = { 0 };
		int count = lpXChipCell( cell, splits, axis, snapped, 0, 1e-6f, &rng, chips, 8, &stats );
		ENSURE( count == 0 || ( count >= 2 && count <= splits + 1 ) );
		if ( count > 0 )
		{
			ENSURE( CheckTiling( &box, chips, count, 1e-5f ) == 0 );
			for ( int i = 0; i < count && trial % 2 == 0; ++i )
			{
				for ( int f = 0; f < chips[i]->faceCount; ++f )
				{
					if ( chips[i]->faces[f].tag == LP_TAG_CUT )
					{
						ENSURE( fabsf( lpDot( chips[i]->faces[f].plane.normal, grain ) ) < 1e-3f );
					}
				}
			}
		}
		total += count;
		FreeCells( chips, count );
	}
	lpShape_Destroy( cell );
	printf( "  %d chips from 40 cells\n", total );
	ENSURE( total > 60 );
	return 0;
}

// ---- the fracture checks (fcheck.h): every validator catches the fault it is for ----

// A box shape: dyadic halves and centres keep every coordinate, plane and volume exact, in its exact form and in float
static lpShape* BoxShape( lpVec3 half, lpVec3 center )
{
	lpXPoly* x = lpAlloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpTransform xf = { center, lpQuat_identity };
	lpShape* shape = lpXPoly_MakeBox( half, xf, 0, x, (lpXWork*)( x + 1 ) ) == lp_xBuilt ? lpShape_CreateExact( x ) : NULL;
	lpFree( x );
	return shape;
}

// The cube [-1, 1]^3 cut into its eight octants: an exact tiling, every inner face with an exact twin
static void Octants( lpShape** cells )
{
	for ( int i = 0; i < 8; ++i )
	{
		lpVec3 c = { ( i & 1 ) ? 0.5f : -0.5f, ( i & 2 ) ? 0.5f : -0.5f, ( i & 4 ) ? 0.5f : -0.5f };
		cells[i] = BoxShape( (lpVec3){ 0.5f, 0.5f, 0.5f }, c );
	}
}

static int TestCheckCatchesFaults( void )
{
	lpXPoly* parent = lpAlloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpVec3 one = { 1.0f, 1.0f, 1.0f };
	ENSURE( lpXPoly_MakeBox( one, lpTransform_identity, 0, parent, (lpXWork*)( parent + 1 ) ) == lp_xBuilt );
	lpIPlane surface[6];
	for ( int f = 0; f < 6; ++f )
	{
		surface[f] = parent->faces[f].plane;
	}
	lpShape* cells[8];
	Octants( cells );
	lpShape* whole = lpShape_CreateExact( parent );

	// Clean: nothing to report
	lpFractureCheck c;
	lpFractureCheck_Init( &c );
	ENSURE( lpFractureCheck_Tiling( &c, parent, cells, 8 ) == 0.0 );
	lpFractureCheck_Overlap( &c, cells, 8 );
	lpFractureCheck_Siblings( &c, surface, 6, cells, 8 );
	lpFractureCheck_Cells( &c, cells, 8 );
	lpFractureCheck_Containment( &c, cells, 8, cells, 8 );
	lpFractureCheck_Chips( &c, whole, cells, 8 );
	printf( "  clean: %d violations, %d sibling faces (%d exact), %d overlap pairs\n", lpFractureCheck_Violations( &c ),
			c.siblingFaces, c.siblingExact, c.overlapPairs );
	ENSURE( lpFractureCheck_Violations( &c ) == 0 );
	ENSURE( c.siblingFaces == 24 && c.siblingExact == 24 && c.overlapPairs == 28 && c.exactCells == 8 );
	ENSURE( c.census.closePairs == 0 && c.census.gridCollisions == 0 && c.census.maxCoordinate == 1.0 );

	// A gap: an octant missing (tiling, and three faces of its neighbours unmatched)
	lpFractureCheck_Init( &c );
	lpFractureCheck_Tiling( &c, parent, cells, 7 );
	lpFractureCheck_Siblings( &c, surface, 6, cells, 7 );
	ENSURE( c.tilingViolations == 1 && c.tilingGaps == 1 && fabs( c.tilingMaxError - 0.125 ) < 1e-12 );
	ENSURE( c.siblingUnmatched == 3 && fabs( c.siblingUnmatchedArea - 3.0 ) < 1e-12 );

	// An overlapping pair: octant 0 pushed 1/8 m into octant 1
	lpShape* moved[8];
	memcpy( moved, cells, sizeof( moved ) );
	moved[0] = BoxShape( (lpVec3){ 0.5f, 0.5f, 0.5f }, (lpVec3){ -0.375f, -0.5f, -0.5f } );
	lpFractureCheck_Init( &c );
	lpFractureCheck_Overlap( &c, moved, 8 );
	ENSURE( c.overlapViolations == 1 && fabs( c.overlapMax - 0.125 ) < 1e-12 );
	// and in a chip set
	lpFractureCheck_Init( &c );
	lpFractureCheck_Chips( &c, whole, moved, 8 );
	ENSURE( c.chipViolations == 1 && c.chipMaxOverlap > 0.0 );
	lpShape_Destroy( moved[0] );

	// A mismatched sibling face: octant 0 ends 1/1024 m short of octant 1 (a gap between faces on near planes). Its
	// face and octant 1's are on near planes, and the faces octants 2 and 4 turn to it are covered but for a strip:
	// four near faces, none exact. Its own faces toward 2 and 4 lie within theirs, exactly: covered.
	moved[0] = BoxShape( (lpVec3){ 0.5f - 1.0f / 2048.0f, 0.5f, 0.5f }, (lpVec3){ -0.5f - 1.0f / 2048.0f, -0.5f, -0.5f } );
	lpFractureCheck_Init( &c );
	lpFractureCheck_Siblings( &c, surface, 6, moved, 8 );
	printf( "  a face 1/1024 m short: %d near, %d covered, %d unmatched, %d exact of %d (max distance %.6g m)\n", c.siblingNear,
			c.siblingCovered, c.siblingUnmatched, c.siblingExact, c.siblingFaces, c.siblingMaxDistance );
	ENSURE( c.siblingNear == 4 && c.siblingCovered == 2 && c.siblingUnmatched == 0 && c.siblingExact == 18 );
	ENSURE( fabs( c.siblingMaxDistance - 1.0 / 1024.0 ) < 1e-9 );
	lpShape_Destroy( moved[0] );

	// A float vertex moved: a corner of octant 0 pushed out past its own face planes. The cell is judged on its exact
	// form, which is whole: measured, and no violation.
	moved[0] = BoxShape( (lpVec3){ 0.5f, 0.5f, 0.5f }, (lpVec3){ -0.5f, -0.5f, -0.5f } );
	for ( int i = 0; i < moved[0]->vertexCount; ++i )
	{
		lpVec3 v = moved[0]->vertices[i];
		if ( v.x == -1.0f && v.y == -1.0f && v.z == -1.0f )
		{
			moved[0]->vertices[i].x = -1.0625f;
		}
	}
	lpFractureCheck_Init( &c );
	lpFractureCheck_Cells( &c, moved, 1 );
	ENSURE( c.invalidCells == 0 && fabs( c.maxConvexExcess - 0.0625 ) < 1e-12 && c.maxPlanarity > 0.0 );
	ENSURE( lpFractureCheck_Violations( &c ) == 0 );
	lpShape_Destroy( moved[0] );

	// An exact form that is no polyhedron: two vertices' triples exchanged (each point then lies off its loops' planes)
	moved[0] = BoxShape( (lpVec3){ 0.5f, 0.5f, 0.5f }, lpVec3_zero );
	for ( int k = 0; k < 3; ++k )
	{
		uint8_t* triples = (uint8_t*)moved[0]->triples;
		uint8_t t = triples[k];
		triples[k] = triples[3 + k];
		triples[3 + k] = t;
	}
	lpFractureCheck_Init( &c );
	lpFractureCheck_Cells( &c, moved, 1 );
	ENSURE( c.invalidCells == 1 && lpFractureCheck_Violations( &c ) == 1 );
	lpShape_Destroy( moved[0] );

	// An open cell: a face missing
	lpShape* open = BoxShape( (lpVec3){ 0.5f, 0.5f, 0.5f }, lpVec3_zero );
	open->faceCount -= 1;
	lpFractureCheck_Init( &c );
	lpFractureCheck_Cells( &c, &open, 1 );
	ENSURE( c.invalidCells == 1 );
	open->faceCount += 1;
	lpShape_Destroy( open );

	// A merged cell missing part of a source cell: octants 0 and 1 merged into a box that stops halfway across octant 1
	lpShape* merged = BoxShape( (lpVec3){ 0.75f, 0.5f, 0.5f }, (lpVec3){ -0.25f, -0.5f, -0.5f } );
	lpFractureCheck_Init( &c );
	lpFractureCheck_Containment( &c, cells, 2, &merged, 1 );
	ENSURE( c.keepersChecked == 2 && c.containViolations == 1 && fabs( c.maxContainExcess - 0.5 ) < 1e-12 );
	lpShape_Destroy( merged );

	// Chips that leave a gap
	lpFractureCheck_Init( &c );
	lpFractureCheck_Chips( &c, whole, cells, 7 );
	ENSURE( c.chipViolations == 1 && fabs( c.chipMaxTilingError - 0.125 ) < 1e-12 );

	// The census: two distinct vertices of one cell closer than the 2^-16 m grid step, on the same grid point
	lpShape* close = BoxShape( (lpVec3){ 0.5f, 0.5f, 0.5f }, (lpVec3){ 0.5f, 0.5f, 0.5f } );
	close->vertices[1] = close->vertices[0]; // the corner at the origin
	close->vertices[1].x += 1.0f / 262144.0f; // 2^-18 m away
	lpShapeCensus census;
	lpShapeCensus_Init( &census );
	lpShapeCensus_Add( &census, close );
	ENSURE( census.closePairs == 1 && census.gridCollisions == 1 && census.minEdge == 1.0 / 262144.0 );
	lpShape_Destroy( close );

	// A check that could not be made is a violation (the review of 11a), and the overlap of two many-sided cells is
	// one that can: two prisms of 36 sides, one turned half a side. What they share, a prism of 72 sides, has more
	// vertices than a polyhedron holds, so the measure cuts one in two and measures the halves.
	enum
	{
		sides = 36
	};
	lpShape* prisms[2];
	lpXPoly* xprism = lpAlloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	for ( int h = 0; h < 2; ++h )
	{
		lpIPlane planes[sides + 2];
		for ( int k = 0; k < sides; ++k )
		{
			lpCosSin cs = lpComputeCosSin( ( (float)k + 0.5f * (float)h ) * ( 2.0f * LP_PI / (float)sides ) );
			lpVec3 n = { cs.cosine, cs.sine, 0.0f };
			int32_t g[3];
			ENSURE( lpGeom_GridPoint( n.x, n.y, 0.0f, g ) && lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, g, planes + k, NULL ) );
		}
		planes[sides] = (lpIPlane){ { 0, 0, 1 }, 65536 };
		planes[sides + 1] = (lpIPlane){ { 0, 0, -1 }, 65536 };
		ENSURE( lpXPoly_FromPlanes( planes, NULL, NULL, sides + 2, xprism, (lpXWork*)( xprism + 1 ) ) == lp_xBuilt );
		prisms[h] = lpShape_CreateExact( xprism );
		ENSURE( prisms[h] != NULL && prisms[h]->faceCount == sides + 2 );
	}
	lpFree( xprism );
	lpFractureCheck_Init( &c );
	lpFractureCheck_Overlap( &c, prisms, 2 );
	double shared = 2.0 * 72.0 * 0.043660942908512; // tan( pi / 72 )
	printf( "  two prisms of %d faces: %d overlap, %.6f m^3 shared (a prism of 72 sides: %.6f), %d checks not made\n", sides + 2,
			c.overlapViolations, c.overlapMax, shared, c.validatorOverflows );
	ENSURE( c.overlapViolations == 1 && c.validatorOverflows == 0 && fabs( c.overlapMax - shared ) < 1e-4 * shared );
	ENSURE( c.measuresHalved == 1 );
	lpShape_Destroy( prisms[0] );
	lpShape_Destroy( prisms[1] );
	lpFractureCheck_Init( &c );
	c.validatorOverflows = 1;
	ENSURE( lpFractureCheck_Violations( &c ) == 1 );

	for ( int i = 0; i < 8; ++i )
	{
		lpShape_Destroy( cells[i] );
	}
	lpShape_Destroy( whole );
	lpFree( parent );
	return 0;
}

// What the world's jobs look like to a hook: snapshots read back, run again, and their digests compared
typedef struct RoundTrip
{
	int jobs;
	int failures;
	int patterns[5];
	lpFractureJob* copy;
} RoundTrip;

static void RoundTripHook( void* context, const lpFractureJob* job )
{
	RoundTrip* rt = context;
	int pattern = job->input.snap ? 4 : (int)job->input.pattern;
	if ( rt->jobs >= 60 && rt->patterns[pattern] > 0 )
	{
		return; // enough of this pattern: wait for the others
	}
	rt->jobs += 1;
	rt->patterns[pattern] += 1;
	uint8_t bytes[LP_JOB_SNAPSHOT_MAX], again[LP_JOB_SNAPSHOT_MAX];
	int size = lpFractureJob_Write( job, bytes, (int)sizeof( bytes ) );
	bool ok = size > 0 && size <= LP_JOB_SNAPSHOT_MAX && lpFractureJob_Read( rt->copy, bytes, size );
	// Read and write are inverses, and running the job leaves its snapshot as it was
	ok = ok && lpFractureJob_Write( rt->copy, again, (int)sizeof( again ) ) == size && memcmp( bytes, again, (size_t)size ) == 0;
	if ( ok )
	{
		lpFracture_RunJob( rt->copy );
		uint64_t digest = lpFractureJob_Digest( rt->copy );
		ok = digest == lpFractureJob_Digest( job );
		ok = ok && lpFractureJob_Write( rt->copy, again, (int)sizeof( again ) ) == size && memcmp( bytes, again, (size_t)size ) == 0;
		// The two digests cover what the integration reads beside the cells' floats (the review of 11a): what the job
		// was given, and each cell's exact form
		uint64_t given = lpFractureJob_InputDigest( rt->copy );
		ok = ok && given == lpFractureJob_InputDigest( job );
		float was = rt->copy->localImpact.x;
		rt->copy->localImpact.x = was + 1.0f;
		ok = ok && lpFractureJob_InputDigest( rt->copy ) != given;
		rt->copy->localImpact.x = was;
		was = rt->copy->impact.energy;
		rt->copy->impact.energy = 2.0f * was + 1.0f;
		ok = ok && lpFractureJob_InputDigest( rt->copy ) != given;
		rt->copy->impact.energy = was;
		rt->copy->planes[0].d += 1;
		ok = ok && lpFractureJob_InputDigest( rt->copy ) != given;
		rt->copy->planes[0].d -= 1;
		ok = ok && lpFractureJob_InputDigest( rt->copy ) == given;
		if ( rt->copy->cellCount > 0 )
		{
			lpShape* cell = rt->copy->cells[rt->jobs % rt->copy->cellCount];
			( (lpIPlane*)cell->planes )[cell->faceCount - 1].d += 1;
			ok = ok && lpFractureJob_Digest( rt->copy ) != digest;
			( (lpIPlane*)cell->planes )[cell->faceCount - 1].d -= 1;
			uint8_t* triple = (uint8_t*)cell->triples + 3 * ( cell->vertexCount - 1 );
			triple[2] ^= 1u;
			ok = ok && lpFractureJob_Digest( rt->copy ) != digest;
			triple[2] ^= 1u;
		}
		ok = ok && lpFractureJob_Digest( rt->copy ) == digest;
		lpFracture_FreeJob( rt->copy );
	}
	// Short, long and corrupt bytes fail cleanly
	ok = ok && lpFractureJob_Read( rt->copy, bytes, size - 1 ) == false && lpFractureJob_Read( rt->copy, bytes, 7 ) == false;
	for ( int k = 0; k < 4 && ok; ++k )
	{
		int at = ( k * 997 + rt->jobs * 31 ) % size;
		bytes[at] ^= (uint8_t)( 1u << ( k + rt->jobs ) % 8 );
		ok = lpFractureJob_Read( rt->copy, bytes, size ) == false;
		bytes[at] ^= (uint8_t)( 1u << ( k + rt->jobs ) % 8 );
	}
	rt->failures += ok ? 0 : 1;
}

// A job's snapshot reads back into a job that runs to the same digest, in memory; truncated or corrupt bytes are refused
static int TestJobSnapshotRoundTrip( void )
{
	Sim s = CreateSimWorkers( lp_sceneWall, 1 );
	RoundTrip rt = { 0 };
	rt.copy = lpFractureJob_Create();
	lpWorld_SetFractureHook( s.world, RoundTripHook, &rt );
	for ( int tick = 0; tick < 400 && ( rt.jobs < 60 || rt.patterns[0] == 0 || rt.patterns[2] == 0 ); ++tick )
	{
		lpSceneBombard( s.world, lp_sceneWall, tick, 12 );
		lpWorld_Step( s.world, 1.0f / 60.0f, 4 );
	}
	printf( "  %d jobs (impact %d, grain %d, radial %d, masonry %d, snap %d) round trip, %d failures\n", rt.jobs, rt.patterns[0],
			rt.patterns[1], rt.patterns[2], rt.patterns[3], rt.patterns[4], rt.failures );
	ENSURE( rt.jobs >= 40 && rt.failures == 0 );
	ENSURE( rt.patterns[0] > 0 && rt.patterns[2] > 0 && rt.patterns[3] > 0 );
	lpFractureJob_Destroy( rt.copy );
	DestroySim( &s );
	return 0;
}

// Sums every job's stats and checks: what --check-fractures counts
typedef struct CheckRun
{
	lpFractureStats stats;
	lpFractureCheck check;
	int jobs;
	int patterns[5]; // jobs by lpBreakPattern, snaps last
} CheckRun;

static void CheckHook( void* context, const lpFractureJob* job )
{
	CheckRun* run = context;
	run->jobs += 1;
	run->patterns[job->input.snap ? 4 : (int)job->input.pattern] += 1;
	lpFractureStats_Add( &run->stats, &job->stats );
	lpFractureJob_Validate( job, &run->check );
	uint8_t bytes[LP_JOB_SNAPSHOT_MAX];
	lpFractureJob_Write( job, bytes, (int)sizeof( bytes ) );
}

static void RunChecked( int workers, int ticks, CheckRun* run, uint64_t* hashes, uint64_t* stressHashes, lpStats* stats )
{
	Sim s = CreateSimWorkers( lp_sceneWall, workers );
	if ( run != NULL )
	{
		memset( run, 0, sizeof( *run ) );
		lpFractureCheck_Init( &run->check );
		lpWorld_SetFractureHook( s.world, CheckHook, run );
	}
	for ( int tick = 0; tick < ticks; ++tick )
	{
		lpSceneBombard( s.world, lp_sceneWall, tick, 12 );
		lpWorld_Step( s.world, 1.0f / 60.0f, 4 );
		hashes[tick] = lpWorld_Hash( s.world );
		stressHashes[tick] = lpWorld_HashStress( s.world );
	}
	*stats = lpWorld_GetStats( s.world );
	DestroySim( &s );
}

// A hook that validates and snapshots every job changes nothing: the state hashes match a run without one, every tick
static int TestFractureHookChangesNothing( void )
{
	enum
	{
		ticks = 240
	};
	static uint64_t a[ticks], b[ticks], sa[ticks], sb[ticks];
	static CheckRun run;
	lpStats stA, stB;
	RunChecked( 1, ticks, &run, a, sa, &stA );
	RunChecked( 1, ticks, NULL, b, sb, &stB );
	for ( int i = 0; i < ticks; ++i )
	{
		if ( a[i] != b[i] || sa[i] != sb[i] )
		{
			printf( "  the hook changed the state at tick %d\n", i );
			return 1;
		}
	}
	printf( "  %d jobs validated, %d ticks equal (final %016llx)\n", run.jobs, ticks, (unsigned long long)a[ticks - 1] );
	ENSURE( run.jobs > 20 && run.check.jobs > 10 );
	return 0;
}

// The jobs' stats and the checks' counts are the same at 1 and 8 workers (only their timings differ)
// Option 3 of milestone 11a's C5 (LP_SITE_FIRST_DRAWS): a loop of site draws that has placed no site in its first 64
// draws gives up. Two promises. A piece that cannot take a site (a pane too thin for the sites' margin, as glass and
// planks are to a blast beside them) stays whole as it did, for a tenth of the draws. And a job that is doing well is
// not touched: where no loop gives up, the generator made the same draws and the same sites to the bit, and the rest of
// the job is a function of those (the cells, their order, the generator's state for the patterns after it).
static int TestSiteDrawsGiveUp( void )
{
	// The pane: 2 m by 1 m and 4 cm thick, tilted, struck on its face
	lpPoly pane;
	lpVec3 half = { 1.0f, 0.02f, 0.5f };
	lpQuat q = lpMakeQuatFromAxisAngle( lpNormalize( (lpVec3){ 0.3f, 0.2f, 1.0f } ), 0.7f );
	lpPoly_MakeBox( &pane, half, (lpTransform){ lpVec3_zero, q }, 0 );
	lpVec3 with[LP_MAX_SITES], without[LP_MAX_SITES];
	int drawsWith = 0, drawsWithout = 0, wholeWith = 0, wholeWithout = 0, gaveUp = 0;
	for ( int seed = 1; seed <= 50; ++seed )
	{
		lpFractureInput input = { 0 };
		input.parent = &pane;
		input.impact = lpRotateVector( q, (lpVec3){ 0.8f, 0.02f, 0.0f } );
		input.radius = 0.6f;
		input.fragmentSize = 0.14f;
		input.plateSize = 0.5f;
		input.maxCells = 64;
		input.pattern = lp_breakImpact;
		input.seed = (uint64_t)seed;
		// The job a piece of that pane gives (its corners on the grid, the cut in its own frame)
		lpFractureJob* job = PatternJob( &input, NULL );
		ENSURE( job != NULL );
		int a[2] = { 0, 0 }, b[2] = { 0, 0 };
		wholeWithout += lpFracture_VoronoiSitesWithin( &job->input, without, a, INT_MAX ) < 2 ? 1 : 0;
		wholeWith += lpFracture_VoronoiSitesWithin( &job->input, with, b, LP_SITE_FIRST_DRAWS ) < 2 ? 1 : 0;
		drawsWithout += a[0];
		drawsWith += b[0];
		gaveUp += b[1];
		ENSURE( a[1] == 0 );

		// and the job itself: no cells, and it counts what it drew
		lpShape* cells[LP_MAX_SITES];
		int cellSites[LP_MAX_SITES];
		lpFractureStats stats = { 0 };
		lpFractureWork* work = lpFractureWork_Create();
		int count = lpFracture_RunPattern( job, work, cells, cellSites, &stats, NULL );
		lpFractureWork_Destroy( work );
		lpFractureJob_Destroy( job );
		FreeCells( cells, count );
		ENSURE( count == 0 );
		ENSURE( stats.siteDraws == b[0] && stats.siteGiveUps == b[1] );
	}
	printf( "  a pane too thin for a site, 50 seeds: whole in %d (%d without the rule), %d draws (%d without), %d loops gave up\n",
			wholeWith, wholeWithout, drawsWith, drawsWithout, gaveUp );
	ENSURE( wholeWith == 50 && wholeWithout == 50 );
	ENSURE( gaveUp >= 50 );
	ENSURE( 5 * drawsWith < drawsWithout );

	// The slab the pattern tests break, by impact and along its grain: the rule does nothing
	int jobs = 0, untouched = 0, sites = 0;
	for ( int pattern = 0; pattern < 2; ++pattern )
	{
		for ( int seed = 1; seed <= 100; ++seed )
		{
			lpPoly slab;
			lpFractureInput input = SlabInput( &slab, pattern == 0 ? lp_breakImpact : lp_breakGrain );
			input.plateSize = 0.5f;
			input.seed = (uint64_t)seed;
			int a[2] = { 0, 0 }, b[2] = { 0, 0 };
			int countWithout = lpFracture_VoronoiSitesWithin( &input, without, a, INT_MAX );
			int countWith = lpFracture_VoronoiSitesWithin( &input, with, b, LP_SITE_FIRST_DRAWS );
			jobs += 1;
			sites += countWith;
			bool same = countWith == countWithout && a[0] == b[0] && b[1] == 0;
			same = same && memcmp( with, without, sizeof( lpVec3 ) * (size_t)countWith ) == 0;
			untouched += same ? 1 : 0;
			// where no loop gave up nothing may differ
			ENSURE( b[1] > 0 || same );
		}
	}
	printf( "  a slab broken well, %d jobs (%d sites): %d with the same draws and the same sites to the bit\n", jobs, sites, untouched );
	ENSURE( untouched == jobs );
	ENSURE( sites > 8 * jobs );
	return 0;
}

// ---- fracture under load (milestone 11a, C5: lpWorldDef.fullFractureJobsPerStep) ----

// A wall of stone blocks, 9 by 6, its bottom course anchored; fullJobs: the def's fullFractureJobsPerStep
static Sim BlockWall( int fullJobs, int workers, float x )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.fullFractureJobsPerStep = fullJobs;
	ld.workerCount = workers;
	Sim s = CreateSimDef( ld, -1 );
	enum
	{
		columns = 9,
		rows = 6
	};
	static lpPartDef parts[columns * rows];
	for ( int r = 0; r < rows; ++r )
	{
		for ( int c = 0; c < columns; ++c )
		{
			lpPartDef* d = parts + r * columns + c;
			*d = lpDefaultPartDef();
			d->halfExtents = (lpVec3){ 0.4f, 0.2f, 0.2f };
			d->transform.p = (lpVec3){ x + 0.8f * (float)( c - columns / 2 ), 0.2f + 0.4f * (float)r, 0.0f };
			d->material = lp_stone;
			d->anchored = r == 0;
		}
	}
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = true;
	def.parts = parts;
	def.partCount = columns * rows;
	lpCreateObject( s.world, &def );
	lpWorld_SettleStructures( s.world );
	return s;
}

static void BlastBlocks( Sim* s, float x, float y )
{
	lpImpactDef im = { 0 };
	im.point = (lpPos){ x, y, 0.2f };
	im.direction = (lpVec3){ 0.0f, 0.0f, -1.0f };
	im.radius = 2.0f;
	im.energy = 300000.0f;
	im.impulse = 6.0f;
	im.explosion = true;
	lpWorld_AddImpact( s->world, &im );
}

// What a blast's jobs did, by the piece each broke (the hook sees every job)
typedef struct LoadJob
{
	int piece;
	uint64_t digest;
	int cells, ejecta;
	float ejectaVolume, impactX;
	bool underLoad, leftWhole;
} LoadJob;

typedef struct LoadRun
{
	LoadJob jobs[256];
	int count;
} LoadRun;

static void LoadHook( void* context, const lpFractureJob* job )
{
	LoadRun* run = context;
	if ( run->count == 256 )
	{
		return;
	}
	LoadJob* out = run->jobs + run->count++;
	*out = (LoadJob){ job->piece, lpFractureJob_Digest( job ), job->cellCount, 0, 0.0f, (float)job->impact.point.x, job->underLoad,
					  job->leftWhole };
	for ( int i = 0; i < job->cellCount && job->cellCount >= 2; ++i )
	{
		// thrown out: its centroid inside the break radius (lpFracture_ClassifyCell)
		if ( lpDistanceSquared( job->cells[i]->centroid, job->localImpact ) < job->input.radius * job->input.radius )
		{
			out->ejecta += 1;
			out->ejectaVolume += job->cells[i]->volume;
		}
	}
}

static const LoadJob* FindLoadJob( const LoadRun* run, int piece )
{
	for ( int i = 0; i < run->count; ++i )
	{
		if ( run->jobs[i].piece == piece )
		{
			return run->jobs + i;
		}
	}
	return NULL;
}

// Under load a blast throws out exactly what it throws out in full, and the pieces it would only crack stay whole and
// are marked. One blast on a wall of stone blocks, in a world that is never under load and in one that always is: every
// job that throws anything out is the same job to the bit in both; the jobs that throw nothing out make plates in the
// first (or one piece again, by the merge) and leave their piece whole in the second, where the blocks just beyond the
// break radius get no job at all. The pieces left whole count one blast each (lpPieceInfo.weakened), and when a second
// blast breaks one, its fragments carry the count on.
static int TestBlastUnderLoad( void )
{
	Sim full = BlockWall( 1000, 1, 0.0f );
	Sim load = BlockWall( 0, 1, 0.0f );
	static LoadRun inFull, underLoad;
	inFull.count = underLoad.count = 0;
	lpWorld_SetFractureHook( full.world, LoadHook, &inFull );
	lpWorld_SetFractureHook( load.world, LoadHook, &underLoad );
	BlastBlocks( &full, 0.0f, 1.3f ); // (0.9 m above the bottom course: beyond the break radius of 0.84 m, within reach of
	BlastBlocks( &load, 0.0f, 1.3f ); // the energy that fractures stone, 0.96 m)
	Run( &full, 1 );
	Run( &load, 1 );
	lpStats stFull = lpWorld_GetStats( full.world ), stLoad = lpWorld_GetStats( load.world );

	// Job by job
	int same = 0, differ = 0, wholeJobs = 0, wouldEject = 0, cracked = 0;
	float thrownFull = 0.0f, thrownLoad = 0.0f;
	for ( int i = 0; i < inFull.count; ++i )
	{
		const LoadJob* a = inFull.jobs + i;
		const LoadJob* b = FindLoadJob( &underLoad, a->piece );
		ENSURE( a->underLoad == false && a->leftWhole == false );
		thrownFull += a->ejectaVolume;
		if ( a->ejecta > 0 )
		{
			// thrown out in full: the same job under load
			ENSURE( b != NULL );
			same += b->digest == a->digest ? 1 : 0;
			differ += b->digest == a->digest ? 0 : 1;
		}
		else if ( b != NULL )
		{
			// nothing thrown out: under load the job stops, or it never split anything
			ENSURE( b->underLoad );
			ENSURE( b->leftWhole || b->cells < 2 );
			wholeJobs += b->leftWhole ? 1 : 0;
			cracked += a->cells >= 2 ? 1 : 0;
		}
	}
	for ( int i = 0; i < underLoad.count; ++i )
	{
		const LoadJob* b = underLoad.jobs + i;
		thrownLoad += b->ejectaVolume;
		wouldEject += b->leftWhole && FindLoadJob( &inFull, b->piece )->ejecta > 0 ? 1 : 0;
	}
	printf( "  one blast: %d jobs in full, %d under load; %d throw something out, the same to the bit in both (%d differ); "
			"thrown out %.4f and %.4f m^3\n",
			inFull.count, underLoad.count, same, differ, (double)thrownFull, (double)thrownLoad );
	printf( "  under load: %d pieces left whole (%d out of reach, with no job; %d by jobs, %d of which cracked their piece in "
			"full)\n",
			stLoad.piecesLeftWhole, stLoad.piecesOutOfReach, wholeJobs, cracked );
	ENSURE( same >= 4 && differ == 0 );
	ENSURE( wouldEject == 0 );
	ENSURE( thrownFull == thrownLoad && thrownFull > 0.05f );
	ENSURE( stFull.jobsUnderLoad == 0 && stFull.piecesLeftWhole == 0 );
	ENSURE( stLoad.jobsUnderLoad == inFull.count );
	ENSURE( wholeJobs >= 2 && cracked >= 1 );
	ENSURE( stLoad.piecesOutOfReach >= 1 );
	ENSURE( stLoad.piecesLeftWhole == wholeJobs + stLoad.piecesOutOfReach );
	ENSURE( underLoad.count + stLoad.piecesOutOfReach == inFull.count );

	// The marks: one on each piece left whole, none in the world that is never under load
	int marked = 0, markedFull = 0, target = -1;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( load.world ); ++i )
	{
		lpPieceInfo p = lpWorld_GetPieceInfo( load.world, i );
		marked += p.body >= 0 && p.weakened == 1 ? 1 : 0;
		ENSURE( p.body < 0 || p.weakened <= 1 );
		target = p.body >= 0 && p.weakened == 1 && target < 0 ? i : target;
	}
	for ( int i = 0; i < lpWorld_GetPieceCapacity( full.world ); ++i )
	{
		lpPieceInfo p = lpWorld_GetPieceInfo( full.world, i );
		markedFull += p.body >= 0 && p.weakened > 0 ? 1 : 0;
	}
	ENSURE( marked == stLoad.piecesLeftWhole && markedFull == 0 );
	ENSURE( lpWorld_Validate( load.world ) );

	// A second blast, on a marked piece: it breaks, and its fragments carry the mark
	ENSURE( target >= 0 );
	lpPos at = lpWorld_ToWorldFrame( load.world, target, load.world->pieces.data[target].shape->centroid );
	uint32_t userId = lpWorld_GetPieceInfo( load.world, target ).userId;
	int part = lpWorld_GetPieceInfo( load.world, target ).part;
	Run( &load, 30 );
	BlastBlocks( &load, (float)at.x, (float)at.y );
	Run( &load, 1 );
	int fragments = 0, carried = 0;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( load.world ); ++i )
	{
		lpPieceInfo p = lpWorld_GetPieceInfo( load.world, i );
		if ( p.body >= 0 && p.userId == userId && p.part == part )
		{
			fragments += 1;
			carried += p.weakened >= 1 ? 1 : 0;
		}
	}
	printf( "  a second blast on a marked block: %d fragments, %d carry its mark\n", fragments, carried );
	ENSURE( fragments >= 3 && carried == fragments );
	DestroySim( &full );
	DestroySim( &load );
	return 0;
}

// The full jobs of a step are shared between its impacts by distance rank, one each in impact order, round after
// round; and the rung every job takes is the same at 1 and 8 workers. Two walls far apart, a blast on each in one
// step, six full jobs for the step: each blast gets three, its three nearest pieces. With one blast it has all six.
static int TestFullJobsShared( void )
{
	// The plan
	int counts[4] = { 10, 0, 3, 10 }, shares[4];
	ENSURE( lpShareFullJobs( counts, 4, 8, shares ) == 0 );
	ENSURE( shares[0] == 3 && shares[1] == 0 && shares[2] == 3 && shares[3] == 2 );
	int few[2] = { 2, 1 };
	ENSURE( lpShareFullJobs( few, 2, 8, shares ) == 5 && shares[0] == 2 && shares[1] == 1 );
	ENSURE( lpShareFullJobs( few, 2, 0, shares ) == 0 && shares[0] == 0 && shares[1] == 0 );

	uint64_t hashes[2] = { 0, 0 };
	for ( int pass = 0; pass < 3; ++pass )
	{
		// Two walls 40 m apart in one world (pass 2: at 8 workers); a blast on each, or (pass 1) on the first only
		Sim s = BlockWall( 6, pass == 2 ? 8 : 1, -20.0f );
		enum
		{
			columns = 9,
			rows = 6
		};
		static lpPartDef parts[columns * rows];
		for ( int r = 0; r < rows; ++r )
		{
			for ( int c = 0; c < columns; ++c )
			{
				lpPartDef* d = parts + r * columns + c;
				*d = lpDefaultPartDef();
				d->halfExtents = (lpVec3){ 0.4f, 0.2f, 0.2f };
				d->transform.p = (lpVec3){ 20.0f + 0.8f * (float)( c - columns / 2 ), 0.2f + 0.4f * (float)r, 0.0f };
				d->material = lp_stone;
				d->anchored = r == 0;
			}
		}
		lpObjectDef def = lpDefaultObjectDef();
		def.isStatic = true;
		def.parts = parts;
		def.partCount = columns * rows;
		lpCreateObject( s.world, &def );
		lpWorld_SettleStructures( s.world );

		static LoadRun run;
		run.count = 0;
		lpWorld_SetFractureHook( s.world, LoadHook, &run );
		BlastBlocks( &s, -20.0f, 1.2f );
		if ( pass != 1 )
		{
			BlastBlocks( &s, 20.0f, 1.2f );
		}
		Run( &s, 1 );
		int fullJobs[2] = { 0, 0 }, loadJobs[2] = { 0, 0 };
		for ( int i = 0; i < run.count; ++i )
		{
			int wall = run.jobs[i].impactX < 0.0f ? 0 : 1;
			fullJobs[wall] += run.jobs[i].underLoad ? 0 : 1;
			loadJobs[wall] += run.jobs[i].underLoad ? 1 : 0;
		}
		lpStats st = lpWorld_GetStats( s.world );
		printf( "  %s, 6 full jobs a step, %d worker%s: in full %d and %d, under load %d and %d (and %d pieces out of reach)\n",
				pass == 1 ? "one blast" : "two blasts", pass == 2 ? 8 : 1, pass == 2 ? "s" : "", fullJobs[0], fullJobs[1], loadJobs[0],
				loadJobs[1], st.piecesOutOfReach );
		if ( pass == 1 )
		{
			ENSURE( fullJobs[0] == 6 && fullJobs[1] == 0 && loadJobs[0] >= 3 );
		}
		else
		{
			ENSURE( fullJobs[0] == 3 && fullJobs[1] == 3 );
			ENSURE( loadJobs[0] >= 3 && loadJobs[1] >= 3 );
			Run( &s, 60 );
			hashes[pass / 2] = lpWorld_Hash( s.world );
		}
		DestroySim( &s );
	}
	ENSURE( hashes[0] == hashes[1] );
	return 0;
}

// What the jobs of a block's lineages made (the hook sees every job, the neighbours' too)
typedef struct GrowthRun
{
	int jobs, cells;
	int maxEdges, maxVertices; // of a cell's exact form
	int maxHullEdges;		   // of a cell's physics hull, after its welds
	int mergeRefusals; // merges refused for their piece's edges (LP_MERGE_MAX_EDGES)
	int hullFails;
	float hullFailVolume;
	int hullsReduced; // hulls of fewer of their cell's vertices (whull.h's second step)
	int target;	   // the piece being hit
	bool split;	   // it broke
	int generation; // being made
	int cellsAt[16];
	int64_t verticesAt[16];
} GrowthRun;

static void GrowthHook( void* context, const lpFractureJob* job )
{
	GrowthRun* run = context;
	run->jobs += 1;
	run->mergeRefusals += job->stats.mergeTooManyEdges;
	run->hullFails += job->stats.hullFailsOther;
	run->hullFailVolume += job->stats.hullFailVolume;
	run->hullsReduced += job->stats.hullsReduced;
	for ( int i = 0; i < job->cellCount && job->cellCount >= 2; ++i )
	{
		const lpShape* cell = job->cells[i];
		int edges = cell->vertexCount + cell->faceCount - 2;
		run->cells += 1;
		run->maxEdges = edges > run->maxEdges ? edges : run->maxEdges;
		run->maxVertices = cell->vertexCount > run->maxVertices ? cell->vertexCount : run->maxVertices;
		if ( job->hulls[i] != NULL )
		{
			int hullEdges = lpPhys_GetHullVertexCount( job->hulls[i] ) + lpPhys_GetHullFaceCount( job->hulls[i] ) - 2;
			run->maxHullEdges = hullEdges > run->maxHullEdges ? hullEdges : run->maxHullEdges;
		}
		if ( job->piece == run->target )
		{
			run->cellsAt[run->generation] += 1;
			run->verticesAt[run->generation] += cell->vertexCount;
		}
	}
	run->split = run->split || ( job->piece == run->target && job->cellCount >= 2 );
}

// The largest piece of generation depth that still has its body, or -1
static int LargestPiece( const lpWorld* w, uint32_t userId, int depth )
{
	int best = -1;
	for ( int i = 0; i < w->pieces.count; ++i )
	{
		const lpPiece* p = w->pieces.data + i;
		if ( p->shape == NULL || p->body < 0 || p->userId != userId || p->depth != depth || LP_PHYS_NULL( p->shapeId ) )
		{
			continue;
		}
		if ( best < 0 || p->shape->volume > w->pieces.data[best].shape->volume )
		{
			best = i;
		}
	}
	return best;
}

// Stone blocks of 6 by 3 by 3 m, each broken generation after generation: its largest piece is hit again. The hook
// sees every job with run as its context; reached[d] counts the lineages that ended at generation d.
static int GrowStone( GrowthRun* run, lpFractureHook* hook, int lineages, int generations, int* reached )
{
	enum
	{
		blockUser = 77
	};
	for ( int lineage = 0; lineage < lineages; ++lineage )
	{
		lpWorldDef ld = lpDefaultWorldDef();
		ld.maxDepth = 64;
		ld.fullFractureJobsPerStep = ld.maxFractureJobsPerStep; // every job in full
		Sim s = CreateSimDef( ld, -1 );
		lpWorld* w = s.world;
		lpWorld_SetFractureHook( w, hook, run );
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = (lpVec3){ 3.0f, 1.5f, 1.5f };
		part.material = lp_stone;
		part.anchored = true;
		lpObjectDef def = lpDefaultObjectDef();
		def.isStatic = true;
		def.parts = &part;
		def.partCount = 1;
		def.userId = blockUser;
		def.transform.p = (lpVec3){ 1.3f + 0.01f * (float)lineage, 1.637f, -2.1f }; // off the grid's lines
		lpCreateObject( w, &def );
		lpRandom rng;
		lpRandom_Seed( &rng, 0x6E0ull + (uint64_t)lineage, 3 );

		int depth = 0;
		for ( int generation = 1; generation <= generations; ++generation )
		{
			run->generation = generation;
			run->split = false;
			for ( int attempt = 0; attempt < 12 && run->split == false; ++attempt )
			{
				run->target = LargestPiece( w, blockUser, generation - 1 );
				if ( run->target < 0 )
				{
					break;
				}
				// A face chosen by area, hit at its centroid from outside
				const lpPiece* piece = w->pieces.data + run->target;
				const lpShape* shape = piece->shape;
				float total = 0.0f;
				for ( int f = 0; f < shape->faceCount; ++f )
				{
					total += lpShape_FaceArea( shape, f, NULL );
				}
				float pick = lpRandom_Range( &rng, 0.0f, total );
				int face = 0;
				lpVec3 at = lpVec3_zero;
				for ( int f = 0; f < shape->faceCount; ++f )
				{
					float area = lpShape_FaceArea( shape, f, &at );
					face = f;
					if ( pick < area )
					{
						break;
					}
					pick -= area;
				}
				lpWorldTransform xf = lpPhys_GetTransform( w->phys, w->bodies.data[piece->body].id );
				lpImpactDef impact = { 0 };
				impact.point = lpTransformWorldPoint( xf, at );
				impact.direction = lpRotateVector( xf.q, lpNeg( shape->faces[face].plane.normal ) );
				impact.radius = 0.6f;
				impact.energy = 14000.0f;
				impact.impulse = 6.0f;
				lpWorld_AddImpact( w, &impact );
				Run( &s, 3 );
			}
			if ( run->split == false )
			{
				break;
			}
			depth = generation;
		}
		reached[depth] += 1;
		ENSURE( lpWorld_Validate( w ) );
		DestroySim( &s );
	}
	return 0;
}

// A stone block broken generation after generation: its largest piece is hit again, eight times over. The keeper merge
// would let the pieces grow without end (a merged piece's vertex clusters go to its cells, whose merges add more: 122
// vertices and 183 edges by the seventh generation), past what a physics hull holds, and such a piece turned to dust:
// stone lost by no rule. The merge refuses a piece of more than LP_MERGE_MAX_EDGES edges, so none is made and none is
// lost. (lpf_bench --growth measures the same on 200 lineages.) The bound is on what the merge makes: a cell cut plainly
// from a piece at the bound can pass it by the faces the cut adds (132 edges seen from a piece of 126, the review of
// 11a), and its hull, welded, still has room. So what is asked of every cell is asked of its hull.
static int TestMergedPiecesBounded( void )
{
	enum
	{
		lineages = 16,
		generations = 8
	};
	GrowthRun run = { 0 };
	int reached[generations + 1] = { 0 };
	ENSURE( GrowStone( &run, GrowthHook, lineages, generations, reached ) == 0 );

	int deep = 0;
	for ( int generation = 6; generation <= generations; ++generation )
	{
		deep += reached[generation];
	}
	printf( "    %d lineages of %d generations (%d reached the sixth, %d the eighth): %d jobs, %d cells; the largest %d vertices "
			"and %d edges (the merge's bound %d), the largest hull %d edges (a hull holds %d); %d merges refused for their "
			"edges; %d cells without a hull, %.4f m^3; %d reduced hulls; mean cell vertices by generation",
			lineages, generations, deep, reached[generations], run.jobs, run.cells, run.maxVertices, run.maxEdges,
			LP_MERGE_MAX_EDGES, run.maxHullEdges, LP_PHYS_MAX_HULL_EDGES, run.mergeRefusals, run.hullFails,
			(double)run.hullFailVolume, run.hullsReduced );
	for ( int generation = 1; generation <= generations; ++generation )
	{
		printf( " %.1f", run.cellsAt[generation] > 0 ? (double)run.verticesAt[generation] / run.cellsAt[generation] : 0.0 );
	}
	printf( "\n" );
	// The lineages go deep, and the rule had work to do
	ENSURE( deep >= lineages * 3 / 4 );
	ENSURE( run.mergeRefusals >= 1 );
	// No hull of more edges than a physics hull holds, no stone lost for want of a hull, and every hull from its
	// cell's own faces (none of fewer of its vertices)
	ENSURE( run.maxHullEdges > 0 && run.maxHullEdges <= LP_PHYS_MAX_HULL_EDGES );
	ENSURE( run.hullFails == 0 && run.hullFailVolume == 0.0f );
	ENSURE( run.hullsReduced == 0 );
	return 0;
}

// The hulls a run's jobs made for the cells that need one (lpShape_CreateHull, whull.h), measured against their cells
typedef struct CellHulls
{
	GrowthRun growth; // first: GrowStone's context is this
	int cells;
	int faces, welded, reduced, none, invalid;
	int maxEdges;
	float offPlane, outside, cut; // the largest of each, metres
	float volumeOff;			  // the largest |hull - cell| / cell
} CellHulls;

static void CellHullsHook( void* context, const lpFractureJob* job )
{
	CellHulls* run = context;
	GrowthHook( &run->growth, job );
	for ( int i = 0; i < job->cellCount && job->cellCount >= 2; ++i )
	{
		const lpShape* cell = job->cells[i];
		uint8_t kind = job->cellClass[i];
		if ( ( kind != lp_cellKeep && kind != lp_cellLight && kind != lp_cellFull ) || lpShape_IsThin( cell ) )
		{
			continue;
		}
		const lpPhysHull* hull = job->hulls[i]; // the job's own: what the piece will collide with
		run->cells += 1;
		if ( hull == NULL )
		{
			run->none += 1;
			continue;
		}
		lpHullReport report;
		lpPhysHull_Measure( hull, cell, &report );
		run->invalid += lpPhys_IsValidHull( hull ) ? 0 : 1;
		run->faces += job->hullPaths[i] == lp_hullPathFaces ? 1 : 0;
		run->welded += job->hullWelded[i] ? 1 : 0;
		run->reduced += job->hullPaths[i] == lp_hullPathReduced ? 1 : 0;
		run->maxEdges = report.edgeCount > run->maxEdges ? report.edgeCount : run->maxEdges;
		run->offPlane = report.offPlane > run->offPlane ? report.offPlane : run->offPlane;
		run->outside = report.outside > run->outside ? report.outside : run->outside;
		run->cut = report.cut > run->cut ? report.cut : run->cut;
		float off = fabsf( report.volume - cell->volume ) / cell->volume;
		run->volumeOff = off > run->volumeOff ? off : run->volumeOff;
	}
}

static int CheckCellHulls( const char* what, const CellHulls* run )
{
	printf( "    %-22s %5d cells: %d from their faces (%d welded), %d reduced, %d none, %d invalid; most edges %d; a face's "
			"vertex off its plane by %.3f mm, a vertex outside a plane by %.4f mm, of the cell outside by %.4f mm; volume off "
			"%.1e\n",
			what, run->cells, run->faces, run->welded, run->reduced, run->none, run->invalid, run->maxEdges,
			1e3 * (double)run->offPlane, 1e3 * (double)run->outside, 1e3 * (double)run->cut, (double)run->volumeOff );
	// Every cell has a hull, from its own faces; the hull is the cell to a thousandth of its volume; its planes are
	// within 10 um of their own vertices (LP_HULL_WELD_PLANE) and the hull is convex to the floats' precision
	ENSURE( run->cells > 100 && run->none == 0 && run->invalid == 0 );
	ENSURE( run->faces == run->cells && run->reduced == 0 && run->welded > 0 );
	ENSURE( run->maxEdges <= LP_PHYS_MAX_HULL_EDGES );
	ENSURE( run->volumeOff < 1e-3f );
	ENSURE( run->offPlane <= 1.2f * LP_HULL_WELD_PLANE && run->outside < 2e-5f && run->cut < 2e-5f );
	return 0;
}

// The physics hull of milestone 11a's C6, as the engine makes it: every cell that needs a hull, of three bombarded
// scenes and of a stone block broken through eight generations, has one from its own faces welded (the job's own
// hull, lpShape_CreateHull), none by the reduced step, none by quickhull and none without
static int TestCellHulls( void )
{
	const int scenes[3][2] = { { lp_sceneKeep, 4 }, { lp_sceneTown, 3 }, { lp_sceneLumber, 12 } };
	for ( int k = 0; k < 3; ++k )
	{
		CellHulls run;
		memset( &run, 0, sizeof( run ) );
		run.growth.target = -1;
		Sim s = CreateSimWorkers( scenes[k][0], 4 );
		lpWorld_SetFractureHook( s.world, CellHullsHook, &run );
		for ( int tick = 0; tick < 300; ++tick )
		{
			lpSceneBombard( s.world, scenes[k][0], tick, scenes[k][1] );
			lpWorld_Step( s.world, 1.0f / 60.0f, 4 );
		}
		DestroySim( &s );
		ENSURE( CheckCellHulls( lpSceneName( scenes[k][0] ), &run ) == 0 );
	}
	CellHulls run;
	memset( &run, 0, sizeof( run ) );
	int reached[9] = { 0 };
	ENSURE( GrowStone( &run.growth, CellHullsHook, 8, 8, reached ) == 0 );
	ENSURE( CheckCellHulls( "stone, 8 generations", &run ) == 0 );
	return 0;
}

// The weld census of milestone 11a's C7 (lpf_bench --check-welds): a world with one steps as a world without; on the
// keep under bombardment the weld test takes every pair that is within the margin by its true distance (Box3D's GJK,
// which only the census asks), and none beyond 6 cm
static int TestWeldCensus( void )
{
	uint64_t hashes[2];
	lpWeldCensus* census = NULL;
	for ( int k = 0; k < 2; ++k )
	{
		lpWorldDef def = lpDefaultWorldDef();
		def.workerCount = 4;
		lpWorld* world = lpCreateWorld( &def );
		if ( k == 1 )
		{
			census = lpWeldCensus_Create( world ); // before the scene, for its own welds
		}
		lpBuildScene( world, lp_sceneKeep );
		for ( int tick = 0; tick < 240; ++tick )
		{
			lpSceneBombard( world, lp_sceneKeep, tick, 4 );
			lpWorld_Step( world, 1.0f / 60.0f, 4 );
		}
		hashes[k] = lpWorld_Hash( world );
		lpDestroyWorld( world );
	}
	lpWeldCensus_Finish( census );
	const lpWeldTally* made = census->at;
	const lpWeldTally* step = census->at + 1;
	printf( "  the keep's own welds: %lld pairs examined, %lld welded (farthest %.2f cm); in 240 steps: %lld examined, %lld "
			"welded (farthest %.2f cm); within the margin and refused %lld\n",
			(long long)made->examined, (long long)made->welds, 100.0 * (double)made->farthest.distance, (long long)step->examined,
			(long long)step->welds, 100.0 * (double)step->farthest.distance, (long long)( made->missed + step->missed ) );
	ENSURE( hashes[0] == hashes[1] );
	ENSURE( made->examined > 100 && made->welds > 100 );
	ENSURE( step->examined > 500 && step->welds > 200 );
	ENSURE( made->missed == 0 && step->missed == 0 && made->disagreed == 0 && step->disagreed == 0 );
	// Bins 0 to 3 are within 3 cm; the last is beyond 6 cm
	ENSURE( made->bins[0] + made->bins[1] + made->bins[2] + made->bins[3] == made->welds );
	ENSURE( step->bins[LP_WELD_BINS - 1] == 0 );
	const lpWeldStats* did = &step->stats;
	ENSURE( did->directions[lp_weldCheckedYes] > 0 && did->directions[lp_weldCheckedNo] > 0 && did->overflows == 0 );
	lpWeldCensus_Destroy( census );
	return 0;
}

static int TestFractureStatsWorkers( void )
{
	enum
	{
		ticks = 240
	};
	static uint64_t a[ticks], b[ticks], sa[ticks], sb[ticks];
	static CheckRun one, eight;
	lpStats stOne, stEight;
	RunChecked( 1, ticks, &one, a, sa, &stOne );
	RunChecked( 8, ticks, &eight, b, sb, &stEight );
	ENSURE( a[ticks - 1] == b[ticks - 1] );
	lpFractureStats x = one.stats, y = eight.stats;
	x.voronoiMs = x.mergeMs = x.hullMs = x.bondMs = x.chipMs = 0.0f;
	y.voronoiMs = y.mergeMs = y.hullMs = y.bondMs = y.chipMs = 0.0f;
	ENSURE( memcmp( &x, &y, sizeof( x ) ) == 0 ); // ints and floats only: no padding
	const lpFractureCheck* p = &one.check;
	const lpFractureCheck* q = &eight.check;
	ENSURE( one.jobs == eight.jobs && p->jobs == q->jobs && lpFractureCheck_Violations( p ) == lpFractureCheck_Violations( q ) );
	ENSURE( p->tilingMaxError == q->tilingMaxError && p->overlapTotal == q->overlapTotal && p->siblingNear == q->siblingNear &&
			p->siblingMaxDistance == q->siblingMaxDistance && p->maxConvexExcess == q->maxConvexExcess &&
			p->maxContainExcess == q->maxContainExcess && p->chipMaxTilingError == q->chipMaxTilingError &&
			p->census.minEdge == q->census.minEdge && p->census.closePairs == q->census.closePairs );
	ENSURE( stOne.clipFailures == stEight.clipFailures );
	printf( "  %d jobs, %d cells, %d clips, %d violations at 1 and 8 workers alike\n", one.jobs, x.outputCells, x.exactClips,
			lpFractureCheck_Violations( p ) );
	return 0;
}

// One anchored piece of a static object, its centre at p in the object's frame
static int RangePiece( lpWorld* w, lpVec3 p, lpVec3 halfExtents, uint8_t material )
{
	lpPartDef part = lpDefaultPartDef();
	part.halfExtents = halfExtents;
	part.transform.p = p;
	part.material = material;
	part.grainAxis = (lpVec3){ 1.0f, 0.0f, 0.0f };
	part.anchored = true;
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = true;
	def.parts = &part;
	def.partCount = 1;
	return lpCreateObject( w, &def );
}

static void RangeBlast( lpWorld* w, lpVec3 p, float radius, float energy )
{
	lpImpactDef im = { 0 };
	im.point = (lpPos){ p.x, p.y, p.z + 0.25f };
	im.direction = (lpVec3){ 0.0f, 0.0f, -1.0f };
	im.radius = radius;
	im.energy = energy;
	im.impulse = 6.0f;
	im.explosion = true;
	lpWorld_AddImpact( w, &im );
}

// Exact fracture holds to the edge of its range: pieces 120 m from their body's origin (the grid ends at 128 m) break
// by every pattern into cells that tile exactly. Past the range there is no second path (milestone 11a, C8: every
// piece is exact): an object with a part that cannot be made exact is refused whole, and nothing of it is made. Ground
// larger than the range is several objects (TestGroundOfTwoObjects).
static int TestFractureAtRange( void )
{
	const lpVec3 at[4] = { { 120.0f, 1.5f, 120.0f }, { 120.0f, 1.5f, -120.0f }, { -120.0f, 1.5f, 120.0f }, { -120.0f, 1.5f, -120.0f } };
	Sim s = CreateSimWorkers( -1, 1 );
	ENSURE( RangePiece( s.world, at[0], (lpVec3){ 3.0f, 1.5f, 0.2f }, lp_concrete ) >= 0 );
	ENSURE( RangePiece( s.world, at[1], (lpVec3){ 3.0f, 0.15f, 0.15f }, lp_wood ) >= 0 );
	ENSURE( RangePiece( s.world, at[2], (lpVec3){ 1.5f, 1.0f, 0.02f }, lp_glass ) >= 0 );
	ENSURE( RangePiece( s.world, at[3], (lpVec3){ 3.0f, 1.5f, 0.15f }, lp_brick ) >= 0 );
	lpWorld_SettleStructures( s.world );
	static CheckRun run;
	memset( &run, 0, sizeof( run ) );
	lpFractureCheck_Init( &run.check );
	lpWorld_SetFractureHook( s.world, CheckHook, &run );
	for ( int round = 0; round < 3; ++round )
	{
		RangeBlast( s.world, lpAdd( at[0], (lpVec3){ 0.8f * (float)round - 0.6f, 0.2f, 0.0f } ), 1.2f, 60000.0f );
		RangeBlast( s.world, lpAdd( at[1], (lpVec3){ 0.9f * (float)round - 1.0f, 0.0f, 0.0f } ), 0.7f, 25000.0f );
		RangeBlast( s.world, lpAdd( at[2], (lpVec3){ 0.5f * (float)round - 0.4f, 0.1f, -0.2f } ), 0.6f, 4000.0f );
		RangeBlast( s.world, lpAdd( at[3], (lpVec3){ 0.8f * (float)round - 0.6f, 0.0f, 0.0f } ), 1.2f, 60000.0f );
		for ( int tick = 0; tick < 20; ++tick )
		{
			lpWorld_Step( s.world, 1.0f / 60.0f, 4 );
			ENSURE( lpWorld_Validate( s.world ) );
		}
	}
	const lpFractureStats* st = &run.stats;
	const lpFractureCheck* c = &run.check;
	printf( "  at 120 m: %d jobs (impact %d, grain %d, radial %d, masonry %d), %d cells out, %d clips; %d violations, tiling "
			"within %.2g, the farthest vertex at %.2f m\n",
			run.jobs, run.patterns[lp_breakImpact], run.patterns[lp_breakGrain], run.patterns[lp_breakRadial],
			run.patterns[lp_breakMasonry], st->outputCells, st->exactClips, lpFractureCheck_Violations( c ), c->tilingMaxError,
			c->census.maxCoordinate );
	printf( "  violations: tiling %d, overlap %d, siblings near %d unmatched %d, invalid %d, contain %d, chips %d %d\n",
			c->tilingViolations, c->overlapViolations, c->siblingNear, c->siblingUnmatched, c->invalidCells,
			c->containViolations, c->chipViolations, c->chipMismatches );
	ENSURE( run.patterns[lp_breakImpact] > 0 && run.patterns[lp_breakGrain] > 0 && run.patterns[lp_breakRadial] > 0 &&
			run.patterns[lp_breakMasonry] > 0 );
	ENSURE( st->clipOverflows == 0 && st->failureCount == 0 );
	ENSURE( c->jobs >= 8 && c->exactCells == c->outputCells && lpFractureCheck_Violations( c ) == 0 );
	ENSURE( c->census.maxCoordinate > 119.0 && c->census.beyondRange == 0 );
	DestroySim( &s );

	// Refused, each with its line on stderr, and the world as it was: no body, no piece, the same hash
	s = CreateSimWorkers( -1, 1 );
	ENSURE( RangePiece( s.world, (lpVec3){ 0.0f, 1.5f, 0.0f }, (lpVec3){ 3.0f, 1.5f, 0.2f }, lp_concrete ) >= 0 );
	int bodies = lpWorld_GetBodyCapacity( s.world );
	int pieces = s.world->pieces.count;
	int detonators = s.world->detonators.count;
	uint64_t hash = lpWorld_Hash( s.world );
	printf( "  five objects and a template that must be refused (their lines are on stderr):\n" );
	fflush( stdout );

	// a wall whose far end is at 130 m from its object's origin
	ENSURE( RangePiece( s.world, (lpVec3){ 127.0f, 1.5f, 0.0f }, (lpVec3){ 3.0f, 1.5f, 0.2f }, lp_concrete ) == -1 );
	// a ground slab 300 m across as one part
	ENSURE( RangePiece( s.world, (lpVec3){ 0.0f, -0.5f, 0.0f }, (lpVec3){ 150.0f, 0.5f, 150.0f }, lp_ground ) == -1 );

	// points that lie in one plane, a part thinner than 0.1 mm, and a good part beside a bad one: the whole object
	lpVec3 flat[5] = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, 1.0f }, { 0.5f, 0.0f, 0.3f } };
	lpPartDef parts[2];
	parts[0] = lpDefaultPartDef();
	parts[0].halfExtents = (lpVec3){ 0.5f, 0.5f, 0.5f };
	parts[0].transform.p = (lpVec3){ 0.0f, 3.0f, 0.0f };
	parts[0].material = lp_concrete;
	parts[0].detonator.radius = 2.0f; // a detonator of a refused object is not made either
	parts[0].detonator.energy = 1000.0f;
	parts[1] = lpDefaultPartDef();
	parts[1].material = lp_concrete;
	parts[1].points = flat;
	parts[1].pointCount = 5;
	lpObjectDef def = lpDefaultObjectDef();
	def.parts = parts + 1;
	def.partCount = 1;
	ENSURE( lpCreateObject( s.world, &def ) == -1 );
	def.parts = parts;
	def.partCount = 2;
	ENSURE( lpCreateObject( s.world, &def ) == -1 );
	ENSURE( lpWorld_AddTemplate( s.world, &def ) == -1 );
	parts[1].points = NULL;
	parts[1].pointCount = 0;
	parts[1].halfExtents = (lpVec3){ 0.5f, 2e-5f, 0.5f };
	ENSURE( lpCreateObject( s.world, &def ) == -1 );
	fflush( stderr );

	ENSURE( lpWorld_GetBodyCapacity( s.world ) == bodies && s.world->pieces.count == pieces );
	ENSURE( s.world->detonators.count == detonators && s.world->templates.count == 0 );
	ENSURE( lpWorld_Hash( s.world ) == hash && lpWorld_Validate( s.world ) );

	// and the same parts made right are taken: the good one alone, as an object and as a template
	def.partCount = 1;
	ENSURE( lpCreateObject( s.world, &def ) >= 0 );
	ENSURE( lpWorld_AddTemplate( s.world, &def ) == 0 );
	ENSURE( s.world->pieces.count == pieces + 1 && lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// Ground wider than an object may be (+-128 m in its own frame) is several objects: two static slabs of 60 m by
// 200 m, each its own object with its own transform, end to end along z, 400 m of ground in all. A crate dropped
// across their seam comes to rest on both as its twin does on one slab, and a car driven over the seam at full
// throttle goes as its twin does over plain ground (its wheels are shape casts). What slides over the seam on its
// hull is TestSeamLikeParts's.
static int TestGroundOfTwoObjects( void )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.workerCount = 1;
	Sim s;
	s.world = lpCreateWorld( &ld );
	for ( int k = 0; k < 2; ++k )
	{
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = (lpVec3){ 30.0f, 0.5f, 100.0f };
		part.transform.p = (lpVec3){ 0.0f, -0.5f, 0.0f };
		part.material = lp_ground;
		part.anchored = true;
		lpObjectDef def = lpDefaultObjectDef();
		def.isStatic = true;
		def.parts = &part;
		def.partCount = 1;
		def.transform.p = (lpPos){ 0.0, 0.0, k == 0 ? -100.0 : 100.0 };
		ENSURE( lpCreateObject( s.world, &def ) >= 0 );
	}

	// A crate across the seam at z = 0, and its twin in the middle of a slab
	int crates[2];
	for ( int k = 0; k < 2; ++k )
	{
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = (lpVec3){ 0.4f, 0.3f, 0.6f };
		part.material = lp_wood;
		lpObjectDef def = lpDefaultObjectDef();
		def.isStatic = false;
		def.parts = &part;
		def.partCount = 1;
		def.transform.p = (lpPos){ -8.0, 0.8, k == 0 ? 0.0 : 64.0 };
		crates[k] = lpCreateObject( s.world, &def );
		ENSURE( crates[k] >= 0 );
	}
	// A car that starts 12 m short of the seam and drives over it (forward is +z), and its twin on the far slab
	int cars[2];
	const float starts[2] = { -12.0f, 52.0f };
	for ( int k = 0; k < 2; ++k )
	{
		cars[k] = lpAddCar( s.world, (lpVec3){ 6.0f, 0.0f, starts[k] }, 0.0f, 0 );
		ENSURE( cars[k] >= 0 );
	}
	ENSURE( lpWorld_Validate( s.world ) );
	Run( &s, 30 );
	lpVehicleControl go = { 1.0f, 0.0f, 0.0f, false };
	lpWorld_SetVehicleControl( s.world, cars[0], &go );
	lpWorld_SetVehicleControl( s.world, cars[1], &go );
	float worstHeight = 0.0f, worstSpeed = 0.0f;
	int grounded[2] = { 4, 4 };
	lpWorldTransform rest[2]; // where each crate lay when last seen as a body of its own (at rest it joins the rubble)
	int seen[2] = { 0, 0 };
	float crateSpeed[2] = { 1.0f, 1.0f };
	for ( int tick = 0; tick < 300; ++tick )
	{
		Run( &s, 1 );
		for ( int k = 0; k < 2; ++k )
		{
			if ( lpWorld_GetBodyTransform( s.world, crates[k], &rest[k] ) )
			{
				seen[k] = tick;
				crateSpeed[k] = lpLength( lpWorld_GetBodyInfo( s.world, crates[k] ).linearVelocity );
			}
		}
		lpVehicleState a = lpWorld_GetVehicleState( s.world, cars[0] );
		lpVehicleState b = lpWorld_GetVehicleState( s.world, cars[1] );
		worstHeight = lpMaxFloat( worstHeight, fabsf( (float)( a.position.y - b.position.y ) ) );
		worstSpeed = lpMaxFloat( worstSpeed, fabsf( a.speed - b.speed ) );
		grounded[0] = a.grounded < grounded[0] ? a.grounded : grounded[0];
		grounded[1] = b.grounded < grounded[1] ? b.grounded : grounded[1];
	}
	lpVehicleState a = lpWorld_GetVehicleState( s.world, cars[0] );
	lpVehicleState b = lpWorld_GetVehicleState( s.world, cars[1] );
	double wentA = a.position.z - (double)starts[0], wentB = b.position.z - (double)starts[1];
	ENSURE( seen[0] > 30 && seen[1] > 30 && crateSpeed[0] < 0.05f && crateSpeed[1] < 0.05f );
	printf( "  the car over the seam went %.2f m and does %.2f m/s, its twin on one slab %.2f m and %.2f m/s; on the way "
			"their heights differ by %.4f m at most, their speeds by %.3f m/s; the crate across the seam rests at y %.4f, "
			"its twin at %.4f\n",
			wentA, (double)a.speed, wentB, (double)b.speed, (double)worstHeight, (double)worstSpeed, rest[0].p.y, rest[1].p.y );
	// The car crossed the seam (it started 12 m short of it), on four wheels all the way, as its twin went
	ENSURE( a.position.z > 5.0 && a.attached == 4 && b.attached == 4 && grounded[0] == grounded[1] );
	ENSURE( fabs( wentA - wentB ) < 0.05 && worstHeight < 0.005f && worstSpeed < 0.05f );
	ENSURE( fabs( a.position.x - b.position.x ) < 0.05 );
	// The crate lies flat on both slabs where it fell, as its twin on one
	ENSURE( fabs( rest[0].p.y - rest[1].p.y ) < 0.002 && fabs( rest[0].p.y - 0.3 ) < 0.02 );
	ENSURE( fabs( rest[0].p.z ) < 0.02 && fabs( rest[0].p.x + 8.0 ) < 0.02 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// A kept cell stays anchored exactly when it keeps a face on the plane its piece was anchored through (milestone 11a's
// C8c: the piece carries that plane as an integer plane, and the cell has it or has it not, with no tolerance). Three
// anchored stone blocks of 1.6 x 2 x 1 m side by side, blasted five times at mid height: on the structure, after every
// step, a piece of stone is anchored exactly when it has a face on y = 0 facing down.
static int TestAnchorFollowsFace( void )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.workerCount = 1;
	Sim s = CreateSimDef( ld, -1 );
	lpWorld* w = s.world;
	lpPartDef parts[3];
	for ( int k = 0; k < 3; ++k )
	{
		parts[k] = lpDefaultPartDef();
		parts[k].halfExtents = (lpVec3){ 0.8f, 1.0f, 0.5f };
		parts[k].transform.p = (lpVec3){ 1.6f * (float)( k - 1 ), 1.0f, 0.0f };
		parts[k].material = lp_stone;
		parts[k].anchored = true;
	}
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = true;
	def.parts = parts;
	def.partCount = 3;
	ENSURE( lpCreateObject( w, &def ) >= 0 );
	lpWorld_SettleStructures( w );
	int anchoredCells = 0, freedCells = 0, wrong = 0, checked = 0, mostFreed = 0;
	for ( int tick = 0; tick < 150; ++tick )
	{
		if ( tick % 30 == 0 )
		{
			lpImpactDef im = { 0 };
			im.point = (lpPos){ -1.6 + 0.8 * (double)( tick / 30 ), 1.1, 0.5 };
			im.direction = (lpVec3){ 0.0f, 0.0f, -1.0f };
			im.radius = 1.2f;
			im.energy = 120000.0f;
			im.impulse = 4.0f;
			im.explosion = true;
			lpWorld_AddImpact( w, &im );
		}
		Run( &s, 1 );
		anchoredCells = 0;
		freedCells = 0;
		for ( int i = 0; i < w->pieces.count; ++i )
		{
			const lpPiece* p = w->pieces.data + i;
			if ( p->shape == NULL || p->body < 0 || p->material != lp_stone || w->bodies.data[p->body].kind != lp_kindStructure )
			{
				continue;
			}
			bool onGround = false;
			for ( int f = 0; f < p->shape->faceCount; ++f )
			{
				lpPlane plane = p->shape->faces[f].plane;
				onGround = onGround || ( plane.normal.y < -0.999999f && fabsf( plane.offset ) < 1e-6f );
			}
			wrong += p->anchored != onGround ? 1 : 0;
			checked += 1;
			anchoredCells += p->depth > 0 && p->anchored ? 1 : 0;
			freedCells += p->depth > 0 && p->anchored == false ? 1 : 0;
		}
		mostFreed = freedCells > mostFreed ? freedCells : mostFreed;
	}
	printf( "  after five blasts: %d cells still anchored, %d on the structure and not (%d at most on the way); %d pieces "
			"checked over 150 steps, %d wrong\n",
			anchoredCells, freedCells, mostFreed, checked, wrong );
	ENSURE( wrong == 0 && anchoredCells > 5 && mostFreed > 5 );
	ENSURE( lpWorld_Validate( w ) );
	DestroySim( &s );
	return 0;
}

// ---- what slides across a seam ----

// The ground under a slide: 120 m along z with a seam at z = 0, as two objects (layout 0) or as two parts of one object
// (1), or one slab without a seam (2)
static void SeamGround( lpWorld* world, int layout )
{
	lpPartDef parts[2];
	for ( int k = 0; k < 2; ++k )
	{
		parts[k] = lpDefaultPartDef();
		parts[k].halfExtents = (lpVec3){ 30.0f, 0.5f, layout == 2 ? 60.0f : 30.0f };
		parts[k].transform.p = (lpVec3){ 0.0f, -0.5f, layout == 1 ? ( k == 0 ? -30.0f : 30.0f ) : 0.0f };
		parts[k].material = lp_ground;
		parts[k].anchored = true;
	}
	int objects = layout == 0 ? 2 : 1;
	for ( int k = 0; k < objects; ++k )
	{
		lpObjectDef def = lpDefaultObjectDef();
		def.isStatic = true;
		def.parts = parts + k;
		def.partCount = layout == 1 ? 2 : 1;
		def.transform.p = (lpPos){ 0.0, 0.0, layout == 0 ? ( k == 0 ? -30.0 : 30.0 ) : 0.0 };
		int body = lpCreateObject( world, &def );
		LP_ASSERT( body >= 0 );
		(void)body;
	}
}

typedef struct SeamSlide
{
	double slid; // along z, from where it started to where it lay when last seen as a body of its own
	float side;	 // and across
	float hop;	 // its largest upward speed on the way
	float spin;	 // and its largest spin, rad/s
	float endY;
} SeamSlide;

// One body pushed along +z from `lead` metres short of the seam, for five seconds. kind 0: a wooden crate of
// 0.8 x 0.6 x 1.2 m; 1: a stone chunk of seven points with a flat base. pitch and yaw in degrees.
static SeamSlide SlideOverSeam( int layout, int kind, float speed, float pitch, float yaw, float lead )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.workerCount = 1;
	lpWorld* world = lpCreateWorld( &ld );
	SeamGround( world, layout );
	const lpVec3 chunk[7] = { { -0.35f, -0.2f, -0.5f }, { 0.4f, -0.2f, -0.45f }, { 0.3f, -0.2f, 0.5f }, { -0.4f, -0.2f, 0.4f },
							  { -0.2f, 0.25f, -0.3f }, { 0.25f, 0.2f, 0.1f },	 { 0.0f, 0.15f, 0.45f } };
	lpPartDef part = lpDefaultPartDef();
	if ( kind == 0 )
	{
		part.halfExtents = (lpVec3){ 0.4f, 0.3f, 0.6f };
		part.material = lp_wood;
	}
	else
	{
		part.points = chunk;
		part.pointCount = 7;
		part.material = lp_stone;
	}
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = false;
	def.parts = &part;
	def.partCount = 1;
	float height = ( kind == 0 ? 0.3f : 0.2f ) + ( pitch != 0.0f ? 0.018f : 0.002f ); // a pitched one's low edge clears
	def.transform.p = (lpPos){ -6.0, (double)height, -(double)lead };
	const float rad = 3.14159265f / 180.0f;
	def.transform.q = lpMulQuat( lpMakeQuatFromAxisAngle( (lpVec3){ 0.0f, 1.0f, 0.0f }, yaw * rad ),
								 lpMakeQuatFromAxisAngle( (lpVec3){ 1.0f, 0.0f, 0.0f }, pitch * rad ) );
	def.linearVelocity = (lpVec3){ 0.0f, 0.0f, speed };
	int body = lpCreateObject( world, &def );
	SeamSlide slide = { 0 };
	lpWorldTransform last = def.transform;
	for ( int tick = 0; tick < 300 && body >= 0; ++tick )
	{
		lpWorld_Step( world, 1.0f / 60.0f, 4 );
		lpWorldTransform x;
		if ( lpWorld_GetBodyTransform( world, body, &x ) )
		{
			lpBodyInfo info = lpWorld_GetBodyInfo( world, body );
			last = x;
			if ( tick > 3 ) // past the first touch of the ground
			{
				slide.hop = lpMaxFloat( slide.hop, info.linearVelocity.y );
				slide.spin = lpMaxFloat( slide.spin, lpLength( info.angularVelocity ) );
			}
		}
	}
	slide.slid = last.p.z + (double)lead;
	slide.side = (float)( last.p.x + 6.0 );
	slide.endY = (float)last.p.y;
	lpDestroyWorld( world );
	return slide;
}

// A seam between two ground objects is a seam between two parts of one object, no more: a crate or a chunk of stone
// pushed across it at 3 and at 8 m/s, flat, pitched and yawed, with its leading edge reaching the seam at every stage
// of the slide (24 starts each), goes as the same body does across the seam of two parts of one object.
// And it measures, without failing on it, what such a seam does to a slide: against the same body on one slab, a
// share of the slides catch on the seam (the ghost edge: Box3D collides a hull with each static hull apart, so the
// leading edge meets the next hull's side face), stop short, hop and spin. A known defect of every seam between
// static pieces (the catalogue's S15), the physics core's to fix.
static int TestSeamLikeParts( void )
{
	// kind, speed, pitch, yaw
	const float kinds[11][4] = { { 0, 3, 0, 0 },  { 0, 3, 3, 0 },  { 0, 3, 0, 20 }, { 0, 8, 0, 0 }, { 0, 8, 3, 0 }, { 0, 8, -3, 0 },
								 { 0, 8, 0, 20 }, { 0, 8, 3, 20 }, { 1, 3, 0, 0 },	{ 1, 8, 0, 0 }, { 1, 8, 0, 35 } };
	const int starts = 24;
	int slides = 0, apart = 0;
	double worstApart = 0.0;
	float worstHopApart = 0.0f, slabHop = 0.0f, lowest = 1.0f;
	for ( int i = 0; i < 11; ++i )
	{
		int caught[2] = { 0, 0 };
		double shortBy = 0.0, slabSlid = 0.0;
		float hop = 0.0f, spin = 0.0f, side = 0.0f;
		for ( int r = 0; r < starts; ++r )
		{
			// From 0.7 m short of the seam (the leading edge nearly on it) to most of the length of the slide
			float span = kinds[i][1] < 5.0f ? 0.55f : 4.0f;
			float lead = 0.7f + span * ( (float)r + 0.37f ) / (float)starts;
			SeamSlide s[3];
			for ( int layout = 0; layout < 3; ++layout )
			{
				s[layout] = SlideOverSeam( layout, (int)kinds[i][0], kinds[i][1], kinds[i][2], kinds[i][3], lead );
			}
			for ( int k = 0; k < 2; ++k )
			{
				caught[k] += fabs( s[2].slid - s[k].slid ) > 0.05 || s[k].hop > s[2].hop + 0.1f ? 1 : 0;
			}
			shortBy = fabs( s[2].slid - s[0].slid ) > fabs( shortBy ) ? s[2].slid - s[0].slid : shortBy;
			hop = lpMaxFloat( hop, s[0].hop );
			spin = lpMaxFloat( spin, s[0].spin );
			side = lpMaxFloat( side, fabsf( s[0].side - s[2].side ) );
			slabHop = lpMaxFloat( slabHop, s[2].hop );
			slabSlid = s[2].slid;
			lowest = lpMinFloat( lowest, lpMinFloat( s[0].endY, s[1].endY ) );
			// Two objects against two parts
			double d = fabs( s[0].slid - s[1].slid );
			float dh = fabsf( s[0].hop - s[1].hop );
			worstApart = d > worstApart ? d : worstApart;
			worstHopApart = lpMaxFloat( worstHopApart, dh );
			apart += d > 0.01 || dh > 0.01f || fabsf( s[0].side - s[1].side ) > 0.01f ? 1 : 0;
			slides += 1;
		}
		printf( "  %s at %g m/s, pitch %+g, yaw %g: %d of %d catch on the seam of two objects (%d on two parts'): at worst %.2f m "
				"short of the %.2f m it slides on one slab, up at %.2f m/s, %.1f rad/s, %.2f m aside\n",
				kinds[i][0] == 0.0f ? "crate" : "chunk", (double)kinds[i][1], (double)kinds[i][2], (double)kinds[i][3], caught[0], starts,
				caught[1], shortBy, slabSlid, (double)hop, (double)spin, (double)side );
	}
	printf( "  two objects against two parts of one: %d of %d slides differ by more than 1 cm or 1 cm/s, at worst by %.3f m and "
			"%.3f m/s; on one slab nothing goes up faster than %.3f m/s\n",
			apart, slides, worstApart, (double)worstHopApart, (double)slabHop );
	// The outcome: the two seams are one kind. Set from perturbed runs (other starts, 1,067 slides a set, four sets):
	// 10 to 17 slides of 1,067 differ by more than a centimetre, by 6.2 cm and 0.10 m/s at worst.
	ENSURE( slides == 264 && 20 * apart <= slides && worstApart < 0.25 && worstHopApart < 0.5f );
	// The hops are the seam's (nothing hops on one slab), and nothing ends in the ground
	ENSURE( slabHop < 0.05f && lowest > 0.1f );
	return 0;
}

// A 40 m brick wall, one piece standing on the ground in a calm world (its course grid starts at the ground)
static Sim LongWall( void )
{
	Sim s = CreateSim( -1 );
	lpPartDef part = lpDefaultPartDef();
	part.halfExtents = (lpVec3){ 20.0f, 1.5f, 0.15f };
	part.transform.p = (lpVec3){ 0.0f, 1.5f, 0.0f };
	part.material = lp_brick;
	part.color = 0xB5553Au;
	part.anchored = true;
	lpObjectDef def = lpDefaultObjectDef();
	def.isStatic = true;
	def.parts = &part;
	def.partCount = 1;
	lpCreateObject( s.world, &def );
	lpWorld_SettleStructures( s.world );
	return s;
}

static void BlastWall( Sim* s, float x )
{
	lpImpactDef im = { 0 };
	im.point = (lpPos){ x, 1.4f, 0.15f };
	im.direction = (lpVec3){ 0.0f, 0.0f, -1.0f };
	im.radius = 1.4f;
	im.energy = 80000.0f;
	im.impulse = 12.0f;
	im.explosion = true;
	lpWorld_AddImpact( s->world, &im );
}

// A brick piece still standing in the wall (in a structure body)
static bool InWall( const lpWorld* w, int piece )
{
	const lpPiece* p = w->pieces.data + piece;
	return p->body >= 0 && p->shape != NULL && p->material == lp_brick && w->bodies.data[p->body].kind == lp_kindStructure;
}

// Points of the wall far from both blasts (more than 4 m along it) that no standing piece of it holds
static int MissingFarWall( const lpWorld* w )
{
	int missing = 0;
	for ( float x = -19.75f; x < 20.0f; x += 0.5f )
	{
		if ( fabsf( x + 12.0f ) <= 4.0f || fabsf( x - 12.0f ) <= 4.0f )
		{
			continue;
		}
		for ( float y = 0.2f; y < 3.0f; y += 0.4f )
		{
			bool held = false;
			for ( int i = 0; i < w->pieces.count && held == false; ++i )
			{
				held = InWall( w, i ) &&
					   lpShape_SignedDistance( w->pieces.data[i].shape, lpWorld_ToBodyFrame( w, i, (lpPos){ x, y, 0.0f } ) ) < 0.0f;
			}
			missing += held ? 0 : 1;
		}
	}
	return missing;
}

// A blast's effects stay local. A grenade at one end of a long brick wall breaks it in its zone (loose bricks, cracked
// bands) and cuts nothing far from it. A second grenade at the other end leaves everything near the first exactly as
// it was without it: the pieces bit for bit and the bonds between them (their contact, joint and health), half a
// second on. Two seconds on, when the stress checks have judged what the blasts left, every cut face of the wall still
// lies within 4 m of a blast along it, and the wall beyond stands whole. It promises nothing about the load the wall
// carries.
// Two Voronoi sites more than 128 m apart on an axis can have a bisector past a plane's range. The review of 11a: a
// box 254 m long, two sites, and the cut skipped on both sides, so the job made two cells that were each the whole box
// (seed 3). Now the later site of such a pair goes before any cell is made, so whatever the sites, the cells tile the
// box and share no volume; with one site left the box stays whole.
static int TestLongPieceSites( void )
{
	lpPoly box;
	lpPoly_MakeBox( &box, (lpVec3){ 127.0f, 2.0f, 2.0f }, lpTransform_identity, 0 );
	lpXPoly* exact = malloc( sizeof( lpXPoly ) );
	ENSURE( exact != NULL );
	lpFractureCheck check;
	lpFractureCheck_Init( &check );
	int split = 0, whole = 0, unbisected = 0, rejects = 0;
	for ( int seed = 0; seed < 100; ++seed )
	{
		lpFractureInput input = { 0 };
		input.parent = &box;
		input.radius = 300.0f;
		input.fragmentSize = 1.0f;
		input.maxCells = seed < 50 ? 2 : 12;
		input.pattern = lp_breakImpact;
		input.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
		input.seed = (uint64_t)seed;
		lpShape* cells[LP_MAX_SITES];
		int sites[LP_MAX_SITES];
		lpFractureStats stats = { 0 };
		lpFractureJob* job = PatternJob( &input, NULL );
		ENSURE( job != NULL );
		lpFractureWork* work = lpFractureWork_Create();
		int count = lpFracture_RunPattern( job, work, cells, sites, &stats, NULL );
		lpXPoly_FromForm( job->poly.faces, job->poly.faceCount, job->poly.indices, job->poly.indexCount, job->poly.vertexCount,
						  job->planes, (const uint8_t( * )[3])job->triples, exact );
		lpFractureWork_Destroy( work );
		lpFractureJob_Destroy( job );
		unbisected += stats.sitesUnbisected;
		rejects += stats.planeRejects + stats.partitionsDiscarded;
		split += count >= 2 ? 1 : 0;
		whole += count < 2 ? 1 : 0;
		if ( count >= 2 )
		{
			lpFractureCheck_Tiling( &check, exact, cells, count );
			lpFractureCheck_Overlap( &check, cells, count );
		}
		if ( seed == 3 )
		{
			ENSURE( stats.sitesUnbisected == 1 && count < 2 ); // the reviewer's job: two sites, one left
		}
		FreeCells( cells, count );
	}
	free( exact );
	printf( "  a box 254 m long, 100 jobs: %d split, %d left whole; %d sites dropped for a bisector that cannot be made, %d "
			"planes refused; %d violations (tiling within %.2g, overlap %.3g m^3)\n",
			split, whole, unbisected, rejects, lpFractureCheck_Violations( &check ), check.tilingMaxError, check.overlapMax );
	ENSURE( unbisected >= 1 && rejects == 0 && split >= 20 );
	ENSURE( lpFractureCheck_Violations( &check ) == 0 );
	return 0;
}

// An object's largest piece struck on a face drawn from rng, `count` times over (hits of 0.6 m and 14 kJ and of 1.3 m
// and 70 kJ by turns, three steps after each), the world's bonds validated after every shot. Returns the shots made
// (fewer when nothing is left to strike), -1 when the bonds were not valid.
static int StrikeLargest( lpWorld* w, lpRandom* rng, uint32_t userId, int count )
{
	int shots = 0;
	for ( int shot = 0; shot < count; ++shot )
	{
		int best = -1;
		for ( int i = 0; i < w->pieces.count; ++i )
		{
			const lpPiece* p = w->pieces.data + i;
			if ( p->shape == NULL || p->body < 0 || p->userId != userId || w->bodies.data[p->body].kind != lp_kindStructure )
			{
				continue;
			}
			best = best < 0 || p->shape->volume > w->pieces.data[best].shape->volume ? i : best;
		}
		if ( best < 0 )
		{
			break;
		}
		const lpPiece* piece = w->pieces.data + best;
		const lpShape* shape = piece->shape;
		int face = (int)( lpRandom_Range( rng, 0.0f, 0.999f ) * (float)shape->faceCount );
		lpVec3 at = lpVec3_zero;
		lpShape_FaceArea( shape, face, &at );
		lpWorldTransform xf = lpPhys_GetTransform( w->phys, w->bodies.data[piece->body].id );
		lpImpactDef impact = { 0 };
		impact.point = lpTransformWorldPoint( xf, at );
		impact.direction = lpRotateVector( xf.q, lpNeg( shape->faces[face].plane.normal ) );
		impact.radius = ( shot & 1 ) != 0 ? 1.3f : 0.6f;
		impact.energy = ( shot & 1 ) != 0 ? 70000.0f : 14000.0f;
		impact.impulse = 6.0f;
		lpWorld_AddImpact( w, &impact );
		for ( int step = 0; step < 3; ++step )
		{
			lpWorld_Step( w, 1.0f / 60.0f, 4 );
		}
		shots += 1;
		if ( lpWorld_ValidateBondGeometry( w ) == false )
		{
			return -1;
		}
	}
	return shots;
}

// A bond by a shared face joins pieces that touch (the review of 11a). The reviewer's world: a wood block 2 m from its
// object's origin, broken fourteen times, each time its largest piece struck on a face. With the face test measuring
// at the origin, two faces 2.2 degrees from opposite were bonded across 6 cm of air there and the engine's own
// validator failed (lpWorld_ValidateBondGeometry: every bond's pieces within 3.5 cm by the exact test).
static int TestFaceBondIsNear( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 0xED6Eull + 822u, 5 );
	lpWorldDef wd = lpDefaultWorldDef();
	wd.workerCount = 1;
	wd.maxDepth = 64;
	wd.fullFractureJobsPerStep = wd.maxFractureJobsPerStep;
	lpWorld* w = lpCreateWorld( &wd );
	lpPartDef part = lpDefaultPartDef();
	part.material = lp_wood;
	float hx = lpRandom_Range( &rng, 0.3f, 1.6f ); // one draw per statement
	float hy = lpRandom_Range( &rng, 0.1f, 1.2f );
	float hz = lpRandom_Range( &rng, 0.05f, 1.4f );
	part.halfExtents = (lpVec3){ hx, hy, hz };
	part.transform.p = (lpVec3){ -2.0f, 2.0f, 2.0f };
	part.anchored = true;
	lpObjectDef od = lpDefaultObjectDef();
	od.isStatic = true;
	od.parts = &part;
	od.partCount = 1;
	od.userId = 9u;
	ENSURE( lpCreateObject( w, &od ) >= 0 );
	int shots = StrikeLargest( w, &rng, 9u, 14 );
	printf( "  %d shots, %d pieces, %d bonds: every bond's pieces touch\n", shots, lpWorld_GetStats( w ).pieceCount, w->bondCount );
	ENSURE( shots >= 10 && w->bondCount > 20 && lpWorld_Validate( w ) );
	lpDestroyWorld( w );
	return 0;
}

// What a run's jobs bonded: pairs of cells bonded more than once in one job, and the facets joined into one bond
typedef struct PairBonds
{
	int jobs, bonds, repeated, facetsJoined, merges;
} PairBonds;

static void PairBondsHook( void* context, const lpFractureJob* job )
{
	PairBonds* run = context;
	run->jobs += 1;
	run->bonds += job->bondCount;
	run->facetsJoined += job->stats.bondFacetsJoined;
	run->merges += job->stats.mergeAccepted;
	for ( int i = 0; i < job->bondCount; ++i )
	{
		for ( int k = i + 1; k < job->bondCount; ++k )
		{
			run->repeated += job->bonds[i].a == job->bonds[k].a && job->bonds[i].b == job->bonds[k].b ? 1 : 0;
		}
	}
}

// Two pieces have one bond (the review of 11a). A piece the keeper merge made of several cells has a facet from each
// against a neighbour of them all, and the job bonded the pair once per facet; when one of the two broke again, each
// of its cells was tried against the other once per bond and bonded each time over the same patch: joints several
// times as strong and as stiff as their contact (435 of the tower rung's 1,983 bonds were such copies). A job joins a
// pair's facets into one bond now, and a broken piece's neighbours are each tried once. A stone block struck again
// and again on its largest piece: no job bonds a pair twice, and the world's validator (one live bond a pair) holds
// after every shot.
static int TestOneBondPerPair( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 0xB02Dull, 7 );
	lpWorldDef wd = lpDefaultWorldDef();
	wd.workerCount = 1;
	wd.maxDepth = 64;
	wd.fullFractureJobsPerStep = wd.maxFractureJobsPerStep;
	lpWorld* w = lpCreateWorld( &wd );
	PairBonds run = { 0 };
	lpWorld_SetFractureHook( w, PairBondsHook, &run );
	lpPartDef part = lpDefaultPartDef();
	part.material = lp_stone;
	part.halfExtents = (lpVec3){ 3.0f, 1.5f, 1.5f };
	part.transform.p = (lpVec3){ 0.0f, 1.5f, 0.0f };
	part.anchored = true;
	lpObjectDef od = lpDefaultObjectDef();
	od.isStatic = true;
	od.parts = &part;
	od.partCount = 1;
	od.userId = 9u;
	ENSURE( lpCreateObject( w, &od ) >= 0 );
	int shots = StrikeLargest( w, &rng, 9u, 12 );
	printf( "  %d shots, %d jobs with %d merges: %d bonds between their cells, %d facets joined into them, %d pairs bonded "
			"twice in a job; %d live bonds, one a pair\n",
			shots, run.jobs, run.merges, run.bonds, run.facetsJoined, run.repeated, w->bondCount );
	ENSURE( shots >= 8 && lpWorld_Validate( w ) );
	ENSURE( run.merges > 0 && run.facetsJoined > 0 ); // the case is there
	ENSURE( run.repeated == 0 );
	lpDestroyWorld( w );
	return 0;
}

// The plan counts courses and bricks in integers, so it checks its ranges first (the review of 11a): a grid, an impact
// or a radius past them gets the impact pattern (-1), with no integer overflowing on the way (the sanitizer builds
// fail on one). The first case is the reviewer's: a course height of 1e-8 m on a piece 100 m below its grid's origin.
static int TestMasonryPlanBounds( void )
{
	lpPoly box;
	lpPoly_MakeBox( &box, (lpVec3){ 1.0f, 1.0f, 1.0f }, lpTransform_identity, 0 );
	lpFractureInput sane = { 0 };
	sane.parent = &box;
	sane.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
	sane.radius = 1.0f;
	sane.outerRadius = 2.0f;
	sane.courseHeight = 0.25f;
	sane.brickLength = 0.5f;
	lpMasonryPlan* plan = lpAlloc( sizeof( lpMasonryPlan ) );
	ENSURE( lpMasonryPlan_Make( &sane, LP_MAX_SITES, plan ) == 1 );

	lpFractureInput in = sane;
	in.gridOrigin.y = 100.0f;
	in.gridImpact.y = -100.0f;
	in.courseHeight = 1e-8f;
	in.brickLength = 1.0f;
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	in = sane;
	in.brickLength = 1e-8f;
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	in = sane;
	in.radius = 1e9f;
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	in = sane;
	in.gridImpact = (lpVec3){ 3e9f, -3e9f, 0.0f };
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	in = sane;
	in.gridOrigin.x = 1e30f;
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	in = sane;
	in.radius = (float)NAN;
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	// A zone whose rows no wall has: within the index range, past the row's
	in = sane;
	in.radius = 3000.0f;
	in.outerRadius = 6000.0f;
	in.courseHeight = 400.0f;
	ENSURE( lpMasonryPlan_Make( &in, LP_MAX_SITES, plan ) == -1 );
	// Just inside the index range (a course index near 2^20), the plan is still made
	in = sane;
	in.gridOrigin.y = -100.0f;
	in.gridImpact.y = 100.0f;
	in.courseHeight = 1.0f / 8192.0f;
	in.brickLength = 0.01f;
	in.radius = 0.002f;
	in.outerRadius = 0.004f;
	int verdict = lpMasonryPlan_Make( &in, LP_MAX_SITES, plan );
	printf( "  courses of 1/8192 m, 100 m up: verdict %d, %d courses from %d\n", verdict, plan->count, plan->count > 0 ? plan->courses[0].k : 0 );
	ENSURE( verdict == 1 && plan->courses[0].k > 800000 );
	lpFree( plan );
	return 0;
}

// A joint across a diagonal run crosses the grid's cube where its own point nearest the origin lies outside it (the
// review of 11a: 165 bricks along (0.8, 0, 0.6) is the point (132, 0, 99)). The joint is then made through another of
// its points, and a wall there is cut as the same wall at the origin is: no joint refused, the same bonded cells (the
// blocks, plates and bands, by count and volume) and as much come loose (a loose brick's chips are drawn by the
// brick's own index, which is another 165 bricks out, so their number may differ).
static int TestMasonryFarJoint( void )
{
	int counts[2] = { 0, 0 }, rejects[2] = { 0, 0 }, kept[2] = { 0, 0 };
	double keptVolume[2] = { 0.0, 0.0 }, looseVolume[2] = { 0.0, 0.0 };
	for ( int far = 0; far < 2; ++far )
	{
		lpVec3 shift = far == 1 ? (lpVec3){ 120.0f, 0.0f, 115.0f } : lpVec3_zero; // 165 bricks along the run, to the bit
		lpPoly box;
		lpPoly_MakeBox( &box, (lpVec3){ 5.25f, 2.0f, 4.75f }, (lpTransform){ shift, lpQuat_identity }, 0 );
		lpFractureInput input = { 0 };
		input.parent = &box;
		input.impact = shift;
		input.radius = 3.0f;
		input.outerRadius = 4.0f;
		input.fragmentSize = 1.0f;
		input.maxCells = 32;
		input.pattern = lp_breakMasonry;
		input.axis = (lpVec3){ 0.8f, 0.0f, 0.6f };
		input.courseHeight = 1.0f;
		input.brickLength = 1.0f;
		input.planSeed = 1;
		lpShape* cells[LP_MAX_SITES];
		int sites[LP_MAX_SITES];
		lpFractureStats stats = { 0 };
		lpPoly made;
		counts[far] = PatternCells( &input, cells, sites, &stats, &made );
		ENSURE( counts[far] > 0 );
		rejects[far] = stats.planeRejects;
		ENSURE( CheckTiling( &made, cells, counts[far], 1e-5f ) == 0 );
		for ( int i = 0; i < counts[far]; ++i )
		{
			kept[far] += sites[i] == LP_SITE_KEEP ? 1 : 0;
			keptVolume[far] += sites[i] == LP_SITE_KEEP ? (double)cells[i]->volume : 0.0;
			looseVolume[far] += sites[i] == LP_SITE_LOOSE ? (double)cells[i]->volume : 0.0;
			lpShape_Destroy( cells[i] );
		}
	}
	printf( "  a wall at the origin and 165 bricks out: %d and %d cells, %d and %d bonded (%.4f and %.4f m^3), loose %.4f and %.4f "
			"m^3, joints refused %d and %d\n",
			counts[0], counts[1], kept[0], kept[1], keptVolume[0], keptVolume[1], looseVolume[0], looseVolume[1], rejects[0],
			rejects[1] );
	ENSURE( rejects[0] == 0 && rejects[1] == 0 );
	ENSURE( kept[0] >= 8 && kept[0] == kept[1] && fabs( keptVolume[0] - keptVolume[1] ) < 1e-4 * keptVolume[0] );
	ENSURE( looseVolume[0] > 1.0 && fabs( looseVolume[0] - looseVolume[1] ) < 1e-4 * looseVolume[0] );
	return 0;
}

static int TestBlastStaysLocal( void )
{
	Sim control = LongWall();
	Sim hit = LongWall();
	BlastWall( &control, -12.0f );
	BlastWall( &hit, -12.0f );
	Run( &control, 60 );
	Run( &hit, 60 );
	BlastWall( &hit, 12.0f );
	Run( &control, 30 );
	Run( &hit, 30 );
	const lpWorld* w = hit.world;

	// Near the first blast, the same pieces and bonds with or without the second
	int nearPieces = 0, samePieces = 0, nearBonds = 0, sameBonds = 0;
	const lpWorld* c = control.world;
	for ( int i = 0; i < c->pieces.count; ++i )
	{
		if ( InWall( c, i ) == false || lpWorld_ToWorldFrame( c, i, c->pieces.data[i].shape->bounds.upperBound ).x >= 0.0f )
		{
			continue;
		}
		nearPieces += 1;
		samePieces += i < w->pieces.count && InWall( w, i ) && w->pieces.data[i].shape->digest == c->pieces.data[i].shape->digest
						  ? 1
						  : 0;
	}
	for ( int i = 0; i < c->bonds.count; ++i )
	{
		const lpBond* a = c->bonds.data + i;
		if ( a->alive == false || InWall( c, a->a ) == false || InWall( c, a->b ) == false ||
			 lpWorld_ToWorldFrame( c, a->a, c->pieces.data[a->a].shape->bounds.upperBound ).x >= 0.0f ||
			 lpWorld_ToWorldFrame( c, a->b, c->pieces.data[a->b].shape->bounds.upperBound ).x >= 0.0f )
		{
			continue;
		}
		nearBonds += 1;
		const lpBond* b = i < w->bonds.count ? w->bonds.data + i : NULL;
		sameBonds += b != NULL && b->alive && b->a == a->a && b->b == a->b && b->joint == a->joint && b->area == a->area &&
							 b->health == a->health && b->centroid.x == a->centroid.x && b->centroid.y == a->centroid.y &&
							 b->centroid.z == a->centroid.z
						 ? 1
						 : 0;
	}
	// Later: no seam runs far from its blast, and the wall far from both stands
	Run( &control, 90 );
	Run( &hit, 90 );
	int cutFaces = 0, farFaces = 0, wallPieces = 0;
	for ( int i = 0; i < w->pieces.count; ++i )
	{
		if ( InWall( w, i ) == false )
		{
			continue;
		}
		wallPieces += 1;
		const lpShape* shape = w->pieces.data[i].shape;
		for ( int f = 0; f < shape->faceCount; ++f )
		{
			const lpFace* face = shape->faces + f;
			if ( face->tag == LP_TAG_EXTERIOR )
			{
				continue;
			}
			cutFaces += 1;
			bool far = false;
			for ( int k = 0; k < face->count; ++k )
			{
				lpPos x = lpWorld_ToWorldFrame( w, i, shape->vertices[shape->indices[face->first + k]] );
				far = far || ( fabsf( x.x + 12.0f ) > 4.0f && fabsf( x.x - 12.0f ) > 4.0f );
			}
			farFaces += far ? 1 : 0;
		}
	}
	int missing = MissingFarWall( w ) + MissingFarWall( c );
	printf( "  near the first blast: %d of %d pieces and %d of %d bonds the same; 2 s on, %d wall pieces with %d cut faces, %d "
			"far from both blasts, %d points of the far wall missing\n",
			samePieces, nearPieces, sameBonds, nearBonds, wallPieces, cutFaces, farFaces, missing );
	ENSURE( nearPieces > 10 && samePieces == nearPieces );
	ENSURE( nearBonds > 10 && sameBonds == nearBonds );
	ENSURE( cutFaces > 50 && farFaces == 0 && missing == 0 );
	DestroySim( &control );
	DestroySim( &hit );
	return 0;
}

int FractureTest( void )
{
	RUN_TEST( TestImpactPattern, OUTCOME );
	RUN_TEST( TestGrainPattern, OUTCOME );
	RUN_TEST( TestRadialPattern, OUTCOME );
	RUN_TEST( TestRadialOnEdge, MECHANISM );
	RUN_TEST( TestFractureDeterminism, DETERMINISM );
	RUN_TEST( TestFractureFuzz, MECHANISM );
	RUN_TEST( TestChipCell, MECHANISM );
	RUN_TEST( TestMasonryGrid, OUTCOME );
	RUN_TEST( TestFaceBondIsNear, MECHANISM );
	RUN_TEST( TestOneBondPerPair, MECHANISM );
	RUN_TEST( TestLongPieceSites, MECHANISM );
	RUN_TEST( TestMasonryPlanBounds, MECHANISM );
	RUN_TEST( TestMasonryFarJoint, MECHANISM );
	RUN_TEST( TestBlastStaysLocal, OUTCOME );
	RUN_TEST( TestFractureAtRange, MECHANISM );
	RUN_TEST( TestGroundOfTwoObjects, OUTCOME );
	RUN_TEST( TestSeamLikeParts, OUTCOME );
	RUN_TEST( TestAnchorFollowsFace, MECHANISM );
	RUN_TEST( TestCheckCatchesFaults, MECHANISM );
	RUN_TEST( TestJobSnapshotRoundTrip, MECHANISM );
	RUN_TEST( TestFractureHookChangesNothing, MECHANISM );
	RUN_TEST( TestSiteDrawsGiveUp, MECHANISM );
	RUN_TEST( TestBlastUnderLoad, OUTCOME );
	RUN_TEST( TestFullJobsShared, MECHANISM );
	RUN_TEST( TestMergedPiecesBounded, OUTCOME );
	RUN_TEST( TestCellHulls, MECHANISM );
	RUN_TEST( TestWeldCensus, MECHANISM );
	RUN_TEST( TestFractureStatsWorkers, MECHANISM );
	return 0;
}
