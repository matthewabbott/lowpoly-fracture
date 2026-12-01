// SPDX-License-Identifier: MIT

#include "fcheck.h"
#include "fracture.h"
#include "grower.h"
#include "test_macros.h"
#include "test_pattern.h"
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

// Fragments near the impact (centroid within 0.4 m) are smaller, on average, than far ones (beyond 1.2 m)
static int FinerAtImpact( lpShape* const* cells, int count, lpVec3 impact )
{
	float nearVolume = 0.0f, farVolume = 0.0f;
	int nearCount = 0, farCount = 0;
	for ( int i = 0; i < count; ++i )
	{
		float d = lpDistance( cells[i]->centroid, impact );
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
	return 0;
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
	ENSURE( FinerAtImpact( cells, count, input.impact ) == 0 );
	int smallest = 0; // and the smallest of all is near it
	for ( int i = 0; i < count; ++i )
	{
		smallest = cells[i]->volume < cells[smallest]->volume ? i : smallest;
	}
	ENSURE( lpDistance( cells[smallest]->centroid, input.impact ) < 0.4f );
	FreeCells( cells, count );

	// At most the material's maxCells cells (lpMaterialDef.maxCells: cells per fracture), its sites too (they fill an
	// array of LP_MAX_SITES): a block struck at several points with 6 to 14. The plan reaches the cap only below 11 (the
	// inner sites stop 9 short of it, and five ring and three far sites follow), so most of these runs meet it.
	int capped = 0;
	lpPoly block;
	lpPoly_MakeBox( &block, (lpVec3){ 1.2f, 1.2f, 1.2f }, lpTransform_identity, 0 );
	for ( int run = 0; run < 18; ++run )
	{
		input = SlabInput( &slab, lp_breakImpact );
		input.parent = &block;
		input.maxCells = 6 + run % 9;
		input.radius = 0.4f + 0.2f * (float)( run / 9 );
		input.impact = (lpVec3){ -0.6f + 0.15f * (float)( run % 9 ), -0.3f + 0.15f * (float)( run % 5 ), 1.2f };
		input.seed = 7 + (uint64_t)run;
		lpVec3 sites[LP_MAX_SITES];
		int siteCount = lpFracture_VoronoiSites( &input, sites, NULL );
		count = PatternCells( &input, cells, NULL, NULL, NULL );
		ENSURE( siteCount <= input.maxCells && count >= 2 && count <= input.maxCells );
		capped += count == input.maxCells ? 1 : 0;
		FreeCells( cells, count );
	}
	ENSURE( capped >= 1 ); // the cap was reached, so it was tested
	return 0;
}

// The cells' extents along dir, summed: each cell's vertices projected on dir, highest less lowest
static float SpanAlong( lpShape* const* cells, int count, lpVec3 dir )
{
	float sum = 0.0f;
	for ( int i = 0; i < count; ++i )
	{
		float lo = FLT_MAX, hi = -FLT_MAX;
		for ( int v = 0; v < cells[i]->vertexCount; ++v )
		{
			float s = lpDot( cells[i]->vertices[v], dir );
			lo = s < lo ? s : lo;
			hi = s > hi ? s : hi;
		}
		sum += hi - lo;
	}
	return sum;
}

// Splinters along the slab's two axes and grains at angles to it, in its plane and out of it: they tile the slab, are
// longer along the grain than across it in the slab's plane, and are smaller near the impact. However the grain lies,
// the impact damages as much of the slab and breaks it into about as many cells: an angle gives at least three
// quarters of the grain along the slab's. So does a beam with its grain along it, however it lies in its object's
// frame (a rafter, a brace), against the beam along the frame's axes. (The smallest cell is not always near the impact
// on a grain: over 60 seeds it is not on 8 to 23 of them at every angle, the grain along the slab too. The cells near
// it are smaller on all.)
static int TestGrainPattern( void )
{
	lpPoly slab;
	lpFractureInput input = SlabInput( &slab, lp_breakGrain );
	lpShape* cells[LP_MAX_SITES];
	lpFractureStats stats = { 0 };
	lpPoly made;
	const lpVec3 grains[8] = { { 1.0f, 0.0f, 0.0f },  { 0.0f, 1.0f, 0.0f }, { 1.0f, 0.3f, 0.0f },	{ 0.4f, 1.0f, 0.0f },
							   { 1.0f, -0.6f, 0.0f }, { 1.0f, 0.0f, 0.2f }, { 1.0f, -0.2f, 0.5f }, { 1.0f, 1.0f, 1.0f } };
	int counts[8];
	for ( int k = 0; k < 8; ++k )
	{
		lpVec3 a = lpNormalize( grains[k] );
		input.axis = a;
		int count = PatternCells( &input, cells, NULL, &stats, &made );
		counts[k] = count;
		ENSURE( count >= 4 && CheckTiling( &made, cells, count, 1e-5f ) == 0 );
		float along = SpanAlong( cells, count, a );
		float across = SpanAlong( cells, count, lpNormalize( (lpVec3){ a.y, -a.x, 0.0f } ) );
		ENSURE( along > 1.5f * across );
		ENSURE( FinerAtImpact( cells, count, input.impact ) == 0 );
		FreeCells( cells, count );
	}
	printf( "  cells by grain: %d %d %d %d %d %d %d %d\n", counts[0], counts[1], counts[2], counts[3], counts[4],
			counts[5], counts[6], counts[7] );
	for ( int k = 1; k < 8; ++k )
	{
		ENSURE( 4 * counts[k] >= 3 * counts[0] );
	}

	lpPoly beam;
	const lpVec3 turns[4] = { { 0.0f, 0.0f, 0.0f }, { 0.5f, 0.4f, 0.0f }, { 0.8f, 0.6f, 0.3f }, { 1.1f, 0.2f, 0.9f } };
	for ( int k = 0; k < 4; ++k )
	{
		lpQuat q = lpMulQuat( lpMakeQuatFromAxisAngle( (lpVec3){ 0.0f, 0.0f, 1.0f }, turns[k].x ),
							  lpMakeQuatFromAxisAngle( (lpVec3){ 0.0f, 1.0f, 0.0f }, turns[k].y ) );
		q = lpMulQuat( q, lpMakeQuatFromAxisAngle( (lpVec3){ 1.0f, 0.0f, 0.0f }, turns[k].z ) );
		lpPoly_MakeBox( &beam, (lpVec3){ 1.5f, 0.25f, 0.15f }, (lpTransform){ lpVec3_zero, q }, 0 );
		input.parent = &beam;
		input.impact = lpRotateVector( q, (lpVec3){ 0.4f, 0.1f, 0.15f } );
		input.axis = lpRotateVector( q, (lpVec3){ 1.0f, 0.0f, 0.0f } );
		int count = PatternCells( &input, cells, NULL, &stats, &made );
		ENSURE( count >= 4 && CheckTiling( &made, cells, count, 1e-5f ) == 0 );
		float along = SpanAlong( cells, count, input.axis );
		float across = SpanAlong( cells, count, lpRotateVector( q, (lpVec3){ 0.0f, 1.0f, 0.0f } ) );
		printf( "  beam turned %d: %d cells, %.2f m along the grain, %.2f m across\n", k, count, along, across );
		ENSURE( along > 1.5f * across );
		FreeCells( cells, count );
		counts[k] = count;
		ENSURE( 4 * counts[k] >= 3 * counts[0] );
	}
	return 0;
}

// A crack on a pane's face: an edge of a cell's face lying on it, inside the pane's outline, in the face's two
// coordinates
typedef struct Crack
{
	float a[2], b[2];
} Crack;

// The cracks of one face of a cell on the pane's face (u and v its coordinates, h the pane's half extents)
static int FaceCracks( const lpPoly* poly, const lpFace* face, const float* h, int u, int v, Crack* cracks, int capacity )
{
	int n = 0;
	for ( int k = 0; k < face->count && n < capacity; ++k )
	{
		const float* from = &poly->vertices[poly->indices[face->first + k]].x;
		const float* next = &poly->vertices[poly->indices[face->first + ( k + 1 ) % face->count]].x;
		bool outline = ( fabsf( fabsf( from[u] ) - h[u] ) < 1e-4f && fabsf( fabsf( next[u] ) - h[u] ) < 1e-4f ) ||
					   ( fabsf( fabsf( from[v] ) - h[v] ) < 1e-4f && fabsf( fabsf( next[v] ) - h[v] ) < 1e-4f );
		if ( outline == false )
		{
			cracks[n++] = (Crack){ { from[u], from[v] }, { next[u], next[v] } };
		}
	}
	return n;
}

// The cracks on the face of a box pane (half extents half, about the origin) whose outward normal is +axis `normal`, of
// the cells; returns how many (at most capacity). Each crack between two cells comes twice.
static int PaneCracks( lpShape* const* cells, int count, lpVec3 half, int normal, Crack* cracks, int capacity )
{
	const float* h = &half.x;
	int u = ( normal + 1 ) % 3, v = ( normal + 2 ) % 3, n = 0;
	static lpPoly poly;
	for ( int i = 0; i < count; ++i )
	{
		lpShape_ToPoly( cells[i], &poly );
		for ( int f = 0; f < poly.faceCount; ++f )
		{
			const lpFace* face = poly.faces + f;
			const float* faceNormal = &face->plane.normal.x;
			if ( faceNormal[normal] > 0.9999f && fabsf( face->plane.offset - h[normal] ) < 1e-4f )
			{
				n += FaceCracks( &poly, face, h, u, v, cracks + n, capacity - n );
			}
		}
	}
	return n;
}

static int CompareFloats( const void* a, const void* b )
{
	float x = *(const float*)a, y = *(const float*)b;
	return x < y ? -1 : ( x > y ? 1 : 0 );
}

// The distinct rays among the cracks that point back at `at`: a crack whose line passes within `near` of it gives the
// angle about it of each of its ends farther than `near` from it (one crack through it gives two); angles within `apart`
// radians of each other are one ray. Rays, not planes: six spokes on three lines through the point are six.
static int CrackRays( const Crack* cracks, int count, const float point[2], float near, float apart )
{
	static float angles[2 * 4096];
	int n = 0;
	for ( int i = 0; i < count && n + 2 <= 2 * 4096; ++i )
	{
		const Crack* crack = cracks + i;
		float runX = crack->b[0] - crack->a[0], runY = crack->b[1] - crack->a[1];
		float length = sqrtf( runX * runX + runY * runY );
		float off = fabsf( runX * ( point[1] - crack->a[1] ) - runY * ( point[0] - crack->a[0] ) );
		if ( length < near || off > near * length )
		{
			continue;
		}
		const float* ends[2] = { crack->a, crack->b };
		for ( int k = 0; k < 2; ++k )
		{
			float endX = ends[k][0] - point[0], endY = ends[k][1] - point[1];
			if ( endX * endX + endY * endY > near * near )
			{
				angles[n++] = atan2f( endY, endX );
			}
		}
	}
	if ( n == 0 )
	{
		return 0;
	}
	qsort( angles, (size_t)n, sizeof( float ), CompareFloats );
	int rays = 0;
	for ( int i = 0; i < n; ++i )
	{
		float gap = i + 1 < n ? angles[i + 1] - angles[i] : angles[0] + 2.0f * LP_PI - angles[i];
		rays += gap > apart ? 1 : 0;
	}
	return rays > 0 ? rays : 1;
}

// F3: glass shatters radially. On the struck face of the pane the cracks run out from the impact: at least six distinct
// rays of crack point back at it (within a millimetre), on panes facing along each axis, struck at three points; the
// cells tile the pane. Calibrated: a fan of six spokes on three lines through a point counts six (rays, not planes),
// three spokes three; the pattern makes six to ten wedges and counts as many, while the impact pattern's Voronoi cells,
// on the same panes and hits, give at most two at this tolerance (six at 5 mm), so it must fail the gauge.
static int TestRadialPattern( void )
{
	const float near = 1e-3f, apart = 0.035f; // a millimetre; two degrees
	// The fan: six spokes from a point, each in three pieces and each piece twice (two cells share it)
	static Crack fan[36];
	const float at0[2] = { 0.3f, -0.2f };
	for ( int k = 0; k < 6; ++k )
	{
		lpCosSin cs = lpComputeCosSin( (float)k * LP_PI / 3.0f + 0.1f );
		for ( int j = 0; j < 3; ++j )
		{
			float inner = 0.1f + 0.2f * (float)j, outer = inner + 0.2f;
			Crack spoke = { { at0[0] + inner * cs.cosine, at0[1] + inner * cs.sine },
							{ at0[0] + outer * cs.cosine, at0[1] + outer * cs.sine } };
			fan[6 * k + 2 * j] = spoke;
			fan[6 * k + 2 * j + 1] = (Crack){ { spoke.b[0], spoke.b[1] }, { spoke.a[0], spoke.a[1] } };
		}
	}
	ENSURE( CrackRays( fan, 36, at0, near, apart ) == 6 );
	ENSURE( CrackRays( fan, 18, at0, near, apart ) == 3 );

	int radial = 0, voronoi = 0;
	for ( int run = 0; run < 18; ++run )
	{
		int pattern = run / 9, normal = ( run / 3 ) % 3, hit = run % 3;
		lpVec3 half = { 0.0f, 0.0f, 0.0f };
		float* h = &half.x;
		int u = ( normal + 1 ) % 3, v = ( normal + 2 ) % 3;
		h[normal] = 0.02f;
		h[u] = 1.0f;
		h[v] = 0.8f;
		lpPoly pane;
		lpPoly_MakeBox( &pane, half, lpTransform_identity, 0 );
		lpFractureInput input = { 0 };
		input.parent = &pane;
		float* struck = &input.impact.x;
		struck[normal] = 0.02f;
		struck[u] = 0.2f - 0.35f * (float)hit;
		struck[v] = -0.1f + 0.3f * (float)hit;
		input.radius = 0.9f;
		input.fragmentSize = 0.07f;
		input.maxCells = 128;
		input.pattern = pattern == 0 ? lp_breakRadial : lp_breakImpact;
		float* axis = &input.axis.x;
		axis[normal] = 1.0f;
		input.seed = 5 + (uint64_t)( 3 * normal + hit );
		lpShape* cells[LP_MAX_SITES];
		lpPoly made;
		int count = PatternCells( &input, cells, NULL, NULL, &made );
		ENSURE( count >= 2 );
		ENSURE( CheckTiling( &made, cells, count, 1e-5f ) == 0 );
		static Crack cracks[4096];
		int n = PaneCracks( cells, count, half, normal, cracks, 4096 );
		const float atFace[2] = { struck[u], struck[v] };
		int rays = CrackRays( cracks, n, atFace, near, apart );
		radial += pattern == 0 && rays >= 6 ? 1 : 0;
		voronoi += pattern == 1 && rays >= 6 ? 1 : 0;
		FreeCells( cells, count );
	}
	ENSURE( radial == 9 && voronoi == 0 );
	return 0;
}

// Glass struck on its edge: the radial pattern's line through the impact a grid unit inside an edge face makes wedges
// under a unit thick, with a volume and none once rounded to floats. Every cell still tiles, twins and can be made, near
// the origin and 100 m from it.
static int TestRadialOnEdge( void )
{
	int trees = 0, dropped = 0;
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
		trees += stats.radialTrees;
		dropped += stats.cellsDropped;
		lpFractureCheck_Tiling( &check, exact, cells, count );
		lpFractureCheck_Overlap( &check, cells, count );
		lpFractureCheck_Siblings( &check, planes, made.faceCount, cells, count );
		lpFractureCheck_Cells( &check, cells, count );
		FreeCells( cells, count );
	}
	free( exact );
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
	for ( int trial = 0; trial < 60; ++trial )
	{
		lpVec3 points[16];
		for ( int i = 0; i < 16; ++i )
		{
			// The draws as statements (rule 13: an initializer's order is unspecified)
			points[i].x = lpRandom_Range( &rng, -1.0f, 1.0f );
			points[i].y = lpRandom_Range( &rng, -0.6f, 0.6f );
			points[i].z = lpRandom_Range( &rng, -0.4f, 0.4f );
		}
		lpShape* shape = ExactShape( points, 16, 0 );
		ENSURE( shape != NULL );
		lpPoly parent;
		lpShape_ToPoly( shape, &parent );
		lpShape_Destroy( shape );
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
		ENSURE( count == 0 || CheckTiling( &made, cells, count, 1e-5f ) == 0 );
		FreeCells( cells, count );
	}
	ENSURE( failures == 0 && broken >= 40 );
	return 0;
}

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

// lpRandomUnitVector: unit vectors spread evenly over the sphere (a draw inside the ball, scaled out), the same for the
// same seed. Evenly: on a sphere each coordinate is uniform on [-1, 1] (Archimedes), so |x| > 0.9 for a tenth of the
// draws; vectors drawn in the cube and scaled out would crowd its corners (|x| > 0.9 for about 2%).
static int TestRandomUnitVector( void )
{
	enum
	{
		draws = 4096
	};
	lpRandom a, b;
	lpRandom_Seed( &a, 0x5EEDull, 9 );
	lpRandom_Seed( &b, 0x5EEDull, 9 );
	int nearPole[3] = { 0, 0, 0 }, negative[3] = { 0, 0, 0 };
	for ( int i = 0; i < draws; ++i )
	{
		lpVec3 v = lpRandomUnitVector( &a );
		lpVec3 again = lpRandomUnitVector( &b );
		ENSURE( memcmp( &v, &again, sizeof( v ) ) == 0 );
		ENSURE_NEAR( lpLength( v ), 1.0f, 1e-6f );
		const float c[3] = { v.x, v.y, v.z };
		for ( int k = 0; k < 3; ++k )
		{
			nearPole[k] += fabsf( c[k] ) > 0.9f ? 1 : 0;
			negative[k] += c[k] < 0.0f ? 1 : 0;
		}
	}
	for ( int k = 0; k < 3; ++k )
	{
		// a tenth and a half, each well inside six standard deviations (0.005 and 0.008 of the draws)
		ENSURE_NEAR( (float)nearPole[k] / (float)draws, 0.1f, 0.03f );
		ENSURE_NEAR( (float)negative[k] / (float)draws, 0.5f, 0.05f );
	}
	return 0;
}

// Masonry: the loose bricks within half the break radius of the impact (centre to impact, in the wall's plane) shatter
// into chips; the rest fly whole. A brick's loose cells (LP_SITE_LOOSE) are told apart by the course grid: course k
// from the height, brick j along the run with the odd courses' half-brick offset. Several impacts on the wall of
// TestMasonryGrid, each kept to the plan's own cell budget.
static int TestMasonryChipsNearCentre( void )
{
	const float h = 0.15f, l = 0.3f, radius = 0.7f;
	int chipped = 0, whole = 0;
	for ( int shot = 0; shot < 6; ++shot )
	{
		lpPoly slab;
		lpPoly_MakeBox( &slab, (lpVec3){ 1.6f, 0.8f, 0.15f }, (lpTransform){ { 1.6f, 0.8f, 0.0f }, lpQuat_identity }, 0 );
		lpFractureInput input = { 0 };
		input.parent = &slab;
		input.impact = (lpVec3){ 1.1f + 0.23f * (float)shot, 0.62f + 0.07f * (float)shot, 0.15f };
		input.radius = radius;
		input.fragmentSize = 0.16f;
		input.maxCells = 80;
		input.pattern = lp_breakMasonry;
		input.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
		input.courseHeight = h;
		input.brickLength = l;
		input.seed = 3;
		lpShape* cells[LP_MAX_SITES];
		int sites[LP_MAX_SITES];
		int count = PatternCells( &input, cells, sites, NULL, NULL );
		ENSURE( count > 10 );
		// loose cells by brick: [course][brick]
		static int loose[16][16];
		memset( loose, 0, sizeof( loose ) );
		for ( int i = 0; i < count; ++i )
		{
			if ( sites[i] == LP_SITE_LOOSE )
			{
				lpVec3 c = cells[i]->centroid;
				int k = (int)floorf( c.y / h );
				int j = (int)floorf( ( c.x - ( ( k & 1 ) != 0 ? 0.5f * l : 0.0f ) ) / l );
				ENSURE( k >= 0 && k < 16 && j >= -1 && j < 15 );
				loose[k][j + 1] += 1;
			}
		}
		for ( int k = 0; k < 16; ++k )
		{
			for ( int j = -1; j < 15; ++j )
			{
				if ( loose[k][j + 1] == 0 )
				{
					continue;
				}
				float alongRun = ( (float)j + 0.5f ) * l + ( ( k & 1 ) != 0 ? 0.5f * l : 0.0f ) - input.impact.x;
				float upWall = ( (float)k + 0.5f ) * h - input.impact.y;
				float d = sqrtf( alongRun * alongRun + upWall * upWall );
				bool chips = loose[k][j + 1] >= 2;
				chipped += chips ? 1 : 0;
				whole += chips ? 0 : 1;
				// chipped only within half the radius; within it always, while the job had room for a brick's chips
				ENSURE( chips == false || d < 0.5f * radius );
				ENSURE( chips || d >= 0.5f * radius || count + 4 > LP_MAX_SITES );
			}
		}
		FreeCells( cells, count );
	}
	ENSURE( chipped > 0 && whole > 0 ); // both kinds were there
	return 0;
}

// Chips tile the cell they came from, and with a grain axis every chip cut contains the axis (splinters stay long)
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

	// A check that could not be made is a violation, and the overlap of two many-sided cells is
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
		// The two digests cover what the integration reads beside the cells' floats: what the job was given, and each
		// cell's exact form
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

// A cut's job (fracture.h, lpFractureInput.cuts) on a tilted block: a slice clips it into two halves on the plane and its
// negation, kept and unbonded; a chop into the part below the floor, the part beyond the roof, bonded only where the
// floor holds both (the hinge), and a loose chip; a second chop with the same floor and a deeper roof bites only the
// part beyond the roof. Every job fractures exactly (fcheck.h) and its snapshot reads back to the same output.
static lpFractureJob* CutJob( const lpShape* shape, int count, const lpIPlane* planes )
{
	lpFractureJob* job = lpFractureJob_Create();
	const int8_t grain[3] = { 1, 0, 0 };
	lpFractureJob_SetPiece( job, shape, grain, shape->centroid );
	job->input.fragmentSize = 0.2f;
	job->input.maxCells = 16;
	job->input.interiorMaterial = lp_stone;
	job->particleVolume = 3.4e-6f;
	job->ghostVolume = 7.3e-4f;
	job->lightVolume = 1.06e-2f;
	job->input.cutCount = count;
	memcpy( job->input.cuts, planes, sizeof( lpIPlane ) * (size_t)count );
	lpFracture_RunJob( job );
	return job;
}

// The job ran exactly, and its snapshot replays to the same cells
static bool CutJobChecks( const lpFractureJob* job )
{
	lpFractureCheck check;
	lpFractureCheck_Init( &check );
	lpFractureJob_Validate( job, &check );
	uint8_t bytes[LP_JOB_SNAPSHOT_MAX];
	int size = lpFractureJob_Write( job, bytes, (int)sizeof( bytes ) );
	lpFractureJob* copy = lpFractureJob_Create();
	bool ok = lpFractureCheck_Violations( &check ) == 0 && lpFractureJob_Read( copy, bytes, size );
	if ( ok )
	{
		lpFracture_RunJob( copy );
		ok = lpFractureJob_Digest( copy ) == lpFractureJob_Digest( job ) && copy->input.cutCount == job->input.cutCount;
	}
	lpFractureJob_Destroy( copy );
	return ok;
}

static bool MakeCutPlane( lpVec3 normal, lpVec3 point, lpIPlane* plane )
{
	int32_t p[3];
	return lpGeom_GridPoint( point.x, point.y, point.z, p ) && lpIPlane_MakeSnapped( normal, LP_XPOLY_SNAP_BITS, p, plane, NULL );
}

static int TestCutJob( void )
{
	lpPoly block;
	lpQuat q = lpMakeQuatFromAxisAngle( lpNormalize( (lpVec3){ 0.2f, 1.0f, 0.1f } ), 0.4f );
	lpPoly_MakeBox( &block, (lpVec3){ 1.0f, 0.3f, 0.25f }, (lpTransform){ lpVec3_zero, q }, lp_stone );
	lpShape* shape = ExactShape( block.vertices, block.vertexCount, lp_stone );
	ENSURE( shape != NULL );

	// The slice
	lpIPlane plane;
	ENSURE( MakeCutPlane( lpNormalize( (lpVec3){ 1.0f, 0.3f, -0.2f } ), (lpVec3){ 0.1f, 0.0f, 0.05f }, &plane ) );
	lpFractureJob* job = CutJob( shape, 1, &plane );
	ENSURE( job->cellCount == 2 && job->bondCount == 0 && CutJobChecks( job ) );
	lpIPlane flipped = lpIPlane_Negate( plane );
	ENSURE( job->cellClass[0] == lp_cellKeep && job->cellClass[1] == lp_cellKeep );
	ENSURE( lpShape_HasFaceOn( job->cells[0], &plane ) && lpShape_HasFaceOn( job->cells[1], &flipped ) );
	ENSURE( lpShape_Side( job->cells[0], &plane ) == 1 && lpShape_Side( job->cells[1], &plane ) == 2 );
	ENSURE_REL( job->cells[0]->volume + job->cells[1]->volume, shape->volume, 1e-5 );
	lpFractureJob_Destroy( job );

	// The chop: a level floor through the block's middle and a roof at 0.6 rad from it, the notch opening to -x (in
	// the block's frame), its apex 0.3 m past the middle
	lpVec3 up = lpRotateVector( q, (lpVec3){ 0.0f, 1.0f, 0.0f } ), along = lpRotateVector( q, (lpVec3){ 1.0f, 0.0f, 0.0f } );
	lpCosSin cs = lpComputeCosSin( 0.6f );
	lpVec3 toB = lpAdd( lpMulSV( cs.sine, along ), lpMulSV( cs.cosine, up ) ); // from the roof into the part beyond it
	lpIPlane planes[2];
	ENSURE( MakeCutPlane( up, lpVec3_zero, planes ) );
	ENSURE( MakeCutPlane( lpNeg( toB ), lpMulSV( 0.3f, along ), planes + 1 ) );
	job = CutJob( shape, 2, planes );
	ENSURE( job->cellCount == 3 && CutJobChecks( job ) );
	ENSURE( job->cellSites[0] == LP_SITE_KEEP && job->cellSites[1] == LP_SITE_KEEP && job->cellSites[2] == LP_SITE_LOOSE );
	ENSURE( job->cellClass[2] != lp_cellKeep );
	int kept = 0; // bonds between kept cells (the integration makes no other)
	lpCellBond hinge = { 0 };
	for ( int i = 0; i < job->bondCount; ++i )
	{
		bool keeps = job->cellClass[job->bonds[i].a] == lp_cellKeep && job->cellClass[job->bonds[i].b] == lp_cellKeep;
		hinge = keeps ? job->bonds[i] : hinge;
		kept += keeps ? 1 : 0;
	}
	ENSURE( kept == 1 && hinge.a == 0 && hinge.b == 1 && lpDot( hinge.contact.normal, up ) > 0.999f );
	ENSURE( lpDot( lpSub( hinge.contact.centroid, lpMulSV( 0.3f, along ) ), along ) > 0.0f ); // behind the apex

	// A second blow on the notch: the same floor, the roof 0.2 m deeper. Only the part beyond the roof is cut: a chip
	// and what is left of it, still holding the floor beyond the new apex
	lpShape* beyond = lpShape_Clone( job->cells[1] );
	lpFractureJob_Destroy( job );
	ENSURE( MakeCutPlane( lpNeg( toB ), lpMulSV( 0.5f, along ), planes + 1 ) );
	job = CutJob( beyond, 2, planes );
	ENSURE( job->cellCount == 2 && CutJobChecks( job ) );
	ENSURE( job->cellSites[0] == LP_SITE_KEEP && job->cellSites[1] == LP_SITE_LOOSE );
	ENSURE( lpShape_Side( job->cells[0], planes ) == 2 );
	lpIPlane floorAbove = lpIPlane_Negate( planes[0] );
	ENSURE( lpShape_HasFaceOn( job->cells[0], &floorAbove ) );
	lpFractureJob_Destroy( job );
	lpShape_Destroy( beyond );
	lpShape_Destroy( shape );
	return 0;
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
	ENSURE( rt.jobs >= 40 && rt.failures == 0 );
	ENSURE( rt.patterns[0] > 0 && rt.patterns[2] > 0 && rt.patterns[3] > 0 );
	lpFractureJob_Destroy( rt.copy );
	DestroySim( &s );
	return 0;
}

// Sums every job's stats and checks, as --check-fractures does, and writes its snapshot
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

static void RunChecked( int ticks, CheckRun* run, uint64_t* hashes, uint64_t* stressHashes )
{
	Sim s = CreateSimWorkers( lp_sceneWall, 1 );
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
	DestroySim( &s );
}

// A hook that validates and snapshots every job changes nothing: the state hashes match a run without one, every tick;
// and every job it validated fractures exactly (fcheck.h)
static int TestFractureHookChangesNothing( void )
{
	enum
	{
		ticks = 240
	};
	static uint64_t a[ticks], b[ticks], sa[ticks], sb[ticks];
	static CheckRun run;
	RunChecked( ticks, &run, a, sa );
	RunChecked( ticks, NULL, b, sb );
	for ( int i = 0; i < ticks; ++i )
	{
		ENSURE( a[i] == b[i] && sa[i] == sb[i] );
	}
	ENSURE( run.jobs > 20 && run.check.jobs > 10 );
	ENSURE( lpFractureCheck_Violations( &run.check ) == 0 );
	return 0;
}

// No two of the sites closer than `apart`
static bool SitesApart( const lpVec3* sites, int count, float apart )
{
	for ( int i = 0; i < count; ++i )
	{
		for ( int k = i + 1; k < count; ++k )
		{
			if ( lpDistanceSquared( sites[i], sites[k] ) < apart * apart )
			{
				return false;
			}
		}
	}
	return true;
}

// A loop of site draws that places no site in its first LP_SITE_FIRST_DRAWS draws gives up. A piece that cannot take a
// site (a pane too thin for the sites' margin) stays whole for a tenth of the draws; where no loop gives up, the draws
// and the sites are the same to the bit. The margin itself shrinks with a thin piece (lpGenerateImpactSites): a plank
// thinner than the sites' spacing still takes sites, all of them well inside it. And no two sites of a pattern lie
// closer than half the fragment size, whichever loop placed them (each keeps a spacing from all the sites before it).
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
	ENSURE( wholeWith == 50 && wholeWithout == 50 );
	ENSURE( gaveUp >= 50 );
	ENSURE( 5 * drawsWith < drawsWithout );

	// The slab the pattern tests break, by impact and along its grain: the rule does nothing
	int jobs = 0, sites = 0;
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
			// where no loop gave up nothing may differ
			ENSURE( b[1] > 0 || same );
			ENSURE( SitesApart( with, countWith, 0.5f * input.fragmentSize ) );
		}
	}
	ENSURE( sites > 8 * jobs );

	// A plank 2 cm thick, far thinner than the sites' spacing, struck on its face: the margin that keeps sites off the
	// surface shrinks with the piece, so it still takes sites, every one inside it by a good part of its half thickness
	// and none closer to another than half the fragment size
	lpPoly plank;
	lpPoly_MakeBox( &plank, (lpVec3){ 1.0f, 0.5f, 0.01f }, lpTransform_identity, 0 );
	int planks = 0, taken = 0;
	float shallowest = 1.0f;
	for ( int seed = 1; seed <= 50; ++seed )
	{
		lpFractureInput input = { 0 };
		input.parent = &plank;
		input.impact = (lpVec3){ 0.2f, 0.1f, 0.01f };
		input.radius = 0.6f;
		input.fragmentSize = 0.14f;
		input.maxCells = 64;
		input.pattern = lp_breakImpact;
		input.seed = (uint64_t)seed;
		int count = lpFracture_VoronoiSites( &input, with, NULL );
		planks += 1;
		taken += count >= 2 ? 1 : 0;
		ENSURE( SitesApart( with, count, 0.5f * input.fragmentSize ) );
		for ( int i = 0; i < count; ++i )
		{
			for ( int f = 0; f < plank.faceCount; ++f )
			{
				float depth = plank.faces[f].plane.offset - lpDot( plank.faces[f].plane.normal, with[i] );
				shallowest = depth < shallowest ? depth : shallowest;
			}
		}
	}
	ENSURE( taken == planks && shallowest > 0.3f * 0.01f ); // (the margin's rule: 0.45 of the half thickness here)
	return 0;
}

// ---- fracture under load (lpWorldDef.fullFractureJobsPerStep) ----

// A wall of stone blocks, 9 by 6, centred at x, its bottom course anchored, settled
static void AddBlockWall( Sim* s, float x )
{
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
	lpCreateObject( s->world, &def );
	lpWorld_SettleStructures( s->world );
}

// A world of one such wall; fullJobs: the def's fullFractureJobsPerStep
static Sim BlockWall( int fullJobs, int workers, float x )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.fullFractureJobsPerStep = fullJobs;
	ld.workerCount = workers;
	Sim s = CreateSimDef( ld, -1 );
	AddBlockWall( &s, x );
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
	int cells, loose, crumbled; // loose: cells it made debris (ghost, light or full); crumbled: of them, crumbs
	float impactX;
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
	*out = (LoadJob){ job->piece, lpFractureJob_Digest( job ), job->cellCount, 0, job->stats.cellsCrumbled,
					  (float)job->impact.point.x, job->underLoad, job->leftWhole };
	for ( int i = 0; i < job->cellCount && job->cellCount >= 2; ++i )
	{
		uint8_t fate = job->cellClass[i];
		out->loose += fate == lp_cellGhost || fate == lp_cellLight || fate == lp_cellFull ? 1 : 0;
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
// are marked. One blast on a stone wall, never and always under load: every job that throws anything out is the same
// to the bit in both; the others leave their piece whole under load, counted in lpPieceInfo.weakened, a count a second
// blast's fragments carry on.
// The block wall never and always under load, one blast on each, one step on; the hooks see every job, and partOf
// (may be NULL; the same in both) gets the block each piece was before it
static void BlastBothWalls( Sim* full, Sim* load, LoadRun* inFull, LoadRun* underLoad, int* partOf )
{
	*full = BlockWall( 1000, 1, 0.0f );
	*load = BlockWall( 0, 1, 0.0f );
	for ( int i = 0; partOf != NULL && i < lpWorld_GetPieceCapacity( full->world ); ++i )
	{
		partOf[i] = lpWorld_GetPieceInfo( full->world, i ).part;
	}
	inFull->count = underLoad->count = 0;
	lpWorld_SetFractureHook( full->world, LoadHook, inFull );
	lpWorld_SetFractureHook( load->world, LoadHook, underLoad );
	// 0.9 m above the bottom course: beyond the break radius of 0.84 m, within reach of the energy that fractures stone,
	// 0.96 m
	BlastBlocks( full, 0.0f, 1.3f );
	BlastBlocks( load, 0.0f, 1.3f );
	Run( full, 1 );
	Run( load, 1 );
}

// A piece's geometry, in its body's frame (which motion does not change), and its volume, as one number
static uint64_t PieceGeometry( const lpWorld* w, int piece )
{
	static lpVertex vertices[4096];
	int count = lpWorld_BuildPieceMesh( w, piece, vertices, 4096 );
	uint64_t h = 0xCBF29CE484222325ull;
	for ( int i = 0; i < count; ++i )
	{
		uint32_t bits[3];
		memcpy( bits, vertices[i].position, sizeof( bits ) );
		h = lpMix64( h ^ bits[0] ) ^ lpMix64( (uint64_t)bits[1] << 32 | bits[2] );
	}
	float volume = lpWorld_GetPieceInfo( w, piece ).volume;
	uint32_t volumeBits;
	memcpy( &volumeBits, &volume, sizeof( volumeBits ) );
	return lpMix64( h ^ volumeBits ^ (uint64_t)(uint32_t)count << 32 );
}

// A stone piece of the block wall, a step after the blast: its block, whether it left the wall (on a body that is no
// longer the wall), its geometry and volume (PieceGeometry), its mark
typedef struct BlockPiece
{
	int block;
	bool thrown;
	uint64_t geometry;
	int weakened;
} BlockPiece;

static int BlockPieces( const lpWorld* w, BlockPiece* out, int capacity )
{
	int n = 0;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( w ) && n < capacity; ++i )
	{
		lpPieceInfo p = lpWorld_GetPieceInfo( w, i );
		if ( p.body >= 0 && p.material == lp_stone )
		{
			bool thrown = lpWorld_GetBodyInfo( w, p.body ).kind != lp_kindStructure;
			out[n++] = (BlockPiece){ p.part, thrown, PieceGeometry( w, i ), p.weakened };
		}
	}
	return n;
}

// Block k's pieces, thrown or not (thrown < 0: all): their geometries, sorted, and how many
static int BlockGeometries( const BlockPiece* pieces, int count, int k, int thrown, uint64_t* out )
{
	int n = 0;
	for ( int i = 0; i < count; ++i )
	{
		if ( pieces[i].block == k && ( thrown < 0 || (int)pieces[i].thrown == thrown ) )
		{
			out[n++] = pieces[i].geometry;
		}
	}
	for ( int i = 1; i < n; ++i ) // insertion sort: a block has a few dozen pieces at most
	{
		for ( int j = i; j > 0 && out[j - 1] > out[j]; --j )
		{
			uint64_t t = out[j - 1];
			out[j - 1] = out[j];
			out[j] = t;
		}
	}
	return n;
}

// Whether every one of sub (sorted) is in within (sorted), each once
static bool SortedSubset( const uint64_t* sub, int subCount, const uint64_t* within, int withinCount )
{
	int j = 0;
	for ( int i = 0; i < subCount; ++i )
	{
		while ( j < withinCount && within[j] < sub[i] )
		{
			j += 1;
		}
		if ( j == withinCount || within[j] != sub[i] )
		{
			return false;
		}
		j += 1;
	}
	return true;
}

// F21, block by block against the world never under load, which is the reference: its jobs are seen through the hook,
// never judged again here. A block the world under load broke was broken by the same job to the bit: its pieces are
// the reference's (geometry and volume), what leaves the wall under load leaves it there too, and every cell the job
// made debris leaves the wall in both. A block it left whole is one piece, and where the blast reached it (its job
// stopped, or it had none: just beyond the break radius) marked weakened; there the reference's job threw nothing out
// (its debris cells were all crumbs). Not compared: crumbs and neighbours' cells, which fall in full and stay on a whole
// block under load (the gap the words name). A second blast breaks a marked block, and its fragments carry the mark.
static int TestBlastUnderLoad( void )
{
	enum
	{
		blocks = 54,
		most = 4096
	};
	Sim full, load;
	static LoadRun inFull, underLoad;
	static int partOf[most];
	BlastBothWalls( &full, &load, &inFull, &underLoad, partOf );
	static BlockPiece expect[most], got[most];
	int expectCount = BlockPieces( full.world, expect, most );
	int gotCount = BlockPieces( load.world, got, most );
	int loose[blocks], ejecta[blocks];
	memset( loose, 0, sizeof( loose ) );
	memset( ejecta, 0, sizeof( ejecta ) );
	for ( int i = 0; i < inFull.count; ++i )
	{
		const LoadJob* a = inFull.jobs + i;
		ENSURE( a->underLoad == false && a->leftWhole == false );
		loose[partOf[a->piece]] += a->loose;
		ejecta[partOf[a->piece]] += a->loose - a->crumbled;
	}
	int threw = 0, marked = 0;
	static uint64_t all[2][most], thrown[2][most];
	for ( int k = 0; k < blocks; ++k )
	{
		int allFull = BlockGeometries( expect, expectCount, k, -1, all[0] );
		int allLoad = BlockGeometries( got, gotCount, k, -1, all[1] );
		int thrownFull = BlockGeometries( expect, expectCount, k, 1, thrown[0] );
		int thrownLoad = BlockGeometries( got, gotCount, k, 1, thrown[1] );
		bool broke = allLoad != 1; // (a block left whole may still fall, its neighbours gone)
		if ( broke )
		{
			ENSURE( allLoad == allFull && memcmp( all[0], all[1], sizeof( uint64_t ) * (size_t)allLoad ) == 0 );
			ENSURE( SortedSubset( thrown[1], thrownLoad, thrown[0], thrownFull ) );
			ENSURE( thrownLoad >= loose[k] && thrownFull >= loose[k] );
			threw += thrownLoad > 0 ? 1 : 0;
			continue;
		}
		int weakened = 0;
		for ( int i = 0; i < gotCount; ++i )
		{
			weakened = got[i].block == k ? got[i].weakened : weakened;
		}
		ENSURE( ejecta[k] == 0 );
		ENSURE( weakened >= ( allFull != 1 ? 1 : 0 ) );
		marked += weakened >= 1 ? 1 : 0;
	}
	// The jobs of the blocks it broke, the same to the bit
	for ( int i = 0; i < underLoad.count; ++i )
	{
		const LoadJob* b = underLoad.jobs + i;
		const LoadJob* a = FindLoadJob( &inFull, b->piece );
		ENSURE( a != NULL && ( b->leftWhole || b->digest == a->digest ) );
	}
	printf( "  under load %d blocks threw pieces out, %d were left whole and marked\n", threw, marked );
	ENSURE( threw >= 1 && marked >= 1 ); // both cases there
	ENSURE( lpWorld_Validate( load.world ) );

	// A second blast, on a marked piece: it breaks, and its fragments carry the mark
	int target = -1;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( load.world ) && target < 0; ++i )
	{
		lpPieceInfo p = lpWorld_GetPieceInfo( load.world, i );
		target = p.body >= 0 && p.weakened == 1 ? i : -1;
	}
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
	ENSURE( fragments >= 3 && carried == fragments );
	DestroySim( &full );
	DestroySim( &load );
	return 0;
}

// lpStats counts fracture under load as the jobs ran: in the world never under load nothing; in the world always under
// load every piece the blast reaches is a job under load, the pieces left whole are the jobs that stopped and the pieces
// just beyond the break radius that got no job at all, and those are what the world never under load gave a job more.
static int TestUnderLoadCounted( void )
{
	Sim full, load;
	static LoadRun inFull, underLoad;
	BlastBothWalls( &full, &load, &inFull, &underLoad, NULL );
	lpStats stFull = lpWorld_GetStats( full.world ), stLoad = lpWorld_GetStats( load.world );
	int stopped = 0;
	for ( int i = 0; i < underLoad.count; ++i )
	{
		stopped += underLoad.jobs[i].leftWhole ? 1 : 0;
	}
	ENSURE( stFull.jobsUnderLoad == 0 && stFull.piecesLeftWhole == 0 );
	ENSURE( stLoad.jobsUnderLoad == inFull.count );
	ENSURE( stLoad.piecesLeftWhole == stopped + stLoad.piecesOutOfReach );
	ENSURE( underLoad.count + stLoad.piecesOutOfReach == inFull.count );
	ENSURE( stopped >= 1 && stLoad.piecesOutOfReach >= 1 ); // both kinds counted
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
		AddBlockWall( &s, 20.0f );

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

// Finer fragments' splits per step: a blast on the stone wall that splits more than finerSplitsPerStep without the cap
// splits that many with it, the jobs past it breaking as with the switch off.
static int TestFinerSplitsCapped( void )
{
	int made[2] = { 0, 0 }, capped[2] = { 0, 0 };
	for ( int pass = 0; pass < 2; ++pass )
	{
		lpWorldDef ld = lpDefaultWorldDef();
		ld.finerFragments = 1.0f;
		ld.finerSplitsPerStep = pass == 0 ? 100000 : 8;
		Sim s = CreateSimDef( ld, -1 );
		AddBlockWall( &s, 0.0f );
		BlastBlocks( &s, 0.0f, 1.3f );
		Run( &s, 1 );
		made[pass] = lpWorld_GetStats( s.world ).finerSplits;
		capped[pass] = lpWorld_GetStats( s.world ).finerCapped;
		DestroySim( &s );
	}
	ENSURE( made[0] > 8 && capped[0] == 0 );
	ENSURE( made[1] > 0 && made[1] <= 8 && capped[1] > 0 );
	return 0;
}

// A stone block broken generation after generation, its largest piece hit again eight times: no piece past
// LP_MERGE_MAX_EDGES edges is made and none is lost, every job validated (check/grower.h; lpf_bench --growth on more
// lineages).
static int TestMergedPiecesBounded( void )
{
	lpGrowthDef def = { lp_stone, { 6.0f, 3.0f, 3.0f }, 0.6f, 14000.0f, 16, 8, 4, true };
	lpGrowth* growth = malloc( sizeof( lpGrowth ) );
	lpGrowth_Run( growth, &def );
	int deep = growth->stopped[6] + growth->stopped[7] + growth->stopped[8];
	// The lineages go deep, and the rule had work to do; every job valid (fcheck), every hull its cell's within the
	// check's bounds and no more edges than one holds, none missing, none reduced
	ENSURE( deep >= def.lineages * 3 / 4 );
	ENSURE( growth->mergeRefusals >= 1 );
	ENSURE( growth->hullEdgesMax > 0 && lpGrowth_Fault( growth ) == false );
	free( growth );
	return 0;
}

// The weld census (lpf_bench --check-welds): a world with one steps as a world without; on the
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

// Pieces 120 m from their body's origin (the grid ends at 128 m) break by every pattern into cells that tile exactly; an
// object with a part past the range is refused whole, and nothing of it is made (larger ground: TestGroundOfTwoObjects).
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

// Ground wider than an object may be is several objects: two static 60 x 200 m slabs end to end along z. A crate dropped
// across their seam rests as its twin does on one slab, and a car driven over it at full throttle goes as its twin does
// over plain ground (sliding hulls: TestSeamLikeParts).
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

// A kept cell stays anchored exactly when it keeps a face on its piece's anchor plane (an integer plane, no tolerance).
// Three anchored stone blocks blasted five times at mid height: after every step, a piece is anchored exactly when it
// has a face on y = 0 facing down.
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
	int anchoredCells = 0, freedCells = 0, wrong = 0, mostFreed = 0;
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
			anchoredCells += p->depth > 0 && p->anchored ? 1 : 0;
			freedCells += p->depth > 0 && p->anchored == false ? 1 : 0;
		}
		mostFreed = freedCells > mostFreed ? freedCells : mostFreed;
	}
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
			}
		}
	}
	slide.slid = last.p.z + (double)lead;
	slide.side = (float)( last.p.x + 6.0 );
	slide.endY = (float)last.p.y;
	lpDestroyWorld( world );
	return slide;
}

// A seam between two ground objects is no worse than one between two parts of one object: a crate or a stone chunk
// pushed across at 3 and 8 m/s, flat, pitched and yawed, from 24 starts each, goes as across the parts' seam (either
// seam catches some slides: the physics core's ghost edge, the catalogue's S15).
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
			slabHop = lpMaxFloat( slabHop, s[2].hop );
			lowest = lpMinFloat( lowest, lpMinFloat( s[0].endY, s[1].endY ) );
			// Two objects against two parts
			double d = fabs( s[0].slid - s[1].slid );
			float dh = fabsf( s[0].hop - s[1].hop );
			worstApart = d > worstApart ? d : worstApart;
			worstHopApart = lpMaxFloat( worstHopApart, dh );
			apart += d > 0.01 || dh > 0.01f || fabsf( s[0].side - s[1].side ) > 0.01f ? 1 : 0;
			slides += 1;
		}
	}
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

// Two Voronoi sites more than 128 m apart on an axis can have a bisector past a plane's range: the later site goes
// before any cell is made, so on a box 254 m long the cells tile it and share no volume; one site left, it stays whole;
// of twelve, those left still split it.
static int TestLongPieceSites( void )
{
	lpPoly box;
	lpPoly_MakeBox( &box, (lpVec3){ 127.0f, 2.0f, 2.0f }, lpTransform_identity, 0 );
	lpXPoly* exact = malloc( sizeof( lpXPoly ) );
	ENSURE( exact != NULL );
	lpFractureCheck check;
	lpFractureCheck_Init( &check );
	int split = 0, unbisected = 0, rejects = 0, alone = 0, longSplit = 0;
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
		if ( count >= 2 )
		{
			lpFractureCheck_Tiling( &check, exact, cells, count );
			lpFractureCheck_Overlap( &check, cells, count );
		}
		if ( input.maxCells == 2 && stats.sitesUnbisected > 0 )
		{
			ENSURE( count < 2 ); // two sites, one left: it stays whole
			alone += 1;
		}
		if ( input.maxCells == 12 && stats.sitesUnbisected > 0 )
		{
			ENSURE( count >= 2 ); // the sites left still split it
			longSplit += 1;
		}
		FreeCells( cells, count );
	}
	free( exact );
	// The case happened, or the rule went untested: a site left unbisected, and a two-site piece left whole by it (today
	// 22 of the 100 seeds and 7 of the 50); and the tiling held wherever the piece was cut
	ENSURE( unbisected >= 1 && alone >= 1 && longSplit >= 1 && rejects == 0 && split >= 20 );
	ENSURE( lpFractureCheck_Violations( &check ) == 0 );
	return 0;
}

// An object's largest piece struck on a face drawn from rng, `count` times over (hits of 0.6 m and 14 kJ and of 1.3 m
// and 70 kJ by turns, three steps after each), the world's bonds validated after every shot (`checked`, may be NULL,
// gains the bonds each validation saw). Returns the shots made (fewer when nothing is left to strike), -1 when the bonds
// were not valid.
static int StrikeLargest( lpWorld* w, lpRandom* rng, uint32_t userId, int count, int* checked )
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
		if ( checked != NULL )
		{
			*checked += w->bondCount;
		}
	}
	return shots;
}

// What a run's jobs bonded: pairs of cells bonded more than once in one job, the facets joined into one bond, and pairs
// of keepers that share a face (lpShape_ContactExact: one plane and its negation, the exact test) left without a bond
typedef struct PairBonds
{
	int jobs, bonds, repeated, facetsJoined, merges, touching, faced, unbonded;
} PairBonds;

static bool CellsBonded( const lpFractureJob* job, int a, int b )
{
	for ( int i = 0; i < job->bondCount; ++i )
	{
		const lpCellBond* bond = job->bonds + i;
		if ( ( bond->a == a && bond->b == b ) || ( bond->a == b && bond->b == a ) )
		{
			return true;
		}
	}
	return false;
}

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
	// Keepers only: ejecta are not held by their bonds, and ghosts are chipped after the bonds are made
	for ( int a = 0; a < job->cellCount; ++a )
	{
		for ( int b = a + 1; b < job->cellCount; ++b )
		{
			if ( job->cellClass[a] != lp_cellKeep || job->cellClass[b] != lp_cellKeep ||
				 lpBoxesTouch( job->cells[a]->bounds, job->cells[b]->bounds, LP_BOND_BOUNDS ) == false )
			{
				continue;
			}
			lpContact contact;
			if ( lpShape_ContactExact( job->cells[a], job->cells[b], &contact ) && contact.area > LP_BOND_MIN_AREA )
			{
				run->touching += 1;
				run->unbonded += CellsBonded( job, a, b ) ? 0 : 1;
			}
		}
	}
	// and a Voronoi keeper's face cut against a site (its tag) whose cell is a keeper too: the face is the pair's
	// (fracture.h), so the pair holds a bond, whichever of the two still has the face after the merge
	for ( int a = 0; a < job->cellCount; ++a )
	{
		const lpShape* shape = job->cells[a];
		for ( int f = 0; f < shape->faceCount && job->cellClass[a] == lp_cellKeep && job->cellSites[a] >= 0; ++f )
		{
			int b = -1;
			for ( int k = 0; k < job->cellCount && shape->faces[f].tag >= 0; ++k )
			{
				b = job->cellSites[k] == shape->faces[f].tag ? k : b;
			}
			lpContact contact;
			if ( b < 0 || b == a || job->cellClass[b] != lp_cellKeep )
			{
				continue;
			}
			lpShape_FaceContact( shape, f, &contact );
			run->faced += contact.area > LP_BOND_MIN_AREA ? 1 : 0;
			run->unbonded += contact.area > LP_BOND_MIN_AREA && CellsBonded( job, a, b ) == false ? 1 : 0;
		}
	}
}

// A bond by a shared face joins pieces that touch: wood blocks 2 m from their object's origin, each one's largest piece
// struck on a face again and again, pass lpWorld_ValidateBondGeometry after every shot (every bond's pieces within
// 3.5 cm, exactly). Blocks are struck until enough was checked, so how a block happens to break does not decide it.
static int TestFaceBondIsNear( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 0xED6Eull + 822u, 5 );
	int shots = 0, bonds = 0;
	// Enough checked: 14 fractures, and 200 bonds seen by the validations after them, so that bonds of refractured and
	// merged pieces are among them (a block that falls apart early gives few of either); at most eight blocks
	for ( int block = 0; block < 8 && ( shots < 14 || bonds < 200 ); ++block )
	{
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
		int made = StrikeLargest( w, &rng, 9u, 14, &bonds );
		ENSURE( made >= 0 && lpWorld_Validate( w ) ); // -1: a bond whose pieces do not touch
		shots += made;
		lpDestroyWorld( w );
	}
	ENSURE( shots >= 14 && bonds >= 200 );
	return 0;
}

// Two kept cells that share a face have one bond, though a merged piece has a facet from each of its cells against a
// neighbour, and though after the merge only one of the two may still have the face: a stone block struck again and
// again on its largest piece, no job bonds a pair twice or leaves a pair that shares a face unbonded, and the world's
// validator (one live bond a pair) holds after every shot.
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
	int shots = StrikeLargest( w, &rng, 9u, 12, NULL );
	ENSURE( shots >= 8 && lpWorld_Validate( w ) );
	ENSURE( run.merges > 0 && run.facetsJoined > 0 ); // the case is there
	ENSURE( run.repeated == 0 );
	ENSURE( run.touching > 0 && run.faced > 0 && run.unbonded == 0 ); // the cases are there, and every pair is bonded
	lpDestroyWorld( w );
	return 0;
}

// The plan counts courses and bricks in integers, so it checks its ranges first: a grid, an impact or a radius past them
// gets the impact pattern (-1), with no integer overflowing on the way (the sanitizer builds fail on one), down to a
// course height of 1e-8 m on a piece 100 m below its grid's origin.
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
	ENSURE( verdict == 1 && plan->courses[0].k > 800000 );
	lpFree( plan );
	return 0;
}

// A masonry joint whose point nearest the origin lies outside the grid (165 bricks along (0.8, 0, 0.6): (132, 0, 99)) is
// made through another of its points: the wall there is cut as at the origin, no joint refused, the same bonded cells by
// count and volume, as much loose (chips drawn by the brick's index may differ in number).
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
	ENSURE( rejects[0] == 0 && rejects[1] == 0 );
	ENSURE( kept[0] >= 8 && kept[0] == kept[1] && fabs( keptVolume[0] - keptVolume[1] ) < 1e-4 * keptVolume[0] );
	ENSURE( looseVolume[0] > 1.0 && fabs( looseVolume[0] - looseVolume[1] ) < 1e-4 * looseVolume[0] );
	return 0;
}

// A blast's effects stay local. A grenade at the far end of a long brick wall leaves everything near one at the near
// end bit for bit (pieces and bonds) half a second on; two seconds on, every cut face lies within 4 m of a blast along
// the wall, which stands whole beyond. Nothing is promised about the load the wall carries.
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
	int cutFaces = 0, farFaces = 0;
	for ( int i = 0; i < w->pieces.count; ++i )
	{
		if ( InWall( w, i ) == false )
		{
			continue;
		}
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
	RUN_TEST( TestRandomUnitVector, MECHANISM );
	RUN_TEST( TestMasonryGrid, OUTCOME );
	RUN_TEST( TestMasonryChipsNearCentre, MECHANISM );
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
	RUN_TEST( TestCutJob, MECHANISM );
	RUN_TEST( TestFractureHookChangesNothing, MECHANISM );
	RUN_TEST( TestSiteDrawsGiveUp, MECHANISM );
	RUN_TEST( TestBlastUnderLoad, OUTCOME );
	RUN_TEST( TestUnderLoadCounted, MECHANISM );
	RUN_TEST( TestFullJobsShared, MECHANISM );
	RUN_TEST( TestFinerSplitsCapped, MECHANISM );
	RUN_TEST( TestMergedPiecesBounded, OUTCOME );
	RUN_TEST( TestWeldCensus, MECHANISM );
	return 0;
}
