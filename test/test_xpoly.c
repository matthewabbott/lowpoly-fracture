// SPDX-License-Identifier: MIT
// The exact working polyhedron (src/xpoly.h): the clip fuzzed through vertices, edges and faces, and half-space
// intersections against brute force. Part of suite `geom`.

#include "test_geomfuzz.h"
#include "test_macros.h"
#include "xpoly.h"

#include <stdlib.h>

#define A_MAX LP_PLANE_NORMAL_MAX
#define P_MAX LP_GRID_RANGE

// The canonical plane c_0 p_0 + ... (planes as (n, d) 4-vectors): it holds every point on all of the p_i. False when
// it is no plane or out of range.
static bool CombinePlanes( const lpIPlane* const* planes, const int* c, int count, lpIPlane* out )
{
	int64_t n[3] = { 0, 0, 0 };
	int64_t d = 0;
	for ( int i = 0; i < count; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			n[k] += (int64_t)c[i] * planes[i]->n[k];
		}
		d += (int64_t)c[i] * planes[i]->d; // |d| < 2^49, |c| <= 3: far inside int64
	}
	uint64_t g = lpGcd64( lpGcd64( lpGcd64( lpAbs64( n[0] ), lpAbs64( n[1] ) ), lpAbs64( n[2] ) ), lpAbs64( d ) );
	if ( n[0] == 0 && n[1] == 0 && n[2] == 0 )
	{
		return false;
	}
	for ( int k = 0; k < 3; ++k )
	{
		n[k] /= (int64_t)g;
		if ( n[k] > A_MAX || n[k] < -A_MAX )
		{
			return false;
		}
	}
	*out = (lpIPlane){ { (int32_t)n[0], (int32_t)n[1], (int32_t)n[2] }, d / (int64_t)g };
	return lpIPlane_IsValid( out );
}

// A plane with a normal snapped to k bits through grid point p (k small: small normals, many coincidences)
static bool SnappedPlane( lpRandom* rng, const int32_t p[3], int k, lpIPlane* plane )
{
	return lpIPlane_MakeSnapped( FuzzDirection( rng ), k, p, plane, NULL );
}

// A random exact polyhedron: an axis-aligned box cut a few times, or half-spaces with small normals tangent around a
// centre; anywhere in the grid's range, from a millimetre to metres
static bool RandomPoly( lpRandom* rng, lpXPoly* out, lpXWork* work )
{
	lpIPlane planes[24];
	int count = 0;
	int32_t reach = 1 << ( 6 + (int)( lpRandom_Next( rng ) % 14u ) );
	int32_t centre[3];
	for ( int k = 0; k < 3; ++k )
	{
		centre[k] = FuzzIn( rng, P_MAX - 2 * reach );
	}
	if ( lpRandom_Next( rng ) % 3u == 0 )
	{
		for ( int k = 0; k < 3; ++k )
		{
			int32_t h = 1 + (int32_t)( lpRandom_Next( rng ) % (uint32_t)reach );
			lpIPlane up = { { 0, 0, 0 }, (int64_t)centre[k] + h };
			lpIPlane down = { { 0, 0, 0 }, -(int64_t)centre[k] + h };
			up.n[k] = 1;
			down.n[k] = -1;
			planes[count++] = up;
			planes[count++] = down;
		}
		int cuts = (int)( lpRandom_Next( rng ) % 5u );
		for ( int i = 0; i < cuts; ++i )
		{
			int32_t p[3];
			for ( int k = 0; k < 3; ++k )
			{
				p[k] = centre[k] + FuzzIn( rng, reach / 2 );
			}
			lpIPlane plane;
			if ( SnappedPlane( rng, p, 1 + (int)( lpRandom_Next( rng ) % 6u ), &plane ) &&
				 lpIPlane_ClassifyPoint( &plane, centre ) < 0 )
			{
				planes[count++] = plane;
			}
		}
	}
	else
	{
		int n = 6 + (int)( lpRandom_Next( rng ) % 14u );
		int k = 1 + (int)( lpRandom_Next( rng ) % 8u );
		for ( int i = 0; i < n; ++i )
		{
			lpVec3 dir = FuzzDirection( rng );
			float r = (float)reach * lpRandom_Range( rng, 0.5f, 1.0f );
			int32_t p[3] = { centre[0] + (int32_t)( r * dir.x ), centre[1] + (int32_t)( r * dir.y ),
							 centre[2] + (int32_t)( r * dir.z ) };
			lpIPlane plane;
			if ( lpIPlane_MakeSnapped( dir, k, p, &plane, NULL ) && lpIPlane_ClassifyPoint( &plane, centre ) < 0 )
			{
				planes[count++] = plane;
			}
		}
	}
	return lpXPoly_FromPlanes( planes, NULL, NULL, count, out, work ) == lp_xBuilt;
}

// The other face holding edge a -> b (as b -> a), or -1
static int FaceAcross( const lpXPoly* poly, int a, int b )
{
	for ( int g = 0; g < poly->faceCount; ++g )
	{
		const lpXFace* face = poly->faces + g;
		for ( int j = 0; j < face->count; ++j )
		{
			int c = poly->indices[face->first + j];
			int e = poly->indices[face->first + ( j + 1 ) % face->count];
			if ( c == b && e == a )
			{
				return g;
			}
		}
	}
	return -1;
}

static int RandomCoefficient( lpRandom* rng )
{
	int c = (int)( lpRandom_Next( rng ) % 7u ) - 3;
	return c == 0 ? 1 : c;
}

// A plane for the fuzz: through the interior at a random small-normal direction (four in ten), through a vertex (a
// combination of its triple's planes), along an edge (of its two faces' planes), in a face (its plane or the negation),
// or through a line in a face (its plane and a random one)
static void FuzzPlane( lpRandom* rng, const lpXPoly* poly, lpIPlane* plane )
{
	int kind = (int)( lpRandom_Next( rng ) % 10u );
	if ( kind >= 4 && kind <= 5 )
	{
		int v = (int)( lpRandom_Next( rng ) % (uint32_t)poly->vertexCount );
		const uint8_t* t = poly->triples[v];
		const lpIPlane* p[3] = { &poly->faces[t[0]].plane, &poly->faces[t[1]].plane, &poly->faces[t[2]].plane };
		int c[3];
		for ( int i = 0; i < 3; ++i )
		{
			c[i] = RandomCoefficient( rng ); // one draw per statement: C leaves the order inside an initializer open
		}
		if ( CombinePlanes( p, c, 3, plane ) )
		{
			return;
		}
	}
	else if ( kind >= 6 && kind <= 7 )
	{
		int f = (int)( lpRandom_Next( rng ) % (uint32_t)poly->faceCount );
		const lpXFace* face = poly->faces + f;
		int k = (int)( lpRandom_Next( rng ) % face->count );
		int g = FaceAcross( poly, poly->indices[face->first + k], poly->indices[face->first + ( k + 1 ) % face->count] );
		const lpIPlane* p[2] = { &face->plane, &poly->faces[g].plane };
		int c[2];
		c[0] = RandomCoefficient( rng );
		c[1] = RandomCoefficient( rng );
		if ( g >= 0 && CombinePlanes( p, c, 2, plane ) )
		{
			return;
		}
	}
	else if ( kind == 8 )
	{
		const lpXFace* face = poly->faces + lpRandom_Next( rng ) % (uint32_t)poly->faceCount;
		*plane = ( lpRandom_Next( rng ) & 1u ) ? face->plane : lpIPlane_Negate( face->plane );
		return;
	}
	// Through a point between two vertices (rounded to the grid), at a small-normal direction
	int a = (int)( lpRandom_Next( rng ) % (uint32_t)poly->vertexCount );
	int b = (int)( lpRandom_Next( rng ) % (uint32_t)poly->vertexCount );
	float s = lpRandom_Float( rng );
	int32_t p[3];
	for ( int k = 0; k < 3; ++k )
	{
		double x = poly->approx[a][k] + (double)s * ( poly->approx[b][k] - poly->approx[a][k] );
		p[k] = (int32_t)floor( x + 0.5 );
	}
	lpIPlane random;
	while ( SnappedPlane( rng, p, 1 + (int)( lpRandom_Next( rng ) % 10u ), &random ) == false )
	{
	}
	if ( kind == 9 )
	{
		const lpXFace* face = poly->faces + lpRandom_Next( rng ) % (uint32_t)poly->faceCount;
		const lpIPlane* q[2] = { &face->plane, &random };
		int c[2];
		c[0] = RandomCoefficient( rng );
		c[1] = RandomCoefficient( rng );
		if ( CombinePlanes( q, c, 2, plane ) )
		{
			return;
		}
	}
	*plane = random;
}

static bool SameValue( const lpIVertex* a, const lpIVertex* b )
{
	return lpI128_Equal( a->x, b->x ) && lpI128_Equal( a->y, b->y ) && lpI128_Equal( a->z, b->z ) && lpI128_Equal( a->w, b->w );
}

// The two caps hold the same vertices, value for value, in opposite orders
static int CheckCaps( const lpXPoly* a, const lpXPoly* b )
{
	const lpXFace* ca = a->faces + a->faceCount - 1;
	const lpXFace* cb = b->faces + b->faceCount - 1;
	ENSURE( ca->count == cb->count );
	int n = ca->count;
	const uint8_t* la = a->indices + ca->first;
	const uint8_t* lb = b->indices + cb->first;
	int j = 0;
	while ( j < n && SameValue( a->vertices + la[0], b->vertices + lb[j] ) == false )
	{
		j += 1;
	}
	ENSURE( j < n );
	for ( int k = 0; k < n; ++k )
	{
		ENSURE( SameValue( a->vertices + la[k], b->vertices + lb[( j - k + n ) % n] ) );
	}
	return 0;
}

static bool CapHolds( const lpXPoly* poly, const lpIVertex* v )
{
	const lpXFace* cap = poly->faces + poly->faceCount - 1;
	for ( int k = 0; k < cap->count; ++k )
	{
		if ( SameValue( poly->vertices + poly->indices[cap->first + k], v ) )
		{
			return true;
		}
	}
	return false;
}

static int EnsureValid( const lpXPoly* poly )
{
	const char* why = lpXPoly_Validate( poly );
	if ( why != NULL )
	{
		printf( "  invalid: %s (%d vertices, %d faces)\n", why, poly->vertexCount, poly->faceCount );
	}
	ENSURE( why == NULL );
	return 0;
}

// The edges of poly crossing the plane (one end strictly inside, the other strictly outside): the vertices a cut makes
static int CrossingCount( const lpXPoly* poly, const lpIPlane* plane )
{
	int count = 0;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpXFace* face = poly->faces + f;
		for ( int k = 0; k < face->count; ++k )
		{
			int a = poly->indices[face->first + k];
			int b = poly->indices[face->first + ( k + 1 ) % face->count];
			bool inside = lpIVertex_Classify( poly->vertices + a, plane ) < 0;
			count += inside && lpIVertex_Classify( poly->vertices + b, plane ) > 0 ? 1 : 0;
		}
	}
	return count;
}

// The polyhedron as a cell whose vertices sit spread out near the top of a pool that is all but full, so that the next
// lpXPool_Reserve moves them (to the bottom: the base is 0)
static void SpreadCell( const lpXPoly* poly, lpXPool* pool, lpXCell* cell )
{
	lpXPool_Load( pool, poly, cell );
	pool->base = 0;
	int top = LP_XPOOL_CAPACITY - 2 * poly->vertexCount - 1;
	for ( int i = poly->vertexCount - 1; i >= 0; --i )
	{
		int p = top + 2 * i; // above every vertex not yet moved
		pool->vertices[p] = pool->vertices[i];
		memcpy( pool->approx[p], pool->approx[i], sizeof( pool->approx[p] ) );
		cell->refs[i] = (uint16_t)p;
	}
	pool->count = LP_XPOOL_CAPACITY - 1;
}

// True when two polyhedra are the same value for value, their doubles too
static bool SamePoly( const lpXPoly* a, const lpXPoly* b )
{
	if ( a->vertexCount != b->vertexCount || a->faceCount != b->faceCount || a->indexCount != b->indexCount )
	{
		return false;
	}
	for ( int v = 0; v < a->vertexCount; ++v )
	{
		if ( SameValue( a->vertices + v, b->vertices + v ) == false ||
			 memcmp( a->triples[v], b->triples[v], sizeof( a->triples[v] ) ) != 0 )
		{
			return false;
		}
	}
	for ( int f = 0; f < a->faceCount; ++f )
	{
		const lpXFace *x = a->faces + f, *y = b->faces + f;
		if ( lpIPlane_Equal( &x->plane, &y->plane ) == false || x->first != y->first || x->count != y->count ||
			 x->material != y->material || x->tag != y->tag )
		{
			return false;
		}
	}
	return memcmp( a->indices, b->indices, (size_t)a->indexCount ) == 0 &&
		   memcmp( a->approx, b->approx, sizeof( a->approx[0] ) * (size_t)a->vertexCount ) == 0;
}

// A half of a cut against what the clip promises (xpoly.h), in no particular order: its faces are the cap (last) and
// the input's faces with a vertex strictly inside, each with its plane, material and tag; its vertices are the input's
// on the closed side, value for value, and one on the plane for each edge that crosses it (on that edge's two faces)
static int CheckHalf( const lpXPoly* in, const lpIPlane* plane, const lpXPoly* half )
{
	int8_t side[LP_XPOLY_MAX_VERTICES];
	for ( int i = 0; i < in->vertexCount; ++i )
	{
		side[i] = (int8_t)lpIVertex_Classify( in->vertices + i, plane );
	}
	int faces = 0;
	for ( int f = 0; f < in->faceCount; ++f )
	{
		const lpXFace* face = in->faces + f;
		bool inside = false;
		for ( int k = 0; k < face->count; ++k )
		{
			inside = inside || side[in->indices[face->first + k]] < 0;
		}
		if ( inside == false )
		{
			continue;
		}
		faces += 1;
		bool found = false;
		for ( int g = 0; g < half->faceCount - 1 && found == false; ++g )
		{
			const lpXFace* halfFace = half->faces + g;
			found = lpIPlane_Equal( &halfFace->plane, &face->plane ) && halfFace->material == face->material &&
					halfFace->tag == face->tag;
		}
		ENSURE( found );
	}
	ENSURE( half->faceCount == faces + 1 );

	int vertices = 0;
	for ( int i = 0; i < in->vertexCount; ++i )
	{
		if ( side[i] > 0 )
		{
			continue;
		}
		vertices += 1;
		bool found = false;
		for ( int v = 0; v < half->vertexCount && found == false; ++v )
		{
			found = SameValue( half->vertices + v, in->vertices + i );
		}
		ENSURE( found );
	}
	for ( int f = 0; f < in->faceCount; ++f )
	{
		const lpXFace* face = in->faces + f;
		for ( int k = 0; k < face->count; ++k )
		{
			int a = in->indices[face->first + k];
			int b = in->indices[face->first + ( k + 1 ) % face->count];
			if ( side[a] >= 0 || side[b] <= 0 )
			{
				continue; // each crossing edge once: inside to outside along this face's loop
			}
			int g = FaceAcross( in, a, b );
			ENSURE( g >= 0 );
			vertices += 1;
			bool found = false;
			for ( int v = 0; v < half->vertexCount && found == false; ++v )
			{
				const lpIVertex* x = half->vertices + v;
				found = lpIVertex_Classify( x, plane ) == 0 && lpIVertex_Classify( x, &face->plane ) == 0 &&
						lpIVertex_Classify( x, &in->faces[g].plane ) == 0;
			}
			ENSURE( found );
		}
	}
	ENSURE( half->vertexCount == vertices );
	return 0;
}

// Seeded random exact polyhedra clipped by a plane and by its exact negation, a third of the planes or more through
// existing vertices, along edges or in faces: both halves valid, their caps the same vertices, on-plane vertices in
// both caps, the volumes summing to the whole, each half the input's faces and vertices on its side and the crossings
// (CheckHalf); a plane with nothing outside leaves it unchanged and its negation empties it. The halves are clipped
// again, so the polyhedra grow faces and coincidences. The cell clip in a pool gives the same, value for value, every
// other time from a pool all but full, which lpXPool_Reserve must make room in without changing the cell.
static int TestXClipFuzz( void )
{
	lpXPoly* work = malloc( 4 * sizeof( lpXPoly ) );
	lpXPoly* poly = work;
	lpXPoly* halfA = work + 1;
	lpXPoly* halfB = work + 2;
	lpXPoly* fromCell = work + 3;
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	lpRandom rng;
	lpRandom_Seed( &rng, 0xF022ull, 1 );
	int planes = 0, touching = 0, faceIn = 0, onPlane = 0;
	for ( int round = 0; round < 3000; ++round )
	{
		while ( RandomPoly( &rng, poly, scratch ) == false )
		{
		}
		ENSURE( EnsureValid( poly ) == 0 );
		for ( int step = 0; step < 8; ++step )
		{
			lpIPlane plane;
			FuzzPlane( &rng, poly, &plane );
			lpIPlane negated = lpIPlane_Negate( plane );
			int on = 0, out = 0;
			for ( int i = 0; i < poly->vertexCount; ++i )
			{
				int s = lpIVertex_Classify( poly->vertices + i, &plane );
				on += s == 0 ? 1 : 0;
				out += s > 0 ? 1 : 0;
			}
			planes += 1;
			touching += on > 0 ? 1 : 0;
			uint8_t material = (uint8_t)( 1 + step );
			lpClipResult ra = lpXPoly_Clip( poly, &plane, material, 1000 + step, halfA );
			lpClipResult rb = lpXPoly_Clip( poly, &negated, material, 2000 + step, halfB );
			ENSURE( ra != lp_clipOverflow && ra != lp_clipFailed && rb != lp_clipOverflow && rb != lp_clipFailed );
			lpXCell* cell = scratch->cells;
			if ( step % 2 == 0 )
			{
				lpXPool_Load( &scratch->pool, poly, cell );
			}
			else
			{
				SpreadCell( poly, &scratch->pool, cell );
			}
			lpXPool_Reserve( &scratch->pool, cell );
			// Room for one clip (xpoly.h), and the cell unchanged where its vertices moved
			ENSURE( LP_XPOOL_CAPACITY - scratch->pool.count >= LP_XPOLY_MAX_VERTICES );
			lpXCell_ToPoly( cell, &scratch->pool, fromCell );
			ENSURE( SamePoly( fromCell, poly ) );
			ENSURE( lpXCell_Clip( cell, &scratch->pool, &plane, material, 1000 + step, scratch->cells + 1, NULL ) == ra );
			if ( ra == lp_clipCut )
			{
				lpXCell_ToPoly( scratch->cells + 1, &scratch->pool, fromCell );
				ENSURE( SamePoly( fromCell, halfA ) );

				// The pool's limit (xpoly.h): a cut whose new vertices just fill the pool is made; one more than it
				// holds is refused, leaving the pool as it was (assert builds stop there: the caller did not reserve)
				int crossings = CrossingCount( poly, &plane );
				lpXCell* last = scratch->cells + 1;
				lpXPool_Load( &scratch->pool, poly, cell );
				scratch->pool.count = LP_XPOOL_CAPACITY - crossings;
				ENSURE( lpXCell_Clip( cell, &scratch->pool, &plane, material, 1000 + step, last, NULL ) == ra );
				ENSURE( scratch->pool.count == LP_XPOOL_CAPACITY );
				lpXCell_ToPoly( last, &scratch->pool, fromCell );
				ENSURE( SamePoly( fromCell, halfA ) );
#if defined( NDEBUG ) && !defined( LP_FORCE_ASSERT )
				if ( crossings > 0 )
				{
					scratch->pool.count = LP_XPOOL_CAPACITY - crossings + 1;
					lpClipResult over = lpXCell_Clip( cell, &scratch->pool, &plane, material, 1000 + step, last, NULL );
					ENSURE( over == lp_clipOverflow );
					ENSURE( scratch->pool.count == LP_XPOOL_CAPACITY - crossings + 1 );
				}
#endif
			}
			if ( out == 0 || out + on == poly->vertexCount )
			{
				// Nothing outside one side: that side unchanged, the other empty
				ENSURE( ( ra == lp_clipUnchanged && rb == lp_clipEmpty ) || ( ra == lp_clipEmpty && rb == lp_clipUnchanged ) );
				ENSURE( ( ra == lp_clipUnchanged ) == ( out == 0 ) );
				// A face in the plane: on the unchanged side, the face's plane is the cut's
				for ( int f = 0; f < poly->faceCount; ++f )
				{
					faceIn += lpIPlane_Equal( &poly->faces[f].plane, ra == lp_clipUnchanged ? &plane : &negated ) ? 1 : 0;
				}
				continue;
			}
			ENSURE( ra == lp_clipCut && rb == lp_clipCut );
			ENSURE( EnsureValid( halfA ) == 0 );
			ENSURE( EnsureValid( halfB ) == 0 );
			const lpXFace* capA = halfA->faces + halfA->faceCount - 1;
			const lpXFace* capB = halfB->faces + halfB->faceCount - 1;
			ENSURE( lpIPlane_Equal( &capA->plane, &plane ) && lpIPlane_Equal( &capB->plane, &negated ) );
			ENSURE( capA->tag == 1000 + step && capB->tag == 2000 + step && capA->material == material );
			ENSURE( CheckCaps( halfA, halfB ) == 0 );
			ENSURE( CheckHalf( poly, &plane, halfA ) == 0 && CheckHalf( poly, &negated, halfB ) == 0 );
			for ( int i = 0; i < poly->vertexCount; ++i )
			{
				if ( lpIVertex_Classify( poly->vertices + i, &plane ) == 0 )
				{
					ENSURE( CapHolds( halfA, poly->vertices + i ) && CapHolds( halfB, poly->vertices + i ) );
					onPlane += 1;
				}
			}
			double whole, a, b, centroid[3];
			lpXPoly_ComputeMassPrecise( poly, &whole, centroid );
			lpXPoly_ComputeMassPrecise( halfA, &a, centroid );
			lpXPoly_ComputeMassPrecise( halfB, &b, centroid );
			double error = fabs( a + b - whole ) / whole;
			ENSURE( error < 1e-12 );

			// Go on with a half, the one with more faces
			lpXPoly_Copy( poly, halfA->faceCount >= halfB->faceCount ? halfA : halfB );
		}
	}
	ENSURE( touching * 10 >= planes * 3 );
	ENSURE( faceIn > 0 && onPlane > 0 );
	free( scratch );
	free( work );
	return 0;
}

// The brute-force vertices of half-spaces: every triple's meeting point inside (or on) every plane
typedef struct BruteVertex
{
	lpIVertex point;
	int planes[3];
} BruteVertex;

static int BruteForce( const lpIPlane* planes, int count, BruteVertex* out, int capacity )
{
	int n = 0;
	for ( int i = 0; i < count; ++i )
	{
		for ( int j = i + 1; j < count; ++j )
		{
			for ( int k = j + 1; k < count; ++k )
			{
				lpIVertex v;
				if ( lpIVertex_FromPlanes( planes + i, planes + j, planes + k, &v ) == false )
				{
					continue;
				}
				bool inside = true;
				for ( int m = 0; m < count && inside; ++m )
				{
					inside = lpIVertex_Classify( &v, planes + m ) <= 0;
				}
				// One entry per point: an earlier triple through it already named it
				bool seen = false;
				for ( int m = 0; m < n && seen == false && inside; ++m )
				{
					seen = lpIVertex_Classify( &v, planes + out[m].planes[0] ) == 0 &&
						   lpIVertex_Classify( &v, planes + out[m].planes[1] ) == 0 &&
						   lpIVertex_Classify( &v, planes + out[m].planes[2] ) == 0;
				}
				if ( inside && seen == false && n < capacity )
				{
					out[n].point = v;
					out[n].planes[0] = i;
					out[n].planes[1] = j;
					out[n].planes[2] = k;
					n += 1;
				}
			}
		}
	}
	return n;
}

static const lpIPlane lp_testRange[6] = {
	{ { 1, 0, 0 }, P_MAX }, { { -1, 0, 0 }, P_MAX }, { { 0, 1, 0 }, P_MAX },
	{ { 0, -1, 0 }, P_MAX }, { { 0, 0, 1 }, P_MAX }, { { 0, 0, -1 }, P_MAX },
};

// lpXPoly_FromPlanes against brute force on random half-space sets (tangent planes with small normals around a centre,
// with repeats, pencils through one point, and planes through the centre's neighbours): built when bounded, every
// vertex on its triple's planes and inside every input plane, every face on an input plane, every brute-force vertex
// found and no other; unbounded exactly when the brute-force vertices with the range box put three on a range plane;
// sets with no interior empty
static int TestXHalfSpaces( void )
{
	lpXPoly* poly = malloc( sizeof( lpXPoly ) );
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	BruteVertex* brute = malloc( 2048 * sizeof( BruteVertex ) );
	lpRandom rng;
	lpRandom_Seed( &rng, 0x4A1Full, 2 );
	int built = 0, unbounded = 0, empty = 0;
	for ( int round = 0; round < 1500; ++round )
	{
		lpIPlane planes[32];
		int count = 0;
		int32_t reach = 1 << ( 4 + (int)( lpRandom_Next( &rng ) % 16u ) );
		int32_t centre[3];
		for ( int k = 0; k < 3; ++k )
		{
			centre[k] = FuzzIn( &rng, P_MAX - 2 * reach );
		}
		int kind = round % 5; // 0-2 tangent sets, 3 a half-open set (unbounded), 4 a set with no interior
		int n = 4 + (int)( lpRandom_Next( &rng ) % 12u );
		int k = 1 + (int)( lpRandom_Next( &rng ) % 6u );
		for ( int i = 0; i < n; ++i )
		{
			lpVec3 dir = FuzzDirection( &rng );
			if ( kind == 3 && dir.z < 0.2f )
			{
				dir.z = 0.2f + lpRandom_Float( &rng ); // every normal up: nothing bounds it downward
			}
			float r = (float)reach * lpRandom_Range( &rng, 0.3f, 1.0f );
			int32_t p[3] = { centre[0] + (int32_t)( r * dir.x ), centre[1] + (int32_t)( r * dir.y ),
							 centre[2] + (int32_t)( r * dir.z ) };
			lpIPlane plane;
			if ( lpIPlane_MakeSnapped( dir, k, p, &plane, NULL ) == false || lpIPlane_ClassifyPoint( &plane, centre ) >= 0 )
			{
				continue;
			}
			planes[count++] = plane;
			uint32_t extra = lpRandom_Next( &rng ) % 8u;
			if ( extra == 0 )
			{
				planes[count++] = plane; // a repeat
			}
			else if ( extra == 1 && kind != 3 )
			{
				// A pencil: two more planes through p, still holding the centre inside
				for ( int j = 0; j < 2; ++j )
				{
					lpIPlane other;
					if ( SnappedPlane( &rng, p, k, &other ) && lpIPlane_ClassifyPoint( &other, centre ) < 0 )
					{
						planes[count++] = other;
					}
				}
			}
		}
		if ( kind == 4 && count > 0 )
		{
			planes[count++] = lpIPlane_Negate( planes[0] ); // with the first: a plane, no interior
		}
		lpXBuild result = lpXPoly_FromPlanes( planes, NULL, NULL, count, poly, scratch );

		// Brute force with the range box: unbounded (or past the range) when a range plane holds three of its vertices
		lpIPlane all[40];
		memcpy( all, planes, sizeof( lpIPlane ) * (size_t)count );
		memcpy( all + count, lp_testRange, sizeof( lp_testRange ) );
		int bruteCount = BruteForce( all, count + 6, brute, 2048 );
		bool onRange = false;
		for ( int r = 0; r < 6; ++r )
		{
			int held = 0;
			for ( int b = 0; b < bruteCount; ++b )
			{
				held += lpIVertex_Classify( &brute[b].point, lp_testRange + r ) == 0 ? 1 : 0;
			}
			onRange = onRange || held >= 3;
		}
		if ( kind == 4 && count > 0 )
		{
			ENSURE( result == lp_xEmpty );
			empty += 1;
			continue;
		}
		if ( count < 4 || onRange )
		{
			ENSURE( result == lp_xUnbounded );
			unbounded += 1;
			continue;
		}
		ENSURE( kind != 3 );
		ENSURE( result == lp_xBuilt );
		built += 1;
		ENSURE( EnsureValid( poly ) == 0 );
		ENSURE( lpIPlane_ClassifyPoint( &poly->faces[0].plane, centre ) < 0 );
		for ( int f = 0; f < poly->faceCount; ++f )
		{
			bool input = false;
			for ( int i = 0; i < count && input == false; ++i )
			{
				input = lpIPlane_Equal( &poly->faces[f].plane, planes + i );
			}
			ENSURE( input );
		}
		for ( int v = 0; v < poly->vertexCount; ++v )
		{
			for ( int i = 0; i < count; ++i )
			{
				ENSURE( lpIVertex_Classify( poly->vertices + v, planes + i ) <= 0 );
			}
			bool found = false;
			for ( int b = 0; b < bruteCount && found == false; ++b )
			{
				found = lpIVertex_Classify( &brute[b].point, &poly->faces[poly->triples[v][0]].plane ) == 0 &&
						lpIVertex_Classify( &brute[b].point, &poly->faces[poly->triples[v][1]].plane ) == 0 &&
						lpIVertex_Classify( &brute[b].point, &poly->faces[poly->triples[v][2]].plane ) == 0;
			}
			ENSURE( found );
		}
		for ( int b = 0; b < bruteCount; ++b )
		{
			bool found = false;
			for ( int v = 0; v < poly->vertexCount && found == false; ++v )
			{
				found = lpIVertex_Classify( poly->vertices + v, all + brute[b].planes[0] ) == 0 &&
						lpIVertex_Classify( poly->vertices + v, all + brute[b].planes[1] ) == 0 &&
						lpIVertex_Classify( poly->vertices + v, all + brute[b].planes[2] ) == 0;
			}
			ENSURE( found );
		}
		ENSURE( bruteCount == poly->vertexCount );
	}
	ENSURE( built > 500 && unbounded > 200 && empty > 200 );
	free( brute );
	free( scratch );
	free( poly );
	return 0;
}

int XPolyTest( void )
{
	RUN_TEST( TestXClipFuzz, MECHANISM );
	RUN_TEST( TestXHalfSpaces, MECHANISM );
	return 0;
}
