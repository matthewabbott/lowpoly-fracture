// SPDX-License-Identifier: MIT
// Exact hulls, authored parts made exact, the grown-plane overlap test and the merge's bridges (src/xhull.h, xmerge.h).
// Part of suite `geom`.

#include "test_macros.h"
#include "test_sim.h"
#include "wcensus.h"
#include "xhull.h"
#include "xmerge.h"

#include <float.h>
#include <stdlib.h>

// ---- brute force ----

static int Sign128( lpI128 x )
{
	return lpI128_Sign( x );
}

static void Sub3( const int32_t a[3], const int32_t b[3], int64_t out[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		out[i] = (int64_t)a[i] - b[i];
	}
}

static void Cross64( const int64_t u[3], const int64_t v[3], int64_t out[3] )
{
	out[0] = u[1] * v[2] - u[2] * v[1];
	out[1] = u[2] * v[0] - u[0] * v[2];
	out[2] = u[0] * v[1] - u[1] * v[0];
}

static lpI128 Dot128( const int64_t u[3], const int64_t v[3] )
{
	return lpI128_Add( lpI128_Add( lpI128_Mul64( u[0], v[0] ), lpI128_Mul64( u[1], v[1] ) ), lpI128_Mul64( u[2], v[2] ) );
}

static uint64_t Gcd64( uint64_t a, uint64_t b )
{
	while ( b != 0 )
	{
		uint64_t r = a % b;
		a = b;
		b = r;
	}
	return a;
}

static uint64_t Abs64( int64_t x )
{
	return x < 0 ? 0u - (uint64_t)x : (uint64_t)x;
}

static int ComparePoints( const int32_t a[3], const int32_t b[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		if ( a[i] != b[i] )
		{
			return a[i] < b[i] ? -1 : 1;
		}
	}
	return 0;
}

static int CompareNormals( const int64_t a[3], const int64_t b[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		if ( a[i] != b[i] )
		{
			return a[i] < b[i] ? -1 : 1;
		}
	}
	return 0;
}

// q on the closed segment a b (q, a, b distinct grid points)
static bool OnSegment( const int32_t q[3], const int32_t a[3], const int32_t b[3] )
{
	int64_t e[3], f[3], c[3];
	Sub3( b, a, e );
	Sub3( q, a, f );
	Cross64( e, f, c );
	if ( c[0] != 0 || c[1] != 0 || c[2] != 0 )
	{
		return false;
	}
	int64_t t = e[0] * f[0] + e[1] * f[1] + e[2] * f[2]; // below 3 2^48
	int64_t l = e[0] * e[0] + e[1] * e[1] + e[2] * e[2];
	return t >= 0 && t <= l;
}

// The sign of N.((b - a) x (q - a)): q left of a -> b seen along N
static int Turn( const int64_t n[3], const int32_t a[3], const int32_t b[3], const int32_t q[3] )
{
	int64_t e[3], f[3], c[3];
	Sub3( b, a, e );
	Sub3( q, a, f );
	Cross64( e, f, c );
	return Sign128( Dot128( n, c ) );
}

// q in the closed triangle a b c, all on a plane of normal n
static bool InTriangle( const int64_t n[3], const int32_t q[3], const int32_t a[3], const int32_t b[3], const int32_t c[3] )
{
	int o = Turn( n, a, b, c );
	if ( o == 0 )
	{
		return false; // degenerate: segments cover it
	}
	return Turn( n, a, b, q ) * o >= 0 && Turn( n, b, c, q ) * o >= 0 && Turn( n, c, a, q ) * o >= 0;
}

typedef struct BruteFace
{
	int64_t n[3];
	lpI128 d;
	int corners[LP_HULL_MAX_POINTS];
	int cornerCount;
} BruteFace;

typedef struct Brute
{
	lpHullKind kind;
	int32_t points[LP_HULL_MAX_POINTS][3]; // unique, sorted
	int count;
	bool vertex[LP_HULL_MAX_POINTS];
	int vertexCount;
	BruteFace faces[2 * LP_HULL_MAX_POINTS];
	int faceCount;
} Brute;

// Every plane through three points with all points on one side is a face; its corners are its points in no triangle
// or segment of its other points
static void BruteHull( const int32_t ( *in )[3], int count, Brute* br )
{
	br->count = 0;
	br->faceCount = 0;
	br->vertexCount = 0;
	for ( int i = 0; i < count; ++i )
	{
		bool seen = false;
		for ( int j = 0; j < br->count && seen == false; ++j )
		{
			seen = ComparePoints( br->points[j], in[i] ) == 0;
		}
		if ( seen == false )
		{
			int j = br->count++;
			while ( j > 0 && ComparePoints( br->points[j - 1], in[i] ) > 0 )
			{
				memcpy( br->points[j], br->points[j - 1], sizeof( br->points[j] ) );
				j -= 1;
			}
			memcpy( br->points[j], in[i], sizeof( br->points[j] ) );
		}
	}
	int m = br->count;
	for ( int i = 0; i < m; ++i )
	{
		br->vertex[i] = false;
	}
	if ( m == 0 )
	{
		br->kind = lp_hullEmpty;
		return;
	}
	bool anyTriangle = false;
	for ( int a = 0; a < m; ++a )
	{
		for ( int b = a + 1; b < m; ++b )
		{
			for ( int c = b + 1; c < m; ++c )
			{
				int64_t e[3], f[3], n[3];
				Sub3( br->points[b], br->points[a], e );
				Sub3( br->points[c], br->points[a], f );
				Cross64( e, f, n );
				if ( n[0] == 0 && n[1] == 0 && n[2] == 0 )
				{
					continue;
				}
				anyTriangle = true;
				int above = 0, below = 0;
				for ( int q = 0; q < m; ++q )
				{
					int64_t g[3];
					Sub3( br->points[q], br->points[a], g );
					int s = Sign128( Dot128( n, g ) );
					above += s > 0 ? 1 : 0;
					below += s < 0 ? 1 : 0;
				}
				if ( above > 0 && below > 0 )
				{
					continue;
				}
				if ( above == 0 && below == 0 )
				{
					continue; // all on one plane: flat
				}
				int sign = above > 0 ? -1 : 1;
				uint64_t gcd = Gcd64( Gcd64( Abs64( n[0] ), Abs64( n[1] ) ), Abs64( n[2] ) );
				int64_t prim[3] = { sign * n[0] / (int64_t)gcd, sign * n[1] / (int64_t)gcd, sign * n[2] / (int64_t)gcd };
				bool known = false;
				for ( int k = 0; k < br->faceCount && known == false; ++k )
				{
					known = CompareNormals( br->faces[k].n, prim ) == 0;
				}
				if ( known )
				{
					continue;
				}
				BruteFace* face = br->faces + br->faceCount++;
				memcpy( face->n, prim, sizeof( prim ) );
				int64_t pa[3] = { br->points[a][0], br->points[a][1], br->points[a][2] };
				face->d = Dot128( prim, pa );
				int on[LP_HULL_MAX_POINTS], onCount = 0;
				for ( int q = 0; q < m; ++q )
				{
					int64_t pq[3] = { br->points[q][0], br->points[q][1], br->points[q][2] };
					if ( lpI128_Equal( Dot128( prim, pq ), face->d ) )
					{
						on[onCount++] = q;
					}
				}
				face->cornerCount = 0;
				for ( int x = 0; x < onCount; ++x )
				{
					const int32_t* q = br->points[on[x]];
					bool inside = false;
					for ( int y = 0; y < onCount && inside == false; ++y )
					{
						for ( int z = y + 1; z < onCount && inside == false && y != x; ++z )
						{
							if ( z == x )
							{
								continue;
							}
							inside = OnSegment( q, br->points[on[y]], br->points[on[z]] );
							for ( int w = z + 1; w < onCount && inside == false; ++w )
							{
								inside = w != x && InTriangle( prim, q, br->points[on[y]], br->points[on[z]], br->points[on[w]] );
							}
						}
					}
					if ( inside == false )
					{
						face->corners[face->cornerCount++] = on[x];
						br->vertex[on[x]] = true;
					}
				}
			}
		}
	}
	if ( br->faceCount > 0 )
	{
		br->kind = lp_hullSolid;
	}
	else
	{
		br->kind = m == 1 ? lp_hullPoint : ( anyTriangle ? lp_hullFlat : lp_hullLine );
	}
	for ( int i = 0; i < m; ++i )
	{
		br->vertexCount += br->vertex[i] ? 1 : 0;
	}
}

// The hull against brute force, and its own invariants; 0 when they hold
static int CheckHull( const int32_t ( *in )[3], int count, const lpGeomHull* hull, const Brute* br )
{
	ENSURE( hull->kind == br->kind );
	if ( hull->kind != lp_hullSolid )
	{
		return 0;
	}
	// Vertices: the brute-force corners, in sorted order, each from the lowest input index holding it
	ENSURE( hull->vertexCount == br->vertexCount );
	int v = 0;
	for ( int i = 0; i < br->count; ++i )
	{
		if ( br->vertex[i] )
		{
			ENSURE( ComparePoints( hull->points[v], br->points[i] ) == 0 );
			int lowest = -1;
			for ( int k = 0; k < count && lowest < 0; ++k )
			{
				lowest = ComparePoints( in[k], br->points[i] ) == 0 ? k : -1;
			}
			ENSURE( hull->source[v] == lowest );
			v += 1;
		}
	}
	// Faces: the brute-force faces by normal, sorted, each loop its corners counter clockwise from its lowest vertex
	ENSURE( hull->faceCount == br->faceCount );
	int edges = 0;
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		const uint8_t* loop = hull->indices + face->first;
		if ( f > 0 )
		{
			const uint8_t* prev = hull->indices + hull->faces[f - 1].first;
			ENSURE( prev[0] < loop[0] || ( prev[0] == loop[0] && prev[1] < loop[1] ) );
		}
		// The normal: a positive multiple of the brute-force face's, from the loop's first three corners
		uint64_t g = Gcd64( Gcd64( Abs64( face->n[0] ), Abs64( face->n[1] ) ), Abs64( face->n[2] ) );
		int64_t prim[3] = { face->n[0] / (int64_t)g, face->n[1] / (int64_t)g, face->n[2] / (int64_t)g };
		const BruteFace* bf = NULL;
		for ( int k = 0; k < br->faceCount && bf == NULL; ++k )
		{
			bf = CompareNormals( br->faces[k].n, prim ) == 0 ? br->faces + k : NULL;
		}
		ENSURE( bf != NULL );
		ENSURE( face->count == bf->cornerCount );
		int64_t e1[3], e2[3], n[3];
		Sub3( hull->points[loop[1]], hull->points[loop[0]], e1 );
		Sub3( hull->points[loop[2]], hull->points[loop[0]], e2 );
		Cross64( e1, e2, n );
		ENSURE( CompareNormals( n, face->n ) == 0 );
		for ( int k = 0; k < face->count; ++k )
		{
			int64_t q[3] = { hull->points[loop[k]][0], hull->points[loop[k]][1], hull->points[loop[k]][2] };
			ENSURE( lpI128_Equal( Dot128( face->n, q ), face->d ) );
		}
		for ( int k = 0; k < face->count; ++k )
		{
			ENSURE( loop[k] < hull->vertexCount );
			ENSURE( k == 0 || loop[k] > loop[0] );
			bool found = false;
			for ( int j = 0; j < bf->cornerCount && found == false; ++j )
			{
				found = ComparePoints( br->points[bf->corners[j]], hull->points[loop[k]] ) == 0;
			}
			ENSURE( found );
			const int32_t* a = hull->points[loop[k]];
			const int32_t* b = hull->points[loop[k + 1 < face->count ? k + 1 : 0]];
			for ( int j = 0; j < face->count; ++j )
			{
				if ( j != k && j != ( k + 1 ) % face->count )
				{
					ENSURE( Turn( face->n, a, b, hull->points[loop[j]] ) > 0 );
				}
			}
		}
		edges += face->count;
	}
	// A closed surface: each directed edge once and its reverse once; V - E + F = 2
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		for ( int k = 0; k < face->count; ++k )
		{
			int a = hull->indices[face->first + k], b = hull->indices[face->first + ( k + 1 ) % face->count];
			int forward = 0, reverse = 0;
			for ( int g = 0; g < hull->faceCount; ++g )
			{
				const lpHullFace* other = hull->faces + g;
				for ( int j = 0; j < other->count; ++j )
				{
					int c = hull->indices[other->first + j], d = hull->indices[other->first + ( j + 1 ) % other->count];
					forward += c == a && d == b ? 1 : 0;
					reverse += c == b && d == a ? 1 : 0;
				}
			}
			ENSURE( forward == 1 && reverse == 1 );
		}
	}
	ENSURE( hull->vertexCount - edges / 2 + hull->faceCount == 2 );
	ENSURE( lpI128_Sign( lpGeomHull_Volume6( hull ) ) > 0 );
	return 0;
}

static int32_t RandomIn( lpRandom* rng, int32_t m )
{
	if ( m <= 0 )
	{
		return 0;
	}
	uint64_t high = lpRandom_Next( rng ); // one draw per statement (determinism rule 13)
	uint64_t r = high << 32 | lpRandom_Next( rng );
	return (int32_t)( r % (uint64_t)( 2 * (int64_t)m + 1 ) ) - m;
}

static int32_t Clamp( int64_t x )
{
	return (int32_t)( x > LP_GRID_RANGE ? LP_GRID_RANGE : ( x < -LP_GRID_RANGE ? -LP_GRID_RANGE : x ) );
}

// A fuzz point set; its kind of degeneracy in *kind (0 random, 1 lattice, 2 coplanar, 3 collinear, 4 repeats, 5 on the
// faces and edges of a coarse polytope, 6 the grid's whole range)
static int FuzzSet( lpRandom* rng, int32_t ( *out )[3], int* kind )
{
	int k = (int)( lpRandom_Next( rng ) % 7u );
	*kind = k;
	int32_t reach = (int32_t)1 << ( 1 + (int)( lpRandom_Next( rng ) % 23u ) ); // 2 u to 2^23 u
	int32_t centre[3];
	for ( int i = 0; i < 3; ++i )
	{
		centre[i] = RandomIn( rng, LP_GRID_RANGE - reach );
	}
	int count = 4 + (int)( lpRandom_Next( rng ) % 20u );
	if ( lpRandom_Next( rng ) % 50u == 0 )
	{
		count = 40 + (int)( lpRandom_Next( rng ) % 25u );
	}
	switch ( k )
	{
		case 1: // a lattice's points: many on one face, on one edge
		{
			int32_t step = 1 + reach / 4;
			for ( int n = 0; n < count; ++n )
			{
				for ( int i = 0; i < 3; ++i )
				{
					out[n][i] = Clamp( (int64_t)centre[i] + (int64_t)step * ( (int)( lpRandom_Next( rng ) % 4u ) - 2 ) );
				}
			}
			break;
		}
		case 2: // one plane
		case 3: // one line
		{
			int32_t e[2][3];
			for ( int j = 0; j < 2; ++j )
			{
				for ( int i = 0; i < 3; ++i )
				{
					e[j][i] = RandomIn( rng, 3 );
				}
			}
			int32_t scale = 1 + reach / 8;
			for ( int n = 0; n < count; ++n )
			{
				int32_t s = RandomIn( rng, 4 ) * scale;
				int32_t t = k == 2 ? RandomIn( rng, 4 ) * scale : 0;
				for ( int i = 0; i < 3; ++i )
				{
					out[n][i] = Clamp( (int64_t)centre[i] + (int64_t)s * e[0][i] + (int64_t)t * e[1][i] );
				}
			}
			break;
		}
		case 4: // repeats of a few points
		{
			int pool = 1 + (int)( lpRandom_Next( rng ) % 6u );
			for ( int n = 0; n < count; ++n )
			{
				if ( n < pool )
				{
					for ( int i = 0; i < 3; ++i )
					{
						out[n][i] = Clamp( (int64_t)centre[i] + RandomIn( rng, reach ) );
					}
				}
				else
				{
					memcpy( out[n], out[lpRandom_Next( rng ) % (uint32_t)pool], sizeof( out[n] ) );
				}
			}
			break;
		}
		case 5: // a coarse polytope's corners (multiples of 8 steps), then points on its faces and edges
		{
			int corners = 4 + (int)( lpRandom_Next( rng ) % 5u );
			int32_t step = 1 + reach / 16;
			for ( int n = 0; n < corners; ++n )
			{
				for ( int i = 0; i < 3; ++i )
				{
					out[n][i] = Clamp( (int64_t)centre[i] + (int64_t)8 * step * RandomIn( rng, 2 ) );
				}
			}
			for ( int n = corners; n < count; ++n )
			{
				const int32_t* a = out[lpRandom_Next( rng ) % (uint32_t)corners];
				const int32_t* b = out[lpRandom_Next( rng ) % (uint32_t)corners];
				const int32_t* c = out[lpRandom_Next( rng ) % (uint32_t)corners];
				int i8 = (int)( lpRandom_Next( rng ) % 9u );
				int j8 = (int)( lpRandom_Next( rng ) % (uint32_t)( 9 - i8 ) );
				for ( int i = 0; i < 3; ++i )
				{
					// a + ((b - a) i + (c - a) j) / 8: on the triangle (an edge when j = 0), and on the grid
					int64_t v = (int64_t)a[i] * 8 + ( (int64_t)b[i] - a[i] ) * i8 + ( (int64_t)c[i] - a[i] ) * j8;
					out[n][i] = Clamp( v / 8 );
				}
			}
			break;
		}
		case 6: // the grid's whole range: the int128 path
		{
			for ( int n = 0; n < count; ++n )
			{
				for ( int i = 0; i < 3; ++i )
				{
					out[n][i] = RandomIn( rng, LP_GRID_RANGE );
				}
			}
			break;
		}
		default:
		{
			for ( int n = 0; n < count; ++n )
			{
				for ( int i = 0; i < 3; ++i )
				{
					out[n][i] = Clamp( (int64_t)centre[i] + RandomIn( rng, reach ) );
				}
			}
			break;
		}
	}
	return count;
}

// A grid point strictly inside a solid hull by its faces (n.p < d), as C3's merge tested its keep-out points
static bool FacesHoldStrictly( const lpGeomHull* hull, const int32_t p[3] )
{
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		lpI128 s = lpI128_Add( lpI128_Add( lpI128_Mul64( face->n[0], p[0] ), lpI128_Mul64( face->n[1], p[1] ) ),
							   lpI128_Mul64( face->n[2], p[2] ) );
		if ( lpI128_Compare( s, face->d ) >= 0 )
		{
			return false;
		}
	}
	return true;
}

// C2b: the triangulation decides as the faces do, on probes made without a draw (the fuzz's sets stay C3's): each
// point, the points a unit off it on each axis, the midpoints of consecutive points, and the mean
static int CheckTriangulation( const int32_t ( *points )[3], int count, const lpGeomHull* hull, lpHullTriangulation* tri,
							   int* probes, int* inside )
{
	ENSURE( lpGeom_HullTriangulate( points, count, tri ) == hull->kind );
	if ( hull->kind != lp_hullSolid )
	{
		return 0;
	}
	ENSURE( lpI128_Equal( lpHullTriangulation_Volume6( tri ), lpGeomHull_Volume6( hull ) ) );
	int64_t sum[3] = { 0, 0, 0 };
	for ( int i = 0; i < count; ++i )
	{
		for ( int probe = 0; probe < 8; ++probe )
		{
			int32_t q[3] = { points[i][0], points[i][1], points[i][2] };
			if ( probe >= 1 && probe <= 6 )
			{
				int axis = ( probe - 1 ) / 2;
				int step = ( probe & 1 ) != 0 ? 1 : -1;
				q[axis] = q[axis] + step >= -LP_GRID_RANGE && q[axis] + step <= LP_GRID_RANGE ? q[axis] + step : q[axis];
			}
			else if ( probe == 7 )
			{
				const int32_t* o = points[i + 1 < count ? i + 1 : 0];
				for ( int k = 0; k < 3; ++k )
				{
					q[k] = (int32_t)( ( (int64_t)q[k] + o[k] ) / 2 );
				}
			}
			bool held = FacesHoldStrictly( hull, q );
			ENSURE( lpHullTriangulation_HoldsStrictly( tri, q ) == held );
			*probes += 1;
			*inside += held ? 1 : 0;
		}
		for ( int k = 0; k < 3; ++k )
		{
			sum[k] += points[i][k];
		}
	}
	int32_t mean[3] = { (int32_t)( sum[0] / count ), (int32_t)( sum[1] / count ), (int32_t)( sum[2] / count ) };
	ENSURE( lpHullTriangulation_HoldsStrictly( tri, mean ) == FacesHoldStrictly( hull, mean ) );
	return 0;
}

static int TestHullFuzz( void )
{
	enum
	{
		lp_sets = 10000
	};
	lpRandom rng;
	lpRandom_Seed( &rng, 0xC3A11ull, 1 );
	lpGeomHull* hull = malloc( sizeof( lpGeomHull ) );
	lpGeomHull* again = malloc( sizeof( lpGeomHull ) );
	lpHullTriangulation* tri = malloc( sizeof( lpHullTriangulation ) );
	int probes = 0, held = 0;
	Brute* br = malloc( sizeof( Brute ) );
	int32_t points[LP_HULL_MAX_POINTS][3], shuffled[LP_HULL_MAX_POINTS][3];
	int kinds[8] = { 0 };
	for ( int set = 0; set < lp_sets; ++set )
	{
		int kind;
		int count = FuzzSet( &rng, points, &kind );
		lpHullKind got = lpGeom_Hull( (const int32_t( * )[3])points, count, hull );
		BruteHull( (const int32_t( * )[3])points, count, br );
		ENSURE( CheckHull( (const int32_t( * )[3])points, count, hull, br ) == 0 );
		kinds[got] += 1;

		// The same set in another order: the same hull (one draw per statement)
		for ( int i = 0; i < count; ++i )
		{
			memcpy( shuffled[i], points[i], sizeof( shuffled[i] ) );
		}
		for ( int i = count - 1; i > 0; --i )
		{
			int j = (int)( lpRandom_Next( &rng ) % (uint32_t)( i + 1 ) );
			int32_t t[3];
			memcpy( t, shuffled[i], sizeof( t ) );
			memcpy( shuffled[i], shuffled[j], sizeof( t ) );
			memcpy( shuffled[j], t, sizeof( t ) );
		}
		ENSURE( lpGeom_Hull( (const int32_t( * )[3])shuffled, count, again ) == got );
		ENSURE( again->vertexCount == hull->vertexCount && again->faceCount == hull->faceCount &&
				again->indexCount == hull->indexCount );
		ENSURE( memcmp( again->points, hull->points, sizeof( hull->points[0] ) * (size_t)hull->vertexCount ) == 0 );
		ENSURE( memcmp( again->indices, hull->indices, (size_t)hull->indexCount ) == 0 );
		for ( int f = 0; f < hull->faceCount; ++f )
		{
			ENSURE( CompareNormals( again->faces[f].n, hull->faces[f].n ) == 0 && again->faces[f].first == hull->faces[f].first &&
					again->faces[f].count == hull->faces[f].count );
		}
		ENSURE( CheckTriangulation( (const int32_t( * )[3])points, count, hull, tri, &probes, &held ) == 0 );
	}
	ENSURE( kinds[lp_hullFailed] == 0 && kinds[lp_hullSolid] > 0 && kinds[lp_hullFlat] > 0 && kinds[lp_hullLine] > 0 &&
			kinds[lp_hullPoint] > 0 );
	ENSURE( held > 0 && held < probes );

	// Limits: empty, too many, off the grid
	ENSURE( lpGeom_Hull( (const int32_t( * )[3])points, 0, hull ) == lp_hullEmpty );
	ENSURE( lpGeom_Hull( (const int32_t( * )[3])points, LP_HULL_MAX_POINTS + 1, hull ) == lp_hullTooMany );
	points[0][0] = LP_GRID_RANGE + 1;
	ENSURE( lpGeom_Hull( (const int32_t( * )[3])points, 4, hull ) == lp_hullOffGrid );
	free( br );
	free( tri );
	free( again );
	free( hull );
	return 0;
}

// The int64 orientation at its bound (xhull.h's budget): equal to the int128 one where 2 S^3 is reached
static int TestHullBudget( void )
{
	const int32_t S = LP_HULL_SPAN64;
	lpI128 top = lpI128_Mul64( 2 * (int64_t)S * S, S ); // 2 S^3 < 2^63 <= 2 (S + 1)^3
	lpI128 past = lpI128_Mul64( 2 * (int64_t)( S + 1 ) * ( S + 1 ), S + 1 );
	ENSURE( top.hi == 0 && ( top.lo >> 63 ) == 0 && ( past.hi != 0 || ( past.lo >> 63 ) != 0 ) );
	lpRandom rng;
	lpRandom_Seed( &rng, 0xB0D6E7ull, 2 );
	int atBound = 0;
	for ( int round = 0; round < 200000; ++round )
	{
		int32_t base[3], p[4][3];
		for ( int i = 0; i < 3; ++i )
		{
			base[i] = RandomIn( &rng, LP_GRID_RANGE - S );
		}
		bool corners = round % 2 == 0;
		for ( int k = 0; k < 4; ++k )
		{
			for ( int i = 0; i < 3; ++i )
			{
				int32_t o = corners ? (int32_t)( lpRandom_Next( &rng ) % 2u ) * S : (int32_t)( lpRandom_Next( &rng ) % (uint32_t)( S + 1 ) );
				p[k][i] = base[i] + o;
			}
		}
		if ( round == 0 )
		{
			// The bound itself: a = 0, b = (S, S, 0), c = (0, S, S), d = (S, 0, S) gives 2 S^3
			int32_t pattern[4][3] = { { 0, 0, 0 }, { S, S, 0 }, { 0, S, S }, { S, 0, S } };
			for ( int k = 0; k < 4; ++k )
			{
				for ( int i = 0; i < 3; ++i )
				{
					p[k][i] = base[i] + pattern[k][i];
				}
			}
		}
		int narrow = lpGeom_Orient( p[0], p[1], p[2], p[3], false );
		int wide = lpGeom_Orient( p[0], p[1], p[2], p[3], true );
		ENSURE( narrow == wide );
		int64_t e[3][3];
		for ( int k = 0; k < 3; ++k )
		{
			Sub3( p[k + 1], p[0], e[k] );
		}
		int64_t n[3];
		Cross64( e[0], e[1], n );
		lpI128 det = Dot128( n, e[2] );
		lpI128 bound = lpI128_Mul64( 2 * (int64_t)S * S, S );
		atBound += lpI128_Equal( det, bound ) || lpI128_Equal( lpI128_Neg( det ), bound ) ? 1 : 0;
	}
	ENSURE( atBound > 0 );
	return 0;
}

// ---- authored parts ----

// lpTryBond's (world.c) weld margin, 3 cm, in grid units rounded up
#define WELD_GRID 1967

// An authored part made exact: valid, its faces the exact hull's of its points on the grid or fewer (near-coplanar
// faces merge), its volume within 1e-4 of that hull's (a box's own) or within what moving every point up to 0.87 u
// can do (a thin box's face snaps through a grid point)
static int CheckPart( const lpPartDef* part, lpXPoly* x, lpXWork* work, lpGeomHull* hull )
{
	ENSURE( lpXPoly_FromPart( part, x, work ) == lp_xBuilt && lpXPoly_Validate( x ) == NULL );
	double volume, centroid[3], reference;
	lpXPoly_ComputeMassPrecise( x, &volume, centroid );
	if ( part->pointCount == 0 )
	{
		lpVec3 h = part->halfExtents;
		reference = 8.0 * (double)h.x * (double)h.y * (double)h.z;
		ENSURE( x->faceCount == 6 );
	}
	else
	{
		int32_t grid[LP_HULL_MAX_POINTS][3];
		for ( int i = 0; i < part->pointCount; ++i )
		{
			lpVec3 p = part->points[i];
			ENSURE( lpGeom_GridPoint( (double)p.x, (double)p.y, (double)p.z, grid[i] ) );
		}
		ENSURE( lpGeom_Hull( (const int32_t( * )[3])grid, part->pointCount, hull ) == lp_hullSolid );
		ENSURE( x->faceCount <= hull->faceCount );
		reference = lpI128_ToDouble( lpGeomHull_Volume6( hull ) ) / ( 6.0 * 281474976710656.0 ); // u^3 = 2^-48 m^3
	}
	lpShape* shape = lpShape_CreateExact( x );
	ENSURE( shape != NULL );
	double area = 0.0;
	for ( int f = 0; f < shape->faceCount; ++f )
	{
		lpVec3 c;
		area += (double)lpShape_FaceArea( shape, f, &c );
	}
	lpShape_Destroy( shape );
	double floor = 0.5 * sqrt( 3.0 ) / 65536.0 * area;
	ENSURE( fabs( volume - reference ) <= 1e-4 * reference || fabs( volume - reference ) <= floor );
	return 0;
}

// Every piece of every scene carries its exact form: a valid exact polyhedron that the shape gives back value for value
// (the same digest again), a physics hull from its own faces. The tools' throwables are made exact as authored
// (CheckPart). Each scene's own welds, by their true distance (the weld census, check/wcensus.h): every pair within the
// margin is welded, and none beyond it.
static int TestExactShapes( void )
{
	lpXPoly* x = malloc( sizeof( lpXPoly ) );
	lpXWork* work = malloc( sizeof( lpXWork ) );
	lpGeomHull* hull = malloc( sizeof( lpGeomHull ) );
	int pieces = 0;
	for ( int scene = 0; scene < lp_sceneCount; ++scene )
	{
		lpWorldDef def = lpDefaultWorldDef();
		lpWorld* world = lpCreateWorld( &def );
		lpWeldCensus* census = lpWeldCensus_Create( world );
		lpBuildScene( world, scene );
		ENSURE( world->reducedHulls == 0 );
		for ( int i = 0; i < world->pieces.count; ++i )
		{
			const lpPiece* piece = world->pieces.data + i;
			const lpShape* shape = piece->shape;
			if ( piece->body < 0 || shape == NULL )
			{
				continue;
			}
			pieces += 1;
			ENSURE( shape->planes != NULL && piece->hull != NULL );
			ENSURE( lpShape_ToXPoly( shape, x ) && lpXPoly_Validate( x ) == NULL );
			lpShape* again = lpShape_CreateExact( x );
			ENSURE( again != NULL && again->digest == shape->digest );
			lpShape_Destroy( again );
		}
		const lpWeldTally* made = census->at;
		ENSURE( made->missed == 0 && made->disagreed == 0 );
		ENSURE( made->bins[0] + made->bins[1] + made->bins[2] + made->bins[3] == made->welds ); // bin 3: to 3 cm
		ENSURE( world->templates.count > 1 );
		for ( int k = 0; k < world->templates.count && scene == 0; ++k )
		{
			const lpObjectDef* td = &world->templates.data[k].def;
			for ( int p = 0; p < td->partCount; ++p )
			{
				ENSURE( CheckPart( td->parts + p, x, work, hull ) == 0 );
			}
		}
		ENSURE( lpWorld_Validate( world ) );
		lpWorld_SetBondHook( world, NULL, NULL );
		lpWorld_SetFractureHook( world, NULL, NULL );
		lpWeldCensus_Destroy( census );
		lpDestroyWorld( world );
	}
	free( hull );
	free( work );
	free( x );
	ENSURE( pieces > 4000 );
	return 0;
}

// ---- the grown-plane test against known distances ----

// An axis-aligned box of integer bounds
static bool IntBox( const int64_t lo[3], const int64_t hi[3], lpXPoly* out, lpXWork* scratch )
{
	lpIPlane planes[6];
	for ( int i = 0; i < 3; ++i )
	{
		lpIPlane up = { { 0, 0, 0 }, hi[i] };
		lpIPlane down = { { 0, 0, 0 }, -lo[i] };
		up.n[i] = 1;
		down.n[i] = -1;
		planes[2 * i] = up;
		planes[2 * i + 1] = down;
	}
	return lpXPoly_FromPlanes( planes, NULL, NULL, 6, out, scratch ) == lp_xBuilt;
}

static int TestGrownFuzz( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 0x6E0E5ull, 3 );
	lpXPoly* x = malloc( 4 * sizeof( lpXPoly ) );
	lpXWork* work = malloc( sizeof( lpXWork ) );
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	lpGeomHull* hull = malloc( sizeof( lpGeomHull ) );
	lpWeldWork* weld = malloc( sizeof( lpWeldWork ) );

	// Boxes: grown planes take a pair exactly when it is within the margin on every axis (gaps are integers)
	int boxes = 0, boxAccepted = 0;
	for ( int round = 0; round < 4000; ++round )
	{
		int64_t margin = 1 + (int64_t)( lpRandom_Next( &rng ) % 2000u );
		int64_t lo[2][3], hi[2][3], gap = INT64_MIN;
		for ( int i = 0; i < 3; ++i )
		{
			int64_t c = RandomIn( &rng, LP_GRID_RANGE / 2 );
			int64_t ha = 1 + (int64_t)( lpRandom_Next( &rng ) % 3000u );
			int64_t hb = 1 + (int64_t)( lpRandom_Next( &rng ) % 3000u );
			int64_t g = RandomIn( &rng, (int32_t)( 2 * margin ) );
			g -= lpRandom_Next( &rng ) % 4u == 0 ? 3000 : 0; // some overlap on this axis
			lo[0][i] = c - ha;
			hi[0][i] = c + ha;
			bool after = lpRandom_Next( &rng ) % 2u == 0;
			lo[1][i] = after ? hi[0][i] + g : lo[0][i] - g - 2 * hb;
			hi[1][i] = lo[1][i] + 2 * hb;
			int64_t above = lo[1][i] - hi[0][i], below = lo[0][i] - hi[1][i]; // an overlap may pass to the other side
			int64_t axisGap = above > below ? above : below;
			gap = axisGap > gap ? axisGap : gap;
		}
		ENSURE( IntBox( lo[0], hi[0], x, scratch ) && IntBox( lo[1], hi[1], x + 1, scratch ) );
		bool grown = lpXPoly_NearlyOverlap( x, x + 1, margin, work );
		ENSURE( grown == ( gap <= margin ) );
		lpShape* sa = lpShape_CreateExact( x );
		lpShape* sb = lpShape_CreateExact( x + 1 );
		ENSURE( sa != NULL && sb != NULL );
		ENSURE( lpShape_NearlyOverlapExact( sa, sb, margin, weld, NULL, NULL ) == grown ); // the engine's form of it
		ENSURE( lpShape_NearlyOverlapExact( sb, sa, margin, weld, NULL, NULL ) == grown );
		lpShape_Destroy( sa );
		lpShape_Destroy( sb );
		boxes += 1;
		boxAccepted += grown ? 1 : 0;
	}

	// Random shapes whose distance is known: A in u.x <= 0 holding the origin, B in u.x >= t u.u holding t u, so the
	// slab between them is t |u| wide and the origin and t u are that far apart. Grown planes (both ways) must take
	// every pair within the margin.
	int within = 0, beyondTaken = 0, beyond = 0;
	for ( int round = 0; round < 6000; ++round )
	{
		int64_t margin = round % 3 == 0 ? WELD_GRID : 50 + (int64_t)( lpRandom_Next( &rng ) % 400u );
		int32_t reach = 64 + (int32_t)( lpRandom_Next( &rng ) % 900u ); // spans below 2000 u: every facet fits a plane
		int32_t u[3];
		do
		{
			for ( int i = 0; i < 3; ++i )
			{
				u[i] = RandomIn( &rng, 3 );
			}
		}
		while ( u[0] == 0 && u[1] == 0 && u[2] == 0 );
		int64_t uu = (int64_t)u[0] * u[0] + (int64_t)u[1] * u[1] + (int64_t)u[2] * u[2];
		double length = sqrt( (double)uu );
		int64_t steps = (int64_t)( 3.0 * (double)margin / length ) + 1;
		int64_t t = (int64_t)( lpRandom_Next( &rng ) % (uint32_t)( steps + 1 ) ) - ( round % 7 == 0 ? 3 : 0 );
		int32_t shift[3];
		for ( int i = 0; i < 3; ++i )
		{
			shift[i] = RandomIn( &rng, 1 << 22 );
		}
		bool built = true;
		for ( int side = 0; side < 2 && built; ++side )
		{
			int32_t pts[24][3];
			int count = 8 + (int)( lpRandom_Next( &rng ) % 16u );
			for ( int i = 0; i < 3; ++i )
			{
				pts[0][i] = shift[i] + ( side == 0 ? 0 : (int32_t)( t * u[i] ) );
			}
			for ( int n = 1; n < count; ++n )
			{
				for ( int tries = 0; tries < 64; ++tries )
				{
					int32_t q[3];
					int64_t along = 0;
					for ( int i = 0; i < 3; ++i )
					{
						q[i] = RandomIn( &rng, reach );
						along += (int64_t)q[i] * u[i];
					}
					if ( ( side == 0 && along < 0 ) || ( side == 1 && along > 0 ) )
					{
						for ( int i = 0; i < 3; ++i )
						{
							pts[n][i] = pts[0][i] + q[i];
						}
						break;
					}
					memcpy( pts[n], pts[0], sizeof( pts[n] ) );
				}
			}
			built = lpGeom_Hull( (const int32_t( * )[3])pts, count, hull ) == lp_hullSolid &&
					lpXPoly_FromHull( hull, x + side, scratch ) == lp_xBuilt;
		}
		if ( built == false )
		{
			continue;
		}
		bool grown = lpXPoly_NearlyOverlap( x, x + 1, margin, work );
		if ( t <= 0 || t * t * uu <= margin * margin )
		{
			within += 1;
			ENSURE( grown );
		}
		else
		{
			beyond += 1;
			beyondTaken += grown ? 1 : 0;
		}
		lpShape* ea = lpShape_CreateExact( x );
		lpShape* eb = lpShape_CreateExact( x + 1 );
		ENSURE( ea != NULL && eb != NULL );
		ENSURE( lpShape_NearlyOverlapExact( ea, eb, margin, weld, NULL, NULL ) == grown );
		lpShape_Destroy( ea );
		lpShape_Destroy( eb );
	}
	ENSURE( boxAccepted > 0 && boxAccepted < boxes && within > 0 && beyond > beyondTaken );
	free( weld );
	free( hull );
	free( scratch );
	free( work );
	free( x );
	return 0;
}

// ---- the weld test's check on vertices against its clip (milestone 11a, C7) ----

typedef struct WeldFuzz
{
	lpXWork* work;
	lpWeldWork* weld;
	lpWeldStats stats;
	int64_t pairs, taken, directions, checked, disagree;
} WeldFuzz;

// One pair, both ways round: the shapes' test (its check, then its clip) against the definition (the clips alone)
static void WeldPair( WeldFuzz* z, const lpXPoly* xa, const lpXPoly* xb, const lpShape* sa, const lpShape* sb, int64_t margin )
{
	bool reaches[2] = { lpXPoly_GrownInside( xa, xb, margin, z->work ),
						lpXPoly_GrownInside( xb, xa, margin, z->work ) };
	bool both = reaches[0] && reaches[1];
	for ( int turn = 0; turn < 2; ++turn )
	{
		lpWeldHow how[2];
		bool taken = turn == 0 ? lpShape_NearlyOverlapExact( sa, sb, margin, z->weld, &z->stats, how )
							   : lpShape_NearlyOverlapExact( sb, sa, margin, z->weld, &z->stats, how );
		z->disagree += taken != both ? 1 : 0;
		for ( int d = 0; d < 2; ++d )
		{
			if ( how[d] == lp_weldNotAsked )
			{
				continue;
			}
			bool said = how[d] == lp_weldCheckedYes || how[d] == lp_weldClippedYes;
			z->directions += 1;
			z->checked += how[d] == lp_weldCheckedYes || how[d] == lp_weldCheckedNo ? 1 : 0;
			z->disagree += said != reaches[turn == 0 ? d : 1 - d] ? 1 : 0;
		}
	}
	z->pairs += 1;
	z->taken += both ? 1 : 0;
}

// A convex hull of random grid points about a centre, or (one in four) a box; false when it is not a solid
static bool RandomSolid( lpRandom* rng, const int32_t centre[3], int32_t reach, lpXPoly* out, lpXWork* scratch, lpGeomHull* hull )
{
	if ( lpRandom_Next( rng ) % 4u == 0 )
	{
		int64_t lo[3], hi[3];
		for ( int i = 0; i < 3; ++i )
		{
			int32_t half = 1 + (int32_t)( lpRandom_Next( rng ) % (uint32_t)reach );
			lo[i] = centre[i] - half;
			hi[i] = centre[i] + half;
		}
		return IntBox( lo, hi, out, scratch );
	}
	int32_t pts[24][3];
	int count = 6 + (int)( lpRandom_Next( rng ) % 18u );
	for ( int n = 0; n < count; ++n )
	{
		for ( int i = 0; i < 3; ++i )
		{
			pts[n][i] = centre[i] + RandomIn( rng, reach );
		}
	}
	return lpGeom_Hull( (const int32_t( * )[3])pts, count, hull ) == lp_hullSolid &&
		   lpXPoly_FromHull( hull, out, scratch ) == lp_xBuilt;
}

// The check on a shape's exact vertices never disagrees with the clip it stands in for, direction by direction, over
// solids scattered about the margin and over the cells of blocks cut by planes (as a fracture's cells meet: sharing
// planes, touching, and apart by the width of a sliver between them). lpf_test --fuzz n runs n pairs or more.
static int TestWeldCheck( void )
{
	enum
	{
		lp_maxCells = 48
	};
	lpRandom rng;
	lpRandom_Seed( &rng, 0xC7A11ull, 5 );
	int64_t wanted = lp_testFuzz > 0 ? lp_testFuzz : 250000;
	lpXPoly* cells = malloc( ( lp_maxCells + 2 ) * sizeof( lpXPoly ) );
	lpShape** shapes = malloc( lp_maxCells * sizeof( lpShape* ) );
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	lpGeomHull* hull = malloc( sizeof( lpGeomHull ) );
	WeldFuzz z = { 0 };
	z.work = malloc( sizeof( lpXWork ) );
	z.weld = malloc( sizeof( lpWeldWork ) );
	int64_t scattered = 0, tiled = 0;
	int rounds = 0;
	while ( z.pairs < wanted )
	{
		int64_t margin = rounds % 3 == 0 ? WELD_GRID : 50 + (int64_t)( lpRandom_Next( &rng ) % 2400u );
		int count = 0;
		bool tiling = rounds % 2 == 1;
		int32_t origin[3];
		for ( int i = 0; i < 3; ++i )
		{
			origin[i] = RandomIn( &rng, 1 << 22 );
		}
		if ( tiling == false )
		{
			// Solids scattered so that neighbours stand about a margin apart
			int32_t reach = 64 + (int32_t)( lpRandom_Next( &rng ) % 2000u );
			int32_t spread = 2 * reach + (int32_t)( 2 * margin );
			int target = 8 + (int)( lpRandom_Next( &rng ) % 17u );
			for ( int n = 0; n < target; ++n )
			{
				int32_t centre[3];
				for ( int i = 0; i < 3; ++i )
				{
					centre[i] = origin[i] + RandomIn( &rng, spread );
				}
				count += RandomSolid( &rng, centre, reach, cells + count, scratch, hull ) ? 1 : 0;
			}
		}
		else
		{
			// A block cut by planes, each cell in two: some planes in parallel pairs about a margin apart
			int64_t lo[3], hi[3];
			int32_t half = 2000 + (int32_t)( lpRandom_Next( &rng ) % 40000u );
			for ( int i = 0; i < 3; ++i )
			{
				lo[i] = origin[i] - half;
				hi[i] = origin[i] + half;
			}
			ENSURE( IntBox( lo, hi, cells, scratch ) );
			count = 1;
			int cuts = 3 + (int)( lpRandom_Next( &rng ) % 6u );
			lpVec3 normal = { 1.0f, 0.0f, 0.0f };
			int32_t through[3] = { origin[0], origin[1], origin[2] };
			for ( int c = 0; c < cuts; ++c )
			{
				bool parallel = c > 0 && lpRandom_Next( &rng ) % 3u == 0;
				if ( parallel )
				{
					float step = (float)margin * lpRandom_Range( &rng, 0.3f, 2.5f );
					through[0] += (int32_t)( step * normal.x );
					through[1] += (int32_t)( step * normal.y );
					through[2] += (int32_t)( step * normal.z );
				}
				else
				{
					float nx = lpRandom_Range( &rng, -1.0f, 1.0f );
					float ny = lpRandom_Range( &rng, -1.0f, 1.0f );
					float nz = lpRandom_Range( &rng, -1.0f, 1.0f );
					bool axis = lpRandom_Next( &rng ) % 4u == 0;
					normal = axis ? (lpVec3){ 0.0f, 1.0f, 0.0f } : (lpVec3){ nx, ny, nz };
					if ( lpLengthSquared( normal ) < 0.01f )
					{
						continue;
					}
					normal = lpNormalize( normal );
					for ( int i = 0; i < 3; ++i )
					{
						through[i] = origin[i] + RandomIn( &rng, half );
					}
				}
				lpIPlane plane;
				int k = 2 + (int)( lpRandom_Next( &rng ) % 15u );
				if ( lpIPlane_MakeSnapped( normal, k, through, &plane, NULL ) == false )
				{
					continue;
				}
				lpIPlane opposite = lpIPlane_Negate( plane );
				int before = count;
				for ( int n = 0; n < before && count < lp_maxCells; ++n )
				{
					lpXPoly* inner = cells + lp_maxCells;
					lpXPoly* outer = cells + lp_maxCells + 1;
					if ( lpXPoly_Clip( cells + n, &plane, 0, 0, inner ) == lp_clipCut &&
						 lpXPoly_Clip( cells + n, &opposite, 0, 0, outer ) == lp_clipCut )
					{
						lpXPoly_Copy( cells + n, inner );
						lpXPoly_Copy( cells + count, outer );
						count += 1;
					}
				}
			}
		}
		int made = 0;
		for ( int n = 0; n < count; ++n )
		{
			lpShape* shape = lpShape_CreateExact( cells + n );
			if ( shape != NULL )
			{
				if ( made != n )
				{
					lpXPoly_Copy( cells + made, cells + n );
				}
				shapes[made++] = shape;
			}
		}
		int64_t before = z.pairs;
		for ( int a = 0; a < made; ++a )
		{
			for ( int b = a + 1; b < made; ++b )
			{
				WeldPair( &z, cells + a, cells + b, shapes[a], shapes[b], margin );
			}
		}
		scattered += tiling ? 0 : z.pairs - before;
		tiled += tiling ? z.pairs - before : 0;
		for ( int n = 0; n < made; ++n )
		{
			lpShape_Destroy( shapes[n] );
		}
		rounds += 1;
	}
	const lpWeldStats* s = &z.stats;
	ENSURE( z.disagree == 0 && s->overflows == 0 );
	ENSURE( scattered > wanted / 8 && tiled > wanted / 8 && z.taken > z.pairs / 20 && z.taken < z.pairs );
	ENSURE( s->directions[lp_weldCheckedYes] > 0 && s->directions[lp_weldCheckedNo] > 0 && s->directions[lp_weldClippedYes] > 0 &&
			s->directions[lp_weldClippedNo] > 0 );
	free( z.weld );
	free( z.work );
	free( hull );
	free( scratch );
	free( shapes );
	free( cells );
	return 0;
}

// ---- the merge's pieces ----

// One pair merged, its points sorted there
static bool MergePair( const lpXPoly* a, const int32_t ( *gridA )[3], const lpXPoly* b, const int32_t ( *gridB )[3],
					   double allowedVolume, const int32_t ( *keepOut )[3], int keepOutCount, uint8_t interiorMaterial,
					   lpXMergeWork* work, lpXMergeStats* stats )
{
	return lpXMerge_PairSorted( a, gridA, NULL, b, gridB, NULL, allowedVolume, keepOut, keepOutCount, interiorMaterial, work,
								stats );
}

static void GridOf( const lpXPoly* cell, int32_t ( *grid )[3] )
{
	for ( int v = 0; v < cell->vertexCount; ++v )
	{
		int64_t g[3];
		lpIVertex_RoundToGrid( cell->vertices + v, g );
		for ( int i = 0; i < 3; ++i )
		{
			grid[v][i] = (int32_t)g[i];
		}
	}
}

// A polyhedron cut in two and merged again is itself (every face of it holds both halves; bridges, if any, cut
// nothing); a half with a corner cut off merged with the other half holds both exactly, valid. Keep-out points and the
// allowance refuse merges.
static int TestMergePieces( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 0x3E26Eull, 5 );
	lpXPoly* x = malloc( 6 * sizeof( lpXPoly ) );
	lpXPoly *whole = x, *a = x + 1, *b = x + 2, *cut = x + 3, *scratch = x + 4, *kept = x + 5;
	lpXMergeWork* work = malloc( sizeof( lpXMergeWork ) );
	lpXMergeStats stats;
	memset( &stats, 0, sizeof( stats ) );
	stats.measure = true;
	int32_t( *gridA )[3] = malloc( sizeof( int32_t[3] ) * LP_XPOLY_MAX_VERTICES );
	int32_t( *gridB )[3] = malloc( sizeof( int32_t[3] ) * LP_XPOLY_MAX_VERTICES );
	int rejoined = 0, joined = 0, refusedOut = 0, refusedFull = 0, bridged = 0, rounds = 0, sorted = 0;
	for ( int round = 0; round < 1500; ++round )
	{
		// A box anywhere, cut by a few planes through its inside
		int64_t lo[3], hi[3];
		int32_t centre[3];
		int32_t reach = 2000 + (int32_t)( lpRandom_Next( &rng ) % 60000u );
		for ( int i = 0; i < 3; ++i )
		{
			centre[i] = RandomIn( &rng, LP_GRID_RANGE / 2 );
			int32_t h = reach / 2 + (int32_t)( lpRandom_Next( &rng ) % (uint32_t)reach );
			lo[i] = (int64_t)centre[i] - h;
			hi[i] = (int64_t)centre[i] + h;
		}
		ENSURE( IntBox( lo, hi, whole, &work->clip ) );
		int cuts = (int)( lpRandom_Next( &rng ) % 4u );
		for ( int k = 0; k < cuts; ++k )
		{
			int32_t p[3];
			for ( int i = 0; i < 3; ++i )
			{
				p[i] = centre[i] + RandomIn( &rng, reach / 2 );
			}
			lpVec3 dir;
			dir.x = lpRandom_Range( &rng, -1.0f, 1.0f );
			dir.y = lpRandom_Range( &rng, -1.0f, 1.0f );
			dir.z = lpRandom_Range( &rng, -1.0f, 1.0f );
			int bits = 2 + (int)( lpRandom_Next( &rng ) % 22u );
			lpIPlane plane;
			if ( lpIPlane_MakeSnapped( dir, bits, p, &plane, NULL ) && lpIPlane_ClassifyPoint( &plane, centre ) < 0 &&
				 lpXPoly_Clip( whole, &plane, 0, LP_TAG_EXTERIOR, scratch ) == lp_clipCut )
			{
				lpXPoly_Copy( whole, scratch );
			}
		}

		// Two halves, by a plane through the centre (site 0 below it, site 1 above)
		lpVec3 dir;
		dir.x = lpRandom_Range( &rng, -1.0f, 1.0f );
		dir.y = lpRandom_Range( &rng, -1.0f, 1.0f );
		dir.z = lpRandom_Range( &rng, -1.0f, 1.0f );
		int bits = 1 + (int)( lpRandom_Next( &rng ) % 23u );
		lpIPlane split;
		if ( lpIPlane_MakeSnapped( dir, bits, centre, &split, NULL ) == false )
		{
			continue;
		}
		lpIPlane other = lpIPlane_Negate( split );
		if ( lpXPoly_Clip( whole, &split, 1, 1, a ) != lp_clipCut || lpXPoly_Clip( whole, &other, 1, 0, b ) != lp_clipCut )
		{
			continue;
		}
		rounds += 1;
		double volume, centroid[3], va, vb;
		lpXPoly_ComputeMassPrecise( whole, &volume, centroid );
		lpXPoly_ComputeMassPrecise( a, &va, centroid );
		lpXPoly_ComputeMassPrecise( b, &vb, centroid );
		GridOf( a, gridA );
		GridOf( b, gridB );

		// Rejoined: the whole again, face for face
		ENSURE( MergePair( a, (const int32_t( * )[3])gridA, b, (const int32_t( * )[3])gridB, 2.0 * volume, NULL, 0, 7,
						   work, &stats ) );
		{
			const lpXPoly* piece = &work->piece;
			ENSURE( lpXPoly_Validate( piece ) == NULL );
			ENSURE( lpXPoly_Contains( piece, a ) && lpXPoly_Contains( piece, b ) );
			ENSURE( piece->faceCount == whole->faceCount && piece->vertexCount == whole->vertexCount );
			for ( int f = 0; f < whole->faceCount; ++f )
			{
				int g = 0;
				while ( g < piece->faceCount && lpIPlane_Equal( &piece->faces[g].plane, &whole->faces[f].plane ) == false )
				{
					g += 1;
				}
				ENSURE( g < piece->faceCount && piece->faces[g].tag == whole->faces[f].tag );
			}
			rejoined += 1;
		}

		// A corner of a cut off, away from the split: the union is not convex, and the piece bridges the notch
		int32_t p[3];
		for ( int i = 0; i < 3; ++i )
		{
			p[i] = (int32_t)( (int64_t)a->approx[0][i] + ( (int64_t)centre[i] - (int64_t)a->approx[0][i] ) / 4 );
		}
		lpVec3 out = { (float)( a->approx[0][0] - centre[0] ), (float)( a->approx[0][1] - centre[1] ),
					   (float)( a->approx[0][2] - centre[2] ) };
		lpIPlane corner;
		if ( lpIPlane_MakeSnapped( out, 12, p, &corner, NULL ) == false || lpXPoly_Clip( a, &corner, 1, LP_TAG_CUT, cut ) != lp_clipCut )
		{
			continue;
		}
		GridOf( cut, gridA );
		int before = stats.accepted;
		int64_t bridgesBefore = stats.bridges;
		if ( MergePair( cut, (const int32_t( * )[3])gridA, b, (const int32_t( * )[3])gridB, 2.0 * volume, NULL, 0, 7, work,
							&stats ) )
		{
			const lpXPoly* piece = &work->piece;
			ENSURE( lpXPoly_Validate( piece ) == NULL );
			ENSURE( lpXPoly_Contains( piece, cut ) && lpXPoly_Contains( piece, b ) );
			double vp;
			lpXPoly_ComputeMassPrecise( piece, &vp, centroid );
			ENSURE( vp <= volume * ( 1.0 + 1e-6 ) );
			joined += 1;
			bridged += stats.bridges > bridgesBefore ? 1 : 0;

			// With each cell's points in the hull's order given (as the job gives them): the same piece, field for field
			lpXPoly_Copy( kept, piece );
			uint8_t orderA[LP_XPOLY_MAX_VERTICES], orderB[LP_XPOLY_MAX_VERTICES];
			lpGeom_SortPoints( (const int32_t( * )[3])gridA, cut->vertexCount, orderA );
			lpGeom_SortPoints( (const int32_t( * )[3])gridB, b->vertexCount, orderB );
			lpXMergeStats sortedStats;
			memset( &sortedStats, 0, sizeof( sortedStats ) );
			ENSURE( lpXMerge_PairSorted( cut, (const int32_t( * )[3])gridA, orderA, b, (const int32_t( * )[3])gridB, orderB,
										 2.0 * volume, NULL, 0, 7, work, &sortedStats ) );
			ENSURE( piece->vertexCount == kept->vertexCount && piece->faceCount == kept->faceCount &&
					piece->indexCount == kept->indexCount );
			ENSURE( memcmp( piece->vertices, kept->vertices, sizeof( lpIVertex ) * (size_t)kept->vertexCount ) == 0 );
			ENSURE( memcmp( piece->triples, kept->triples, sizeof( kept->triples[0] ) * (size_t)kept->vertexCount ) == 0 );
			ENSURE( memcmp( piece->indices, kept->indices, (size_t)kept->indexCount ) == 0 );
			for ( int f = 0; f < kept->faceCount; ++f )
			{
				const lpXFace *p = piece->faces + f, *q = kept->faces + f;
				ENSURE( lpIPlane_Equal( &p->plane, &q->plane ) && p->first == q->first && p->count == q->count &&
						p->material == q->material && p->tag == q->tag );
			}
			sorted += 1;
		}
		ENSURE( stats.accepted == before + 1 );

		// Refused: a keep-out point inside (the centre of a's grid points), or too little allowance
		int32_t inside[1][3];
		for ( int i = 0; i < 3; ++i )
		{
			inside[0][i] = centre[i];
		}
		GridOf( a, gridA );
		int keptOut = stats.keptOut;
		bool taken = MergePair( a, (const int32_t( * )[3])gridA, b, (const int32_t( * )[3])gridB, 2.0 * volume,
									(const int32_t( * )[3])inside, 1, 7, work, &stats );
		ENSURE( taken == false && stats.keptOut == keptOut + 1 );
		refusedOut += 1;
		int tooFull = stats.tooFull;
		taken = MergePair( a, (const int32_t( * )[3])gridA, b, (const int32_t( * )[3])gridB, 0.5 * volume, NULL, 0, 7, work,
							   &stats );
		ENSURE( taken == false && stats.tooFull == tooFull + 1 );
		refusedFull += 1;
	}
	ENSURE( bridged > 0 && refusedOut > 0 && refusedFull > 0 );
	ENSURE( rejoined == rounds && sorted == joined && stats.overflows == 0 && stats.unbounded == 0 );
	free( gridB );
	free( gridA );
	free( work );
	free( x );
	return 0;
}

int XHullTest( void )
{
	RUN_TEST( TestHullFuzz, MECHANISM );
	RUN_TEST( TestHullBudget, MECHANISM );
	RUN_TEST( TestExactShapes, MECHANISM );
	RUN_TEST( TestGrownFuzz, MECHANISM );
	RUN_TEST( TestWeldCheck, MECHANISM );
	RUN_TEST( TestMergePieces, MECHANISM );
	return 0;
}
