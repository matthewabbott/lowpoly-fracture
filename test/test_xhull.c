// SPDX-License-Identifier: MIT
// Exact hulls, authored parts made exact, the grown-plane overlap test and the merge's bridges (src/xhull.h, xmerge.h,
// milestone 11a's C3). Part of suite `geom`.

#include "test_macros.h"
#include "test_quick.h"
#include "test_sim.h"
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
	int kinds[8] = { 0 }, byKind[7] = { 0 }, wide = 0, maxFaces = 0, maxVertices = 0, coplanarMerged = 0, skipped = 0;
	for ( int set = 0; set < lp_sets; ++set )
	{
		int kind;
		int count = FuzzSet( &rng, points, &kind );
		byKind[kind] += 1;
		lpHullKind got = lpGeom_Hull( (const int32_t( * )[3])points, count, hull );
		BruteHull( (const int32_t( * )[3])points, count, br );
		if ( CheckHull( (const int32_t( * )[3])points, count, hull, br ) != 0 )
		{
			printf( "  set %d (kind %d, %d points): hull %d, brute force %d; %d vertices against %d, %d faces against %d\n", set,
					kind, count, (int)got, (int)br->kind, hull->vertexCount, br->vertexCount, hull->faceCount, br->faceCount );
			return 1;
		}
		kinds[got] += 1;
		wide += hull->wide ? 1 : 0;
		if ( got == lp_hullSolid )
		{
			maxFaces = hull->faceCount > maxFaces ? hull->faceCount : maxFaces;
			maxVertices = hull->vertexCount > maxVertices ? hull->vertexCount : maxVertices;
			for ( int f = 0; f < hull->faceCount; ++f )
			{
				coplanarMerged += hull->faces[f].count > 3 ? 1 : 0;
			}
			skipped += count - hull->vertexCount;
		}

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
	printf( "  %d sets (random %d, lattice %d, coplanar %d, collinear %d, repeats %d, on faces and edges %d, whole range "
			"%d): solid %d, flat %d, line %d, point %d; %d int128; up to %d faces, %d vertices; %d faces of four "
			"corners or more, %d points not corners\n",
			lp_sets, byKind[0], byKind[1], byKind[2], byKind[3], byKind[4], byKind[5], byKind[6], kinds[lp_hullSolid],
			kinds[lp_hullFlat], kinds[lp_hullLine], kinds[lp_hullPoint], wide, maxFaces, maxVertices, coplanarMerged, skipped );
	ENSURE( kinds[lp_hullFailed] == 0 );
	printf( "  the triangulation's volume and inside as the faces': %d probes, %d strictly inside\n", probes, held );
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
	int checked = 0, atBound = 0;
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
		checked += 1;
	}
	printf( "  %d orientations within %d u: int64 and int128 agree, %d of them at the bound 2 S^3\n", checked, S, atBound );
	ENSURE( atBound > 0 );
	return 0;
}

// ---- authored parts ----

// Volume and surface area of a float polyhedron, in doubles (fans from each face's first vertex about the origin)
static void PolyVolumeArea( const lpPoly* poly, double* volume, double* area )
{
	double v6 = 0.0, a2 = 0.0;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpFace* face = poly->faces + f;
		lpVec3 a = poly->vertices[poly->indices[face->first]];
		for ( int k = 1; k + 1 < face->count; ++k )
		{
			lpVec3 b = poly->vertices[poly->indices[face->first + k]];
			lpVec3 c = poly->vertices[poly->indices[face->first + k + 1]];
			double u[3] = { (double)b.x - a.x, (double)b.y - a.y, (double)b.z - a.z };
			double w[3] = { (double)c.x - a.x, (double)c.y - a.y, (double)c.z - a.z };
			double n[3] = { u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0] };
			v6 += (double)a.x * n[0] + (double)a.y * n[1] + (double)a.z * n[2];
			a2 += sqrt( n[0] * n[0] + n[1] * n[1] + n[2] * n[2] );
		}
	}
	*volume = v6 / 6.0;
	*area = 0.5 * a2;
}

// The shortest edge of an exact polyhedron (grid units, from the doubles)
static double ShortestEdge( const lpXPoly* poly )
{
	double shortest = 1e30;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpXFace* face = poly->faces + f;
		for ( int k = 0; k < face->count; ++k )
		{
			const double* a = poly->approx[poly->indices[face->first + k]];
			const double* b = poly->approx[poly->indices[face->first + ( k + 1 ) % face->count]];
			double d = sqrt( ( a[0] - b[0] ) * ( a[0] - b[0] ) + ( a[1] - b[1] ) * ( a[1] - b[1] ) + ( a[2] - b[2] ) * ( a[2] - b[2] ) );
			shortest = d < shortest ? d : shortest;
		}
	}
	return shortest;
}

static void AddPartStats( lpXPartStats* total, const lpXPartStats* one )
{
	total->parts += one->parts;
	total->boxes += one->boxes;
	total->failures += one->failures;
	total->hullFaces += one->hullFaces;
	total->hullVertices += one->hullVertices;
	total->merged += one->merged;
	total->widestSlab = one->widestSlab > total->widestSlab ? one->widestSlab : total->widestSlab;
	total->exactPlanes += one->exactPlanes;
	total->snappedPlanes += one->snappedPlanes;
	total->lostFaces += one->lostFaces;
	total->corners4 += one->corners4;
	total->kept4 += one->kept4;
	total->clusters += one->clusters;
	total->clusterVertices += one->clusterVertices;
	total->widestCluster = one->widestCluster > total->widestCluster ? one->widestCluster : total->widestCluster;
	total->stray += one->stray;
	for ( int k = 0; k < 2; ++k )
	{
		double a = k == 0 ? one->shortestEdge : one->shortestSpan;
		double* b = k == 0 ? &total->shortestEdge : &total->shortestSpan;
		*b = a > 0.0 && ( *b == 0.0 || a < *b ) ? a : *b;
	}
}

// lpTryBond's (world.c): pieces whose bounds come within the weld margin are tried; a shared face of at least 1 cm^2
// within 2 mm bonds them; the rest are welded when the grown-plane test takes them. Here it is held against the true
// distance (Box3D's GJK, the larger of its two orders): within the margin or not
#define WELD_MARGIN 0.03f
#define WELD_GRID 1967 // ceil( 0.03 * 2^16 ): the margin in grid units, rounded up

typedef struct PartTally
{
	int objects, parts, boxes, failed, invalid, box3dFailed;
	// By kind (boxes, points), exact and Box3D's quickhull: faces and vertices
	int64_t faces[2][2], vertices[2][2];
	int faceDiffs, faceDiffsMerged;
	double worstVolume[2], worstFloor[2]; // relative volume error, and its ratio to the grid's floor
	int overVolume[2];					  // parts whose volume is off by more than 1e-4
	int overFloor;						  // parts off by more than 1e-4 and more than the grid's floor (never)
	double shortestEdge[2];				  // m
	lpXPartStats stats;
	// welds
	int touching, contact, contactGrown, examined, both, onlyGrown, onlyGjk, neither;
	double onlyGrownFar; // the farthest pair only grown planes take (m, GJK's distance)
	int printed;
	const char* scene;
	uint64_t digest; // of every exact part, in order
} PartTally;

typedef struct PartRun
{
	PartTally* tally;
	lpXWork* scratch;
	lpPoly* poly;
} PartRun;

// One part made exact, against Box3D's quickhull of the same points (a box: of its float corners); out holds it
static void TallyPart( PartRun* run, const lpPartDef* part, int index, lpXPoly* out )
{
	PartTally* t = run->tally;
	lpXPartStats one = { 0 };
	t->parts += 1;
	lpXBuild built = lpXPoly_FromPart( part, out, run->scratch, &one );
	AddPartStats( &t->stats, &one );
	bool box = part->pointCount == 0;
	t->boxes += box ? 1 : 0;
	lpPoly* poly = run->poly;
	bool qh;
	if ( box )
	{
		lpPoly_MakeBox( poly, part->halfExtents, part->transform, part->material );
		lpVec3 corners[8];
		memcpy( corners, poly->vertices, sizeof( corners ) );
		qh = QuickPoly( poly, corners, 8, part->material );
	}
	else
	{
		qh = QuickPoly( poly, part->points, part->pointCount, part->material );
	}
	t->box3dFailed += qh ? 0 : 1;
	if ( built != lp_xBuilt )
	{
		t->failed += 1;
		out->faceCount = 0;
		return;
	}
	uint64_t d = lpXPoly_Digest( out );
	t->digest = lpHashWords( t->digest, &d, sizeof( d ) );
	const char* why = lpXPoly_Validate( out );
	if ( why != NULL )
	{
		t->invalid += 1;
		printf( "  %s part %d: invalid (%s)\n", t->scene, index, why );
	}
	double volume, centroid[3];
	lpXPoly_ComputeMassPrecise( out, &volume, centroid );
	double reference, area;
	if ( box )
	{
		lpVec3 h = part->halfExtents;
		reference = 8.0 * (double)h.x * (double)h.y * (double)h.z;
		area = 8.0 * ( (double)h.x * h.y + (double)h.y * h.z + (double)h.z * h.x );
	}
	else
	{
		PolyVolumeArea( poly, &reference, &area );
	}
	int kind = box ? 0 : 1;
	double error = fabs( volume - reference ) / reference;
	double floor = 0.5 * sqrt( 3.0 ) / 65536.0 * area / reference; // every point moved up to 0.87 u
	t->worstVolume[kind] = error > t->worstVolume[kind] ? error : t->worstVolume[kind];
	t->worstFloor[kind] = error / floor > t->worstFloor[kind] ? error / floor : t->worstFloor[kind];
	t->overVolume[kind] += error > 1e-4 ? 1 : 0;
	t->overFloor += error > 1e-4 && error > floor ? 1 : 0;
	double edge = ShortestEdge( out ) / 65536.0;
	t->shortestEdge[kind] = edge < t->shortestEdge[kind] ? edge : t->shortestEdge[kind];
	t->faces[kind][0] += out->faceCount;
	t->vertices[kind][0] += out->vertexCount;
	if ( qh )
	{
		t->faces[kind][1] += poly->faceCount;
		t->vertices[kind][1] += poly->vertexCount;
		if ( poly->faceCount != out->faceCount )
		{
			t->faceDiffs += 1;
			t->faceDiffsMerged += one.merged > 0 && out->faceCount < poly->faceCount ? 1 : 0;
			if ( t->printed < 12 )
			{
				t->printed += 1;
				printf( "  %s part %d (%s, %d points): %d faces, %d vertices; Box3D %d, %d; the hull %d faces before %d "
						"merges (slab %.2f u), %d lost\n",
						t->scene, index, box ? "box" : "points", part->pointCount, out->faceCount, out->vertexCount,
						poly->faceCount, poly->vertexCount, one.hullFaces, one.merged, one.widestSlab, one.lostFaces );
			}
		}
	}
}

static void PartHook( void* context, const lpWorld* world, const lpObjectDef* def, int body, int first )
{
	PartRun* run = context;
	PartTally* t = run->tally;
	t->objects += 1;
	lpXPoly* exact = malloc( sizeof( lpXPoly ) * (size_t)( def->partCount > 0 ? def->partCount : 1 ) );
	for ( int i = 0; i < def->partCount; ++i )
	{
		TallyPart( run, def->parts + i, i, exact + i );
	}

	// Welds: the object's pieces as lpTryBond tries them
	const lpBody* b = world->bodies.data + body;
	lpXWork* work = malloc( sizeof( lpXWork ) );
	for ( int k = first; k < b->pieces.count; ++k )
	{
		const lpPiece* pa = world->pieces.data + b->pieces.data[k];
		for ( int j = k + 1; j < b->pieces.count; ++j )
		{
			const lpPiece* pb = world->pieces.data + b->pieces.data[j];
			if ( lpBoxesTouch( pa->shape->bounds, pb->shape->bounds, WELD_MARGIN ) == false )
			{
				continue;
			}
			t->touching += 1;
			const lpXPoly* xa = exact + pa->part;
			const lpXPoly* xb = exact + pb->part;
			bool haveExact = xa->faceCount > 0 && xb->faceCount > 0;
			lpContact contact;
			if ( lpShape_Contact( pa->shape, pb->shape, 2e-3f, &contact ) && contact.area >= 1e-4f )
			{
				t->contact += 1;
				t->contactGrown += haveExact && lpXPoly_NearlyOverlap( xa, xb, WELD_GRID, work ) ? 1 : 0;
				continue;
			}
			t->examined += 1;
			float d = lpPhys_HullDistance( pa->shape->vertices, pa->shape->vertexCount, pb->shape->vertices, pb->shape->vertexCount );
			float back = lpPhys_HullDistance( pb->shape->vertices, pb->shape->vertexCount, pa->shape->vertices, pa->shape->vertexCount );
			d = back > d ? back : d;
			bool gjk = d < WELD_MARGIN;
			bool grown = haveExact && lpXPoly_NearlyOverlap( xa, xb, WELD_GRID, work );
			t->both += gjk && grown ? 1 : 0;
			t->onlyGjk += gjk && grown == false ? 1 : 0;
			t->neither += gjk == false && grown == false ? 1 : 0;
			if ( grown && gjk == false )
			{
				t->onlyGrown += 1;
				t->onlyGrownFar = (double)d > t->onlyGrownFar ? (double)d : t->onlyGrownFar;
			}
			if ( gjk && grown == false )
			{
				printf( "  %s: pieces of parts %d and %d: within the margin by GJK, and grown planes do not weld them\n", t->scene, pa->part, pb->part );
			}
		}
	}
	free( work );
	free( exact );
}

static void PrintTally( const PartTally* t )
{
	const lpXPartStats* s = &t->stats;
	double boxEdge = t->boxes > 0 ? 1000.0 * t->shortestEdge[0] : 0.0;
	printf( "  %-12s %4d parts: %4d boxes (faces %5lld / %5lld, vertices %5lld / %5lld, volume %.1e: %d over 1e-4, %.2f of "
			"the floor, edge %.1f mm); %3d points (faces %4lld / %4lld, vertices %4lld / %4lld, volume %.1e: %d over 1e-4, "
			"%.2f of the floor)\n",
			t->scene, t->parts, t->boxes, (long long)t->faces[0][0], (long long)t->faces[0][1], (long long)t->vertices[0][0],
			(long long)t->vertices[0][1], t->worstVolume[0], t->overVolume[0], t->worstFloor[0], boxEdge, t->parts - t->boxes,
			(long long)t->faces[1][0], (long long)t->faces[1][1], (long long)t->vertices[1][0], (long long)t->vertices[1][1],
			t->worstVolume[1], t->overVolume[1], t->worstFloor[1] );
	printf( "  %-12s %d face counts differ (%d by merges); %d faces merged (slab %.2f u); %d exact planes, %d snapped; "
			"four-face corners %d, kept %d; clusters %d (%d vertices, %.3f u); %d stray, %d lost faces; %d failed (Box3D %d), "
			"%d invalid; points' shortest edge %.3g u (%.3g mm between two hull vertices)\n",
			"", t->faceDiffs, t->faceDiffsMerged, s->merged, s->widestSlab, s->exactPlanes, s->snappedPlanes, s->corners4,
			s->kept4, s->clusters, s->clusterVertices, s->widestCluster, s->stray, s->lostFaces, t->failed, t->box3dFailed,
			t->invalid, s->shortestEdge, 1000.0 * s->shortestSpan / 65536.0 );
	printf( "  %-12s welds: %d pairs within the margin, %d by a shared face (grown planes take %d), %d examined: both %d, "
			"only grown planes %d (GJK distance up to %.1f mm), only GJK %d, neither %d\n",
			"", t->touching, t->contact, t->contactGrown, t->examined, t->both, t->onlyGrown, 1000.0 * t->onlyGrownFar,
			t->onlyGjk, t->neither );
}

static void AddTally( PartTally* all, const PartTally* t )
{
	all->objects += t->objects;
	all->parts += t->parts;
	all->boxes += t->boxes;
	all->failed += t->failed;
	all->invalid += t->invalid;
	all->box3dFailed += t->box3dFailed;
	for ( int k = 0; k < 2; ++k )
	{
		for ( int j = 0; j < 2; ++j )
		{
			all->faces[k][j] += t->faces[k][j];
			all->vertices[k][j] += t->vertices[k][j];
		}
		all->worstVolume[k] = t->worstVolume[k] > all->worstVolume[k] ? t->worstVolume[k] : all->worstVolume[k];
		all->worstFloor[k] = t->worstFloor[k] > all->worstFloor[k] ? t->worstFloor[k] : all->worstFloor[k];
		all->overVolume[k] += t->overVolume[k];
		all->shortestEdge[k] = t->shortestEdge[k] < all->shortestEdge[k] ? t->shortestEdge[k] : all->shortestEdge[k];
	}
	all->faceDiffs += t->faceDiffs;
	all->faceDiffsMerged += t->faceDiffsMerged;
	all->overFloor += t->overFloor;
	AddPartStats( &all->stats, &t->stats );
	all->touching += t->touching;
	all->contact += t->contact;
	all->contactGrown += t->contactGrown;
	all->examined += t->examined;
	all->both += t->both;
	all->onlyGrown += t->onlyGrown;
	all->onlyGjk += t->onlyGjk;
	all->neither += t->neither;
	all->onlyGrownFar = t->onlyGrownFar > all->onlyGrownFar ? t->onlyGrownFar : all->onlyGrownFar;
	all->digest = lpHashWords( all->digest, &t->digest, sizeof( t->digest ) );
}

static int TestAuthoredHulls( void )
{
	PartRun run;
	run.scratch = malloc( sizeof( lpXWork ) );
	run.poly = malloc( sizeof( lpPoly ) );
	PartTally* tallies = calloc( lp_sceneCount + 2, sizeof( PartTally ) );
	PartTally* all = tallies + lp_sceneCount + 1;
	all->scene = "all";
	all->shortestEdge[0] = all->shortestEdge[1] = 1e30;
	all->digest = LP_HASH_INIT;
	for ( int scene = 0; scene <= lp_sceneCount; ++scene )
	{
		PartTally* t = tallies + scene;
		t->scene = scene < lp_sceneCount ? lpSceneName( scene ) : "templates";
		t->shortestEdge[0] = t->shortestEdge[1] = 1e30;
		t->digest = LP_HASH_INIT;
		run.tally = t;
		lpWorldDef def = lpDefaultWorldDef();
		lpWorld* world = lpCreateWorld( &def );
		lpWorld_SetObjectHook( world, scene < lp_sceneCount ? PartHook : NULL, &run );
		lpBuildScene( world, scene < lp_sceneCount ? scene : lp_sceneWall );
		lpWorld_SetObjectHook( world, NULL, NULL );
		if ( scene == lp_sceneCount )
		{
			// The tools' throwables (every scene registers the same): their parts alone
			lpXPoly* out = malloc( sizeof( lpXPoly ) );
			for ( int k = 0; k < world->templates.count; ++k )
			{
				const lpObjectDef* td = &world->templates.data[k].def;
				t->objects += 1;
				for ( int i = 0; i < td->partCount; ++i )
				{
					TallyPart( &run, td->parts + i, i, out );
				}
			}
			free( out );
		}
		lpDestroyWorld( world );
		PrintTally( t );

		AddTally( all, t );
	}
	PrintTally( all );
	printf( "  the exact parts' digest: %016llx\n", (unsigned long long)lpMix64( all->digest ) );
	free( run.scratch );
	free( run.poly );
	PartTally total = *all;
	free( tallies );
	// Valid; Box3D's face count unless a near-coplanar merge explains it; the volume within 1e-4 or within what moving
	// every point up to 0.87 u can do (thin boxes: a face snapped through a grid point moves up to 0.5 u); welds as GJK's
	ENSURE( total.failed == total.box3dFailed && total.invalid == 0 );
	ENSURE( total.faceDiffs == total.faceDiffsMerged && total.overFloor == 0 );
	// Every pair within the margin is welded; of the scenes' own parts none beyond it is (the test may take such a
	// pair, xpoly.h: the scenes have none)
	ENSURE( total.onlyGjk == 0 && total.onlyGrown == 0 );
	return 0;
}

// ---- the exact form on the world's pieces (milestone 11a, C5) ----

// Every authored part of every scene carries its exact form: a valid exact polyhedron that the shape gives back value
// for value (the same digest again), none left float. Measured for C6: float vertices that coincide or lie closer
// than the grid step (the clusters of snapped point parts), what the piece's physics hull makes of them (since C6b
// its own faces with those clusters welded, whull.h: as many vertices as quickhull kept, to seven in 35,000, and none
// from fewer of its vertices), and what the exact form costs in memory.
static int TestExactShapes( void )
{
	lpXPoly* x = malloc( sizeof( lpXPoly ) );
	int pieces = 0, floats = 0, invalid = 0, changed = 0, noHull = 0, hullFaceDiffs = 0, reduced = 0;
	int64_t vertices = 0, hullVertices = 0, sameFloat = 0, underGrid = 0, floatBytes = 0, exactBytes = 0;
	int64_t pointVertices = 0, pointHullVertices = 0;
	for ( int scene = 0; scene < lp_sceneCount; ++scene )
	{
		lpWorldDef def = lpDefaultWorldDef();
		lpWorld* world = lpCreateWorld( &def );
		lpBuildScene( world, scene );
		reduced += world->reducedHulls;
		for ( int i = 0; i < world->pieces.count; ++i )
		{
			const lpPiece* piece = world->pieces.data + i;
			const lpShape* shape = piece->shape;
			if ( piece->body < 0 || shape == NULL )
			{
				continue;
			}
			floats += shape->planes == NULL ? 1 : 0;
			pieces += 1;
			if ( lpShape_ToXPoly( shape, x ) == false )
			{
				continue;
			}
			invalid += lpXPoly_Validate( x ) == NULL ? 0 : 1;
			lpShape* again = lpShape_CreateExact( x );
			changed += again != NULL && again->digest == shape->digest ? 0 : 1;
			lpShape_Destroy( again );
			int same = 0, close = 0;
			for ( int a = 0; a < shape->vertexCount; ++a )
			{
				for ( int b = a + 1; b < shape->vertexCount; ++b )
				{
					float d = lpDistance( shape->vertices[a], shape->vertices[b] );
					same += d == 0.0f ? 1 : 0;
					close += d < 1.0f / 65536.0f ? 1 : 0;
				}
			}
			sameFloat += same;
			underGrid += close;
			vertices += shape->vertexCount;
			floatBytes += (int64_t)( sizeof( lpShape ) + sizeof( lpVec3 ) * (size_t)shape->vertexCount +
									 sizeof( lpFace ) * (size_t)shape->faceCount + (size_t)shape->indexCount );
			exactBytes += (int64_t)( sizeof( lpIPlane ) * (size_t)shape->faceCount + 3 * (size_t)shape->vertexCount );
			noHull += piece->hull == NULL ? 1 : 0;
			int hv = piece->hull != NULL ? lpPhys_GetHullVertexCount( piece->hull ) : 0;
			hullVertices += hv;
			if ( shape->vertexCount != 8 || shape->faceCount != 6 )
			{
				pointVertices += shape->vertexCount;
				pointHullVertices += hv;
			}
			hullFaceDiffs += piece->hull != NULL && lpPhys_GetHullFaceCount( piece->hull ) != shape->faceCount ? 1 : 0;
		}
		ENSURE( lpWorld_Validate( world ) );
		lpDestroyWorld( world );
	}
	printf( "  %d authored pieces: %d float, %d invalid, %d changed by a round trip, %d without a physics hull, %d with a "
			"reduced one\n",
			pieces, floats, invalid, changed, noHull, reduced );
	printf( "  %lld vertices, %lld on their physics hulls (parts that are not boxes: %lld, %lld); %lld pairs of one shape "
			"on the same float, %lld closer than the grid step\n",
			(long long)vertices, (long long)hullVertices, (long long)pointVertices, (long long)pointHullVertices,
			(long long)sameFloat, (long long)underGrid );
	printf( "  %d pieces whose physics hull has another number of faces than the shape\n", hullFaceDiffs );
	printf( "  a shape's memory: %.0f bytes before, %.0f with its exact form (+%.0f%%)\n", (double)floatBytes / pieces,
			(double)( floatBytes + exactBytes ) / pieces, 100.0 * (double)exactBytes / (double)floatBytes );
	free( x );
	ENSURE( pieces > 4000 && floats == 0 && invalid == 0 && changed == 0 && noHull == 0 && reduced == 0 );
	return 0;
}

// ---- the grown-plane test against known distances ----

// The float shape of an exact polyhedron (its vertices rounded: grid points round exactly)
static lpShape* ShapeOf( const lpXPoly* x, lpPoly* poly )
{
	lpVec3 rounded[LP_XPOLY_MAX_VERTICES];
	lpXPoly_Round( x, rounded );
	lpXPoly_ToPoly( x, rounded, poly );
	return lpShape_Create( poly );
}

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
	lpPoly* poly = malloc( sizeof( lpPoly ) );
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
	// every pair within the margin, and so every pair GJK takes.
	int pairs = 0, within = 0, beyondTaken = 0, beyond = 0, gjkTaken = 0, onlyGjk = 0;
	int skipped = 0;
	double worstRatio = 0.0;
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
			skipped += 1;
			continue;
		}
		pairs += 1;
		double distance = (double)( t > 0 ? t : 0 ) * length;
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
			worstRatio = grown && distance / (double)margin > worstRatio ? distance / (double)margin : worstRatio;
		}
		lpShape* sa = ShapeOf( x, poly );
		lpShape* sb = ShapeOf( x + 1, poly );
		ENSURE( sa != NULL && sb != NULL );
		float m = (float)margin / 65536.0f;
		bool gjk = lpPhys_HullDistance( sa->vertices, sa->vertexCount, sb->vertices, sb->vertexCount ) < m;
		gjkTaken += gjk ? 1 : 0;
		onlyGjk += gjk && grown == false ? 1 : 0;
		lpShape_Destroy( sa );
		lpShape_Destroy( sb );
		lpShape* ea = lpShape_CreateExact( x );
		lpShape* eb = lpShape_CreateExact( x + 1 );
		ENSURE( ea != NULL && eb != NULL );
		ENSURE( lpShape_NearlyOverlapExact( ea, eb, margin, weld, NULL, NULL ) == grown );
		lpShape_Destroy( ea );
		lpShape_Destroy( eb );
	}
	printf( "  boxes: %d pairs, %d taken, each exactly when within the margin on every axis\n", boxes, boxAccepted );
	printf( "  shapes of known distance: %d pairs (%d not solid), %d within the margin, all taken; %d beyond it, %d taken "
			"(up to %.3f margins away); GJK takes %d, only GJK %d\n",
			pairs, skipped, within, beyond, beyondTaken, worstRatio, gjkTaken, onlyGjk );
	ENSURE( onlyGjk == 0 );
	free( weld );
	free( poly );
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
	int64_t pairs, taken, directions, checked, disagree, withinRefused, gjkWrong;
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
	// Every pair within the margin is taken: by GJK's distance on the float vertices, with 20 um for the vertices'
	// rounding and its own error. Box3D's GJK is not symmetric and can return 0 for two solids well apart (one pair
	// in four million here: PATCHES.md), so the larger of the two orders is taken, and a face of either with the
	// whole of the other beyond the margin from it settles it against GJK (counted).
	if ( both == false && sa->vertexCount <= LP_PHYS_MAX_POINTS && sb->vertexCount <= LP_PHYS_MAX_POINTS )
	{
		float m = (float)margin / 65536.0f - 2e-5f;
		float forth = lpPhys_HullDistance( sa->vertices, sa->vertexCount, sb->vertices, sb->vertexCount );
		float back = lpPhys_HullDistance( sb->vertices, sb->vertexCount, sa->vertices, sa->vertexCount );
		bool apart = false;
		for ( int turn = 0; turn < 2 && apart == false; ++turn )
		{
			const lpShape* p = turn == 0 ? sa : sb;
			const lpShape* q = turn == 0 ? sb : sa;
			for ( int f = 0; f < q->faceCount && apart == false; ++f )
			{
				float least = FLT_MAX;
				for ( int v = 0; v < p->vertexCount; ++v )
				{
					float d = lpDot( q->faces[f].plane.normal, p->vertices[v] ) - q->faces[f].plane.offset;
					least = d < least ? d : least;
				}
				apart = least > m;
			}
		}
		z->gjkWrong += ( forth < m || back < m ) && apart ? 1 : 0;
		z->withinRefused += ( forth > back ? forth : back ) < m && apart == false ? 1 : 0;
	}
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
	printf( "  %lld pairs (%lld of scattered solids, %lld of cells of cut blocks), %lld taken; each asked both ways "
			"round: %lld directions, %lld decided by the check on vertices (%lld a vertex inside, %lld a plane with nothing "
			"inside), %lld by a clip (%lld kept a volume, %lld planes, %lld out of room); disagreements with the clips alone "
			"%lld; pairs within the margin refused %lld (and %lld where GJK said so of two solids a face holds apart)\n",
			(long long)z.pairs, (long long)scattered, (long long)tiled, (long long)z.taken,
			(long long)z.directions, (long long)z.checked, (long long)s->directions[lp_weldCheckedYes],
			(long long)s->directions[lp_weldCheckedNo], (long long)( s->directions[lp_weldClippedYes] + s->directions[lp_weldClippedNo] ),
			(long long)s->directions[lp_weldClippedYes], (long long)s->clips, (long long)s->overflows, (long long)z.disagree,
			(long long)z.withinRefused, (long long)z.gjkWrong );
	ENSURE( z.disagree == 0 && z.withinRefused == 0 && s->overflows == 0 );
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
	int64_t bridges = 0;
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
		if ( MergePair( a, (const int32_t( * )[3])gridA, b, (const int32_t( * )[3])gridB, 2.0 * volume, NULL, 0, 7, work,
							&stats ) )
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
		else
		{
			printf( "  round %d: the halves of a polyhedron would not merge\n", round );
			return 1;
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
		bridges = stats.bridges;
	}
	printf( "  %d polyhedra split in two: every one rejoined face for face; %d with a corner cut off merged (%d of them "
			"bridged, %lld bridges), each holding both exactly, valid, within the whole's volume (the largest over its "
			"hull's by %.2g; %d again with the points' order given, the same piece); %d refused by a keep-out point, %d by "
			"the allowance; %d overflows\n",
			rounds, joined, bridged, (long long)bridges, stats.maxExcess, sorted, refusedOut, refusedFull, stats.overflows );
	ENSURE( rejoined == rounds && sorted == joined && stats.overflows == 0 && stats.unbounded == 0 );
	free( gridB );
	free( gridA );
	free( work );
	free( x );
	return 0;
}

// The exact hull's cost against Box3D's quickhull, on sets like the merge's: two blobs of 13 points that share 4
static int TestHullCost( void )
{
	enum
	{
		lp_sets = 2000,
		lp_points = 26,
		lp_rounds = 5
	};
	lpRandom rng;
	lpRandom_Seed( &rng, 0xC057ull, 4 );
	int32_t( *sets )[lp_points][3] = malloc( sizeof( *sets ) * lp_sets );
	lpVec3( *floats )[lp_points] = malloc( sizeof( *floats ) * lp_sets );
	for ( int s = 0; s < lp_sets; ++s )
	{
		int32_t reach = 3000 + (int32_t)( lpRandom_Next( &rng ) % 30000u ); // 5 cm to 50 cm
		for ( int n = 0; n < lp_points; ++n )
		{
			int blob = n < 13 ? 0 : 1;
			for ( int i = 0; i < 3; ++i )
			{
				int32_t r = RandomIn( &rng, reach );
				sets[s][n][i] = r + ( i == 0 ? blob * reach : 0 );
			}
			if ( n >= 22 )
			{
				memcpy( sets[s][n], sets[s][n - 13], sizeof( sets[s][n] ) ); // the shared face's corners
			}
		}
		for ( int n = 0; n < lp_points; ++n )
		{
			floats[s][n] = (lpVec3){ (float)sets[s][n][0] / 65536.0f, (float)sets[s][n][1] / 65536.0f, (float)sets[s][n][2] / 65536.0f };
		}
	}
	lpGeomHull* hull = malloc( sizeof( lpGeomHull ) );
	double exactMs = 1e30, box3dMs = 1e30;
	int64_t faces = 0, vertices = 0;
	for ( int round = 0; round < lp_rounds; ++round )
	{
		uint64_t ticks = lpGetTicks();
		faces = 0;
		for ( int s = 0; s < lp_sets; ++s )
		{
			lpGeom_Hull( (const int32_t( * )[3])sets[s], lp_points, hull );
			faces += hull->faceCount;
			vertices += hull->vertexCount;
		}
		double ms = lpGetMilliseconds( ticks );
		exactMs = ms < exactMs ? ms : exactMs;
		ticks = lpGetTicks();
		for ( int s = 0; s < lp_sets; ++s )
		{
			lpPhysHull* h = lpPhys_CreateHull( floats[s], lp_points, LP_POLY_MAX_VERTICES );
			faces += h != NULL ? 0 : 1;
			lpPhys_DestroyHull( h );
		}
		ms = lpGetMilliseconds( ticks );
		box3dMs = ms < box3dMs ? ms : box3dMs;
	}
	printf( "  hulls of %d points (two blobs sharing four): exact %.2f us, Box3D's quickhull %.2f us (best of %d; %s; %lld)\n",
			lp_points, 1000.0 * exactMs / lp_sets, 1000.0 * box3dMs / lp_sets, lp_rounds, lpI128_Path(), (long long)( faces + vertices ) );
	free( hull );
	free( floats );
	free( sets );
	return 0;
}

int XHullTest( void )
{
	RUN_TEST( TestHullFuzz, MECHANISM );
	RUN_TEST( TestHullBudget, MECHANISM );
	RUN_TEST( TestAuthoredHulls, MECHANISM );
	RUN_TEST( TestExactShapes, MECHANISM );
	RUN_TEST( TestGrownFuzz, MECHANISM );
	RUN_TEST( TestWeldCheck, MECHANISM );
	RUN_TEST( TestMergePieces, MECHANISM );
	RUN_TEST( TestHullCost, TIMING );
	return 0;
}
