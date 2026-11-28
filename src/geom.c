// SPDX-License-Identifier: MIT

#include "geom.h"

#include <math.h>

#if defined( _MSC_VER )
#include <intrin.h>
#endif

static uint64_t lpAbs64( int64_t x )
{
	return x < 0 ? 0u - (uint64_t)x : (uint64_t)x;
}

// The number of trailing zero bits of x > 0
static int lpTrailingZeros64( uint64_t x )
{
#if defined( _MSC_VER )
	unsigned long index;
	_BitScanForward64( &index, x );
	return (int)index;
#elif defined( __GNUC__ ) || defined( __clang__ )
	return __builtin_ctzll( x );
#else
	int n = 0;
	while ( ( x & 1u ) == 0 )
	{
		x >>= 1;
		n += 1;
	}
	return n;
#endif
}

// Stein's binary gcd: Euclid's answer (a gcd is unique) without a division. Euclid's 64-bit remainders (40 to 90 cycles
// each on x64) made a bisector cost about 140 ns, 15 classifications (milestone 11a, C2b). gcd(0, b) = b.
static uint64_t lpGcd64( uint64_t a, uint64_t b )
{
	if ( a == 0 || b == 0 )
	{
		return a | b;
	}
	if ( a == 1 || b == 1 )
	{
		return 1; // the common case of a gcd of three (a primitive pair first)
	}
	int shift = lpTrailingZeros64( a | b );
	a >>= lpTrailingZeros64( a );
	do
	{
		// Both odd: the smaller stays, the difference (even) goes on; minimum and maximum without a branch
		b >>= lpTrailingZeros64( b );
		uint64_t low = a < b ? a : b;
		b = ( a < b ? b : a ) - low;
		a = low;
	}
	while ( b != 0 );
	return a << shift;
}

static bool lpGeomFail( lpGeomReject* why, lpGeomReject reason )
{
	if ( why != NULL )
	{
		*why = reason;
	}
	return false;
}

static bool lpGeomOk( lpGeomReject* why )
{
	if ( why != NULL )
	{
		*why = lp_geomOk;
	}
	return true;
}

int lpIPlane_Compare( const lpIPlane* a, const lpIPlane* b )
{
	for ( int i = 0; i < 3; ++i )
	{
		if ( a->n[i] != b->n[i] )
		{
			return a->n[i] < b->n[i] ? -1 : 1;
		}
	}
	return a->d < b->d ? -1 : ( a->d > b->d ? 1 : 0 );
}

bool lpIPlane_IsValid( const lpIPlane* plane )
{
	uint64_t g = lpAbs64( plane->d );
	int64_t l1 = 0;
	for ( int i = 0; i < 3; ++i )
	{
		int64_t n = plane->n[i];
		if ( n > LP_PLANE_NORMAL_MAX || n < -LP_PLANE_NORMAL_MAX )
		{
			return false;
		}
		l1 += n < 0 ? -n : n;
		g = lpGcd64( lpAbs64( n ), g );
	}
	return l1 > 0 && lpAbs64( plane->d ) <= (uint64_t)l1 * LP_GRID_RANGE && g == 1;
}

// x / g, exactly: no division when g is 1 (most planes), a 32-bit one when both fit (a 64-bit division costs 40 to 90
// cycles on x64)
static uint64_t lpDivideExact( uint64_t x, uint64_t g )
{
	if ( g == 1 )
	{
		return x;
	}
	if ( ( x | g ) <= 0xFFFFFFFFu )
	{
		return (uint32_t)x / (uint32_t)g;
	}
	return x / g;
}

// The canonical half-space v.x <= v.m2 / 2 (a plane through the half-grid point m2 / 2, which lies within the grid's
// range): v divided by its gcd, then doubled only when the offset would be a half. Every constructor ends here.
static bool lpIPlane_Through( const int64_t v[3], const int64_t m2[3], lpIPlane* plane, lpGeomReject* why )
{
	uint64_t g = lpGcd64( lpGcd64( lpAbs64( v[0] ), lpAbs64( v[1] ) ), lpAbs64( v[2] ) );
	if ( g == 0 )
	{
		return lpGeomFail( why, lp_geomDegenerate );
	}
	int64_t n[3];
	for ( int i = 0; i < 3; ++i )
	{
		// |v_i| / g <= 2^63 here; the range check follows before any product
		uint64_t m = lpDivideExact( lpAbs64( v[i] ), g );
		if ( m > LP_PLANE_NORMAL_MAX )
		{
			return lpGeomFail( why, lp_geomNormalRange );
		}
		n[i] = v[i] < 0 ? -(int64_t)m : (int64_t)m;
	}
	// |n_i| < 2^24 and |m2_i| <= 2^24: |d2| < 3 2^48
	int64_t d2 = n[0] * m2[0] + n[1] * m2[1] + n[2] * m2[2];
	if ( d2 % 2 == 0 )
	{
		// gcd(n) = 1, so gcd(n, d2 / 2) = 1
		*plane = (lpIPlane){ { (int32_t)n[0], (int32_t)n[1], (int32_t)n[2] }, d2 / 2 };
		return lpGeomOk( why );
	}
	for ( int i = 0; i < 3; ++i )
	{
		// gcd(2 n) = 2 and d2 is odd, so gcd(2 n, d2) = 1
		n[i] *= 2;
		if ( n[i] > LP_PLANE_NORMAL_MAX || n[i] < -LP_PLANE_NORMAL_MAX )
		{
			return lpGeomFail( why, lp_geomNormalRange );
		}
	}
	*plane = (lpIPlane){ { (int32_t)n[0], (int32_t)n[1], (int32_t)n[2] }, d2 };
	return lpGeomOk( why );
}

bool lpIPlane_MakeBisector( const int32_t a[3], const int32_t b[3], lpIPlane* plane, lpGeomReject* why )
{
	if ( lpGrid_Contains( a ) == false || lpGrid_Contains( b ) == false )
	{
		return lpGeomFail( why, lp_geomOffGrid );
	}
	// 2 (b - a).x <= (b - a).(a + b): halved, the plane through the midpoint with normal b - a
	int64_t v[3], m2[3];
	for ( int i = 0; i < 3; ++i )
	{
		v[i] = (int64_t)b[i] - a[i];
		m2[i] = (int64_t)a[i] + b[i];
	}
	return lpIPlane_Through( v, m2, plane, why );
}

// ---- snapping ----

// x rounded half away from zero (|x| < 2^31)
static int32_t lpRoundHalfAway( double x )
{
	double ax = x < 0.0 ? -x : x;
	double f = floor( ax );
	double r = ( ax - f >= 0.5 ? f + 1.0 : f ); // ax - f is exact
	return x < 0.0 ? -(int32_t)r : (int32_t)r;
}

bool lpGeom_SnapDirection( lpVec3 direction, int k, int32_t out[3] )
{
	double v[3] = { (double)direction.x, (double)direction.y, (double)direction.z };
	return lpGeom_SnapDirectionD( v, k, out );
}

bool lpGeom_SnapDirectionD( const double v[3], int k, int32_t out[3] )
{
	if ( k < 0 || k > LP_SNAP_BITS_MAX )
	{
		return false;
	}
	double m = 0.0;
	for ( int i = 0; i < 3; ++i )
	{
		if ( !( v[i] - v[i] == 0.0 ) )
		{
			return false; // NaN or infinite
		}
		double a = v[i] < 0.0 ? -v[i] : v[i];
		m = a > m ? a : m;
	}
	if ( m == 0.0 )
	{
		return false;
	}
	double scale = (double)( 1 << k );
	for ( int i = 0; i < 3; ++i )
	{
		// v_i / m is in [-1, 1] and exactly +-1 for the largest; times 2^k exactly
		out[i] = lpRoundHalfAway( v[i] / m * scale );
	}
	return true;
}

// A candidate axis scored against a: cos^2 of the angle between them times |a|^2. Only primitive candidates are scored
// (a direction has one), and a tie goes to the lower (x, y, z): one rule for the search and for the brute force.
// Doubles without contraction: the same choice everywhere.
static void lpAxisCandidate( const double a[3], int x, int y, int z, double* best, int32_t pick[3] )
{
	// Sign: the first nonzero component positive
	if ( x < 0 || ( x == 0 && ( y < 0 || ( y == 0 && z < 0 ) ) ) )
	{
		x = -x;
		y = -y;
		z = -z;
	}
	int norm2 = x * x + y * y + z * z;
	if ( norm2 == 0 || lpGcd64( lpGcd64( (uint64_t)x, lpAbs64( y ) ), lpAbs64( z ) ) != 1 )
	{
		return;
	}
	double dot = (double)x * a[0] + (double)y * a[1] + (double)z * a[2];
	double score = dot * dot / (double)norm2;
	bool lower = x < pick[0] || ( x == pick[0] && ( y < pick[1] || ( y == pick[1] && z < pick[2] ) ) );
	if ( score > *best || ( score == *best && lower ) )
	{
		*best = score;
		pick[0] = x;
		pick[1] = y;
		pick[2] = z;
	}
}

static bool lpAxisDoubles( lpVec3 axis, double a[3] )
{
	a[0] = (double)axis.x;
	a[1] = (double)axis.y;
	a[2] = (double)axis.z;
	double length2 = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
	return length2 > 0.0 && length2 - length2 == 0.0;
}

bool lpGeom_SnapAxisBrute( lpVec3 axis, int32_t g[3] )
{
	double a[3];
	if ( lpAxisDoubles( axis, a ) == false )
	{
		return false;
	}
	enum
	{
		lp_m = LP_GRAIN_AXIS_MAX
	};
	double best = -1.0;
	g[0] = lp_m + 1; // above every candidate, so the first one scored is taken
	g[1] = 0;
	g[2] = 0;
	for ( int x = 0; x <= lp_m; ++x )
	{
		for ( int y = -lp_m; y <= lp_m; ++y )
		{
			for ( int z = -lp_m; z <= lp_m; ++z )
			{
				lpAxisCandidate( a, x, y, z, &best, g );
			}
		}
	}
	return true;
}

// The search: the best axis has its largest component m on some coordinate j, and its other two near m a_k / a_j. For
// every j and m, the candidates are the integers from one below to one above each of those two ratios (16 a pair, 768
// in all against the brute force's 18,513; TestConstructors holds the two equal on 40,000 axes).
bool lpGeom_SnapAxis( lpVec3 axis, int32_t g[3] )
{
	double a[3];
	if ( lpAxisDoubles( axis, a ) == false )
	{
		return false;
	}
	enum
	{
		lp_m = LP_GRAIN_AXIS_MAX
	};
	double best = -1.0;
	g[0] = lp_m + 1;
	g[1] = 0;
	g[2] = 0;
	for ( int j = 0; j < 3; ++j )
	{
		int k1 = ( j + 1 ) % 3, k2 = ( j + 2 ) % 3;
		if ( a[j] == 0.0 )
		{
			continue; // no axis has its largest component where a has none (another j covers it)
		}
		for ( int m = 1; m <= lp_m; ++m )
		{
			// Clamped before the conversion: a ratio may be huge where a_j is small
			double r1 = (double)m * a[k1] / a[j];
			double r2 = (double)m * a[k2] / a[j];
			r1 = r1 < -(double)lp_m ? -(double)lp_m : ( r1 > (double)lp_m ? (double)lp_m : r1 );
			r2 = r2 < -(double)lp_m ? -(double)lp_m : ( r2 > (double)lp_m ? (double)lp_m : r2 );
			int f1 = (int)floor( r1 );
			int f2 = (int)floor( r2 );
			for ( int d1 = -1; d1 <= 2; ++d1 )
			{
				for ( int d2 = -1; d2 <= 2; ++d2 )
				{
					int c[3];
					c[j] = m;
					c[k1] = f1 + d1;
					c[k2] = f2 + d2;
					if ( c[k1] < -lp_m || c[k1] > lp_m || c[k2] < -lp_m || c[k2] > lp_m )
					{
						continue;
					}
					lpAxisCandidate( a, c[0], c[1], c[2], &best, g );
				}
			}
		}
	}
	return true;
}

bool lpGeom_GridPoint( double x, double y, double z, int32_t p[3] )
{
	double c[3] = { x * 65536.0, y * 65536.0, z * 65536.0 }; // exact: a power of two
	for ( int i = 0; i < 3; ++i )
	{
		// Within the range before rounding: |c| <= P + 1/2 rounds into it (half away from zero takes P + 1/2 out)
		if ( !( c[i] > -( LP_GRID_RANGE + 0.5 ) && c[i] < LP_GRID_RANGE + 0.5 ) )
		{
			return false;
		}
		p[i] = lpRoundHalfAway( c[i] );
	}
	return true;
}

bool lpIPlane_MakeSnapped( lpVec3 normal, int k, const int32_t p[3], lpIPlane* plane, lpGeomReject* why )
{
	double v[3] = { (double)normal.x, (double)normal.y, (double)normal.z };
	return lpIPlane_MakeSnappedD( v, k, p, plane, why );
}

bool lpIPlane_MakeSnappedD( const double normal[3], int k, const int32_t p[3], lpIPlane* plane, lpGeomReject* why )
{
	if ( lpGrid_Contains( p ) == false )
	{
		return lpGeomFail( why, lp_geomOffGrid );
	}
	if ( k < 0 || k > LP_SNAP_BITS_MAX )
	{
		return lpGeomFail( why, lp_geomParamRange );
	}
	int32_t s[3];
	if ( lpGeom_SnapDirectionD( normal, k, s ) == false )
	{
		return lpGeomFail( why, lp_geomDegenerate );
	}
	int64_t v[3] = { s[0], s[1], s[2] };
	int64_t m2[3] = { 2 * (int64_t)p[0], 2 * (int64_t)p[1], 2 * (int64_t)p[2] };
	return lpIPlane_Through( v, m2, plane, why );
}

bool lpIPlane_MakeAxial( const int32_t g[3], const int32_t p[3], lpVec3 direction, int k, lpIPlane* plane,
						 lpGeomReject* why )
{
	if ( lpGrid_Contains( p ) == false )
	{
		return lpGeomFail( why, lp_geomOffGrid );
	}
	if ( k < 0 || k > LP_SNAP_BITS_MAX )
	{
		return lpGeomFail( why, lp_geomParamRange );
	}
	for ( int i = 0; i < 3; ++i )
	{
		if ( g[i] > LP_PLANE_NORMAL_MAX || g[i] < -LP_PLANE_NORMAL_MAX )
		{
			return lpGeomFail( why, lp_geomParamRange );
		}
	}
	int32_t s[3];
	if ( lpGeom_SnapDirection( direction, k, s ) == false )
	{
		return lpGeomFail( why, lp_geomDegenerate );
	}
	// |g_i| < 2^24, |s_i| <= 2^23: each product below 2^47
	int64_t v[3] = { (int64_t)g[1] * s[2] - (int64_t)g[2] * s[1], (int64_t)g[2] * s[0] - (int64_t)g[0] * s[2],
					 (int64_t)g[0] * s[1] - (int64_t)g[1] * s[0] };
	int64_t m2[3] = { 2 * (int64_t)p[0], 2 * (int64_t)p[1], 2 * (int64_t)p[2] };
	return lpIPlane_Through( v, m2, plane, why ); // v = 0 (s along g): degenerate
}

bool lpIPlane_MakeSupport( const double normal[3], int k, const lpIVertex* points, int count, lpIPlane* plane,
						   lpGeomReject* why )
{
	if ( k < 0 || k > LP_SNAP_BITS_MAX )
	{
		return lpGeomFail( why, lp_geomParamRange );
	}
	int32_t s[3];
	if ( count <= 0 || lpGeom_SnapDirectionD( normal, k, s ) == false )
	{
		return lpGeomFail( why, lp_geomDegenerate );
	}
	// Primitive: gcd(n) = 1, so (n, d) is canonical for any d
	int32_t g = (int32_t)lpGcd64( lpGcd64( lpAbs64( s[0] ), lpAbs64( s[1] ) ), lpAbs64( s[2] ) );
	lpIPlane p = { { s[0] / g, s[1] / g, s[2] / g }, 0 };
	int64_t limit = (int64_t)( lpAbs64( p.n[0] ) + lpAbs64( p.n[1] ) + lpAbs64( p.n[2] ) ) * LP_GRID_RANGE;

	// The estimate: the largest n.X / W (n.X is the classification against (n, 0)), rounded up
	double best = -1e300;
	for ( int i = 0; i < count; ++i )
	{
		double e = lpGeom_Ratio( lpIVertex_Evaluate( points + i, &p ), points[i].w );
		best = e > best ? e : best;
	}
	if ( !( best <= (double)limit + 2.0 && best >= -(double)limit - 2.0 ) )
	{
		return lpGeomFail( why, lp_geomOffGrid );
	}
	// Settled exactly: up until every point is inside or on (the estimate is within a unit: a step at most), then down
	// while every point still is, so d is the least such integer
	int64_t d = (int64_t)ceil( best );
	for ( int i = 0; i < count; ++i )
	{
		p.d = d;
		while ( lpIVertex_Classify( points + i, &p ) > 0 )
		{
			d += 1;
			p.d = d;
		}
	}
	for ( ;; )
	{
		p.d = d - 1;
		int i = 0;
		while ( i < count && lpIVertex_Classify( points + i, &p ) <= 0 )
		{
			i += 1;
		}
		if ( i < count )
		{
			break;
		}
		d -= 1;
	}
	if ( d > limit || d < -limit )
	{
		return lpGeomFail( why, lp_geomOffGrid );
	}
	p.d = d;
	*plane = p;
	return lpGeomOk( why );
}

// ---- the grain's metric ----

bool lpIMetric_Make( lpVec3 axis, float stretch, int32_t extent, lpIMetric* metric, lpGeomReject* why )
{
	int32_t g[3];
	if ( lpGeom_SnapAxis( axis, g ) == false )
	{
		// (a stretch or an extent out of range is reported first, as before the axis was split off)
		bool params = !( stretch >= 1.0f ) || !( stretch - stretch == 0.0f ) || extent < 0 || extent > 2 * LP_GRID_RANGE;
		return lpGeomFail( why, params ? lp_geomParamRange : lp_geomDegenerate );
	}
	return lpIMetric_MakeAxis( g, stretch, extent, metric, why );
}

bool lpIMetric_MakeAxis( const int32_t g[3], float stretch, int32_t extent, lpIMetric* metric, lpGeomReject* why )
{
	if ( !( stretch >= 1.0f ) || !( stretch - stretch == 0.0f ) || extent < 0 || extent > 2 * LP_GRID_RANGE )
	{
		return lpGeomFail( why, lp_geomParamRange );
	}
	int32_t gm = 0;
	for ( int i = 0; i < 3; ++i )
	{
		int32_t c = g[i] < 0 ? -g[i] : g[i];
		gm = c > gm ? c : gm;
	}
	if ( gm == 0 || gm > LP_GRAIN_AXIS_MAX )
	{
		return lpGeomFail( why, gm == 0 ? lp_geomDegenerate : lp_geomParamRange );
	}
	double sigma = (double)stretch;
	int32_t t = lpRoundHalfAway( (double)LP_GRAIN_Q * ( 1.0 - 1.0 / ( sigma * sigma ) ) );
	if ( t >= LP_GRAIN_Q )
	{
		return lpGeomFail( why, lp_geomParamRange ); // c would reach 1: stretch beyond about 22.6
	}
	int32_t norm2 = g[0] * g[0] + g[1] * g[1] + g[2] * g[2];
	int32_t s = LP_GRAIN_Q * norm2;
	int32_t h = (int32_t)lpGcd64( (uint64_t)s, (uint64_t)t ); // t = 0: s / s = 1
	s /= h;
	t /= h;
	// |K|_inf: the largest absolute row sum of s I - t g g^T (s > t g_i^2, so the diagonal stays positive)
	int64_t rowMax = 0;
	for ( int i = 0; i < 3; ++i )
	{
		int64_t row = 0;
		for ( int j = 0; j < 3; ++j )
		{
			int64_t k = ( i == j ? (int64_t)s : 0 ) - (int64_t)t * g[i] * g[j];
			row += k < 0 ? -k : k;
		}
		rowMax = row > rowMax ? row : rowMax;
	}
	int32_t span = (int32_t)( LP_PLANE_NORMAL_MAX / ( 2 * rowMax ) );
	int32_t lattice = 1;
	while ( (int64_t)span * lattice < extent )
	{
		lattice *= 2;
	}
	*metric = (lpIMetric){ { g[0], g[1], g[2] }, s, t, lattice, span };
	return lpGeomOk( why );
}

bool lpIPlane_MakeMetricBisector( const lpIMetric* metric, const int32_t a[3], const int32_t b[3], lpIPlane* plane,
								  lpGeomReject* why )
{
	if ( lpGrid_Contains( a ) == false || lpGrid_Contains( b ) == false )
	{
		return lpGeomFail( why, lp_geomOffGrid );
	}
	int64_t delta[3], m2[3];
	for ( int i = 0; i < 3; ++i )
	{
		int64_t step = (int64_t)b[i] - a[i];
		if ( step % metric->lattice != 0 )
		{
			return lpGeomFail( why, lp_geomOffLattice );
		}
		delta[i] = step / metric->lattice;
		m2[i] = (int64_t)a[i] + b[i];
	}
	// v = K delta: |delta_i| <= 2^24 and |K| < 2^17, far inside int64. The bisector is 2 v.x <= v.(a + b).
	const int32_t* g = metric->g;
	int64_t along = g[0] * delta[0] + g[1] * delta[1] + g[2] * delta[2];
	int64_t v[3];
	for ( int i = 0; i < 3; ++i )
	{
		v[i] = (int64_t)metric->s * delta[i] - (int64_t)metric->t * g[i] * along;
	}
	return lpIPlane_Through( v, m2, plane, why );
}

// ---- predicates ----

bool lpIVertex_FromPlanes( const lpIPlane* a, const lpIPlane* b, const lpIPlane* c, lpIVertex* vertex )
{
	// Cross products of the normals, in int64: each component below 2^49
	const int32_t* n1 = a->n;
	const int32_t* n2 = b->n;
	const int32_t* n3 = c->n;
	int64_t c23[3] = { (int64_t)n2[1] * n3[2] - (int64_t)n2[2] * n3[1], (int64_t)n2[2] * n3[0] - (int64_t)n2[0] * n3[2],
					   (int64_t)n2[0] * n3[1] - (int64_t)n2[1] * n3[0] };
	int64_t c31[3] = { (int64_t)n3[1] * n1[2] - (int64_t)n3[2] * n1[1], (int64_t)n3[2] * n1[0] - (int64_t)n3[0] * n1[2],
					   (int64_t)n3[0] * n1[1] - (int64_t)n3[1] * n1[0] };
	int64_t c12[3] = { (int64_t)n1[1] * n2[2] - (int64_t)n1[2] * n2[1], (int64_t)n1[2] * n2[0] - (int64_t)n1[0] * n2[2],
					   (int64_t)n1[0] * n2[1] - (int64_t)n1[1] * n2[0] };

	lpI128 w = lpI128_Add( lpI128_Add( lpI128_Mul64( n1[0], c23[0] ), lpI128_Mul64( n1[1], c23[1] ) ),
						   lpI128_Mul64( n1[2], c23[2] ) );
	int sign = lpI128_Sign( w );
	if ( sign == 0 )
	{
		return false;
	}
	lpI128 x[3];
	for ( int i = 0; i < 3; ++i )
	{
		x[i] = lpI128_Add( lpI128_Add( lpI128_Mul64( a->d, c23[i] ), lpI128_Mul64( b->d, c31[i] ) ),
						   lpI128_Mul64( c->d, c12[i] ) );
	}
	if ( sign < 0 )
	{
		w = lpI128_Neg( w );
		for ( int i = 0; i < 3; ++i )
		{
			x[i] = lpI128_Neg( x[i] );
		}
	}
	vertex->x = x[0];
	vertex->y = x[1];
	vertex->z = x[2];
	vertex->w = w;
	return true;
}

lpI128 lpIVertex_Evaluate( const lpIVertex* vertex, const lpIPlane* plane )
{
	lpI128 s = lpI128_Add( lpI128_Mul( vertex->x, plane->n[0] ), lpI128_Mul( vertex->y, plane->n[1] ) );
	s = lpI128_Add( s, lpI128_Mul( vertex->z, plane->n[2] ) );
	return lpI128_Sub( s, lpI128_Mul( vertex->w, plane->d ) );
}

// ---- canonical rounding ----

// 2^-45: an estimate further than this (relative) from a rounding boundary is on its side (the estimate is within 2^-50)
#define LP_ROUND_SLACK ( 1.0 / 35184372088832.0 )

// lpGeom_RoundToGrid with the estimate given: e = lpGeom_Ratio( x, w ) bit for bit (a vertex converts its w once for
// its three coordinates, and an lpXPoly keeps its vertices' ratios: neither converts nor divides again)
static int64_t lpRoundToGrid( const lpI128* xp, const lpI128* wp, double e )
{
	lpI128 x = *xp;
	lpI128 w = *wp;
	LP_ASSERT( lpI128_Sign( w ) > 0 );
	double ae = e < 0.0 ? -e : e;
	LP_ASSERT( ae <= 1125899906842624.0 ); // 2^50 (an estimate of a value just below may round to it)
	// The nearest integer to ae, halves up (ae - f is exact)
#if defined( __aarch64__ ) || defined( _M_ARM64 ) || defined( _M_ARM64EC )
	// ARM64: floor is an instruction, and the selects do not branch
	double f = floor( ae );
	double r = ae - f >= 0.5 ? f + 1.0 : f;
	int64_t q = e < 0.0 ? -(int64_t)r : (int64_t)r;
#else
	// x64: floor is a library call below SSE4.1, and the truncation (exact for ae < 2^63) is the same; the half added as
	// an integer, without a branch on the fraction (as good as random; C2b)
	double f = (double)(int64_t)ae;
	int64_t magnitude = (int64_t)f + ( ae - f >= 0.5 ? 1 : 0 );
	int64_t q = e < 0.0 ? -magnitude : magnitude;
#endif
	// e - q is exact (Sterbenz: q within a factor of two of e, or q = 0); the estimate is within ae 2^-50 of x / w
	double frac = e - (double)q;
	frac = frac < 0.0 ? -frac : frac;
	if ( 0.5 - frac > ae * LP_ROUND_SLACK )
	{
		return q;
	}
	// x / w in [q - 1/2, q + 1/2] exactly when 2x in [(2q - 1) w, (2q + 1) w]; at a half, away from zero
	lpI128 twice = lpI128_Add( x, x );
	for ( ;; )
	{
		int below = lpI128_Compare( twice, lpI128_Mul( w, 2 * q - 1 ) );
		if ( below < 0 || ( below == 0 && q <= 0 ) )
		{
			q -= 1;
			continue;
		}
		int above = lpI128_Compare( twice, lpI128_Mul( w, 2 * q + 1 ) );
		if ( above > 0 || ( above == 0 && q >= 0 ) )
		{
			q += 1;
			continue;
		}
		return q;
	}
}

int64_t lpGeom_RoundToGrid( lpI128 x, lpI128 w )
{
	return lpRoundToGrid( &x, &w, lpI128_ToDouble( x ) / lpI128_ToDouble( w ) );
}

void lpIVertex_RoundToGrid( const lpIVertex* v, int64_t out[3] )
{
	double dw = lpI128_ToDouble( v->w );
	out[0] = lpRoundToGrid( &v->x, &v->w, lpI128_ToDouble( v->x ) / dw );
	out[1] = lpRoundToGrid( &v->y, &v->w, lpI128_ToDouble( v->y ) / dw );
	out[2] = lpRoundToGrid( &v->z, &v->w, lpI128_ToDouble( v->z ) / dw );
}

#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
// True when ratio is lpGeom_Ratio of each coordinate (for the asserts of the two below)
static bool lpIsRatioOf( const lpIVertex* v, const double ratio[3] )
{
	return ratio[0] == lpGeom_Ratio( v->x, v->w ) && ratio[1] == lpGeom_Ratio( v->y, v->w ) &&
		   ratio[2] == lpGeom_Ratio( v->z, v->w );
}
#endif

void lpIVertex_RoundToGridFrom( const lpIVertex* v, const double ratio[3], int64_t out[3] )
{
	LP_ASSERT( lpIsRatioOf( v, ratio ) );
	out[0] = lpRoundToGrid( &v->x, &v->w, ratio[0] );
	out[1] = lpRoundToGrid( &v->y, &v->w, ratio[1] );
	out[2] = lpRoundToGrid( &v->z, &v->w, ratio[2] );
}

static uint32_t lpBitsOfFloat( float value )
{
	uint32_t bits;
	memcpy( &bits, &value, sizeof( bits ) );
	return bits;
}

static float lpFloatOfBits( uint32_t bits )
{
	float value;
	memcpy( &value, &bits, sizeof( value ) );
	return value;
}

// The bit length of a >= 0
static int lpBitLength128( lpI128 a )
{
	int n = 0;
	for ( uint64_t h = a.hi; h != 0; h >>= 1 )
	{
		n += 1;
	}
	if ( n > 0 )
	{
		return 64 + n;
	}
	for ( uint64_t l = a.lo; l != 0; l >>= 1 )
	{
		n += 1;
	}
	return n;
}

// The sign of a / (w 2^16) - m for a >= 0, w > 0 and m a float's midpoint with a neighbour (a normal double whose
// significand has at most 26 bits): m = K 2^t with K odd, so the comparison is a against w K 2^(t + 16), shifted on
// whichever side keeps both below 2^101 when m is near a / (w 2^16), as it is here. A shift that would pass 2^127 says
// the answer without being made (the other side is below 2^127), so the comparison is exact for any such m.
static int lpCompareToMidpoint( lpI128 a, lpI128 w, double m )
{
	uint64_t bits;
	memcpy( &bits, &m, sizeof( bits ) );
	int t = (int)( ( bits >> 52 ) & 0x7FFu ) - 1075; // m = significand 2^t
	uint64_t significand = ( bits & 0xFFFFFFFFFFFFFull ) | ( 1ull << 52 );
	while ( ( significand & 1u ) == 0 )
	{
		significand >>= 1;
		t += 1;
	}
	LP_ASSERT( significand < ( 1ull << 26 ) );
	lpI128 wk = lpI128_Mul( w, (int64_t)significand ); // < 2^75 2^26
	int s = t + 16;
	if ( s >= 0 )
	{
		if ( lpBitLength128( wk ) + s >= 128 )
		{
			return -1; // w K 2^s >= 2^127 > a
		}
		return lpI128_Compare( a, lpI128_Shl( wk, s ) );
	}
	if ( lpBitLength128( a ) - s >= 128 )
	{
		return 1; // a 2^-s >= 2^127 > w K
	}
	return lpI128_Compare( lpI128_Shl( a, -s ), wk );
}

// lpGeom_RoundToFloat with the estimate given: ratio = lpGeom_Ratio( x, w ) bit for bit, as lpRoundToGrid
static float lpRoundToFloat( const lpI128* xp, const lpI128* wp, double ratio )
{
	lpI128 x = *xp;
	lpI128 w = *wp;
	LP_ASSERT( lpI128_Sign( w ) > 0 );
	if ( lpI128_IsZero( x ) )
	{
		return 0.0f;
	}
	// lpGeom_Ratio of |x| and w, bit for bit, without making |x| or branching on the sign (as good as random): the
	// conversion is odd (lpI128_ToDouble of -x is minus that of x) and so is the division, so |x|'s ratio is the
	// magnitude of x's
	uint32_t negative = (uint32_t)( x.hi >> 63 );
	double e = fabs( ratio ) * ( 1.0 / 65536.0 );
	float f = (float)e; // the float nearest the estimate; |x| / (w 2^16) is a normal float's distance from it at most
	for ( ;; )
	{
		uint32_t bits = lpBitsOfFloat( f );
		// The midpoints with the neighbours, exact in double (26 significant bits at most)
		double lower = 0.5 * ( (double)lpFloatOfBits( bits - 1u ) + (double)f );
		double upper = 0.5 * ( (double)f + (double)lpFloatOfBits( bits + 1u ) );
		double slack = e * LP_ROUND_SLACK;
		if ( e - lower > slack && upper - e > slack ) // e - lower and upper - e are exact (Sterbenz)
		{
			break;
		}
		bool odd = ( bits & 1u ) != 0; // at a midpoint, the even significand
		lpI128 a = negative != 0 ? lpI128_Neg( x ) : x;
		int below = lpCompareToMidpoint( a, w, lower );
		if ( below < 0 || ( below == 0 && odd ) )
		{
			f = lpFloatOfBits( bits - 1u );
			continue;
		}
		int above = lpCompareToMidpoint( a, w, upper );
		if ( above > 0 || ( above == 0 && odd ) )
		{
			f = lpFloatOfBits( bits + 1u );
			continue;
		}
		break;
	}
#if defined( LP_INT128_BRANCHLESS )
	return lpFloatOfBits( lpBitsOfFloat( f ) | negative << 31 ); // -f when x < 0, without MSVC's branch
#else
	return negative != 0 ? -f : f;
#endif
}

float lpGeom_RoundToFloat( lpI128 x, lpI128 w )
{
	return lpRoundToFloat( &x, &w, lpI128_ToDouble( x ) / lpI128_ToDouble( w ) );
}

lpVec3 lpIVertex_RoundToFloat( const lpIVertex* v )
{
	double dw = lpI128_ToDouble( v->w );
	lpVec3 r;
	r.x = lpRoundToFloat( &v->x, &v->w, lpI128_ToDouble( v->x ) / dw );
	r.y = lpRoundToFloat( &v->y, &v->w, lpI128_ToDouble( v->y ) / dw );
	r.z = lpRoundToFloat( &v->z, &v->w, lpI128_ToDouble( v->z ) / dw );
	return r;
}

lpVec3 lpIVertex_RoundToFloatFrom( const lpIVertex* v, const double ratio[3] )
{
	LP_ASSERT( lpIsRatioOf( v, ratio ) );
	lpVec3 r;
	r.x = lpRoundToFloat( &v->x, &v->w, ratio[0] );
	r.y = lpRoundToFloat( &v->y, &v->w, ratio[1] );
	r.z = lpRoundToFloat( &v->z, &v->w, ratio[2] );
	return r;
}
