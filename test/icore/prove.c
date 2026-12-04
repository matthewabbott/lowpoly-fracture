// SPDX-License-Identifier: MIT
// CBMC's proofs of the integer core's helpers (docs/research/m12-integer-core.md §8): each function below is one
// proof, run by `python3 tools/kernels.py --prove` (CBMC with --signed-overflow-check, --undefined-shift-check and
// --bounds-check): no undefined behaviour on any input that meets the helper's contract (__CPROVER_assume), and the
// property stated beside it. The battery (check/battery.c) runs the same helpers on every leg; these hold for every
// input. Never compiled into the engine or the tests.
#include "icore/contact.c" // its static helpers too (lpkFloorSum, lpkSumWide)
#include "icore/narrow.c" // the narrowphase's helpers (2c)

LPK_THREAD_LOCAL uint32_t lpk_saturations;

#define ASSUME( c ) __CPROVER_assume( c ) // CBMC's built-ins
#define ASSERT( c, what ) __CPROVER_assert( c, what )

int32_t nondet_int32( void );
uint32_t nondet_uint32( void );
uint64_t nondet_uint64( void );

static int32_t AnyValue( void ) // the subset's values: +-(2^31 - 1)
{
	int32_t x = nondet_int32();
	ASSUME( x > -2147483647 - 1 );
	return x;
}

// lpkMas rounds to nearest, halves away from zero, and is symmetric: for the exact sum x, |result| = (|x| + 2^(sh-1))
// >> sh (sh > 0), saturated. Shown on sums of products by 1 and by 2^30 (to 2^62: CBMC cannot afford two general
// products compared), and free of undefined behaviour on one product of any two values and on three of values to 2^30
static void MasRounds( int32_t a, int32_t b, int32_t c, int32_t d, int32_t sh )
{
	int64_t x = (int64_t)b * a + (int64_t)d * c;
	int32_t r = lpkSum2( a, b, c, d, sh );
	int64_t m = x < 0 ? -x : x;
	int64_t want = sh == 0 ? m : ( m + ( (int64_t)1 << ( sh - 1 ) ) ) >> sh;
	want = want > 2147483647 ? 2147483647 : want;
	ASSERT( r == ( x < 0 ? -want : want ), "rounded half away from zero, saturated" );
}

void ProveMas( void )
{
	int32_t a = AnyValue(), b = AnyValue(), c = AnyValue(), d = AnyValue(), e = AnyValue(), f = AnyValue();
	int32_t sh = nondet_int32();
	ASSUME( sh >= 0 && sh <= 62 );
	MasRounds( 1, b, 1, d, sh );
	MasRounds( 1 << 30, b, 1 << 30, d, sh );
	(void)lpkMul( a, b, sh );
	ASSUME( a > -( 1 << 30 ) && a < 1 << 30 && b > -( 1 << 30 ) && b < 1 << 30 && c > -( 1 << 30 ) && c < 1 << 30 );
	ASSUME( d > -( 1 << 30 ) && d < 1 << 30 && e > -( 1 << 30 ) && e < 1 << 30 && f > -( 1 << 30 ) && f < 1 << 30 );
	(void)lpkSum3( a, b, c, d, e, f, sh );
}

// lpkAddSat and lpkSubSat: the exact sum, saturated
void ProveAddSat( void )
{
	int32_t a = AnyValue(), b = AnyValue();
	int64_t s = (int64_t)a + b, t = (int64_t)a - b;
	s = s > 2147483647 ? 2147483647 : s < -2147483647 ? -2147483647 : s;
	t = t > 2147483647 ? 2147483647 : t < -2147483647 ? -2147483647 : t;
	ASSERT( lpkAddSat( a, b ) == s && lpkSubSat( a, b ) == t, "the exact sum, saturated" );
}

// lpkRescale: no undefined behaviour for sh in [-30, 62]
void ProveRescale( void )
{
	int32_t x = AnyValue(), sh = nondet_int32();
	ASSUME( sh >= -30 && sh <= 62 );
	(void)lpkRescale( x, sh );
}

// lpkClz: the leading zeros
void ProveClz( void )
{
	uint32_t x = nondet_uint32();
	int32_t n = lpkClz( x );
	ASSERT( n >= 0 && n <= 32, "in range" );
	ASSERT( n == 32 ? x == 0u : ( x >> ( 31 - n ) ) == 1u, "the highest set bit is at 31 - n" );
}

// lpkDivQ31: no undefined behaviour for any n, d and k in [0, 32]; the sign of n / d; and exact (saturated) when d is a
// power of two. Exactness against C's division on other divisors is the battery's (CBMC cannot afford it)
void ProveDivQ31( void )
{
	int32_t n = AnyValue(), d = AnyValue(), k = nondet_int32(), j = nondet_int32();
	ASSUME( k >= 0 && k <= 32 && j >= 0 && j <= 30 );
	int32_t q = lpkDivQ31( n, d, k );
	ASSERT( q == 0 || ( q < 0 ) == ( ( n < 0 ) != ( d < 0 ) ), "the sign of n / d" );
	int64_t w = ( (int64_t)( n < 0 ? -n : n ) << k ) >> j;
	w = w > 2147483647 ? 2147483647 : w;
	ASSERT( lpkDivQ31( n, 1 << j, k ) == ( n < 0 ? -w : w ), "exact on powers of two" );
}

// lpkDivClamp: no undefined behaviour for lim > 0; +-lim for d = 0
void ProveDivClamp( void )
{
	int32_t n = AnyValue(), d = AnyValue(), k = nondet_int32(), lim = nondet_int32();
	ASSUME( k >= 0 && k <= 32 && lim > 0 );
	int32_t q = lpkDivClamp( n, d, k, lim );
	ASSERT( d != 0 || n == 0 || q == ( n < 0 ? -lim : lim ), "+-lim for d = 0" );
}

// lpkRsqrt: no undefined behaviour for even su in [0, 60] and sy in [0, 40]; never negative
void ProveRsqrt( void )
{
	int32_t u = AnyValue(), su = nondet_int32(), sy = nondet_int32();
	ASSUME( su >= 0 && su <= 60 && ( su & 1 ) == 0 && sy >= 0 && sy <= 40 );
	ASSERT( lpkRsqrt( u, su, sy ) >= 0, "never negative" );
}

// lpkSqrt: no undefined behaviour for even sx in [0, 56]; lpkRecipE: a mantissa in [2^29, 2^30] for k > 0
void ProveSqrtRecipE( void )
{
	int32_t x = AnyValue(), sx = nondet_int32(), ek = nondet_int32();
	ASSUME( sx >= 0 && sx <= 56 && ( sx & 1 ) == 0 && ek >= 0 && ek <= 40 );
	(void)lpkSqrt( x, sx );
	lpkMantissa m = lpkRecipE( x, ek );
	ASSERT( x <= 0 || ( m.m >= ( 1 << 29 ) && m.m <= ( 1 << 30 ) ), "a mantissa in [2^29, 2^30]" );
}

// lpkIsqrt64: the floor of the square root, below 2^ISQRT_BITS (CBMC cannot afford the squares beyond: the battery
// checks the rest, squares and their neighbours among them); unsigned, so no undefined behaviour anywhere
#define ISQRT_BITS 30
void ProveIsqrt64( void )
{
	uint64_t x = nondet_uint64();
	ASSUME( x < (uint64_t)1 << ISQRT_BITS );
	uint32_t r = lpkIsqrt64( x );
	ASSERT( r < 1u << ( ISQRT_BITS / 2 ), "below 2^(ISQRT_BITS / 2)" );
	uint64_t s = r & ( ( 1u << ( ISQRT_BITS / 2 ) ) - 1u ); // r itself (above), in a multiplier CBMC can afford
	uint64_t r2 = s * s;
	ASSERT( r2 <= x && r2 + 2u * s + 1u > x, "the floor of sqrt(x)" );
}

// lpkDiscScale: no undefined behaviour for m >= 0; 1 for a zero (x, y). Its range [0, 1] is the battery's (CBMC takes
// over twenty minutes on it)
void ProveDiscScale( void )
{
	int32_t x = AnyValue(), y = AnyValue(), m = AnyValue();
	ASSUME( m >= 0 );
	int32_t s = lpkDiscScale( x, y, m, 1 << 30 );
	ASSERT( x != 0 || y != 0 || s == 1 << 30, "1 for a zero (x, y)" );
}

// lpkAtan2: no undefined behaviour; the angle within [-pi, pi] (Q2.29)
void ProveAtan2( void )
{
	int32_t y = AnyValue(), x = AnyValue();
	int32_t a = lpkAtan2( y, x );
	ASSERT( a >= -1686629713 && a <= 1686629713, "within [-pi, pi]" );
}

// lpkQuatNormalize: no undefined behaviour for components below sqrt(2) (a box around its contract, |q|^2 < 2)
static int32_t QuatComponent( void )
{
	int32_t c = nondet_int32();
	ASSUME( c > -1518500250 && c < 1518500250 ); // sqrt(2) in Q1.30
	return c;
}

void ProveQuatNormalize( void )
{
	int32_t x = QuatComponent(), y = QuatComponent(), z = QuatComponent(), s = QuatComponent();
	(void)lpkQuatNormalize( lpkQ4Make( x, y, z, s ) );
}

// lpkPosDeltaAxis: antisymmetric, and no undefined behaviour, for positions within +-2^29 m
void ProvePosDelta( void )
{
	int64_t a = (int64_t)nondet_uint64(), b = (int64_t)nondet_uint64();
	ASSUME( a < ( (int64_t)1 << 61 ) && a > -( (int64_t)1 << 61 ) ); // within +-2^29 m
	ASSUME( b < ( (int64_t)1 << 61 ) && b > -( (int64_t)1 << 61 ) );
	ASSERT( lpkPosDeltaAxis( a, b ) == -lpkPosDeltaAxis( b, a ), "a - b is -(b - a)" );
}

// The helpers below were unproved through step 1 (§8): every one that adds, multiplies or shifts

// A component of a unit quaternion or vector in Q1.30, a little past 1 (rounding)
static int32_t UnitComponent( void )
{
	int32_t c = nondet_int32();
	ASSUME( c >= -( ( 1 << 30 ) + 1024 ) && c <= ( 1 << 30 ) + 1024 );
	return c;
}

static int64_t Square( int32_t c )
{
	return (int64_t)c * c;
}

static lpkQ4 UnitQuat( void ) // |q|^2 within 2^-26 of 1, as lpkQuatNormalize leaves it
{
	lpkQ4 q = lpkQ4Make( UnitComponent(), UnitComponent(), UnitComponent(), UnitComponent() );
	int64_t n = Square( q.x ) + Square( q.y ) + Square( q.z ) + Square( q.s );
	ASSUME( n >= ( (int64_t)1 << 60 ) - ( (int64_t)1 << 34 ) && n <= ( (int64_t)1 << 60 ) + ( (int64_t)1 << 34 ) );
	return q;
}

// lpkRotate and lpkInvRotate: no undefined behaviour turning the unit axes +-2^30 by any unit quaternion (Bound's use,
// where t + t overflowed before da21d9f). Weaker than its contract, |v| <= 2^30 in any direction: CBMC did not finish
// that in 25 minutes (a product of two free values compared with another); the battery's rotate covers it (§8)
void ProveRotate( void )
{
	lpkQ4 q = UnitQuat();
	int32_t k = nondet_int32(), one = nondet_int32();
	ASSUME( k >= 0 && k <= 2 && ( one == 1 << 30 || one == -( 1 << 30 ) ) );
	lpkV3 v = lpkV3Make( k == 0 ? one : 0, k == 1 ? one : 0, k == 2 ? one : 0 );
	(void)lpkRotate( q, v );
	(void)lpkInvRotate( q, v );
}

// The general rotation, slow (Kissat: kernels.py --prove --slow --sat kissat; times in §8): no undefined behaviour for
// a unit quaternion and |v|^2 <= 2^60 (proved: every exact axis and point; not lpkUnit3's units, up to 2^60 + 2^33.6)
void ProveRotate60( void ) // slow
{
	lpkQ4 q = UnitQuat();
	lpkV3 v = lpkV3Make( UnitComponent(), UnitComponent(), UnitComponent() );
	ASSUME( Square( v.x ) + Square( v.y ) + Square( v.z ) <= (int64_t)1 << 60 );
	(void)lpkRotate( q, v );
	(void)lpkInvRotate( q, v );
}

// The same at |v|^2 <= 2^61, which would cover every call site (§8). UNPROVED: Kissat's 2 hours ran out (§8)
void ProveRotate61( void ) // slow
{
	lpkQ4 q = UnitQuat();
	int32_t l = 1518500249; // floor( 2^30.5 )
	lpkV3 v = lpkV3Make( nondet_int32(), nondet_int32(), nondet_int32() );
	ASSUME( v.x >= -l && v.x <= l && v.y >= -l && v.y <= l && v.z >= -l && v.z <= l );
	ASSUME( Square( v.x ) + Square( v.y ) + Square( v.z ) <= (int64_t)1 << 61 );
	(void)lpkRotate( q, v );
	(void)lpkInvRotate( q, v );
}

// A unit turned stays one: |v|^2 <= 2^60 + 2^36 (lpkUnit3's, test/icore/unit3bound.c) gives |r|^2 <= 2^61, so a
// normal turned to the world can be turned again (contact.c's delta frames). UNPROVED: Kissat's 2 hours ran out (§8)
void ProveRotateOut( void ) // slow
{
	lpkQ4 q = UnitQuat();
	lpkV3 v = lpkV3Make( UnitComponent(), UnitComponent(), UnitComponent() );
	ASSUME( Square( v.x ) + Square( v.y ) + Square( v.z ) <= ( (int64_t)1 << 60 ) + ( (int64_t)1 << 36 ) );
	lpkV3 r = lpkRotate( q, v ), s = lpkInvRotate( q, v );
	ASSERT( (uint64_t)Square( r.x ) + (uint64_t)Square( r.y ) + (uint64_t)Square( r.z ) <= 1ull << 61, "|r|^2 <= 2^61" );
	ASSERT( (uint64_t)Square( s.x ) + (uint64_t)Square( s.y ) + (uint64_t)Square( s.z ) <= 1ull << 61, "|s|^2 <= 2^61" );
}

// lpkQuatMul: no undefined behaviour for two unit quaternions
void ProveQuatMul( void )
{
	lpkQ4 a = UnitQuat(), b = UnitQuat();
	(void)lpkQuatMul( a, b );
}

// The vector helpers on components below 2^30 (lpkMas's contract: partial sums below 2^62), lpkMulAddSV and
// lpkMulSubSV with sh >= 30 (s b below 2^30, so a + s b below 2^31)
void ProveVectors( void )
{
	int32_t sh = nondet_int32(), s = nondet_int32();
	ASSUME( sh >= 30 && sh <= 62 && s > -( 1 << 30 ) && s < 1 << 30 );
	lpkV3 a = lpkV3Make( nondet_int32(), nondet_int32(), nondet_int32() ), b = a;
	b = lpkV3Make( nondet_int32(), nondet_int32(), nondet_int32() );
	ASSUME( a.x > -( 1 << 30 ) && a.x < 1 << 30 && a.y > -( 1 << 30 ) && a.y < 1 << 30 && a.z > -( 1 << 30 ) );
	ASSUME( a.z < 1 << 30 && b.x > -( 1 << 30 ) && b.x < 1 << 30 && b.y > -( 1 << 30 ) && b.y < 1 << 30 );
	ASSUME( b.z > -( 1 << 30 ) && b.z < 1 << 30 );
	lpkSym3 m = { a.x, a.y, a.z, b.x, b.y, b.z };
	(void)lpkAdd3( a, b );
	(void)lpkSub3( a, b );
	(void)lpkMulAddSV( a, s, b, sh );
	(void)lpkMulSubSV( a, s, b, sh );
	(void)lpkDot3( a, b, sh );
	(void)lpkCross3( a, b, sh );
	(void)lpkMulSym( m, a, sh );
}

// lpkLeverMass (§2), its dot: for a lever below 2^29 units (any e_r to 4: 512 m) and u = invI r >> 29 below 2^30
// (argued, §8), at any shift, the lever mass is below 2^30 and nothing saturates whenever the exact dot is below
// 2^(sh + 30) less half a unit: the bound a body's lever bits keep at eK (iworld.c's eL: the lever mass at most
// 2^(7 + eL) inverse masses, the inverse mass below 2^(23 - eL) at eK)
void ProveLeverMass( void )
{
	lpkV3 r = lpkV3Make( nondet_int32(), nondet_int32(), nondet_int32() );
	ASSUME( r.x > -( 1 << 29 ) && r.x < 1 << 29 && r.y > -( 1 << 29 ) && r.y < 1 << 29 && r.z > -( 1 << 29 ) );
	ASSUME( r.z < 1 << 29 );
	lpkV3 u = lpkV3Make( AnyValue(), AnyValue(), AnyValue() );
	ASSUME( lpkAbs( u.x ) < 1 << 30 && lpkAbs( u.y ) < 1 << 30 && lpkAbs( u.z ) < 1 << 30 );
	int32_t sh = nondet_int32();
	ASSUME( sh >= 1 && sh <= 62 );
	int64_t x = (int64_t)r.x * u.x + (int64_t)r.y * u.y + (int64_t)r.z * u.z;
	ASSUME( sh >= 31 || ( x < 0 ? -x : x ) < ( (int64_t)1 << ( sh + 30 ) ) - ( (int64_t)1 << ( sh - 1 ) ) );
	lpk_saturations = 0u;
	int32_t k = lpkDot3( r, u, sh );
	ASSERT( lpk_saturations == 0u && k > -( 1 << 30 ) && k < 1 << 30, "the lever mass below 2^30, unsaturated" );
}

// lpkUnit3 and lpkLen3: an axis at any power of two is its own unit, exactly. Weaker than no undefined behaviour on
// any vector, which CBMC did not finish in 25 minutes; the battery's unit3/len3 covers it, components above -2^31 (§8)
void ProveUnit3( void )
{
	int32_t j = nondet_int32(), k = nondet_int32(), g = nondet_int32();
	ASSUME( j >= 0 && j <= 30 && k >= 0 && k <= 2 && ( g == 1 || g == -1 ) );
	int32_t x = g * ( 1 << j );
	lpkV3 a = lpkV3Make( k == 0 ? x : 0, k == 1 ? x : 0, k == 2 ? x : 0 );
	lpkV3 u = lpkUnit3( a );
	ASSERT( u.x + u.y + u.z == g * ( 1 << 30 ), "an axis is its own unit" );
	ASSERT( lpkLen3( a ) == g * x, "and its length" );
}

// lpkFloorTerm, a share's term (§5): no undefined behaviour for any sum and shift, and the term within +-( 2^47 - 1 )
void ProveFloorTerm( void )
{
	int64_t r = lpkFloorTerm( (int64_t)nondet_uint64(), nondet_int32() );
	ASSERT( r >= -( ( (int64_t)1 << 47 ) - 1 ) && r <= ( (int64_t)1 << 47 ) - 1, "a term within 2^47 - 1" );
}

// lpkFloorSum, the whole term: no undefined behaviour for any b, d, f and |a| + |c| + |e| < 2^32 (a mass mantissa
// alone, or a row of the world inverse inertia, §8), at any shift; the term within +-( 2^47 - 1 ). Slow: three
// products of free values summed
void ProveFloorSum( void ) // slow
{
	int32_t a = AnyValue(), b = AnyValue(), c = AnyValue(), d = AnyValue(), e = AnyValue(), f = AnyValue();
	int32_t sh = nondet_int32();
	ASSUME( (int64_t)lpkAbs( a ) + lpkAbs( c ) + lpkAbs( e ) < ( (int64_t)1 << 32 ) );
	int64_t r = lpkFloorSum( a, b, c, d, e, f, sh );
	ASSERT( r >= -( ( (int64_t)1 << 47 ) - 1 ) && r <= ( (int64_t)1 << 47 ) - 1, "a term within 2^47 - 1" );
}

// A hub's gather (lpkGatherHubs: at most LPK_GATHER_MAX terms, its loop's bound and iworld.c's cap a colour), by
// induction: k terms of at most 2^47 - 1 sum within k ( 2^47 - 1 ), so the wrapping sum never wraps and 4,096 stay
// below 2^59; and the sum's rounding has no undefined behaviour
void ProveGatherSum( void )
{
	int64_t most = ( (int64_t)1 << 47 ) - 1, k = (int64_t)nondet_uint32();
	ASSUME( k < LPK_GATHER_MAX );
	lpkWide3 s, t;
	s.x = (int64_t)nondet_uint64();
	s.y = s.x;
	s.z = s.x;
	t.x = (int64_t)nondet_uint64();
	t.y = t.x;
	t.z = t.x;
	ASSUME( s.x >= -k * most && s.x <= k * most && t.x >= -most && t.x <= most );
	lpkWide3 r = lpkSumWide( s, t );
	ASSERT( r.x >= -( k + 1 ) * most && r.x <= ( k + 1 ) * most, "k + 1 terms within ( k + 1 ) ( 2^47 - 1 )" );
	ASSERT( ( k + 1 ) * most < (int64_t)1 << 59, "below 2^59" );
	(void)lpkRoundWide( r.x );
}

// lpkUnit3 on any vector: no undefined behaviour, slow (Kissat: seconds; MiniSat did not finish in 25 minutes)
void ProveUnit3Free( void ) // slow
{
	lpkV3 a = lpkV3Make( AnyValue(), AnyValue(), AnyValue() );
	(void)lpkUnit3( a );
}

// The rest on any input their contracts allow: no undefined behaviour (the 64-bit and hash helpers are unsigned)
void ProveSmall( void )
{
	int32_t a = AnyValue(), b = AnyValue(), k = nondet_int32(), sd = nondet_int32(), sr = nondet_int32();
	ASSUME( k >= 0 && k <= 63 && sd >= 0 && sd <= 62 && sr >= 0 && sr <= 62 );
	ASSUME( sr + sd - 30 >= 0 && sr + sd - 30 <= 32 );
	int64_t p = (int64_t)nondet_uint64(), r = (int64_t)nondet_uint64();
	(void)lpkMsb( a );
	(void)lpkShiftOf( a );
	(void)lpkClamp( a, lpkMin( a, b ), lpkMax( a, b ) );
	(void)lpkRecip( b, sd, sr );
	(void)lpkShl64( p, k );
	(void)lpkPosAdd( ( lpkPos3 ){ p, r, p }, lpkV3Make( a, b, a ) );
	(void)lpkPosDelta( ( lpkPos3 ){ p, r, p }, ( lpkPos3 ){ r, p, r } );
	(void)lpkGridSpan( p, a, b );
	(void)lpkHashEnd( lpkHashWord( lpkHashStart( nondet_uint32(), nondet_uint32() ), nondet_uint32() ) );
}

// The narrowphase's helpers (2c, narrow.c), each free of UB on what its callers give it (§8): the bias, the support
// key's truncation, the plane area and the matrix of a unit quaternion; the bias and the truncation with their property
void ProveNarrow( void )
{
	int64_t x = (int64_t)nondet_uint64();
	int64_t r = lpkBias( x );
	ASSUME( x > INT64_MIN );
	ASSERT( lpkBias( -x ) == -r, "the bias is odd" );
	ASSERT( x < 0 || ( r <= x && r >= x - ( x >> 4 ) ), "0.95 x within x / 16 of x, never past it" );
	int32_t k = AnyValue();
	int32_t t = lpkTrunc17( k );
	ASSERT( k <= 0 ? t == k : t <= k && k - t <= ( k >> 16 ), "the lowest bits cleared: 17 kept" );
	(void)lpkArea( AnyValue(), AnyValue(), AnyValue(), AnyValue(), AnyValue(), AnyValue() );
	(void)lpkDeltaAt( (int64_t)nondet_uint64(), (int64_t)nondet_uint64(), 10 + (int32_t)( nondet_uint32() % 5u ) );
	(void)lpkFlipPair( nondet_uint32() );
	lpkV3 a = lpkV3Make( AnyValue(), AnyValue(), AnyValue() );
	(void)lpkMid3( a, lpkNeg3( a ) );
	(void)lpkRescale3( a, nondet_int32() % 31 );
}

// lpkMatrix of a unit quaternion (its components within 2^30 + 1024) and lpkArcCanReach on dots of unit vectors:
// free of UB, and the arc's sum within int64 without wrapping (§8)
void ProveNarrowUnit( void )
{
	lpkQ4 q = lpkQ4Make( UnitComponent(), UnitComponent(), UnitComponent(), UnitComponent() );
	(void)lpkMatrix( q );
	int32_t a = UnitComponent(), b = UnitComponent(), c = UnitComponent();
	(void)lpkArcCanReach( a, b, c, AnyValue(), AnyValue() );
	int64_t sq = (int64_t)( (uint64_t)( (int64_t)a * a ) + (uint64_t)( (int64_t)b * b ) );
	ASSERT( sq >= 0 && sq < (int64_t)1 << 62, "a^2 + b^2 below 2^62" );
}

// The hull sweep's arithmetic (narrow.c, §8): a unit-ish axis against points below 2^30 projects within 2^62 exactly,
// so a gap (one projection less another) never wraps; the turn's bound from a unit rotation's chord (c^2 <= 2^61 + a
// rounding's 2^33) and a reach below 2^28 stays below 2^31 with its two round-ups
void ProveSweep( void )
{
	lpkV3 n = lpkV3Make( UnitComponent(), UnitComponent(), UnitComponent() );
	int32_t px = nondet_int32(), py = nondet_int32(), pz = nondet_int32();
	ASSUME( px > -( 1 << 30 ) && px < 1 << 30 && py > -( 1 << 30 ) && py < 1 << 30 && pz > -( 1 << 30 ) && pz < 1 << 30 );
	int64_t x = lpkDot64( n, lpkV3Make( px, py, pz ) );
	ASSERT( x > -( (int64_t)1 << 62 ) && x < (int64_t)1 << 62, "a projection within 2^62: a gap within 2^63" );
	int64_t c2 = (int64_t)nondet_uint64();
	ASSUME( c2 >= 0 && c2 <= ( (int64_t)1 << 61 ) + ( (int64_t)1 << 33 ) );
	int32_t c = (int32_t)lpkIsqrt64( (uint64_t)c2 ) + 1;
	int32_t r = nondet_int32();
	ASSUME( r >= 0 && r < 1 << 28 );
	int32_t turn = lpkSat32( lpkAsr64( lpkMulWide( r, c ), LPK_S_Q ) ) + 1;
	int32_t more = lpkSat32( lpkAsr64( lpkMulWide( turn, (int32_t)lpkAsr64( c2, 32 ) ), LPK_S_Q ) ) + 1;
	ASSERT( turn > 0 && more > 0 && (int64_t)turn + more < (int64_t)1 << 30, "the turn's bound within 2^30" );
}

// nlerp between unit quaternions at t in [0, 1]: free of undefined behaviour (its lerp saturates where it must)
void ProveSweepLerp( void )
{
	int32_t t = nondet_int32();
	ASSUME( t >= 0 && t <= 1 << 30 );
	(void)lpkNLerp( UnitQuat(), UnitQuat(), t );
}

// Ghost edges (narrow.c, §8): a patch's planes against a point below 2^30 P units and a unit-ish normal, each dot
// within 2^62 and the offset's product within 2^61, so the plane distance never wraps (lpkGhost on a patch of a face
// and two sides, any face rule, any e_r and e_p); the frame back to B's free of UB
static lpkHullFace AnyPlane( void )
{
	lpkHullFace h;
	h.normal = lpkV3Make( UnitComponent(), UnitComponent(), UnitComponent() );
	h.offset = AnyValue();
	h.edge = nondet_uint32();
	return h;
}

static lpkV3 PointBelow30( void )
{
	int32_t x = nondet_int32(), y = nondet_int32(), z = nondet_int32();
	ASSUME( x > -( 1 << 30 ) && x < 1 << 30 && y > -( 1 << 30 ) && y < 1 << 30 && z > -( 1 << 30 ) && z < 1 << 30 );
	return lpkV3Make( x, y, z );
}

void ProveGhost( void )
{
	lpkHullFace planes[3] = { AnyPlane(), AnyPlane(), AnyPlane() };
	lpkCollideArgs args = { 0 };
	args.patches = planes;
	const lpkCollideArgs* lpkArgs = &args;
	lpkShape s = { 0 };
	s.eR = (int32_t)( nondet_uint32() % 5u );
	s.patchCount = 3u;
	int32_t band = nondet_int32();
	ASSUME( band >= 0 );
	(void)lpkGhost( LPK_ARGS_PASS s, PointBelow30(), lpkV3Make( UnitComponent(), UnitComponent(), UnitComponent() ),
					nondet_uint32(), s.eR + 2 + (int32_t)( nondet_uint32() % 3u ), band );
	lpkFrame f;
	f.r = lpkMatrix( UnitQuat() );
	f.t = lpkV3Make( AnyValue(), AnyValue(), AnyValue() );
	(void)lpkToFrame( lpkInvert( f ), PointBelow30() );
}

// lpkUnghost keeps m's points in order and adds none (a patch of a face and one side, a face to pick from), the other
// body a ball (lpkReach in it free of UB for any frame, its centre below 2^30)
void ProveUnghost( void )
{
	lpkHullFace planes[2] = { AnyPlane(), AnyPlane() }, faces[1] = { AnyPlane() };
	lpkCollideArgs args = { 0 };
	args.patches = planes;
	args.faces = faces;
	const lpkCollideArgs* lpkArgs = &args;
	lpkShape s = { 0 };
	s.patchCount = 2u;
	s.faceCount = 1u;
	lpkLocal m = lpkNoLocal();
	m.count = nondet_uint32() % 5u;
	for ( uint32_t k = 0u; k < 4u; ++k )
	{
		m.point[k] = PointBelow30();
		m.id[k] = k;
	}
	lpkFrame none;
	none.r = lpkMatrix( lpkQ4Make( 0, 0, 0, 1 << 30 ) );
	none.t = lpkV3Make( 0, 0, 0 );
	uint32_t face = nondet_uint32() % 3u;
	face = face == 2u ? LPK_HULL_FACES + 1u : ( face == 1u ? LPK_HULL_FACES : 0u );
	lpkV3 n = lpkV3Make( UnitComponent(), UnitComponent(), UnitComponent() );
	lpkShape o = { 0 }; // a ball: its reach any value as the points go (a hull's is ProveReach's)
	o.type = LPK_SHAPE_SPHERE;
	lpkFrame fo;
	fo.r = lpkMatrix( UnitQuat() );
	fo.t = PointBelow30();
	int32_t rad = nondet_int32();
	ASSUME( rad >= 0 && rad < 1 << 30 );
	lpkLocal r = lpkUnghost( LPK_ARGS_PASS m, s, none, false, n, face, 2, nondet_int32() & 0x7fffffff, o, fo, rad );
	ASSERT( r.count <= m.count, "no point added" );
	for ( uint32_t k = 1u; k < 4u; ++k )
	{
		ASSERT( k >= r.count || r.id[k - 1u] < r.id[k], "in order" );
	}
}

// lpkReach's sums never wrap (narrow.c, §8): ProveReach runs lpkReach (free of UB, in bounds) and, beside it, the
// same sums from the same lpkMulWide products in plain 64-bit arithmetic, which --signed-overflow-check asserts never
// overflow: a flat side's unit-ish normal and any offset, the other body a ball (radius below 2^30) or a hull's vertex,
// its centre or the vertex below 2^30 P units an axis (lpkGhost's contract, points below 2^30; lpkCollide refuses a
// pair 2^29 apart, narrow.c:1395, inside it), any e_r and e_p. Assumed: the side's normal in o's frame unit-ish
// (|d| <= 2^30 + 1024, as a rotation leaves it). Not proved: that lpkReach's result equals these sums
// (ProveReachEqual timed out, §14); that rests on review, TestIworldGhostReach and its mutants. Its proof mutant (any
// int32 coordinates) finds the wrap: past 2^30, not below
static int64_t Dot64Plain( lpkV3 a, lpkV3 b )
{
	return lpkMulWide( a.x, b.x ) + lpkMulWide( a.y, b.y ) + lpkMulWide( a.z, b.z );
}

static lpkV3 Unitish( void )
{
	int32_t x = UnitComponent();
	int32_t y = UnitComponent();
	int32_t z = UnitComponent();
	return lpkV3Make( x, y, z );
}

void ProveReach( void )
{
	lpkHullFace planes[2];
	planes[0] = AnyPlane(); // one draw a statement
	planes[1] = AnyPlane();
	planes[0].edge = 1u; // a patch of one side, flat
	planes[1].edge = 1u + nondet_uint32() % 255u;
	lpkHullVertex vertex[1];
	int32_t vx = nondet_int32();
	int32_t vy = nondet_int32();
	int32_t vz = nondet_int32();
	vertex[0].p = lpkV3Make( vx, vy, vz );
	vertex[0].edge = 0u;
	lpkCollideArgs args = { 0 };
	args.patches = planes;
	args.vertices = vertex;
	const lpkCollideArgs* lpkArgs = &args;
	lpkShape s = { 0 };
	s.eR = (int32_t)( nondet_uint32() % 5u );
	s.patchCount = 2u;
	int32_t ep = s.eR + 2 + (int32_t)( nondet_uint32() % 3u );
	lpkShape o = { 0 };
	o.type = nondet_uint32() % 2u == 0u ? LPK_SHAPE_SPHERE : LPK_SHAPE_HULL;
	o.vertexCount = 1u;
	o.eR = ep - 2 - (int32_t)( nondet_uint32() % 3u );
	lpkV3 v = lpkVertex( LPK_ARGS_PASS o, 0u, ep );
	ASSUME( v.x > -( 1 << 30 ) && v.x < 1 << 30 && v.y > -( 1 << 30 ) && v.y < 1 << 30 && v.z > -( 1 << 30 ) &&
			v.z < 1 << 30 );
	lpkFrame fo;
	fo.r.c0 = Unitish();
	fo.r.c1 = Unitish();
	fo.r.c2 = Unitish();
	fo.t = PointBelow30();
	int32_t rad = nondet_int32();
	ASSUME( rad >= 0 && rad < 1 << 30 );
	lpkV3 n = planes[1].normal;
	lpkV3 d = lpkMulTV( fo.r, n ); // the normal in o's frame: unit-ish, as a rotation leaves it
	ASSUME( lpkAbs( d.x ) <= ( 1 << 30 ) + 1024 && lpkAbs( d.y ) <= ( 1 << 30 ) + 1024 &&
			lpkAbs( d.z ) <= ( 1 << 30 ) + 1024 );
	(void)lpkReach( LPK_ARGS_PASS s, 0u, o, fo, rad, ep );
	int64_t lo = o.type == LPK_SHAPE_SPHERE ? Dot64Plain( n, fo.t ) - lpkMulWide( rad, LPK_ONE ) :
											  Dot64Plain( d, v ) + Dot64Plain( n, fo.t );
	int64_t depth = lpkMulWide( lpkRescale( planes[1].offset, ep - s.eR ), LPK_ONE ) - lo; // no overflow: no wrap
	(void)depth;
}

// Step 3's helpers (3a), free of UB on any input: lpkSolve3 and lpkInvSym3 (k within +-2^7), lpkTwist (within [-pi,
// pi]: twice a rounded pi / 2) and lpkClampLen3
static lpkV3 AnyVector( void )
{
	return lpkV3Make( AnyValue(), AnyValue(), AnyValue() );
}

void ProveSolve3( void )
{
	int32_t k = nondet_int32();
	ASSUME( k >= -128 && k <= 128 );
	(void)lpkSolve3( AnyVector(), AnyVector(), AnyVector(), AnyVector(), k );
	lpkSym3 a = { AnyValue(), AnyValue(), AnyValue(), AnyValue(), AnyValue(), AnyValue() };
	(void)lpkInvSym3( a, k );
}

void ProveStep3Small( void )
{
	int32_t a = lpkTwist( lpkQ4Make( AnyValue(), AnyValue(), AnyValue(), AnyValue() ) );
	ASSERT( a >= -1686629714 && a <= 1686629714, "within [-pi, pi]" );
	int32_t m = AnyValue();
	ASSUME( m >= 0 );
	(void)lpkClampLen3( AnyVector(), m );
}

// The guard on w before the gyroscopic step turns it, lpkGuardW: for any w the result meets lpkInvRotate's contract
// (|w|^2 <= 2^60, ProveRotate60's), and a w within 2^29 on each axis keeps its bits
void ProveGuardW( void )
{
	lpkV3 w = lpkV3Make( AnyValue(), AnyValue(), AnyValue() );
	lpkV3 r = lpkGuardW( w );
	ASSERT( Square( r.x ) + Square( r.y ) + Square( r.z ) <= (int64_t)1 << 60, "|r|^2 <= 2^60" );
	bool within = w.x >= -( 1 << 29 ) && w.x <= 1 << 29 && w.y >= -( 1 << 29 ) && w.y <= 1 << 29 &&
				  w.z >= -( 1 << 29 ) && w.z <= 1 << 29;
	ASSERT( !within || ( r.x == w.x && r.y == w.y && r.z == w.z ), "kept within" );
}

// R's rolling cap (5a2), lpkRollingCap: free of UB on any impulse, any cap >= 0 and e_P within +-2^8 (Box3D's test and
// scale with FLT_EPSILON at e_P: the 64-bit squares, the root's and eps's shifts clamped)
void ProveRollingCap( void )
{
	int32_t top = AnyValue(), e = nondet_int32();
	ASSUME( top >= 0 && e >= -256 && e <= 256 );
	(void)lpkRollingCap( AnyVector(), top, e );
}

// The gyroscopic step's J (3a), lpkGyroColumn: no saturation for any w, h in (0, 1/240 s] and a normalised inertia
// (diagonal 0 to 2^30, off-diagonals within 2^29 + 64: measured on every body, graveyard 35c29f7)
void ProveGyroColumn( void )
{
	int32_t h = nondet_int32(), c = nondet_int32(), m = ( 1 << 29 ) + 64, d = 1 << 30;
	lpkSym3 n = { AnyValue(), AnyValue(), AnyValue(), AnyValue(), AnyValue(), AnyValue() };
	ASSUME( h > 0 && h <= 17895697 && c >= 0 && c <= 2 && n.xx >= 0 && n.xx <= d && n.yy >= 0 && n.yy <= d );
	ASSUME( n.zz >= 0 && n.zz <= d && n.xy >= -m && n.xy <= m && n.xz >= -m && n.xz <= m && n.yz >= -m && n.yz <= m );
	(void)lpkGyroColumn( n, AnyVector(), h, c );
	ASSERT( lpk_saturations == 0u, "nothing saturates" );
}
