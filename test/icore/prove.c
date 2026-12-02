// SPDX-License-Identifier: MIT
// CBMC's proofs of the integer core's helpers (docs/research/m12-integer-core.md §8): each function below is one
// proof, run by `python3 tools/kernels.py --prove` (CBMC with --signed-overflow-check, --undefined-shift-check and
// --bounds-check): no undefined behaviour on any input that meets the helper's contract (__CPROVER_assume), and the
// property stated beside it. The battery (check/battery.c) runs the same helpers on every leg; these hold for every
// input. Never compiled into the engine or the tests.
#include "icore/contact.h"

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
