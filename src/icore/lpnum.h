// SPDX-License-Identifier: MIT
// lpnum.h: the integer core's arithmetic (V4: block-scaled int32), in the kernel subset (lpk.h). Taken from the GPU
// lab's toy (lab/gpu/toy/num.slang, its five gates passed on four GPUs and two compilers) with its rules: every product
// is 32 x 32 -> 64 with one shift, rounded to nearest with halves away from zero (symmetric: -x rounds to the negation
// of x's rounding), and every narrow to int32 saturates at +-(2^31 - 1) and is counted (LPK_SATURATED). Formats are
// static per quantity (LPK_S_*: bits after the binary point) or carried as exponents beside a mantissa. Not here yet:
// the narrowphase's frames (step 2c) and the joints' helpers (step 3).
//
// The exact helpers (lpkDivQ31, lpkIsqrt64) give the mathematical result; the others are fixed sequences of rounded
// products, the same bits everywhere. Their inputs' contracts are in the comments; tools/kernels.py --prove checks the
// helpers under them with CBMC (test/icore/prove.c), and the battery (check/battery.c) runs them on every leg.
#ifndef LPNUM_H
#define LPNUM_H

#include "lpk.h"

#define LPK_S_Q 30	// unit vectors, quaternions, rotation matrices, dimensionless scales: Q1.30
#define LPK_S_R 24	// points and anchors at e_r = 0: Q8.24 (+-128 m); at e_r, Q8.24 x 2^e_r
#define LPK_S_S 22	// separations: Q9.22
#define LPK_S_V 22	// linear velocity: Q9.22 (+-512 m/s)
#define LPK_S_W 20	// angular velocity: Q11.20 (+-2048 rad/s)
#define LPK_S_DP 26 // position change over a step: Q5.26 (+-32 m)
#define LPK_S_P 32	// positions: int64 Q32.32
#define LPK_S_IH 8	// 1/h: Q23.8
#define LPK_S_BR 24 // bias rates (1/s): Q8.24
#define LPK_S_A 29	// angles: Q2.29 (+-4 rad)
#define LPK_S_G 10	// the broadphase grid: 2^-10 m

#define LPK_MAX32 2147483647

LPK_STRUCT( lpkV3 )
{
	int32_t x;
	int32_t y;
	int32_t z;
};

LPK_STRUCT( lpkQ4 )
{
	int32_t x;
	int32_t y;
	int32_t z;
	int32_t s;
};

LPK_STRUCT( lpkSym3 )
{
	int32_t xx;
	int32_t xy;
	int32_t xz;
	int32_t yy;
	int32_t yz;
	int32_t zz;
};

// A position: Q32.32 per axis
LPK_STRUCT( lpkPos3 )
{
	int64_t x;
	int64_t y;
	int64_t z;
};

// A mantissa and its exponent: the value is m 2^-e
LPK_STRUCT( lpkMantissa )
{
	int32_t m;
	int32_t e;
};

// Cells [lo, hi] of the broadphase grid on one axis
LPK_STRUCT( lpkSpan )
{
	int32_t lo;
	int32_t hi;
};

// Two 32-bit murmur3 lanes: one 64-bit element hash
LPK_STRUCT( lpkH2 )
{
	uint32_t a;
	uint32_t b;
};

// =====================================================================================================================
// Products, sums and format changes
// =====================================================================================================================

// y narrowed to int32: beyond +-(2^31 - 1) saturated and counted
LPK_FN int32_t lpkSat32( int64_t y )
{
	int32_t r = 0;
	if ( y > LPK_MAX32 || y < -LPK_MAX32 )
	{
		LPK_SATURATED();
		r = y > 0 ? LPK_MAX32 : -LPK_MAX32;
	}
	else
	{
		r = (int32_t)y;
	}
	return r;
}

// The one helper with products inside: a b + c d + e f, shifted by sh in [0, 62] and rounded to nearest with halves
// away from zero, then narrowed (lpkSat32). The exact sum and every partial sum stay below 2^62 in magnitude (the
// callers' formats; every product of two int32 above -2^31 is below it). The offset is 2^(sh-1) for x >= 0 and
// 2^(sh-1) - 1 for x < 0 (0 for sh = 0): (2^sh + (x >> 63)) >> 1, no select.
LPK_FN int32_t lpkMas( int32_t a, int32_t b, int32_t c, int32_t d, int32_t e, int32_t f, int32_t sh )
{
	int64_t x = lpkMulWide( a, b ) + lpkMulWide( c, d ) + lpkMulWide( e, f );
	int64_t offset = lpkAsr64( ( (int64_t)1 << sh ) + lpkAsr64( x, 63 ), 1 );
	return lpkSat32( lpkAsr64( x + offset, sh ) );
}

LPK_FN int32_t lpkMul( int32_t a, int32_t b, int32_t sh )
{
	return lpkMas( a, b, 0, 0, 0, 0, sh );
}

LPK_FN int32_t lpkSum2( int32_t a, int32_t b, int32_t c, int32_t d, int32_t sh )
{
	return lpkMas( a, b, c, d, 0, 0, sh );
}

LPK_FN int32_t lpkDif2( int32_t a, int32_t b, int32_t c, int32_t d, int32_t sh )
{
	return lpkMas( a, b, -c, d, 0, 0, sh );
}

LPK_FN int32_t lpkSum3( int32_t a, int32_t b, int32_t c, int32_t d, int32_t e, int32_t f, int32_t sh )
{
	return lpkMas( a, b, c, d, e, f, sh );
}

// a + b and a - b, saturated and counted (an operand may itself be saturated)
LPK_FN int32_t lpkAddSat( int32_t a, int32_t b )
{
	return lpkSat32( (int64_t)a + (int64_t)b );
}

LPK_FN int32_t lpkSubSat( int32_t a, int32_t b )
{
	return lpkSat32( (int64_t)a - (int64_t)b );
}

// A format change by sh in [-30, 62] (callers clamp): sh > 0 rounds as lpkMas (0 from 32 on), sh < 0 shifts, saturating
LPK_FN int32_t lpkRescale( int32_t x, int32_t sh )
{
	int32_t s = sh < 0 ? 0 : sh;
	int32_t m = sh < 0 ? ( 1 << ( -sh ) ) : 1;
	return lpkMas( x, m, 0, 0, 0, 0, s );
}

// Wrapping sums and shifts of 64-bit values (positions; two's complement, as the GPU does)
LPK_FN int64_t lpkAddWrap64( int64_t a, int64_t b )
{
	return (int64_t)( (uint64_t)a + (uint64_t)b );
}

LPK_FN int64_t lpkSubWrap64( int64_t a, int64_t b )
{
	return (int64_t)( (uint64_t)a - (uint64_t)b );
}

LPK_FN int64_t lpkShl64( int64_t x, int32_t k )
{
	return (int64_t)( (uint64_t)x << k );
}

// =====================================================================================================================
// Bits, exponents, compares and selects
// =====================================================================================================================

// Leading zeros of a 32-bit word (32 for 0), without intrinsics
LPK_FN int32_t lpkClz( uint32_t x )
{
	int32_t n = 0;
	if ( x == 0u )
	{
		n = 32;
	}
	else
	{
		if ( ( x & 0xffff0000u ) == 0u )
		{
			n += 16;
			x = x << 16;
		}
		if ( ( x & 0xff000000u ) == 0u )
		{
			n += 8;
			x = x << 8;
		}
		if ( ( x & 0xf0000000u ) == 0u )
		{
			n += 4;
			x = x << 4;
		}
		if ( ( x & 0xc0000000u ) == 0u )
		{
			n += 2;
			x = x << 2;
		}
		if ( ( x & 0x80000000u ) == 0u )
		{
			n += 1;
		}
	}
	return n;
}

LPK_FN int32_t lpkAbs( int32_t a )
{
	return a < 0 ? -a : a;
}

LPK_FN int32_t lpkMin( int32_t a, int32_t b )
{
	return a < b ? a : b;
}

LPK_FN int32_t lpkMax( int32_t a, int32_t b )
{
	return a > b ? a : b;
}

LPK_FN int32_t lpkClamp( int32_t a, int32_t lo, int32_t hi )
{
	return a < lo ? lo : ( a > hi ? hi : a );
}

// The position of |x|'s highest set bit (-1 for 0); |x| <= 2^31 - 1
LPK_FN int32_t lpkMsb( int32_t x )
{
	return 31 - lpkClz( (uint32_t)lpkAbs( x ) );
}

// A shift for lpkMas, computed in prepare: clamped to [1, 62], counted as a saturation when it is not
LPK_FN int32_t lpkShiftOf( int32_t sh )
{
	int32_t r = sh;
	if ( sh < 1 || sh > 62 )
	{
		LPK_SATURATED();
		r = sh < 1 ? 1 : 62;
	}
	return r;
}

// =====================================================================================================================
// Division and roots
// =====================================================================================================================

// The exact quotient n 2^k / d rounded toward zero (C's integer division), for n, d in [-(2^31 - 1), 2^31 - 1] and k
// in [0, 32]. A quotient beyond +-(2^31 - 1), or d == 0 with n != 0, saturates and counts. Restoring division, one
// bit a step: N = |n| 2^k < 2^63 and the quotient below 2^31.
LPK_FN int32_t lpkDivQ31( int32_t n, int32_t d, int32_t k )
{
	uint64_t un = (uint64_t)lpkAbs( n );
	uint64_t ud = (uint64_t)lpkAbs( d );
	int32_t q = 0;
	if ( un != 0u )
	{
		// | ud >> 32, 0 in contract: the GB10 (driver 580.82.09) loses r when n and k are both constants (§14)
		uint64_t r = ( un << k ) | ( ud >> 32 );
		if ( ud == 0u || r >= ( ud << 31 ) )
		{
			LPK_SATURATED();
			q = LPK_MAX32;
		}
		else
		{
			uint32_t uq = 0u;
			for ( int32_t b = 30; b >= 0; --b )
			{
				uint64_t s = ud << b;
				if ( r >= s )
				{
					r = r - s;
					uq = uq | ( 1u << b );
				}
			}
			q = (int32_t)uq;
		}
	}
	return ( n < 0 ) != ( d < 0 ) ? -q : q;
}

// 1/d with d in format sd, the result in format sr (sr + sd - 30 in [0, 32]); saturates and counts when 1/d does not
// fit, or d == 0
LPK_FN int32_t lpkRecip( int32_t d, int32_t sd, int32_t sr )
{
	return lpkDivQ31( 1 << 30, d, sr + sd - 30 );
}

// n 2^k / d clamped to [-lim, lim] (lim > 0): |n| 2^k >= lim |d| (d == 0 among them) gives +-lim without counting, n ==
// 0 gives 0; otherwise lpkDivQ31, which then cannot saturate
LPK_FN int32_t lpkDivClamp( int32_t n, int32_t d, int32_t k, int32_t lim )
{
	uint64_t un = (uint64_t)lpkAbs( n );
	int32_t ad = lpkAbs( d );
	int32_t q = 0;
	if ( un == 0u )
	{
		q = 0;
	}
	else if ( ( un << k ) >= (uint64_t)lpkMulWide( lim, ad ) )
	{
		q = ( n < 0 ) != ( d < 0 ) ? -lim : lim;
	}
	else
	{
		q = lpkDivQ31( n, d, k );
	}
	return q;
}

// 1/sqrt(u) for u > 0 in format su (even), the result in format sy (0 for u <= 0). u is clz-normalised by an even
// shift t to x = u 2^t / 2^30 in [0.5, 2); z ~ 1/sqrt(x) in Q1.30 from the line 1.5604 - 0.4714 x (relative error below
// 13%) and four Newton steps z (3/2 - x z^2 / 2); then 1/sqrt(u 2^-su) = z 2^((t + su - 30) / 2).
LPK_FN int32_t lpkRsqrt( int32_t u, int32_t su, int32_t sy )
{
	int32_t r = 0;
	if ( u > 0 )
	{
		int32_t p = 31 - lpkClz( (uint32_t)u );
		int32_t t = ( ( 29 - p ) & 1 ) == 0 ? 29 - p : 30 - p;
		int32_t x = (int32_t)( (uint32_t)u << t );
		int32_t z = lpkSubSat( 1675443764, lpkMul( 506166750, x, 30 ) );
		for ( int32_t i = 0; i < 4; ++i )
		{
			int32_t xz2 = lpkMul( lpkMul( x, z, 30 ), z, 31 ); // x z^2 / 2
			z = lpkMul( z, lpkSubSat( 1610612736, xz2 ), 30 ); // 3/2 - x z^2 / 2
		}
		int32_t c = lpkAsr32( t + su - 30, 1 ) + sy - 30; // the result is z 2^c
		if ( c > 30 )
		{
			LPK_SATURATED();
			r = LPK_MAX32;
		}
		else if ( c >= 0 )
		{
			r = lpkMas( z, 1 << c, 0, 0, 0, 0, 0 );
		}
		else
		{
			r = c < -62 ? 0 : lpkMas( z, 1, 0, 0, 0, 0, -c );
		}
	}
	return r;
}

// 1/k for k > 0 in format ek, as a mantissa in [2^29, 2^30] and its exponent (the value m 2^-e); 0 for k <= 0. With p =
// msb(k): 2^(30 + p) / k, exact to the truncation.
LPK_FN lpkMantissa lpkRecipE( int32_t k, int32_t ek )
{
	lpkMantissa r;
	r.m = 0;
	r.e = 0;
	if ( k > 0 )
	{
		int32_t p = lpkMsb( k );
		r.m = lpkDivQ31( 1 << 30, k, p );
		r.e = 30 + p - ek;
	}
	return r;
}

// sqrt(x) for x >= 0 in format sx (even, at most 56), the result in format sx: x times its rsqrt, taken in a format sy
// where it has about 29 bits (sy = 29 - (sx + 1 - p) / 2, p = msb(x)); 0 for x <= 0
LPK_FN int32_t lpkSqrt( int32_t x, int32_t sx )
{
	int32_t r = 0;
	if ( x > 0 )
	{
		int32_t p = lpkMsb( x );
		int32_t sy = 29 - lpkAsr32( sx + 1 - p, 1 );
		int32_t y = lpkRsqrt( x, sx, sy );
		r = lpkMul( x, y, sy );
	}
	return r;
}

// The floor of sqrt(x), exact: one result bit a step
LPK_FN uint32_t lpkIsqrt64( uint64_t x )
{
	uint64_t r = 0u;
	uint64_t bit = (uint64_t)1u << 62;
	for ( int32_t i = 0; i < 32; ++i )
	{
		if ( x >= r + bit )
		{
			x = x - ( r + bit );
			r = ( r >> 1 ) + bit;
		}
		else
		{
			r = r >> 1;
		}
		bit = bit >> 2;
	}
	return (uint32_t)r;
}

// The friction disc's scale in Q1.30: 1 when |(x, y)| <= m, else m / |(x, y)| (m >= 0; x, y, m in one format). The
// three are shifted together so the largest has its top bit at 27, so the squares cannot overflow at any magnitude;
// |(x, y)|^2 is then in [1/4, 2) whenever it exceeds m^2, its rsqrt in Q2.29.
LPK_FN int32_t lpkDiscScale( int32_t x, int32_t y, int32_t m, int32_t one )
{
	int32_t mx = lpkMax( lpkMax( lpkAbs( x ), lpkAbs( y ) ), m );
	int32_t r = one;
	if ( mx > 0 )
	{
		int32_t s = lpkClz( (uint32_t)mx ) - 4;
		int32_t a = lpkRescale( x, -s );
		int32_t b = lpkRescale( y, -s );
		int32_t c = lpkRescale( m, -s );
		int32_t lsq = lpkSum2( a, a, b, b, 28 );
		int32_t c2 = lpkMul( c, c, 28 );
		if ( lsq > c2 )
		{
			r = lpkMul( c, lpkRsqrt( lsq, 28, 29 ), 27 );
		}
	}
	return r;
}

// atan2( y, x ) in Q2.29 for y and x in one format (Box3D's b3Atan2: a minimax polynomial on [0, 1], then the
// octant); atan2( 0, 0 ) = 0
LPK_FN int32_t lpkAtan2( int32_t y, int32_t x )
{
	int32_t r = 0;
	if ( !( x == 0 && y == 0 ) )
	{
		int32_t ax = lpkAbs( x );
		int32_t ay = lpkAbs( y );
		int32_t a = lpkDivQ31( lpkMin( ay, ax ), lpkMax( ay, ax ), 30 );
		int32_t s = lpkMul( a, a, LPK_S_Q );
		int32_t c = lpkMul( s, a, LPK_S_Q );
		int32_t q = lpkMul( s, s, LPK_S_Q );
		int32_t rr = lpkMul( 26672053, q, LPK_S_Q ) + 200590198;
		int32_t t = lpkMul( -101036902, q, LPK_S_Q ) - 356622645;
		rr = lpkMul( rr, s, LPK_S_Q ) + t;
		rr = lpkMul( rr, c, LPK_S_Q ) + a;
		rr = lpkRescale( rr, LPK_S_Q - LPK_S_A );
		rr = ay > ax ? 843314857 - rr : rr; // pi / 2
		rr = x < 0 ? 1686629713 - rr : rr;	// pi
		r = y < 0 ? -rr : rr;
	}
	return r;
}

// =====================================================================================================================
// Vectors and quaternions, in Box3D's order of operations
// =====================================================================================================================

LPK_FN lpkV3 lpkV3Make( int32_t x, int32_t y, int32_t z )
{
	lpkV3 r;
	r.x = x;
	r.y = y;
	r.z = z;
	return r;
}

LPK_FN lpkV3 lpkAdd3( lpkV3 a, lpkV3 b )
{
	return lpkV3Make( a.x + b.x, a.y + b.y, a.z + b.z );
}

LPK_FN lpkV3 lpkSub3( lpkV3 a, lpkV3 b )
{
	return lpkV3Make( a.x - b.x, a.y - b.y, a.z - b.z );
}

// a + b and a - b saturated per component (state updates: an operand may already be saturated)
LPK_FN lpkV3 lpkAddSat3( lpkV3 a, lpkV3 b )
{
	return lpkV3Make( lpkAddSat( a.x, b.x ), lpkAddSat( a.y, b.y ), lpkAddSat( a.z, b.z ) );
}

LPK_FN lpkV3 lpkSubSat3( lpkV3 a, lpkV3 b )
{
	return lpkV3Make( lpkSubSat( a.x, b.x ), lpkSubSat( a.y, b.y ), lpkSubSat( a.z, b.z ) );
}

LPK_FN lpkV3 lpkMulSV( int32_t s, lpkV3 a, int32_t sh )
{
	return lpkV3Make( lpkMul( s, a.x, sh ), lpkMul( s, a.y, sh ), lpkMul( s, a.z, sh ) );
}

// a + s b and a - s b
LPK_FN lpkV3 lpkMulAddSV( lpkV3 a, int32_t s, lpkV3 b, int32_t sh )
{
	return lpkAdd3( a, lpkMulSV( s, b, sh ) );
}

LPK_FN lpkV3 lpkMulSubSV( lpkV3 a, int32_t s, lpkV3 b, int32_t sh )
{
	return lpkSub3( a, lpkMulSV( s, b, sh ) );
}

LPK_FN int32_t lpkDot3( lpkV3 a, lpkV3 b, int32_t sh )
{
	return lpkSum3( a.x, b.x, a.y, b.y, a.z, b.z, sh );
}

LPK_FN lpkV3 lpkCross3( lpkV3 a, lpkV3 b, int32_t sh )
{
	return lpkV3Make( lpkDif2( a.y, b.z, a.z, b.y, sh ), lpkDif2( a.z, b.x, a.x, b.z, sh ),
					  lpkDif2( a.x, b.y, a.y, b.x, sh ) );
}

// m a for a symmetric m
LPK_FN lpkV3 lpkMulSym( lpkSym3 m, lpkV3 a, int32_t sh )
{
	return lpkV3Make( lpkSum3( m.xx, a.x, m.xy, a.y, m.xz, a.z, sh ), lpkSum3( m.xy, a.x, m.yy, a.y, m.yz, a.z, sh ),
					  lpkSum3( m.xz, a.x, m.yz, a.y, m.zz, a.z, sh ) );
}

LPK_FN lpkSym3 lpkSymRescale( lpkSym3 a, int32_t sh )
{
	lpkSym3 r;
	r.xx = lpkRescale( a.xx, sh );
	r.xy = lpkRescale( a.xy, sh );
	r.xz = lpkRescale( a.xz, sh );
	r.yy = lpkRescale( a.yy, sh );
	r.yz = lpkRescale( a.yz, sh );
	r.zz = lpkRescale( a.zz, sh );
	return r;
}

LPK_FN lpkSym3 lpkSymAdd( lpkSym3 a, lpkSym3 b )
{
	lpkSym3 r;
	r.xx = lpkAddSat( a.xx, b.xx );
	r.xy = lpkAddSat( a.xy, b.xy );
	r.xz = lpkAddSat( a.xz, b.xz );
	r.yy = lpkAddSat( a.yy, b.yy );
	r.yz = lpkAddSat( a.yz, b.yz );
	r.zz = lpkAddSat( a.zz, b.zz );
	return r;
}

LPK_FN lpkQ4 lpkQ4Make( int32_t x, int32_t y, int32_t z, int32_t s )
{
	lpkQ4 r;
	r.x = x;
	r.y = y;
	r.z = z;
	r.s = s;
	return r;
}

// b3MulQuat
LPK_FN lpkQ4 lpkQuatMul( lpkQ4 q1, lpkQ4 q2 )
{
	lpkV3 v1 = lpkV3Make( q1.x, q1.y, q1.z );
	lpkV3 v2 = lpkV3Make( q2.x, q2.y, q2.z );
	lpkV3 t = lpkMulAddSV( lpkMulAddSV( lpkCross3( v1, v2, LPK_S_Q ), q1.s, v2, LPK_S_Q ), q2.s, v1, LPK_S_Q );
	return lpkQ4Make( t.x, t.y, t.z, lpkSubSat( lpkMul( q1.s, q2.s, LPK_S_Q ), lpkDot3( v1, v2, LPK_S_Q ) ) );
}

// b3RotateVector: v + 2 cross(q.v, cross(q.v, v) + q.s v); v keeps its format
LPK_FN lpkV3 lpkRotate( lpkQ4 q, lpkV3 v )
{
	lpkV3 qv = lpkV3Make( q.x, q.y, q.z );
	lpkV3 t = lpkCross3( qv, lpkMulAddSV( lpkCross3( qv, v, LPK_S_Q ), q.s, v, LPK_S_Q ), LPK_S_Q );
	return lpkAdd3( lpkAdd3( v, t ), t ); // v + t = (v + r) / 2 for the result r: no int32 overflow where t + t had one
}

// b3InvRotateVector: v + 2 cross(q.v, cross(q.v, v) - q.s v)
LPK_FN lpkV3 lpkInvRotate( lpkQ4 q, lpkV3 v )
{
	lpkV3 qv = lpkV3Make( q.x, q.y, q.z );
	lpkV3 t = lpkCross3( qv, lpkMulSubSV( lpkCross3( qv, v, LPK_S_Q ), q.s, v, LPK_S_Q ), LPK_S_Q );
	return lpkAdd3( lpkAdd3( v, t ), t ); // as lpkRotate: the same bits as v + 2t, mod 2^32
}

// b3NormalizeQuat with the integer rsqrt (|q|^2 below 2); a zero quaternion gives the identity
LPK_FN lpkQ4 lpkQuatNormalize( lpkQ4 q )
{
	int32_t x = lpkAddSat( lpkSum3( q.x, q.x, q.y, q.y, q.z, q.z, LPK_S_Q ), lpkMul( q.s, q.s, LPK_S_Q ) );
	lpkQ4 r = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );
	if ( x > 0 )
	{
		int32_t y = lpkRsqrt( x, LPK_S_Q, LPK_S_Q );
		r = lpkQ4Make( lpkMul( q.x, y, LPK_S_Q ), lpkMul( q.y, y, LPK_S_Q ), lpkMul( q.z, y, LPK_S_Q ),
					   lpkMul( q.s, y, LPK_S_Q ) );
	}
	return r;
}

// a / |a| in Q1.30 for a vector in any format (the format cancels); zero for a zero vector. The largest component is
// shifted into [2^28, 2^29) (exactly; rounded when it has 30 or 31 bits), so |a'|^2 / 2^30 lies in [1/16, 3/4] and its
// rsqrt in [1.15, 4] (Q3.28): 30 bits at any length. Components above -2^31 (lpkAbs), as every value in the subset.
LPK_FN lpkV3 lpkUnit3( lpkV3 a )
{
	int32_t m = lpkMax( lpkMax( lpkAbs( a.x ), lpkAbs( a.y ) ), lpkAbs( a.z ) );
	lpkV3 r = lpkV3Make( 0, 0, 0 );
	if ( m > 0 )
	{
		int32_t s = lpkClz( (uint32_t)m ) - 3; // m << s has its top bit at 28
		lpkV3 b = a;
		if ( s > 0 )
		{
			b = lpkV3Make( (int32_t)( (uint32_t)a.x << s ), (int32_t)( (uint32_t)a.y << s ),
						   (int32_t)( (uint32_t)a.z << s ) );
		}
		else if ( s < 0 )
		{
			b = lpkV3Make( lpkRescale( a.x, -s ), lpkRescale( a.y, -s ), lpkRescale( a.z, -s ) );
		}
		int32_t y = lpkRsqrt( lpkDot3( b, b, 30 ), 30, 28 );
		r = lpkV3Make( lpkMul( b.x, y, 28 ), lpkMul( b.y, y, 28 ), lpkMul( b.z, y, 28 ) );
	}
	return r;
}

// |a| in a's format
LPK_FN int32_t lpkLen3( lpkV3 a )
{
	return lpkDot3( a, lpkUnit3( a ), LPK_S_Q );
}

// =====================================================================================================================
// Step 3's helpers: 3x3 systems (the gyroscopic term, the joints' blocks), the hinge's angle, the motors' caps
// =====================================================================================================================

// each component's format changed by sh bits (lpkRescale)
LPK_FN lpkV3 lpkRescale3( lpkV3 a, int32_t sh )
{
	return lpkV3Make( lpkRescale( a.x, sh ), lpkRescale( a.y, sh ), lpkRescale( a.z, sh ) );
}

// a scaled to length m when longer (m >= 0, a's format; Box3D's caps: m a / |a| when |a| > m)
LPK_FN lpkV3 lpkClampLen3( lpkV3 a, int32_t m )
{
	lpkV3 u = lpkUnit3( a );
	return lpkDot3( a, u, LPK_S_Q ) > m ? lpkMulSV( m, u, LPK_S_Q ) : a;
}

// b3GetTwistAngle: 2 atan2( q.z, q.s ) of a relative rotation, its sign taken from q.s so it lies in [-pi, pi]; Q2.29
LPK_FN int32_t lpkTwist( lpkQ4 q )
{
	int32_t a = q.s < 0 ? lpkAtan2( -q.z, -q.s ) : lpkAtan2( q.z, q.s );
	return lpkAddSat( a, a );
}

// The highest set bit of |x| (-1 for 0), |x| < 2^63; x 2^-s narrowed, rounded as lpkMas (s in [0, 62], |x| < 2^62)
LPK_FN int32_t lpkMsb64( int64_t x )
{
	uint64_t u = (uint64_t)( x < 0 ? -x : x );
	return ( u >> 32 ) != 0u ? 63 - lpkClz( (uint32_t)( u >> 32 ) ) : 31 - lpkClz( (uint32_t)u );
}

LPK_FN int32_t lpkNarrow64( int64_t x, int32_t s )
{
	return lpkSat32( lpkAsr64( x + lpkAsr64( ( (int64_t)1 << s ) + lpkAsr64( x, 63 ), 1 ), s ) );
}

LPK_FN int32_t lpkMaxAbs3( lpkV3 a )
{
	return lpkMax( lpkMax( lpkAbs( a.x ), lpkAbs( a.y ) ), lpkAbs( a.z ) );
}

// a . b in 64 bits, unrounded (wrapping past 2^63: below it for the sweep's operands, §8, and the solve's); a x b's
// largest msb (exact: entries below 2^29), and a x b narrowed by s
LPK_FN int64_t lpkDot64( lpkV3 a, lpkV3 b )
{
	return lpkAddWrap64( lpkAddWrap64( lpkMulWide( a.x, b.x ), lpkMulWide( a.y, b.y ) ), lpkMulWide( a.z, b.z ) );
}

LPK_FN int32_t lpkCrossMsb( lpkV3 a, lpkV3 b )
{
	int32_t x = lpkMsb64( lpkMulWide( a.y, b.z ) - lpkMulWide( a.z, b.y ) );
	int32_t y = lpkMsb64( lpkMulWide( a.z, b.x ) - lpkMulWide( a.x, b.z ) );
	return lpkMax( lpkMax( x, y ), lpkMsb64( lpkMulWide( a.x, b.y ) - lpkMulWide( a.y, b.x ) ) );
}

LPK_FN lpkV3 lpkCrossNarrow( lpkV3 a, lpkV3 b, int32_t s )
{
	return lpkV3Make( lpkNarrow64( lpkMulWide( a.y, b.z ) - lpkMulWide( a.z, b.y ), s ),
					  lpkNarrow64( lpkMulWide( a.z, b.x ) - lpkMulWide( a.x, b.z ), s ),
					  lpkNarrow64( lpkMulWide( a.x, b.y ) - lpkMulWide( a.y, b.x ), s ) );
}

// A 3x3 matrix's inverse as rows over a determinant, block-scaled (lpkAdjugate): m^-1 = r / d 2^-e, with r's entries
// below 2^29 and |d| below 2^30 (0: singular to the scaling, Box3D's |det| <= 1000 FLT_MIN)
LPK_STRUCT( lpkAdj3 )
{
	lpkV3 r0;
	lpkV3 r1;
	lpkV3 r2;
	int32_t d;
	int32_t e;
};

// The matrix of columns c0, c1, c2 (any int32 entries, taken as integers): its entries rounded below 2^29 when larger
// (2^-em), the inverse's rows (Cramer, as b3Solve3: c1 x c2, c2 x c0, c0 x c1) narrowed below 2^29 together (2^-ec),
// the determinant c0 . r0 narrowed below 2^30 (2^-ed): m^-1 = r / d 2^-(em + ed)
LPK_FN lpkAdj3 lpkAdjugate( lpkV3 c0, lpkV3 c1, lpkV3 c2 )
{
	int32_t em = lpkMax( lpkMsb( lpkMax( lpkMax( lpkMaxAbs3( c0 ), lpkMaxAbs3( c1 ) ), lpkMaxAbs3( c2 ) ) ) - 28, 0 );
	lpkV3 a = lpkRescale3( c0, em );
	lpkV3 b = lpkRescale3( c1, em );
	lpkV3 c = lpkRescale3( c2, em );
	int32_t ec = lpkMax( lpkMax( lpkMax( lpkCrossMsb( b, c ), lpkCrossMsb( c, a ) ), lpkCrossMsb( a, b ) ) - 28, 0 );
	lpkAdj3 m;
	m.r0 = lpkCrossNarrow( b, c, ec );
	m.r1 = lpkCrossNarrow( c, a, ec );
	m.r2 = lpkCrossNarrow( a, b, ec );
	int64_t det = lpkDot64( a, m.r0 );
	int32_t ed = lpkMax( lpkMsb64( det ) - 29, 0 );
	m.d = lpkNarrow64( det, ed );
	m.e = em + ed;
	return m;
}

// n / d 2^r rounded (|n| <= 2^30 + 1, r within +-2^8): n shifted to 29 bits or more, the quotient taken to 30 bits
// (n 2^k / d, k in [0, 31]), then shifted; past int32 saturates (counted); 0 for d == 0
LPK_FN int32_t lpkQuotient( int32_t n, int32_t d, int32_t r )
{
	int32_t x = 0;
	if ( n != 0 && d != 0 )
	{
		int32_t t = lpkMax( 28 - lpkMsb( n ), 0 );
		int32_t m = n * ( 1 << t );
		int32_t k = lpkClamp( lpkMsb( d ) - lpkMsb( m ) + 29, 0, 32 );
		int32_t q = lpkDivQ31( m, d, k );
		int32_t s = r - k - t; // the result is q 2^s
		x = s <= 0 ? lpkRescale( q, lpkMin( -s, 62 ) ) : lpkRescale( q, lpkMax( -s, -30 ) );
		x = s > 30 ? lpkRescale( x, -1 ) : x;
	}
	return x;
}

// 2^k m^-1 b, m's and b's entries taken as integers (x's format: b's less m's plus k), as Box3D's b3Solve3: b shifted
// to [2^28, 2^29), each row's dot exact below 2^60 and the three narrowed below 2^30 together (2^-en). 0 when b is 0
// or m singular to the scaling
LPK_FN lpkV3 lpkSolve3( lpkV3 c0, lpkV3 c1, lpkV3 c2, lpkV3 b, int32_t k )
{
	lpkAdj3 m = lpkAdjugate( c0, c1, c2 );
	int32_t eb = 28 - lpkMsb( lpkMaxAbs3( b ) );
	lpkV3 a = lpkRescale3( b, -eb );
	int64_t n0 = lpkDot64( m.r0, a );
	int64_t n1 = lpkDot64( m.r1, a );
	int64_t n2 = lpkDot64( m.r2, a );
	int32_t en = lpkMax( lpkMax( lpkMax( lpkMsb64( n0 ), lpkMsb64( n1 ) ), lpkMsb64( n2 ) ) - 29, 0 );
	int32_t r = k + en - eb - m.e;
	return lpkV3Make( lpkQuotient( lpkNarrow64( n0, en ), m.d, r ), lpkQuotient( lpkNarrow64( n1, en ), m.d, r ),
					  lpkQuotient( lpkNarrow64( n2, en ), m.d, r ) );
}

// 2^k a^-1 for a symmetric a, its entries taken as integers
LPK_FN lpkSym3 lpkInvSym3( lpkSym3 a, int32_t k )
{
	lpkAdj3 m = lpkAdjugate( lpkV3Make( a.xx, a.xy, a.xz ), lpkV3Make( a.xy, a.yy, a.yz ), lpkV3Make( a.xz, a.yz, a.zz ) );
	int32_t r = k - m.e;
	lpkSym3 x;
	x.xx = lpkQuotient( m.r0.x, m.d, r );
	x.xy = lpkQuotient( m.r0.y, m.d, r );
	x.xz = lpkQuotient( m.r0.z, m.d, r );
	x.yy = lpkQuotient( m.r1.y, m.d, r );
	x.yz = lpkQuotient( m.r1.z, m.d, r );
	x.zz = lpkQuotient( m.r2.z, m.d, r );
	return x;
}

// =====================================================================================================================
// Positions and the broadphase grid
// =====================================================================================================================

// p + d for d in Q5.26 (wrapping, as two words would)
LPK_FN lpkPos3 lpkPosAdd( lpkPos3 p, lpkV3 d )
{
	int32_t k = LPK_S_P - LPK_S_DP;
	lpkPos3 r;
	r.x = lpkAddWrap64( p.x, lpkShl64( d.x, k ) );
	r.y = lpkAddWrap64( p.y, lpkShl64( d.y, k ) );
	r.z = lpkAddWrap64( p.z, lpkShl64( d.z, k ) );
	return r;
}

// b - a on one axis in Q8.24, rounded as lpkMas (+128 at bit 7 for a difference >= 0, +127 for a negative one), so
// a - b is exactly -(b - a), saturations included (lpkSat32: beyond 128 m)
LPK_FN int32_t lpkPosDeltaAxis( int64_t a, int64_t b )
{
	int64_t d = lpkSubWrap64( b, a );
	return lpkSat32( lpkAsr64( lpkAddWrap64( d, d < 0 ? 127 : 128 ), 8 ) );
}

// b - a in Q8.24 (the narrowphase's relative position)
LPK_FN lpkV3 lpkPosDelta( lpkPos3 a, lpkPos3 b )
{
	return lpkV3Make( lpkPosDeltaAxis( a.x, b.x ), lpkPosDeltaAxis( a.y, b.y ), lpkPosDeltaAxis( a.z, b.z ) );
}

// The cells of p + [lo, hi] (offsets Q8.24), conservatively: floor(p) + floor(lo) and floor(p) + floor(hi) + 1, on the
// 2^-10 m grid, as int32 (wrapping)
LPK_FN lpkSpan lpkGridSpan( int64_t p, int32_t lo, int32_t hi )
{
	uint32_t g = (uint32_t)lpkAsr64( p, LPK_S_P - LPK_S_G );
	lpkSpan r;
	r.lo = (int32_t)( g + (uint32_t)lpkAsr32( lo, LPK_S_R - LPK_S_G ) );
	r.hi = (int32_t)( g + (uint32_t)lpkAsr32( hi, LPK_S_R - LPK_S_G ) + 1u );
	return r;
}

// =====================================================================================================================
// Hashing: two 32-bit murmur3 lanes make one 64-bit element hash
// =====================================================================================================================

LPK_FN uint32_t lpkRotl32( uint32_t x, uint32_t r )
{
	return ( x << r ) | ( x >> ( 32u - r ) );
}

LPK_FN uint32_t lpkMurmurStep( uint32_t h, uint32_t w )
{
	uint32_t k = lpkRotl32( w * 0xcc9e2d51u, 15u ) * 0x1b873593u;
	return lpkRotl32( h ^ k, 13u ) * 5u + 0xe6546b64u;
}

LPK_FN uint32_t lpkMurmurFinal( uint32_t h )
{
	h = ( h ^ ( h >> 16 ) ) * 0x85ebca6bu;
	h = ( h ^ ( h >> 13 ) ) * 0xc2b2ae35u;
	return h ^ ( h >> 16 );
}

// The element's index and category seed both lanes, so an order-free sum still tells elements apart
LPK_FN lpkH2 lpkHashStart( uint32_t category, uint32_t index )
{
	lpkH2 h;
	h.a = lpkMurmurStep( 0x243f6a88u ^ category, index );
	h.b = lpkMurmurStep( 0x85a308d3u ^ ( category * 0x9e3779b9u ), index ^ 0x5bd1e995u );
	return h;
}

LPK_FN lpkH2 lpkHashWord( lpkH2 h, uint32_t w )
{
	lpkH2 r;
	r.a = lpkMurmurStep( h.a, w );
	r.b = lpkMurmurStep( h.b, w ^ 0x9e3779b9u );
	return r;
}

LPK_FN lpkH2 lpkHashEnd( lpkH2 h )
{
	lpkH2 r;
	r.a = lpkMurmurFinal( h.a );
	r.b = lpkMurmurFinal( h.b );
	return r;
}

#endif
