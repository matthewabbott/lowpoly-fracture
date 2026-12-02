// SPDX-License-Identifier: MIT
// The integer core's helper battery (battery.h)
#include "battery.h"

#include "core.h"
#include "icore/lpnum.h"

#include <string.h>

#define VECTORS 4096

typedef struct Run
{
	lpRandom rng;
	uint64_t hash;
} Run;

static uint32_t Next( Run* r )
{
	return lpRandom_Next( &r->rng );
}

// In [lo, hi]
static int32_t Int( Run* r, int32_t lo, int32_t hi )
{
	return lo + (int32_t)( Next( r ) % (uint32_t)( hi - lo + 1 ) );
}

// Zero, +-1, +-(2^31 - 1), powers of two and their neighbours, small, medium and full-range values (the toy's)
static int32_t Value( Run* r )
{
	uint32_t c = Next( r ) % 10u;
	bool negative = ( Next( r ) & 1u ) != 0;
	int32_t v;
	switch ( c )
	{
		case 0:
			return 0;
		case 1:
			v = 1;
			break;
		case 2:
			v = INT32_MAX;
			break;
		case 3:
			v = (int32_t)( 1u << Int( r, 0, 30 ) );
			break;
		case 4:
		{
			int32_t k = Int( r, 1, 30 );
			v = (int32_t)( 1u << k ) + ( ( Next( r ) & 1u ) != 0 ? 1 : -1 );
			break;
		}
		case 5:
			v = (int32_t)( Next( r ) >> 16 );
			break;
		case 6:
			v = (int32_t)( Next( r ) >> 8 );
			break;
		default:
			v = (int32_t)( Next( r ) >> 1 );
			break;
	}
	return negative ? -v : v;
}

// Within +-limit
static int32_t Bounded( Run* r, int32_t limit )
{
	int32_t v = Value( r );
	return v > limit || v < -limit ? v % limit : v;
}

static uint64_t Wide( Run* r )
{
	uint64_t hi = Next( r );
	uint64_t lo = Next( r );
	return hi << 32 | lo;
}

// Wide, shifted right by a draw in [lo, hi] (arithmetically when signed)
static uint64_t WideShifted( Run* r, int32_t lo, int32_t hi )
{
	uint64_t x = Wide( r );
	return x >> Int( r, lo, hi );
}

static void Out( Run* r, int32_t x )
{
	uint8_t bytes[4] = { (uint8_t)x, (uint8_t)( (uint32_t)x >> 8 ), (uint8_t)( (uint32_t)x >> 16 ),
						 (uint8_t)( (uint32_t)x >> 24 ) };
	r->hash = lpHashBytes( r->hash, bytes, 4 );
}

static void OutV( Run* r, lpkV3 v )
{
	Out( r, v.x );
	Out( r, v.y );
	Out( r, v.z );
}

static void OutQ( Run* r, lpkQ4 q )
{
	Out( r, q.x );
	Out( r, q.y );
	Out( r, q.z );
	Out( r, q.s );
}

static void Out64( Run* r, int64_t x )
{
	Out( r, (int32_t)(uint32_t)(uint64_t)x );
	Out( r, (int32_t)(uint32_t)( (uint64_t)x >> 32 ) );
}

// Draws in order, one a statement (the order of a call's arguments is the compiler's)
static lpkV3 Vec( Run* r, int32_t limit )
{
	lpkV3 v;
	v.x = Bounded( r, limit );
	v.y = Bounded( r, limit );
	v.z = Bounded( r, limit );
	return v;
}

// A quaternion: unit by lpkQuatNormalize (one in eight), else its length in [0.6, 1.4]; one in sixteen zero
static lpkQ4 Quat( Run* r )
{
	uint32_t c = Next( r ) % 16u;
	if ( c == 0 )
	{
		return lpkQ4Make( 0, 0, 0, 0 );
	}
	lpkQ4 q;
	int64_t l2;
	do
	{
		q.x = Int( r, -( 1 << 29 ), 1 << 29 );
		q.y = Int( r, -( 1 << 29 ), 1 << 29 );
		q.z = Int( r, -( 1 << 29 ), 1 << 29 );
		q.s = Int( r, -( 1 << 29 ), 1 << 29 );
		l2 = (int64_t)q.x * q.x + (int64_t)q.y * q.y + (int64_t)q.z * q.z + (int64_t)q.s * q.s;
	}
	while ( l2 < ( (int64_t)1 << 59 ) ); // |q| at least 0.71, so 1/|q| fits Q1.30
	q = lpkQuatNormalize( q );
	if ( c > 2 )
	{
		int32_t len = Int( r, 644245094, 1503238553 ); // 0.6 to 1.4 in Q1.30
		q = lpkQ4Make( lpkMul( q.x, len, 30 ), lpkMul( q.y, len, 30 ), lpkMul( q.z, len, 30 ), lpkMul( q.s, len, 30 ) );
	}
	return q;
}

static int32_t Sign( int64_t x )
{
	return x < 0 ? -1 : 1;
}

// trunc( n 2^k / d ) by C's division, saturated as lpkDivQ31
static int32_t DivReference( int32_t n, int32_t d, int32_t k )
{
	if ( n == 0 )
	{
		return 0;
	}
	if ( d == 0 )
	{
		return n < 0 ? -INT32_MAX : INT32_MAX;
	}
	int64_t q = ( (int64_t)n * ( (int64_t)1 << k ) ) / d;
	return q > INT32_MAX ? INT32_MAX : q < -INT32_MAX ? -INT32_MAX : (int32_t)q;
}

static bool IsqrtExact( uint64_t x, uint32_t s )
{
	uint64_t s2 = (uint64_t)s * s;
	return s2 <= x && ( s == UINT32_MAX || s2 + 2u * (uint64_t)s + 1u > x );
}

void lpBattery_Run( lpBattery* b )
{
	static const char* names[LP_BATTERY_HELPERS] = {
		"mul",		 "sum2/dif2", "sum3",	"addSat/subSat", "rescale",		  "select",		   "clz",	   "msb/shiftOf",
		"divQ31",	 "recip",	  "divClamp", "rsqrt",		   "recipE",		  "sqrt",		   "isqrt64",  "discScale",
		"atan2",	 "quatNormalize", "quatMul", "rotate",	   "unit3/len3",	  "pos/grid",	   "posDelta", "hash",
		"solve3/invSym3", "twist/clamp",
	};
	memset( b, 0, sizeof( *b ) );
	uint64_t all = LP_HASH_INIT;
	for ( int h = 0; h < LP_BATTERY_HELPERS; ++h )
	{
		Run run;
		Run* r = &run;
		lpRandom_Seed( &r->rng, 0x6d31326261747479ull, (uint64_t)h ); // "m12batty"
		r->hash = LP_HASH_INIT;
		int n = h == 8 || h == 10 || h == 14 ? 4 * VECTORS : VECTORS;
		lpk_saturations = 0;
		for ( int i = 0; i < n; ++i )
		{
			switch ( h )
			{
				case 0:
				{
					int32_t x = Value( r );
					int32_t y = Value( r );
					Out( r, lpkMul( x, y, Int( r, 0, 62 ) ) );
					break;
				}
				case 1:
				{
					int32_t limit = 1 << 30; // each product below 2^60: the sum below 2^61
					int32_t x = Bounded( r, limit );
					int32_t y = Bounded( r, limit );
					int32_t z = Bounded( r, limit );
					int32_t w = Bounded( r, limit );
					int32_t sh = Int( r, 0, 62 );
					Out( r, lpkSum2( x, y, z, w, sh ) );
					Out( r, lpkDif2( x, y, z, w, sh ) );
					break;
				}
				case 2:
				{
					int32_t limit = 1 << 30; // each product below 2^60: the sum below 2^62
					lpkV3 p = Vec( r, limit );
					lpkV3 q = Vec( r, limit );
					Out( r, lpkSum3( p.x, p.y, p.z, q.x, q.y, q.z, Int( r, 0, 62 ) ) );
					break;
				}
				case 3:
				{
					int32_t x = Value( r );
					int32_t y = Value( r );
					Out( r, lpkAddSat( x, y ) );
					Out( r, lpkSubSat( x, y ) );
					break;
				}
				case 4:
				{
					int32_t x = Value( r );
					Out( r, lpkRescale( x, Int( r, -30, 62 ) ) );
					break;
				}
				case 5:
				{
					int32_t x = Value( r );
					int32_t y = Value( r );
					int32_t z = Value( r );
					Out( r, lpkMin( x, y ) );
					Out( r, lpkMax( x, y ) );
					Out( r, lpkAbs( x ) );
					Out( r, lpkClamp( x, lpkMin( y, z ), lpkMax( y, z ) ) );
					break;
				}
				case 6:
				{
					uint32_t c = Next( r ) % 4u;
					uint32_t x = c == 0 ? 0u : c == 1 ? 1u : Next( r );
					Out( r, lpkClz( x >> Int( r, 0, 31 ) ) );
					break;
				}
				case 7:
				{
					int32_t x = Value( r );
					Out( r, lpkMsb( x ) );
					Out( r, lpkShiftOf( Int( r, -8, 70 ) ) );
					break;
				}
				case 8:
				{
					int32_t x = Value( r );
					int32_t d = Value( r );
					int32_t k = Int( r, 0, 32 );
					int32_t q = lpkDivQ31( x, d, k );
					b->inexact += q != DivReference( x, d, k );
					Out( r, q );
					break;
				}
				case 9:
				{
					int32_t d = Value( r );
					int32_t sd = Int( r, 0, 40 );
					Out( r, lpkRecip( d, sd, 30 - sd + Int( r, 0, 32 ) ) );
					break;
				}
				case 10:
				{
					int32_t x = Value( r );
					int32_t d = Value( r );
					int32_t k = Int( r, 0, 32 );
					int32_t lim = lpkMax( lpkAbs( Value( r ) ), 1 );
					int32_t q = lpkDivClamp( x, d, k, lim );
					int64_t big = (int64_t)lpkAbs( x ) * ( (int64_t)1 << k );
					int32_t want = x == 0 ? 0
							   : big >= (int64_t)lim * lpkAbs( d ) ? lim * Sign( (int64_t)x * Sign( d ) )
																	: DivReference( x, d, k );
					b->inexact += q != want;
					Out( r, q );
					break;
				}
				case 11:
				{
					int32_t x = Value( r );
					int32_t sx = 2 * Int( r, 0, 30 );
					Out( r, lpkRsqrt( x, sx, Int( r, 0, 40 ) ) );
					break;
				}
				case 12:
				{
					int32_t x = Value( r );
					lpkMantissa m = lpkRecipE( x, Int( r, 0, 40 ) );
					Out( r, m.m );
					Out( r, m.e );
					break;
				}
				case 13:
				{
					int32_t x = Value( r );
					Out( r, lpkSqrt( x, 2 * Int( r, 0, 28 ) ) ); // its contract: sx even, at most 56
					break;
				}
				case 14:
				{
					uint32_t c = Next( r ) % 4u;
					uint64_t s = Next( r );
					s = s >> Int( r, 0, 31 );
					uint64_t x = c == 1 ? s * s : c == 2 ? s * s - 1u : c == 3 ? ~(uint64_t)0 - ( s & 7u ) : 0u;
					x = c == 0 ? WideShifted( r, 0, 63 ) : x;
					uint32_t q = lpkIsqrt64( x );
					b->inexact += IsqrtExact( x, q ) == false;
					Out( r, (int32_t)q );
					break;
				}
				case 15:
				{
					int32_t x = Value( r );
					int32_t y = Value( r );
					int32_t m = lpkAbs( Value( r ) );
					int32_t s = lpkDiscScale( x, y, m, 1 << 30 );
					Out( r, s );
					Out( r, lpkMul( s, x, 30 ) );
					Out( r, lpkMul( s, y, 30 ) );
					break;
				}
				case 16:
				{
					int32_t y = Value( r );
					Out( r, lpkAtan2( y, Value( r ) ) );
					break;
				}
				case 17:
				{
					lpkQ4 q = Quat( r );
					OutQ( r, lpkQuatNormalize( q ) );
					break;
				}
				case 18:
				{
					lpkQ4 p = Quat( r );
					lpkQ4 q = Quat( r );
					OutQ( r, lpkQuatMul( p, q ) );
					break;
				}
				case 19:
				{
					lpkQ4 q = lpkQuatNormalize( Quat( r ) );
					lpkV3 v = Vec( r, 1 << 29 );
					if ( i == 0 ) // a unit axis turned by nearly 180 degrees: t + t overflowed before da21d9f
					{
						q = lpkQ4Make( -29139, -302197, 1073741782, -27200 ); // as lpkQuatNormalize leaves it
						v = lpkV3Make( 1 << 30, 0, 0 );
					}
					OutV( r, lpkRotate( q, v ) );
					OutV( r, lpkInvRotate( q, v ) );
					break;
				}
				case 20:
				{
					lpkV3 v = Vec( r, INT32_MAX );
					OutV( r, lpkUnit3( v ) );
					Out( r, lpkLen3( v ) );
					break;
				}
				case 21:
				{
					lpkPos3 p;
					p.x = (int64_t)Wide( r );
					p.y = (int64_t)WideShifted( r, 0, 40 );
					p.z = (int64_t)Wide( r ) >> 20;
					lpkPos3 q = lpkPosAdd( p, Vec( r, INT32_MAX ) );
					int32_t o = Bounded( r, 1 << 30 );
					Out64( r, q.x );
					Out64( r, q.y );
					Out64( r, q.z );
					lpkSpan s = lpkGridSpan( q.x, -o, o );
					Out( r, s.lo );
					Out( r, s.hi );
					s = lpkGridSpan( q.y, 0, o );
					Out( r, s.lo );
					Out( r, s.hi );
					break;
				}
				case 22:
				{
					int64_t a = (int64_t)Wide( r );
					a = a >> Int( r, 0, 32 );
					int64_t d = (int64_t)Wide( r );
					d = d >> Int( r, 20, 63 );
					lpkPos3 p = { a, a >> 1, -( a >> 2 ) };
					lpkPos3 q = { lpkAddWrap64( a, d ), lpkSubWrap64( a >> 1, d ), lpkAddWrap64( -( a >> 2 ), d >> 3 ) };
					lpkV3 pq = lpkPosDelta( p, q );
					lpkV3 qp = lpkPosDelta( q, p );
					b->inexact += pq.x != -qp.x || pq.y != -qp.y || pq.z != -qp.z; // exactly antisymmetric
					OutV( r, pq );
					break;
				}
				case 23:
				{
					uint32_t category = Next( r );
					lpkH2 x = lpkHashStart( category, Next( r ) );
					for ( int w = Int( r, 0, 6 ); w > 0; --w )
					{
						x = lpkHashWord( x, Next( r ) );
					}
					x = lpkHashEnd( x );
					Out( r, (int32_t)x.a );
					Out( r, (int32_t)x.b );
					break;
				}
				case 24:
				{
					lpkV3 c0 = Vec( r, INT32_MAX ); // any matrix: its entries as integers
					lpkV3 c1 = Vec( r, INT32_MAX );
					lpkV3 c2 = Vec( r, INT32_MAX );
					lpkV3 v = Vec( r, INT32_MAX );
					OutV( r, lpkSolve3( c0, c1, c2, v, Int( r, -40, 70 ) ) );
					lpkSym3 x = lpkInvSym3( ( lpkSym3 ){ c0.x, c0.y, c0.z, c1.y, c1.z, c2.z }, Int( r, 0, 90 ) );
					OutV( r, lpkV3Make( x.xx, x.xy, x.xz ) );
					OutV( r, lpkV3Make( x.yy, x.yz, x.zz ) );
					break;
				}
				default:
				{
					lpkQ4 q = Quat( r );
					q.z = Next( r ) % 8u == 0u ? Value( r ) : q.z; // any z: twist reads z and s
					Out( r, lpkTwist( q ) );
					lpkV3 v = Vec( r, INT32_MAX );
					OutV( r, lpkClampLen3( v, lpkAbs( Value( r ) ) ) );
					break;
				}
			}
		}
		b->name[h] = names[h];
		b->vectors[h] = n;
		b->saturations[h] = lpk_saturations;
		b->hash[h] = r->hash;
		all = lpHashBytes( all, &r->hash, sizeof( r->hash ) );
	}
	b->all = all;
}
