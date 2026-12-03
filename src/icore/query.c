// SPDX-License-Identifier: MIT
// query.c: the queries' shape tests (query.h), in the subset; Box3D's names where its code is ported (hull.c's
// b3RayCastHull, sphere.c's b3RayCastSphere, as vendored)
#include "query.h"

#define LPK_ONE ( 1 << LPK_S_Q )
#define LPK_CAST_SLOP 83886 // Box3D's linear slop, 5 mm, Q8.24

// A face's fraction num / den in Q1.30, both terms exact (|num| < 2^60, |den| < 2^59): the denominator narrowed below
// 2^29, the numerator by as much (below 2^30, else the quotient is past 2: +-2^31 by the signs), the quotient
// lpkDivClamp's
LPK_FN int32_t lpkRayPlane( int64_t num, int64_t den )
{
	int32_t k = lpkMax( lpkMsb64( den ) - 28, 0 );
	int32_t t = ( num < 0 ) != ( den < 0 ) ? -LPK_MAX32 : LPK_MAX32;
	return lpkMsb64( num ) - k < 30 ? lpkDivClamp( lpkNarrow64( num, k ), lpkNarrow64( den, k ), LPK_S_Q, LPK_MAX32 ) : t;
}

// b3RayCastHull: o + t d (t in [0, 1]) clipped by each face, the last face it enters the hit; a ray that starts inside
// hits at 0 with no normal. A face's terms (offset - n . o, n . d) are exact in 64 bits (P units below 2^28, n Q1.30),
// its fraction lpkRayPlane's. A face with |n|^2 past 2^60 + 2^37 is refused and counted (lpkSweepGap's bound)
lpkQueryHit lpkRayHull( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 o, lpkV3 d, int32_t ep )
{
	int32_t lower = 0, upper = LPK_ONE, best = -1;
	bool missed = false;
	for ( uint32_t f = 0u; f < LPK_HULL_FACES; ++f )
	{
		if ( f < s.faceCount && !missed )
		{
			lpkHullFace face = LPK_BUF( faces )[s.faceStart + f];
			int64_t num = lpkSubWrap64( lpkShl64( lpkRescale( face.offset, ep - s.eR ), LPK_S_Q ),
										lpkDot64( face.normal, o ) );
			int64_t den = lpkDot64( face.normal, d );
			int32_t t = lpkRayPlane( num, den );
			if ( lpkDot64( face.normal, face.normal ) > lpkAddWrap64( lpkShl64( 1, 60 ), lpkShl64( 1, 37 ) ) )
			{
				LPK_SATURATED();
			}
			else if ( den == 0 )
			{
				missed = num < 0;
			}
			else if ( den < 0 && t > lower )
			{
				lower = t, best = (int32_t)f;
			}
			else if ( den > 0 && t < upper )
			{
				upper = t;
			}
			missed = missed || upper < lower;
		}
	}
	lpkQueryHit h;
	h.fraction = missed ? -1 : lower;
	h.normal = !missed && best >= 0 ? LPK_BUF( faces )[s.faceStart + (uint32_t)best].normal : lpkV3Make( 0, 0, 0 );
	h.point = lpkV3Make( 0, 0, 0 );
	return h;
}

// b3RayCastSphere: the sphere's radius about the frame's origin. Box3D's steps: the ray's closest point c to the centre
// along the unit direction u (at t), the root h back from it (lpkIsqrt64: the floor), the hit at t - h over |d|; a ray
// that starts inside and does not reach that root within [0, 1] hits at 0 with no normal
lpkQueryHit lpkRaySphere( lpkShape s, lpkV3 o, lpkV3 d, int32_t ep )
{
	int32_t r = lpkRescale( s.radius, ep - s.eR );
	int64_t rr = lpkMulWide( r, r );
	lpkQueryHit h;
	h.fraction = lpkDot64( o, o ) < rr ? 0 : -1; // inside: 0
	h.normal = lpkV3Make( 0, 0, 0 );
	h.point = h.normal;
	int32_t len = lpkLen3( d );
	lpkV3 u = lpkUnit3( d );
	int32_t t = -lpkDot3( o, u, LPK_S_Q );
	lpkV3 c = lpkMulAddSV( o, t, u, LPK_S_Q );
	int64_t cc = lpkDot64( c, c );
	if ( len > 0 && cc <= rr )
	{
		int32_t front = t - (int32_t)lpkIsqrt64( (uint64_t)( rr - cc ) );
		if ( front >= 0 && front <= len )
		{
			h.fraction = lpkDivClamp( front, len, LPK_S_Q, LPK_ONE );
			h.normal = lpkUnit3( lpkMulAddSV( o, h.fraction, d, LPK_S_Q ) );
		}
	}
	return h;
}

// b3ShapeCast (distance.c) of a point of radius r against a hull or a sphere (b3ShapeCastHull's and
// b3ShapeCastSphere's pairs): conservative advancement on the point's distance to the hull (narrow.c's lpkHullSphere)
// or the sphere's centre, 20 iterations, to max( slop, radii - slop ) within a quarter slop, each advance
// lpkRayPlane's; approaching no more, or past the translation, a miss. A start within hits at 0 with no normal, its
// point halfway between the shapes' (pointA + rA n and pointB - rB n; inside a hull, the point itself)
lpkQueryHit lpkCastPoint( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 c, lpkV3 d, int32_t r, int32_t ep )
{
	bool sphere = s.type == LPK_SHAPE_SPHERE, done = false;
	int32_t rs = sphere ? lpkRescale( s.radius, ep - s.eR ) : 0, slop = lpkRescale( LPK_CAST_SLOP, ep ), alpha = 0;
	int32_t target = lpkMax( slop, lpkAddSat( rs, r ) - slop );
	lpkQueryHit h;
	h.fraction = -1;
	h.normal = lpkV3Make( 0, 0, 0 );
	h.point = h.normal;
	for ( uint32_t i = 0u; i < 20u; ++i )
	{
		if ( !done )
		{
			lpkV3 p = lpkMulAddSV( c, alpha, d, LPK_S_Q );
			lpkHullFace f;
			f.normal = lpkUnit3( p ), f.offset = lpkLen3( p ), f.edge = 0u;
			f = sphere ? f : lpkPointHull( LPK_ARGS_PASS s, p, ep );
			int32_t back = i > 0u ? f.offset - rs : ( f.offset > 0 ? lpkAsr32( f.offset - rs + r, 1 ) : 0 ); // b3's
			done = f.offset < target + lpkAsr32( slop, 2 );
			h.fraction = done ? alpha : -1;
			h.normal = done && i > 0u ? f.normal : h.normal;
			h.point = done ? lpkMulSubSV( p, back, f.normal, LPK_S_Q ) : h.point;
			int64_t den = lpkDot64( d, f.normal );
			int64_t next = (int64_t)alpha; // in 64 bits: a far crossing's step saturates at 2^31 - 1, alpha below 2^30
			next += done || den >= 0 ? 0 : lpkRayPlane( lpkMulWide( target - f.offset, LPK_ONE ), den );
			done = done || den >= 0 || next >= LPK_ONE;
			alpha = done ? alpha : (int32_t)next;
		}
	}
	return h;
}
