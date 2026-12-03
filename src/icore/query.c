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

// a hull's vertex in P units (narrow.c's lpkVertex; a half-edge's origin is bits 16-23)
LPK_FN lpkV3 lpkQVertex( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t v, int32_t ep )
{
	return lpkRescale3( LPK_BUF( vertices )[s.vertexStart + v].p, ep - s.eR );
}

// wheel.c's rim cosines (k + 6: its sines), Q1.30 of its floats: 0.70710678f is 11863283 2^-24, so 759250112 exactly
LPK_FN int32_t lpkRim( uint32_t k )
{
	int32_t m = ( k & 1u ) == 1u ? 759250112 : ( ( k & 3u ) == 2u ? 0 : LPK_ONE );
	return ( ( k + 1u ) & 7u ) < 3u ? m : -m;
}

LPK_FN lpkV3 lpkRimPoint( lpkV3 c, lpkV3 rh, lpkV3 rv, uint32_t k )
{
	return lpkAddSat3( c, lpkAddSat3( lpkMulSV( lpkRim( k ), rh, LPK_S_Q ), lpkMulSV( lpkRim( k + 6u ), rv, LPK_S_Q ) ) );
}

// y (on the disc's plane, axle its normal) inside every rim side (outward: side x axle)
LPK_FN bool lpkInDisc( lpkV3 c, lpkV3 rh, lpkV3 rv, lpkV3 axle, lpkV3 y )
{
	bool in = true;
	for ( uint32_t k = 0u; k < 8u; ++k )
	{
		lpkV3 a = lpkRimPoint( c, rh, rv, k ), u = lpkUnit3( lpkSubSat3( lpkRimPoint( c, rh, rv, k + 1u ), a ) );
		in = in && lpkDot3( lpkCross3( u, axle, LPK_S_Q ), lpkSubSat3( y, a ), LPK_S_Q ) <= 0;
	}
	return in;
}

// The disc's point nearest x: x on its plane when that is inside, else the nearest point of the rim's sides
LPK_FN lpkV3 lpkOnDisc( lpkV3 c, lpkV3 rh, lpkV3 rv, lpkV3 axle, lpkV3 x )
{
	lpkV3 y = lpkMulSubSV( x, lpkDot3( axle, lpkSubSat3( x, c ), LPK_S_Q ), axle, LPK_S_Q ), best = y;
	int32_t dist = LPK_MAX32;
	for ( uint32_t k = 0u; k < 8u; ++k )
	{
		lpkV3 a = lpkRimPoint( c, rh, rv, k ), e = lpkSubSat3( lpkRimPoint( c, rh, rv, k + 1u ), a ), u = lpkUnit3( e );
		lpkV3 z = lpkAddSat3( a, lpkMulSV( lpkClamp( lpkDot3( u, lpkSubSat3( x, a ), LPK_S_Q ), 0, lpkLen3( e ) ), u,
										   LPK_S_Q ) );
		best = lpkLen3( lpkSubSat3( x, z ) ) < dist ? z : best;
		dist = lpkMin( dist, lpkLen3( lpkSubSat3( x, z ) ) );
	}
	return lpkInDisc( c, rh, rv, axle, y ) ? y : best;
}

// p's least distance from segment a + l e (l in [0, 1]) as a hit: the distance, the unit from the segment to p, the
// segment's point. The ends decided exactly ((p - a) . e against 0 and e . e, below 2^60 in the framing), else l
// lpkRayPlane's (within 5 units of 2^-30) and the point rounded (sqrt(3)/2)
LPK_FN lpkQueryHit lpkPointSeg( lpkV3 p, lpkV3 a, lpkV3 e )
{
	int64_t pe = lpkDot64( lpkSubSat3( p, a ), e ), ee = lpkDot64( e, e );
	lpkQueryHit h;
	h.point = pe <= 0 ? a
					  : ( pe >= ee ? lpkAddSat3( a, e ) : lpkAddSat3( a, lpkMulSV( lpkRayPlane( pe, ee ), e, LPK_S_Q ) ) );
	h.normal = lpkUnit3( lpkSubSat3( p, h.point ) ), h.fraction = lpkLen3( lpkSubSat3( p, h.point ) );
	return h;
}

// The least distance of segments a + s ea and b + t eb (s, t in [0, 1]) as a hit: the distance, the unit from A to B,
// B's point. n = ea x eb exact in 64 bits, narrowed: s and t from (w x eb) . n / |n|^2 and (w x ea) . n / |n|^2 (w =
// b - a; Q1.30, each cross narrowed by its own msb; past 2 clamped, uncounted); both inside by their error e = 64 +
// 2^(msb(w x e) - msb(n) + 7): |n . w| / |n| less 1 + |w| 2^-25 (infinity norms); else (n = 0 too) the least of the
// four ends' distances to the other segment less K = 2 + (6 (|ea| + |eb|) + 25 |w|) 2^-24, rounded up ([f])
LPK_FN lpkQueryHit lpkSegments( lpkV3 a, lpkV3 ea, lpkV3 b, lpkV3 eb )
{
	lpkV3 w = lpkSubSat3( b, a );
	int32_t mn = lpkCrossMsb( ea, eb ), ms = lpkCrossMsb( w, eb ), mt = lpkCrossMsb( w, ea ), en = lpkMax( mn - 27, 0 );
	int32_t es = lpkMax( ms - 27, 0 ), et = lpkMax( mt - 27, 0 );
	lpkV3 n = lpkCrossNarrow( ea, eb, en ), m = lpkUnit3( n );
	int64_t nn = lpkDot64( n, n );
	int32_t s = lpkRayPlane( lpkDot64( lpkCrossNarrow( w, eb, es ), n ), nn ), hs = lpkClamp( es - en, 0, 30 );
	int32_t t = lpkRayPlane( lpkDot64( lpkCrossNarrow( w, ea, et ), n ), nn ), ht = lpkClamp( et - en, 0, 30 );
	s = lpkRescale( lpkClamp( s, -lpkAsr32( LPK_MAX32, hs ), lpkAsr32( LPK_MAX32, hs ) ), lpkMax( en - es, -30 ) );
	t = lpkRescale( lpkClamp( t, -lpkAsr32( LPK_MAX32, ht ), lpkAsr32( LPK_MAX32, ht ) ), lpkMax( en - et, -30 ) );
	int32_t ds = 64 + ( 1 << lpkClamp( ms - mn + 7, 0, 30 ) ), dt = 64 + ( 1 << lpkClamp( mt - mn + 7, 0, 30 ) );
	int32_t d = lpkDot3( m, w, LPK_S_Q ), cw = lpkAsr32( lpkMaxAbs3( w ) + ( 1 << 25 ) - 1, 25 );
	int64_t k = lpkMulWide( lpkMaxAbs3( ea ), 6 ) + lpkMulWide( lpkMaxAbs3( eb ), 6 ) + lpkMulWide( lpkMaxAbs3( w ), 25 );
	int32_t kk = 2 + (int32_t)lpkAsr64( k + ( 1 << 24 ) - 1, 24 ); // K, rounded up
	bool inside = nn > 0 && s > ds && s < LPK_ONE - ds && t > dt && t < LPK_ONE - dt;
	lpkQueryHit h = lpkPointSeg( a, b, eb ), e = lpkPointSeg( lpkAddSat3( a, ea ), b, eb ); // A's ends: B's points
	h = e.fraction < h.fraction ? e : h;
	h.normal = lpkV3Make( -h.normal.x, -h.normal.y, -h.normal.z );
	e = lpkPointSeg( b, a, ea ), e.point = b;
	h = e.fraction < h.fraction ? e : h;
	e = lpkPointSeg( lpkAddSat3( b, eb ), a, ea ), e.point = lpkAddSat3( b, eb );
	h = e.fraction < h.fraction ? e : h;
	h.point = inside ? lpkAddSat3( b, lpkMulSV( t, eb, LPK_S_Q ) ) : h.point;
	h.normal = inside ? ( d < 0 ? lpkV3Make( -m.x, -m.y, -m.z ) : m ) : h.normal;
	h.fraction = lpkMax( inside ? lpkAbs( d ) - 1 - cw : h.fraction - kk, 0 );
	return h;
}

// The disc's gap along n ([f]): its rim points' least less the hull's vertices' most (a sphere's centre)
LPK_FN int32_t lpkDiscGap( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 p, lpkV3 rh, lpkV3 rv, lpkV3 n,
						   int32_t ep )
{
	int32_t lo = LPK_MAX32, hi = s.type == LPK_SHAPE_SPHERE ? 0 : -LPK_MAX32;
	for ( uint32_t k = 0u; k < 8u; ++k )
	{
		lo = lpkMin( lo, lpkDot3( n, lpkRimPoint( p, rh, rv, k ), LPK_S_Q ) );
	}
	for ( uint32_t k = 0u; k < LPK_HULL_VERTICES; ++k )
	{
		if ( s.type != LPK_SHAPE_SPHERE && k < s.vertexCount )
		{
			hi = lpkMax( hi, lpkDot3( n, lpkQVertex( LPK_ARGS_PASS s, k, ep ), LPK_S_Q ) );
		}
	}
	return lpkSubSat( lo, hi );
}

// The disc's pick ([f]): a feature within bound (its value dist, its normal n, the cast's point x) by its gap along
// n, the largest kept (the first of equals); its point on the hull, dist back along n
LPK_FN lpkQueryHit lpkCastPick( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 p, lpkV3 rh, lpkV3 rv, int32_t ep,
								lpkQueryHit pk, int32_t bound, int32_t dist, lpkV3 n, lpkV3 x )
{
	lpkQueryHit c;
	c.fraction = dist <= bound ? lpkDiscGap( LPK_ARGS_PASS s, p, rh, rv, n, ep ) : pk.fraction;
	c.normal = n, c.point = lpkMulSubSV( x, dist, n, LPK_S_Q );
	return c.fraction > pk.fraction ? c : pk;
}

// b3ShapeCast (distance.c) of a point, or of the tyre's disc (rh, rv: its rim's heading and down, rim long; zero for a
// point), of radius r against a hull or a sphere (b3ShapeCastHull's and b3ShapeCastSphere's pairs): conservative
// advancement on the least distance over features, 20 iterations, to max( slop, radii - slop ) within a quarter slop,
// each advance lpkRayPlane's; approaching no more, or past the translation, a miss. The features: a rim point (the
// point) and the hull (narrow.c's lpkHullSphere) or the sphere's centre, a hull vertex or the centre and the disc, a
// hull edge and a rim side (segment and segment, by their units). A disc that starts through a hull (a side through
// it, an edge through the disc) is at 0 there. A start within hits at 0 with no normal, its point halfway between the
// shapes' (pointA + rA n and pointB - rB n)
lpkQueryHit lpkCast( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 c, lpkV3 rh, lpkV3 rv, lpkV3 d, int32_t r,
					 int32_t ep )
{
	bool sphere = s.type == LPK_SHAPE_SPHERE, done = false, disc = lpkMaxAbs3( rh ) > 0 || lpkMaxAbs3( rv ) > 0;
	int32_t rs = sphere ? lpkRescale( s.radius, ep - s.eR ) : 0, slop = lpkRescale( LPK_CAST_SLOP, ep ), alpha = 0;
	bool pick = false; // the hit's pass again ([f])
	int32_t bound = 0;
	int32_t target = lpkMax( slop, lpkAddSat( rs, r ) - slop );
	lpkV3 axle = lpkCross3( lpkUnit3( rh ), lpkUnit3( rv ), LPK_S_Q ), zero = lpkV3Make( 0, 0, 0 );
	int32_t len = lpkLen3( d );
	len = lpkAddSat( len, lpkAsr32( len, 27 ) + 2 ); // |d| rounded up (lpkUnit3 within 2^-27 of 1, [f])
	lpkQueryHit h;
	h.fraction = -1;
	h.normal = zero;
	h.point = zero;
	for ( uint32_t i = 0u; i < 21u; ++i ) // 20 advances; the hit's pass again to pick its normal ([f])
	{
		if ( ( !done && i < 20u ) || pick )
		{
			lpkV3 p = lpkMulAddSV( c, alpha, d, LPK_S_Q );
			lpkQueryHit pk = h;
			int32_t dn = 0; // the segments' largest band
			pk.fraction = -LPK_MAX32 - 1;
			lpkV3 at = disc && sphere ? lpkOnDisc( p, rh, rv, axle, zero ) : p; // the cast's nearest point
			lpkHullFace f;
			f.normal = lpkUnit3( at ), f.offset = lpkLen3( at ), f.edge = 0u;
			for ( uint32_t k = 0u; k < 8u; ++k ) // a rim point and the hull
			{
				if ( !sphere && ( k == 0u || disc ) )
				{
					lpkV3 x = lpkRimPoint( p, rh, rv, k );
					lpkHullFace g = lpkPointHull( LPK_ARGS_PASS s, x, ep );
					at = k == 0u || g.offset < f.offset ? x : at;
					f = k == 0u || g.offset < f.offset ? g : f;
					pk = pick ? lpkCastPick( LPK_ARGS_PASS s, p, rh, rv, ep, pk, bound, g.offset, g.normal, x ) : pk;
				}
			}
			for ( uint32_t k = 0u; k < LPK_HULL_VERTICES; ++k ) // a hull vertex and the disc
			{
				if ( disc && !sphere && k < s.vertexCount )
				{
					lpkV3 x = lpkQVertex( LPK_ARGS_PASS s, k, ep ), y = lpkOnDisc( p, rh, rv, axle, x );
					int32_t dist = lpkLen3( lpkSubSat3( y, x ) );
					f.normal = dist < f.offset ? lpkUnit3( lpkSubSat3( y, x ) ) : f.normal;
					at = dist < f.offset ? y : at;
					lpkV3 u = pick ? lpkUnit3( lpkSubSat3( y, x ) ) : zero;
					pk = pick ? lpkCastPick( LPK_ARGS_PASS s, p, rh, rv, ep, pk, bound, dist, u, y ) : pk;
					f.offset = lpkMin( dist, f.offset );
				}
			}
			for ( uint32_t e = 0u; e < LPK_HULL_EDGES; e += 2u ) // a hull edge and a rim side; through the disc
			{
				if ( disc && !sphere && e < s.edgeCount )
				{
					lpkV3 a = lpkQVertex( LPK_ARGS_PASS s, ( LPK_BUF( edges )[s.edgeStart + e] >> 16u ) & 255u, ep );
					lpkV3 ea = lpkSubSat3( lpkQVertex( LPK_ARGS_PASS s, ( LPK_BUF( edges )[s.edgeStart + e + 1u] >> 16u ) & 255u,
													   ep ), a );
					int32_t sa = lpkDot3( axle, lpkSubSat3( p, a ), LPK_S_Q );
					int32_t sb = lpkDot3( axle, lpkSubSat3( p, lpkAddSat3( a, ea ) ), LPK_S_Q );
					lpkV3 x = lpkAddSat3( a, lpkMulSV( lpkDivClamp( sa, sa - sb, LPK_S_Q, LPK_ONE ), ea, LPK_S_Q ) );
					bool through = i == 0u && ( sa < 0 ) != ( sb < 0 ) && f.offset > 0;
					through = through && lpkInDisc( p, rh, rv, axle, x );
					f.normal = through ? zero : f.normal;
					at = through ? x : at;
					f.offset = through ? 0 : f.offset;
					for ( uint32_t k = 0u; k < 8u; ++k )
					{
						lpkV3 b = lpkRimPoint( p, rh, rv, k ), eb = lpkSubSat3( lpkRimPoint( p, rh, rv, k + 1u ), b );
						lpkQueryHit g = lpkSegments( a, ea, b, eb );
						int64_t bd = lpkMulWide( lpkMaxAbs3( lpkSubSat3( b, a ) ), 4 ) + lpkMaxAbs3( ea ) + lpkMaxAbs3( eb );
						int32_t dist = g.fraction;
						dn = lpkMax( dn, 9 + (int32_t)lpkAsr64( bd + 2097151, 21 ) ); // 9 + ceil( (...) 2^-21 ) ([f])
						pk = pick ? lpkCastPick( LPK_ARGS_PASS s, p, rh, rv, ep, pk, bound, dist, g.normal, g.point ) : pk;
						f.normal = dist < f.offset ? g.normal : f.normal;
						at = dist < f.offset ? g.point : at;
						f.offset = lpkMin( dist, f.offset );
					}
				}
			}
			for ( uint32_t k = 0u; k < 8u; ++k ) // at the start, a rim side through the hull
			{
				if ( i == 0u && disc && !sphere && f.offset > 0 )
				{
					lpkV3 x = lpkRimPoint( p, rh, rv, k ), e = lpkSubSat3( lpkRimPoint( p, rh, rv, k + 1u ), x );
					lpkQueryHit g = lpkRayHull( LPK_ARGS_PASS s, x, e, ep );
					at = g.fraction >= 0 ? lpkMulAddSV( x, g.fraction, e, LPK_S_Q ) : at;
					f.normal = g.fraction >= 0 ? zero : f.normal;
					f.offset = g.fraction >= 0 ? 0 : f.offset;
				}
			}
			int32_t back = i > 0u ? f.offset - rs : ( f.offset > 0 ? lpkAsr32( f.offset - rs + r, 1 ) : 0 ); // b3's
			done = f.offset < target + lpkAsr32( slop, 2 );
			h.fraction = done ? alpha : -1;
			h.normal = done && i > 0u ? f.normal : h.normal;
			h.point = done ? lpkMulSubSV( at, back, f.normal, LPK_S_Q ) : h.point;
			h.normal = pick ? pk.normal : h.normal;
			h.point = pick ? pk.point : h.point;
			pick = !pick && h.fraction >= 0 && i > 0u && disc && !sphere; // a hit: pick on the next pass
			int32_t ed = lpkRescale( 3, ep - s.eR ) + lpkAsr32( f.offset, 25 ) + 20; // e_d / 2 ([f]), rounded up
			bound = lpkAddSat( f.offset, lpkAddSat( dn, ed + ed ) );			  // the least and T
			int32_t gap = disc ? lpkDiscGap( LPK_ARGS_PASS s, p, rh, rv, f.normal, ep ) : 0; // along the normal ([f])
			int32_t sep = disc ? lpkMin( f.offset, lpkSubSat( gap, 2 ) ) : f.offset;
			bool far = sep > target; // the plane's step (moving away a miss), else only the 1-Lipschitz one
			int64_t den = lpkDot64( d, f.normal );
			int32_t step = done || den >= 0 || !far ? 0 : lpkRayPlane( lpkMulWide( target - sep, LPK_ONE ), den );
			int32_t lip = lpkRayPlane( lpkMulWide( f.offset - target, LPK_ONE ), lpkMulWide( len, LPK_ONE ) );
			step = disc && !done ? lpkMax( step, lip ) : step;
			int64_t next = (int64_t)alpha + step; // in 64 bits: a far crossing saturates the step to 2^31 - 1
			done = done || ( den >= 0 && far ) || next >= LPK_ONE;
			alpha = done ? alpha : (int32_t)next;
		}
	}
	return h;
}
