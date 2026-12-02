// SPDX-License-Identifier: MIT
// narrow.c: step 2a's narrowphase (narrow.h), a kernel of the subset (lpk.h). Lengths inside a pair are at the pair's
// scale e_p ("P units", Q8.24 x 2^e_p); directions and rotations Q1.30.
#include "narrow.h"

// Box3D's tolerances at the pair's scale are computed from these (Q8.24 at e_p = 0)
#define LPK_FACE_TOLERANCE 41943 // 0.5 linear slop, 2.5 mm: face B over face A, and the edge's absolute preference
#define LPK_EDGE_RELATIVE 966367642 // 0.9: an edge contact replaces the face's when edge > 0.9 face + tolerance
#define LPK_PARALLEL_SQ 26844		// 0.005^2: edges closer to parallel give no axis (B3_PARALLEL_EDGE_TOL)
#define LPK_RECYCLE 209715			// Box3D's recycle distance, 10 linear slop (5 cm), Q9.22
#define LPK_SPECULATIVE 83886		// Box3D's speculative distance, 4 linear slop (2 cm), Q9.22
#define LPK_RECYCLE_APART LPK_SPECULATIVE // a pair without points recycles within it
#define LPK_RECYCLE_ANGULAR 1065585552 // cos^2 of 5 degrees, Q1.30 (B3_CONTACT_RECYCLE_ANGULAR_DISTANCE)

// Three columns: a rotation's matrix, or one body's axes in another's frame
LPK_STRUCT( lpkM3 )
{
	lpkV3 c0;
	lpkV3 c1;
	lpkV3 c2;
};

LPK_FN int32_t lpkGet( lpkV3 v, int32_t i )
{
	return i == 0 ? v.x : ( i == 1 ? v.y : v.z );
}

LPK_FN lpkV3 lpkSet( lpkV3 v, int32_t i, int32_t x )
{
	lpkV3 r = v;
	if ( i == 0 )
	{
		r.x = x;
	}
	else if ( i == 1 )
	{
		r.y = x;
	}
	else
	{
		r.z = x;
	}
	return r;
}

LPK_FN lpkV3 lpkCol( lpkM3 m, int32_t j )
{
	return j == 0 ? m.c0 : ( j == 1 ? m.c1 : m.c2 );
}

LPK_FN int32_t lpkSign( int32_t x )
{
	return x < 0 ? -1 : 1;
}

// b3MakeMatrixFromQuat, Q1.30
LPK_FN lpkM3 lpkMatrix( lpkQ4 q )
{
	int32_t one = 1 << LPK_S_Q;
	lpkM3 m;
	m.c0 = lpkV3Make( lpkSubSat( one, lpkSum2( q.y, q.y, q.z, q.z, 29 ) ), lpkSum2( q.x, q.y, q.s, q.z, 29 ),
					  lpkDif2( q.x, q.z, q.s, q.y, 29 ) );
	m.c1 = lpkV3Make( lpkDif2( q.x, q.y, q.s, q.z, 29 ), lpkSubSat( one, lpkSum2( q.x, q.x, q.z, q.z, 29 ) ),
					  lpkSum2( q.y, q.z, q.s, q.x, 29 ) );
	m.c2 = lpkV3Make( lpkSum2( q.x, q.z, q.s, q.y, 29 ), lpkDif2( q.y, q.z, q.s, q.x, 29 ),
					  lpkSubSat( one, lpkSum2( q.x, q.x, q.y, q.y, 29 ) ) );
	return m;
}

// m^T v
LPK_FN lpkV3 lpkMulTV( lpkM3 m, lpkV3 v )
{
	return lpkV3Make( lpkDot3( m.c0, v, LPK_S_Q ), lpkDot3( m.c1, v, LPK_S_Q ), lpkDot3( m.c2, v, LPK_S_Q ) );
}

// m v
LPK_FN lpkV3 lpkMulMV( lpkM3 m, lpkV3 v )
{
	return lpkV3Make( lpkSum3( m.c0.x, v.x, m.c1.x, v.y, m.c2.x, v.z, LPK_S_Q ),
					  lpkSum3( m.c0.y, v.x, m.c1.y, v.y, m.c2.y, v.z, LPK_S_Q ),
					  lpkSum3( m.c0.z, v.x, m.c1.z, v.y, m.c2.z, v.z, LPK_S_Q ) );
}

LPK_FN lpkM3 lpkTranspose( lpkM3 m )
{
	lpkM3 t;
	t.c0 = lpkV3Make( m.c0.x, m.c1.x, m.c2.x );
	t.c1 = lpkV3Make( m.c0.y, m.c1.y, m.c2.y );
	t.c2 = lpkV3Make( m.c0.z, m.c1.z, m.c2.z );
	return t;
}

// (b - a) on one axis, from Q32.32 to a shift sh more bits, rounded as lpkPosDeltaAxis
LPK_FN int32_t lpkDeltaAt( int64_t a, int64_t b, int32_t sh )
{
	int64_t d = lpkSubWrap64( b, a );
	int64_t offset = (int64_t)1 << ( sh - 1 );
	return lpkSat32( lpkAsr64( lpkAddWrap64( d, d < 0 ? offset - 1 : offset ), sh ) );
}

LPK_FN lpkV3 lpkHalfP( lpkShape s, int32_t ep )
{
	return lpkV3Make( lpkRescale( s.ext.x, ep - s.eR ), lpkRescale( s.ext.y, ep - s.eR ),
					  lpkRescale( s.ext.z, ep - s.eR ) );
}

// One point at p (the frame body's frame, P units) with separation sep (P units); kept within the margin
LPK_FN lpkContactOut lpkAddPoint( lpkContactOut c, lpkV3 p, int32_t sep, uint32_t id, int32_t margin )
{
	lpkContactOut r = c;
	if ( sep <= margin && r.pointCount < 4u )
	{
		lpkPointOut o;
		o.anchorA = p;
		o.anchorB = lpkV3Make( 0, 0, 0 );
		o.separation = sep;
		o.id = id;
		r.points[r.pointCount] = o;
		r.pointCount = r.pointCount + 1u;
	}
	return r;
}

LPK_FN lpkContactOut lpkEmptyContact( void )
{
	lpkContactOut c;
	lpkPointOut o;
	o.anchorA = lpkV3Make( 0, 0, 0 );
	o.anchorB = lpkV3Make( 0, 0, 0 );
	o.separation = 0;
	o.id = 0u;
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		c.points[i] = o;
	}
	c.normal = lpkV3Make( 0, 0, 1 << LPK_S_Q );
	c.pointCount = 0u;
	c.recycled = 0u;
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		c.base[i] = 0;
	}
	c.qA = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );
	c.qB = c.qA;
	c.relP = lpkV3Make( 0, 0, 0 );
	c.relQ = c.qA;
	return c;
}

// The plane of a side of the reference face: d = sgn x_axis - lim (inside when d <= 0)
LPK_FN int32_t lpkSide( lpkV3 p, int32_t axis, int32_t sgn, int32_t lim )
{
	return lpkSubSat( sgn * lpkGet( p, axis ), lim );
}

// The reference box's face `axis` (half extents a) against the incident box (half extents b, centre t and axes m in the
// reference frame): the incident face most against the normal, clipped to the reference face's four sides (Sutherland-
// Hodgman), its points within the margin at the middle between the two faces, at most four kept (the deepest, the
// farthest from it, then the largest triangle on each side). Points in the reference frame, normal toward the incident
// box.
LPK_FN lpkContactOut lpkFaceClip( lpkV3 a, lpkV3 b, lpkV3 t, lpkM3 m, int32_t axis, int32_t margin, uint32_t idBase )
{
	int32_t s = lpkSign( lpkGet( t, axis ) );
	int32_t j = 0;
	int32_t best = -1;
	for ( int32_t k = 0; k < 3; ++k )
	{
		int32_t c = lpkAbs( lpkGet( lpkCol( m, k ), axis ) );
		if ( c > best )
		{
			best = c;
			j = k;
		}
	}
	int32_t towards = -s * lpkSign( lpkGet( lpkCol( m, j ), axis ) ); // the incident face's side of its centre
	int32_t k1 = j == 2 ? 0 : j + 1;
	int32_t k2 = 3 - j - k1;
	lpkV3 fc = lpkAddSat3( t, lpkMulSV( towards * lpkGet( b, j ), lpkCol( m, j ), LPK_S_Q ) );
	lpkV3 u = lpkMulSV( lpkGet( b, k1 ), lpkCol( m, k1 ), LPK_S_Q );
	lpkV3 w = lpkMulSV( lpkGet( b, k2 ), lpkCol( m, k2 ), LPK_S_Q );

	LPK_ARRAY( lpkV3, poly, 8 );
	LPK_ARRAY( uint32_t, ids, 8 );
	LPK_ARRAY( lpkV3, next, 8 );
	LPK_ARRAY( uint32_t, nextIds, 8 );
	poly[0] = lpkAddSat3( lpkAddSat3( fc, u ), w );
	poly[1] = lpkAddSat3( lpkSubSat3( fc, u ), w );
	poly[2] = lpkSubSat3( lpkSubSat3( fc, u ), w );
	poly[3] = lpkSubSat3( lpkAddSat3( fc, u ), w );
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		ids[i] = i + 1u;
		next[i] = poly[i];
		nextIds[i] = 0u;
	}
	for ( uint32_t i = 4u; i < 8u; ++i )
	{
		poly[i] = poly[0];
		ids[i] = 0u;
		next[i] = poly[0];
		nextIds[i] = 0u;
	}
	uint32_t count = 4u;
	int32_t i1 = axis == 2 ? 0 : axis + 1;
	int32_t i2 = 3 - axis - i1;
	for ( uint32_t plane = 0u; plane < 4u; ++plane )
	{
		int32_t pa = plane < 2u ? i1 : i2;
		int32_t ps = ( plane & 1u ) == 0u ? 1 : -1;
		int32_t lim = lpkGet( a, pa );
		uint32_t n = 0u;
		for ( uint32_t e = 0u; e < count; ++e )
		{
			lpkV3 p = poly[e];
			lpkV3 q = poly[e + 1u < count ? e + 1u : 0u];
			int32_t dp = lpkSide( p, pa, ps, lim );
			int32_t dq = lpkSide( q, pa, ps, lim );
			if ( dp <= 0 && n < 8u )
			{
				next[n] = p;
				nextIds[n] = ids[e];
				n = n + 1u;
			}
			if ( ( ( dp < 0 && dq > 0 ) || ( dp > 0 && dq < 0 ) ) && n < 8u )
			{
				int32_t f = lpkDivQ31( dp, lpkSubSat( dp, dq ), LPK_S_Q ); // in [0, 1]
				lpkV3 d = lpkSubSat3( q, p );
				next[n] = lpkAddSat3( p, lpkMulSV( f, d, LPK_S_Q ) );
				nextIds[n] = 16u | plane << 2u | ( e & 3u ) | ( dp <= 0 ? 0u : 64u );
				n = n + 1u;
			}
		}
		for ( uint32_t e = 0u; e < n; ++e )
		{
			poly[e] = next[e];
			ids[e] = nextIds[e];
		}
		count = n;
	}

	// separations, and the deepest point
	LPK_ARRAY( int32_t, seps, 8 );
	uint32_t deepest = 0u;
	for ( uint32_t e = 0u; e < 8u; ++e )
	{
		seps[e] = 0;
		if ( e < count )
		{
			seps[e] = lpkSubSat( s * lpkGet( poly[e], axis ), lpkGet( a, axis ) );
			deepest = seps[e] < seps[deepest] ? e : deepest;
		}
	}
	// the reduction: the deepest, the farthest from it in the face, the largest triangle each side of their line
	uint32_t pick0 = deepest;
	uint32_t pick1 = deepest;
	int32_t far = -1;
	for ( uint32_t e = 0u; e < count; ++e )
	{
		lpkV3 d = lpkSubSat3( poly[e], poly[pick0] );
		int32_t d2 = lpkSum2( lpkGet( d, i1 ), lpkGet( d, i1 ), lpkGet( d, i2 ), lpkGet( d, i2 ), 24 );
		if ( d2 > far )
		{
			far = d2;
			pick1 = e;
		}
	}
	uint32_t pick2 = pick0;
	uint32_t pick3 = pick0;
	int32_t maxArea = 0;
	int32_t minArea = 0;
	lpkV3 edge = lpkSubSat3( poly[pick1], poly[pick0] );
	for ( uint32_t e = 0u; e < count; ++e )
	{
		lpkV3 d = lpkSubSat3( poly[e], poly[pick0] );
		int32_t area = lpkDif2( lpkGet( edge, i1 ), lpkGet( d, i2 ), lpkGet( edge, i2 ), lpkGet( d, i1 ), 24 );
		if ( area > maxArea )
		{
			maxArea = area;
			pick2 = e;
		}
		if ( area < minArea )
		{
			minArea = area;
			pick3 = e;
		}
	}

	lpkContactOut r = lpkEmptyContact();
	for ( uint32_t e = 0u; e < count; ++e )
	{
		bool keep = count <= 4u || e == pick0 || e == pick1 || e == pick2 || e == pick3;
		if ( keep )
		{
			// at the middle: half the separation back toward the reference face
			lpkV3 p = lpkSet( poly[e], axis, lpkSubSat( lpkGet( poly[e], axis ), s * lpkAsr32( seps[e], 1 ) ) );
			r = lpkAddPoint( r, p, seps[e], idBase | (uint32_t)j << 8u | ids[e], margin );
		}
	}
	r.normal = lpkSet( lpkV3Make( 0, 0, 0 ), axis, s * ( 1 << LPK_S_Q ) );
	return r;
}

// Two boxes in A's frame: t B's centre, m B's axes; the separating axes, then a face clip or an edge pair
LPK_FN lpkContactOut lpkBoxBox( lpkV3 a, lpkV3 b, lpkV3 t, lpkM3 m, int32_t margin, int32_t ep )
{
	int32_t tol = lpkRescale( LPK_FACE_TOLERANCE, ep );
	lpkM3 mt = lpkTranspose( m ); // A's axes in B's frame
	int32_t faceA = -LPK_MAX32;
	int32_t axisA = 0;
	int32_t faceB = -LPK_MAX32;
	int32_t axisB = 0;
	lpkV3 tb = lpkMulTV( m, t ); // B's centre from A, in B's frame
	for ( int32_t i = 0; i < 3; ++i )
	{
		lpkV3 r = lpkCol( mt, i ); // row i of m
		int32_t rb = lpkSum3( lpkAbs( r.x ), b.x, lpkAbs( r.y ), b.y, lpkAbs( r.z ), b.z, LPK_S_Q );
		int32_t sa = lpkSubSat( lpkSubSat( lpkAbs( lpkGet( t, i ) ), lpkGet( a, i ) ), rb );
		if ( sa > faceA )
		{
			faceA = sa;
			axisA = i;
		}
		lpkV3 c = lpkCol( m, i );
		int32_t ra = lpkSum3( lpkAbs( c.x ), a.x, lpkAbs( c.y ), a.y, lpkAbs( c.z ), a.z, LPK_S_Q );
		int32_t sb = lpkSubSat( lpkSubSat( lpkAbs( lpkGet( tb, i ) ), lpkGet( b, i ) ), ra );
		if ( sb > faceB )
		{
			faceB = sb;
			axisB = i;
		}
	}
	// edges: L = A_i x B_j, |L| = sqrt( 1 - m_ij^2 ); its separation ( |t.L| - rA - rB ) / |L|
	int32_t edgeSep = -LPK_MAX32;
	lpkV3 edgeAxis = lpkV3Make( 0, 0, 0 );
	int32_t edgeI = -1;
	int32_t edgeJ = 0;
	for ( int32_t i = 0; i < 3; ++i )
	{
		for ( int32_t j = 0; j < 3; ++j )
		{
			lpkV3 c = lpkCol( m, j );
			int32_t cij = lpkGet( c, i );
			int32_t l2 = lpkSubSat( 1 << LPK_S_Q, lpkMul( cij, cij, LPK_S_Q ) );
			if ( l2 > LPK_PARALLEL_SQ )
			{
				lpkV3 ei = lpkSet( lpkV3Make( 0, 0, 0 ), i, 1 << LPK_S_Q );
				lpkV3 l = lpkCross3( ei, c, LPK_S_Q );
				int32_t len = lpkSqrt( l2, LPK_S_Q );
				int32_t ra = lpkSum3( lpkAbs( l.x ), a.x, lpkAbs( l.y ), a.y, lpkAbs( l.z ), a.z, LPK_S_Q );
				lpkV3 lb = lpkMulTV( m, l ); // L in B's frame
				int32_t rb = lpkSum3( lpkAbs( lb.x ), b.x, lpkAbs( lb.y ), b.y, lpkAbs( lb.z ), b.z, LPK_S_Q );
				int32_t tl = lpkDot3( t, l, LPK_S_Q );
				int32_t num = lpkSubSat( lpkSubSat( lpkAbs( tl ), ra ), rb );
				int32_t sep = lpkDivQ31( num, len, LPK_S_Q );
				if ( sep > edgeSep )
				{
					edgeSep = sep;
					edgeI = i;
					edgeJ = j;
					edgeAxis = lpkUnit3( tl < 0 ? lpkV3Make( -l.x, -l.y, -l.z ) : l );
				}
			}
		}
	}
	lpkContactOut r = lpkEmptyContact();
	int32_t worst = lpkMax( lpkMax( faceA, faceB ), edgeSep );
	if ( worst > margin )
	{
		return r;
	}
	bool useB = faceB > lpkAddSat( faceA, tol );
	int32_t face = useB ? faceB : faceA;
	// Box3D tuned the edge's relative slack (0.1 face) for faces within its speculative distance; a grown margin lets
	// a face lie farther, so past that distance the slack stays at its value there and an edge must truly be nearer
	int32_t within = lpkMin( face, lpkRescale( LPK_SPECULATIVE, ep - 2 ) );
	int32_t prefer = lpkAddSat( lpkMul( LPK_EDGE_RELATIVE, within, LPK_S_Q ), lpkSubSat( face, within ) );
	if ( edgeI >= 0 && edgeSep > lpkAddSat( prefer, tol ) )
	{
		// the edge pair: A's edge along i and B's along j at their supports, the middle of their closest points
		lpkV3 pa = lpkV3Make( 0, 0, 0 );
		lpkV3 pb = t;
		for ( int32_t k = 0; k < 3; ++k )
		{
			if ( k != edgeI )
			{
				pa = lpkSet( pa, k, lpkSign( lpkGet( edgeAxis, k ) ) * lpkGet( a, k ) );
			}
			if ( k != edgeJ )
			{
				lpkV3 c = lpkCol( m, k );
				int32_t side = -lpkSign( lpkDot3( c, edgeAxis, LPK_S_Q ) );
				pb = lpkAddSat3( pb, lpkMulSV( side * lpkGet( b, k ), c, LPK_S_Q ) );
			}
		}
		// closest points of pa + x e_i and pb + y c_j: x = ( d - b e ) / den, y = ( b d - e ) / den with
		// b = e_i . c_j, d = e_i . (pb - pa), e = c_j . (pb - pa), den = 1 - b^2 (> the parallel tolerance)
		lpkV3 cj = lpkCol( m, edgeJ );
		lpkV3 w = lpkSubSat3( pb, pa );
		int32_t bb = lpkGet( cj, edgeI );
		int32_t d = lpkGet( w, edgeI );
		int32_t e = lpkDot3( cj, w, LPK_S_Q );
		int32_t den = lpkSubSat( 1 << LPK_S_Q, lpkMul( bb, bb, LPK_S_Q ) );
		int32_t x = lpkDivClamp( lpkDif2( d, 1 << LPK_S_Q, bb, e, LPK_S_Q ), den, LPK_S_Q, lpkGet( a, edgeI ) );
		int32_t y = lpkDivClamp( lpkDif2( bb, d, e, 1 << LPK_S_Q, LPK_S_Q ), den, LPK_S_Q, lpkGet( b, edgeJ ) );
		lpkV3 qa = lpkSet( pa, edgeI, x );
		lpkV3 qb = lpkAddSat3( pb, lpkMulSV( y, cj, LPK_S_Q ) );
		lpkV3 mid = lpkV3Make( lpkAsr32( lpkAddSat( qa.x, qb.x ), 1 ), lpkAsr32( lpkAddSat( qa.y, qb.y ), 1 ),
							   lpkAsr32( lpkAddSat( qa.z, qb.z ), 1 ) );
		r = lpkAddPoint( r, mid, edgeSep, 0x80000000u | (uint32_t)edgeI << 4u | (uint32_t)edgeJ, margin );
		r.normal = edgeAxis;
	}
	else if ( useB )
	{
		// B's face is the reference: A's centre and axes in B's frame, the points back in A's frame
		lpkV3 ta = lpkMulTV( m, lpkV3Make( -t.x, -t.y, -t.z ) );
		lpkContactOut f = lpkFaceClip( b, a, ta, mt, axisB, margin, 0x40000000u | (uint32_t)axisB << 12u );
		for ( uint32_t k = 0u; k < f.pointCount; ++k )
		{
			lpkPointOut p = f.points[k];
			p.anchorA = lpkAddSat3( lpkMulMV( m, p.anchorA ), t );
			f.points[k] = p;
		}
		lpkV3 n = lpkMulMV( m, f.normal );
		f.normal = lpkV3Make( -n.x, -n.y, -n.z );
		r = f;
	}
	else
	{
		r = lpkFaceClip( a, b, t, m, axisA, margin, (uint32_t)axisA << 12u );
	}
	return r;
}

// A sphere (centre c in the box's frame, radius rad) against a box (half extents a): the box's closest point, or for a
// centre inside, the nearest face. The point at the middle of the gap; the normal from the box to the sphere.
LPK_FN lpkContactOut lpkSphereBox( lpkV3 a, lpkV3 c, int32_t rad, int32_t margin )
{
	lpkV3 q = lpkV3Make( lpkClamp( c.x, -a.x, a.x ), lpkClamp( c.y, -a.y, a.y ), lpkClamp( c.z, -a.z, a.z ) );
	lpkV3 d = lpkSubSat3( c, q );
	lpkV3 n = lpkV3Make( 0, 1 << LPK_S_Q, 0 );
	int32_t dist = 0;
	uint32_t id = 0u;
	if ( d.x == 0 && d.y == 0 && d.z == 0 )
	{
		// inside: the face with the least depth
		int32_t axis = 0;
		int32_t depth = LPK_MAX32;
		for ( int32_t i = 0; i < 3; ++i )
		{
			int32_t di = lpkSubSat( lpkGet( a, i ), lpkAbs( lpkGet( c, i ) ) );
			if ( di < depth )
			{
				depth = di;
				axis = i;
			}
		}
		int32_t s = lpkSign( lpkGet( c, axis ) );
		n = lpkSet( lpkV3Make( 0, 0, 0 ), axis, s * ( 1 << LPK_S_Q ) );
		q = lpkSet( c, axis, s * lpkGet( a, axis ) );
		dist = -depth;
		id = 1u + (uint32_t)axis;
	}
	else
	{
		n = lpkUnit3( d );
		dist = lpkLen3( d );
	}
	int32_t sep = lpkSubSat( dist, rad );
	lpkV3 p = lpkAddSat3( q, lpkMulSV( lpkAsr32( sep, 1 ), n, LPK_S_Q ) );
	lpkContactOut r = lpkAddPoint( lpkEmptyContact(), p, sep, id, margin );
	r.normal = n;
	return r;
}

LPK_FN lpkQ4 lpkConj( lpkQ4 q )
{
	return lpkQ4Make( -q.x, -q.y, -q.z, q.s );
}

LPK_FN int32_t lpkDotQ( lpkQ4 a, lpkQ4 b )
{
	return lpkAddSat( lpkSum3( a.x, b.x, a.y, b.y, a.z, b.z, LPK_S_Q ), lpkMul( a.s, b.s, LPK_S_Q ) );
}

// A shape's farthest extent per axis in its frame, P units (b3BodySim.maxExtent); none for a static body
LPK_FN lpkV3 lpkExtentP( lpkShape s, int32_t ep )
{
	int32_t r = lpkRescale( s.radius, ep - s.eR );
	lpkV3 e = s.type == LPK_SHAPE_BOX ? lpkHalfP( s, ep ) : lpkV3Make( r, r, r );
	return s.fixed != 0 ? lpkV3Make( 0, 0, 0 ) : e;
}

// Box3D's recycling test (b3Collide, in its order): each body turned under 5 degrees since the cache, B's centre in
// A's frame moved under the tolerance, and that distance plus twice the arc of the relative turn at the larger
// extent (b3ModifiedCross) still under it. Lengths in P units; every component gated before it is summed.
LPK_FN bool lpkRecycleTest( lpkContactOut c, lpkPose pa, lpkPose pb, lpkV3 rel, lpkV3 e, int32_t ep )
{
	int32_t tol = lpkRescale( c.pointCount > 0u ? LPK_RECYCLE : LPK_RECYCLE_APART, ep - 2 );
	int32_t angleA = lpkDotQ( pa.q, c.qA );
	int32_t angleB = lpkDotQ( pb.q, c.qB );
	int32_t angular = lpkMin( lpkMul( angleA, angleA, LPK_S_Q ), lpkMul( angleB, angleB, LPK_S_Q ) );
	lpkV3 d = lpkSubSat3( rel, c.relP );
	if ( angular <= LPK_RECYCLE_ANGULAR || lpkAbs( d.x ) >= tol || lpkAbs( d.y ) >= tol || lpkAbs( d.z ) >= tol )
	{
		return false;
	}
	lpkQ4 qr = lpkQuatMul( lpkConj( c.relQ ), lpkQuatMul( lpkConj( pa.q ), pb.q ) );
	lpkV3 aq = lpkV3Make( lpkAbs( qr.x ), lpkAbs( qr.y ), lpkAbs( qr.z ) );
	lpkV3 arc = lpkV3Make( lpkSum2( aq.y, e.z, aq.z, e.y, LPK_S_Q ), lpkSum2( aq.z, e.x, aq.x, e.z, LPK_S_Q ),
						   lpkSum2( aq.x, e.y, aq.y, e.x, LPK_S_Q ) );
	if ( arc.x >= tol || arc.y >= tol || arc.z >= tol )
	{
		return false;
	}
	int32_t arcLen = lpkLen3( arc );
	return lpkAddSat( lpkLen3( d ), lpkAddSat( arcLen, arcLen ) ) < tol;
}

// Last tick's contact kept: each separation the cache's plus n . (dc + RB rB - RA rA), RX the body's turn since the
// cache, dc the centres' offset now (Box3D: "keep anchors but update separation, same as sub-stepping")
LPK_FN lpkContactOut lpkRecycle( lpkContactOut c, lpkPose pa, lpkPose pb, lpkShape sa, lpkShape sb, lpkV3 dw,
								 int32_t ep )
{
	lpkContactOut r = c;
	r.recycled = 1u;
	lpkM3 ra = lpkMatrix( lpkQuatMul( pa.q, lpkConj( c.qA ) ) );
	lpkM3 rb = lpkMatrix( lpkQuatMul( pb.q, lpkConj( c.qB ) ) );
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		if ( i < c.pointCount )
		{
			lpkV3 a = c.points[i].anchorA;
			lpkV3 b = c.points[i].anchorB;
			lpkV3 rA = lpkMulMV( ra, lpkV3Make( lpkRescale( a.x, ep - sa.eR ), lpkRescale( a.y, ep - sa.eR ),
												 lpkRescale( a.z, ep - sa.eR ) ) );
			lpkV3 rB = lpkMulMV( rb, lpkV3Make( lpkRescale( b.x, ep - sb.eR ), lpkRescale( b.y, ep - sb.eR ),
												 lpkRescale( b.z, ep - sb.eR ) ) );
			lpkV3 dp = lpkAddSat3( dw, lpkSubSat3( rB, rA ) );
			r.points[i].separation = lpkAddSat( c.base[i], lpkRescale( lpkDot3( dp, c.normal, LPK_S_Q ), 2 - ep ) );
		}
	}
	return r;
}

LPK_KERNEL( lpkCollide, lpkCollideArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkPairIn pr = LPK_BUF( pairs )[k];
	lpkShape sa = LPK_BUF( shapes )[pr.bodyA];
	lpkShape sb = LPK_BUF( shapes )[pr.bodyB];
	lpkPose pa = LPK_BUF( poses )[pr.bodyA];
	lpkPose pb = LPK_BUF( poses )[pr.bodyB];
	int32_t ep = lpkMax( sa.eR, sb.eR ) + 2;
	int32_t margin = lpkRescale( pr.margin, ep - 2 );
	lpkV3 dw = lpkV3Make( lpkDeltaAt( pa.p.x, pb.p.x, 8 + ep ), lpkDeltaAt( pa.p.y, pb.p.y, 8 + ep ),
						  lpkDeltaAt( pa.p.z, pb.p.z, 8 + ep ) ); // B's centre from A's, world, P units
	// a pair 2^29 P units apart on an axis (128 m x 2^e_r) is past the rotations' contract (|v| <= 2^30, §8): no
	// contact, counted. Its bounds overlap only if a reach or a tick's turn is past what e_r covers
	if ( lpkMax( lpkMax( lpkAbs( dw.x ), lpkAbs( dw.y ) ), lpkAbs( dw.z ) ) >= 1 << 29 )
	{
		LPK_SATURATED();
		LPK_BUF( contacts )[k] = lpkEmptyContact();
		return;
	}
	lpkV3 rel = lpkInvRotate( pa.q, dw );
	if ( pr.prev != 0u )
	{
		lpkContactOut last = LPK_BUF( prev )[pr.prev - 1u];
		lpkV3 ea = lpkExtentP( sa, ep );
		lpkV3 eb = lpkExtentP( sb, ep );
		lpkV3 e = lpkV3Make( lpkMax( ea.x, eb.x ), lpkMax( ea.y, eb.y ), lpkMax( ea.z, eb.z ) );
		if ( lpkRecycleTest( last, pa, pb, rel, e, ep ) )
		{
			LPK_BUF( contacts )[k] = lpkRecycle( last, pa, pb, sa, sb, dw, ep );
			return;
		}
	}

	// the frame body F: the box against a sphere, else A (a sphere pair works in the world frame)
	bool frameB = sa.type == LPK_SHAPE_SPHERE && sb.type == LPK_SHAPE_BOX;
	lpkQ4 qf = frameB ? pb.q : pa.q;
	lpkContactOut c = lpkEmptyContact();
	if ( sa.type == LPK_SHAPE_BOX && sb.type == LPK_SHAPE_BOX )
	{
		lpkQ4 qa = lpkQ4Make( -pa.q.x, -pa.q.y, -pa.q.z, pa.q.s );
		lpkM3 m = lpkMatrix( lpkQuatMul( qa, pb.q ) );
		c = lpkBoxBox( lpkHalfP( sa, ep ), lpkHalfP( sb, ep ), lpkInvRotate( pa.q, dw ), m, margin, ep );
	}
	else if ( sa.type == LPK_SHAPE_SPHERE && sb.type == LPK_SHAPE_SPHERE )
	{
		qf = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );
		int32_t ra = lpkRescale( sa.radius, ep - sa.eR );
		int32_t rb = lpkRescale( sb.radius, ep - sb.eR );
		lpkV3 n = lpkV3Make( 0, 1 << LPK_S_Q, 0 );
		if ( dw.x != 0 || dw.y != 0 || dw.z != 0 )
		{
			n = lpkUnit3( dw );
		}
		int32_t sep = lpkSubSat( lpkSubSat( lpkLen3( dw ), ra ), rb );
		lpkV3 p = lpkMulSV( lpkAddSat( ra, lpkAsr32( sep, 1 ) ), n, LPK_S_Q );
		c = lpkAddPoint( c, p, sep, 0u, margin );
		c.normal = n;
	}
	else
	{
		// the sphere's centre in the box's frame; the normal from the box to the sphere, so from A to B when A is the box
		lpkShape box = frameB ? sb : sa;
		lpkShape ball = frameB ? sa : sb;
		lpkV3 dball = frameB ? lpkV3Make( -dw.x, -dw.y, -dw.z ) : dw;
		lpkContactOut f = lpkSphereBox( lpkHalfP( box, ep ), lpkInvRotate( qf, dball ),
										lpkRescale( ball.radius, ep - ball.eR ), margin );
		if ( frameB )
		{
			f.normal = lpkV3Make( -f.normal.x, -f.normal.y, -f.normal.z );
		}
		c = f;
	}

	// to the world: anchors from each centre at each body's exponent, separations in Q9.22
	lpkContactOut r = lpkEmptyContact();
	r.normal = lpkRotate( qf, c.normal );
	r.pointCount = c.pointCount;
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		if ( i < c.pointCount )
		{
			lpkPointOut p = c.points[i];
			lpkV3 fromF = lpkRotate( qf, p.anchorA );
			lpkV3 fromOther = frameB ? lpkAddSat3( fromF, dw ) : lpkSubSat3( fromF, dw );
			lpkV3 fromA = frameB ? fromOther : fromF;
			lpkV3 fromB = frameB ? fromF : fromOther;
			lpkPointOut o;
			o.anchorA = lpkV3Make( lpkRescale( fromA.x, sa.eR - ep ), lpkRescale( fromA.y, sa.eR - ep ),
								   lpkRescale( fromA.z, sa.eR - ep ) );
			o.anchorB = lpkV3Make( lpkRescale( fromB.x, sb.eR - ep ), lpkRescale( fromB.y, sb.eR - ep ),
								   lpkRescale( fromB.z, sb.eR - ep ) );
			o.separation = lpkRescale( p.separation, 2 - ep );
			o.id = p.id;
			r.points[i] = o;
			r.base[i] = o.separation;
		}
	}
	r.qA = pa.q;
	r.qB = pb.q;
	r.relP = rel;
	r.relQ = lpkQuatMul( lpkConj( pa.q ), pb.q );
	LPK_BUF( contacts )[k] = r;
}
