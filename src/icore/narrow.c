// SPDX-License-Identifier: MIT
// narrow.c: the narrowphase (narrow.h), a kernel of the subset (lpk.h). Lengths inside a pair are at the pair's scale
// e_p ("P units", Q8.24 x 2^e_p); directions and rotations Q1.30. Box3D's names are given where its code is ported
// (convex_manifold.c, manifold.c, hull.c as vendored), its tests in its order, strictness and ties. Where Box3D tests
// against its speculative distance the pair's margin stands (the distance grown by the approach, §4).
#include "narrow.h"

#define LPK_SLOP 20972				   // Box3D's linear slop, 5 mm, Q9.22
#define LPK_SPECULATIVE 83886		   // its speculative distance, 4 linear slop (2 cm), Q9.22
#define LPK_RECYCLE 209715			   // its recycle distance, 10 linear slop (5 cm), Q9.22
#define LPK_RECYCLE_APART LPK_SPECULATIVE // a pair without points recycles within it
#define LPK_RECYCLE_ANGULAR 1065585552 // cos^2 of 5 degrees, Q1.30 (B3_CONTACT_RECYCLE_ANGULAR_DISTANCE)
#define LPK_PARALLEL 5368709		   // 0.005, Q1.30 (B3_PARALLEL_EDGE_TOL)
#define LPK_ARC_PARALLEL 107374		   // 1e-4, Q1.30 (B3_PARALLEL_TOL)
#define LPK_MILLI 1073742			   // 0.001, Q1.30 (the culls' relative slack)
#define LPK_DEEP 201				   // 100 FLT_EPSILON m, Q8.24 (the sphere's deep case)
#define LPK_ONE ( 1 << LPK_S_Q )
#define LPK_MIN32 ( -LPK_MAX32 - 1 ) // below every saturated value: Box3D's -FLT_MAX and -INFINITY

// Three columns: a rotation's matrix
LPK_STRUCT( lpkM3 )
{
	lpkV3 c0;
	lpkV3 c1;
	lpkV3 c2;
};

// b3MakeMatrixFromQuat, Q1.30
LPK_FN lpkM3 lpkMatrix( lpkQ4 q )
{
	lpkM3 m;
	int32_t h = 1 << 29; // the diagonal 1 - 2 (a^2 + b^2) in one rounding: 2 (a^2 + b^2) reaches 2^31 at 180 degrees
	m.c0 = lpkV3Make( lpkMas( LPK_ONE, h, -q.y, q.y, -q.z, q.z, 29 ), lpkSum2( q.x, q.y, q.s, q.z, 29 ),
					  lpkDif2( q.x, q.z, q.s, q.y, 29 ) );
	m.c1 = lpkV3Make( lpkDif2( q.x, q.y, q.s, q.z, 29 ), lpkMas( LPK_ONE, h, -q.x, q.x, -q.z, q.z, 29 ),
					  lpkSum2( q.y, q.z, q.s, q.x, 29 ) );
	m.c2 = lpkV3Make( lpkSum2( q.x, q.z, q.s, q.y, 29 ), lpkDif2( q.y, q.z, q.s, q.x, 29 ),
					  lpkMas( LPK_ONE, h, -q.x, q.x, -q.y, q.y, 29 ) );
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

LPK_FN lpkV3 lpkNeg3( lpkV3 a )
{
	return lpkV3Make( -a.x, -a.y, -a.z );
}

LPK_FN lpkV3 lpkMid3( lpkV3 a, lpkV3 b )
{
	return lpkV3Make( lpkAsr32( lpkAddSat( a.x, b.x ), 1 ), lpkAsr32( lpkAddSat( a.y, b.y ), 1 ),
					  lpkAsr32( lpkAddSat( a.z, b.z ), 1 ) );
}

// (b - a) on one axis, from Q32.32 to a shift sh more bits, rounded as lpkPosDeltaAxis
LPK_FN int32_t lpkDeltaAt( int64_t a, int64_t b, int32_t sh )
{
	int64_t d = lpkSubWrap64( b, a );
	int64_t offset = (int64_t)1 << ( sh - 1 );
	return lpkSat32( lpkAsr64( lpkAddWrap64( d, d < 0 ? offset - 1 : offset ), sh ) );
}

// 0.95 x, the reduction's pecking-order bias: |x| less 0.05 |x| to 24 binary digits (each term floored), the sign
// put back, so -x gives the negation. Free of UB on any x (INT64_MIN, never reached, gives a value of no meaning)
LPK_FN int64_t lpkBias( int64_t x )
{
	int64_t m = x < 0 ? lpkSubWrap64( 0, x ) : x;
	int64_t f = 0;
	for ( int32_t k = 0; k < 6; ++k )
	{
		f = lpkAddWrap64( f, lpkAddWrap64( lpkAsr64( m, 4 * k + 5 ), lpkAsr64( m, 4 * k + 6 ) ) );
	}
	return x < 0 ? lpkSubWrap64( f, m ) : lpkSubWrap64( m, f );
}

// x > 0 with all but its 17 highest bits cleared: a float's 24 less the 7 that Box3D's support search replaces with
// the vertex index (b3EmbedIndexW)
LPK_FN int32_t lpkTrunc17( int32_t x )
{
	int32_t s = lpkMsb( x ) - 16;
	return x > 0 && s > 0 ? lpkAsr32( x, s ) * ( 1 << s ) : x;
}

// (p - o) x (q - o) of plane coordinates, P^2
LPK_FN int64_t lpkArea( int32_t px, int32_t py, int32_t ox, int32_t oy, int32_t qx, int32_t qy )
{
	return lpkMulWide( lpkSubSat( px, ox ), lpkSubSat( qy, oy ) ) - lpkMulWide( lpkSubSat( py, oy ), lpkSubSat( qx, ox ) );
}

// ---------------------------------------------------------------------------------------------------------------------
// Frames and hulls
// ---------------------------------------------------------------------------------------------------------------------

// One body's frame in another's: x -> r x + t, P units
LPK_STRUCT( lpkFrame )
{
	lpkM3 r;
	lpkV3 t;
};

LPK_FN lpkV3 lpkToFrame( lpkFrame f, lpkV3 x )
{
	return lpkAddSat3( lpkMulMV( f.r, x ), f.t );
}

LPK_FN lpkFrame lpkInvert( lpkFrame f )
{
	lpkFrame g;
	g.r.c0 = lpkV3Make( f.r.c0.x, f.r.c1.x, f.r.c2.x );
	g.r.c1 = lpkV3Make( f.r.c0.y, f.r.c1.y, f.r.c2.y );
	g.r.c2 = lpkV3Make( f.r.c0.z, f.r.c1.z, f.r.c2.z );
	g.t = lpkNeg3( lpkMulTV( f.r, f.t ) );
	return g;
}

// a hull's vertex at e_r, and in P units
LPK_FN lpkV3 lpkRaw( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t v )
{
	return LPK_BUF( vertices )[s.vertexStart + v].p;
}

LPK_FN lpkV3 lpkVertex( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t v, int32_t ep )
{
	return lpkRescale3( LPK_BUF( vertices )[s.vertexStart + v].p, ep - s.eR );
}

LPK_FN lpkV3 lpkNormal( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t f )
{
	return LPK_BUF( faces )[s.faceStart + f].normal;
}

LPK_FN int32_t lpkOffset( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t f, int32_t ep )
{
	return lpkRescale( LPK_BUF( faces )[s.faceStart + f].offset, ep - s.eR );
}

LPK_FN uint32_t lpkEdge( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t e )
{
	return LPK_BUF( edges )[s.edgeStart + e];
}

LPK_FN uint32_t lpkNext( uint32_t w )
{
	return w & 255u;
}

LPK_FN uint32_t lpkTwin( uint32_t w )
{
	return ( w >> 8u ) & 255u;
}

LPK_FN uint32_t lpkOrigin( uint32_t w )
{
	return ( w >> 16u ) & 255u;
}

LPK_FN uint32_t lpkFaceOf( uint32_t w )
{
	return w >> 24u;
}

// b3MakeFeaturePair as b3MakeFeatureId's word: owner 0 is A, 1 is B
LPK_FN uint32_t lpkPair( uint32_t owner1, uint32_t index1, uint32_t owner2, uint32_t index2 )
{
	return owner1 << 24u | index1 << 16u | owner2 << 8u | index2;
}

// b3FlipPair: the owners swapped and each the other's, the indices swapped
LPK_FN uint32_t lpkFlipPair( uint32_t id )
{
	return lpkPair( 1u - ( ( id >> 8u ) & 255u ), id & 255u, 1u - ( id >> 24u ), ( id >> 16u ) & 255u );
}

// b3FindHullSupportVertex: the vertex farthest along d (the hull's frame), the first on ties
LPK_FN uint32_t lpkSupport( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 d )
{
	uint32_t best = 0u;
	int32_t bestDot = LPK_MIN32;
	for ( uint32_t v = 0u; v < s.vertexCount; ++v )
	{
		int32_t x = lpkDot3( d, lpkRaw( LPK_ARGS_PASS s, v ), LPK_S_Q );
		if ( x > bestDot )
		{
			best = v;
			bestDot = x;
		}
	}
	return best;
}

// b3GetSupportWide's choice: the least bias - d . v as Box3D compares its floats with the index in their 7 lowest
// mantissa bits: 17 significant bits, then the first vertex. The bias is b3GetFaceSeparation's, from the bounding box
LPK_FN uint32_t lpkSupportWide( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 d )
{
	int32_t box = lpkSum3( lpkAbs( d.x ), s.ext.x, lpkAbs( d.y ), s.ext.y, lpkAbs( d.z ), s.ext.z, LPK_S_Q );
	int32_t bias = lpkAddSat( lpkDot3( d, s.mid, LPK_S_Q ), lpkAddSat( box, lpkAsr32( box, 4 ) ) );
	uint32_t best = 0u;
	int32_t bestKey = LPK_MAX32;
	for ( uint32_t v = 0u; v < s.vertexCount; ++v )
	{
		int32_t key = lpkTrunc17( lpkSubSat( bias, lpkDot3( d, lpkRaw( LPK_ARGS_PASS s, v ), LPK_S_Q ) ) );
		if ( v == 0u || key < bestKey )
		{
			best = v;
			bestKey = key;
		}
	}
	return best;
}

// ---------------------------------------------------------------------------------------------------------------------
// The separating axes (b3ComputeSeparatingAxis)
// ---------------------------------------------------------------------------------------------------------------------

LPK_STRUCT( lpkAxis )
{
	lpkV3 normal; // A's frame, from A to B
	int32_t sep;  // P units
	int32_t a;	  // A's face, vertex or half-edge; -1 for none
	int32_t b;
};

LPK_STRUCT( lpkAxes )
{
	lpkAxis faceA;
	lpkAxis faceB;
	lpkAxis edge;
	uint32_t separated; // LPK_AXIS_*: the axis found past the margin when stopping early
};

LPK_FN lpkAxis lpkNoAxis( void )
{
	lpkAxis x;
	x.normal = lpkV3Make( 0, 0, 0 );
	x.sep = LPK_MIN32;
	x.a = -1;
	x.b = -1;
	return x;
}

// face i of r against o's vertices (o's frame into r's by f): the least separation, at b3GetSupportWide's vertex
LPK_FN lpkAxis lpkFaceAxis( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape r, lpkShape o, lpkFrame f, uint32_t i,
							int32_t ep )
{
	lpkV3 n = lpkNormal( LPK_ARGS_PASS r, i );
	uint32_t v = lpkSupportWide( LPK_ARGS_PASS o, lpkNeg3( lpkMulTV( f.r, n ) ) );
	lpkAxis x;
	x.normal = n;
	x.sep = lpkSubSat( lpkDot3( n, lpkToFrame( f, lpkVertex( LPK_ARGS_PASS o, v, ep ) ), LPK_S_Q ),
					   lpkOffset( LPK_ARGS_PASS r, i, ep ) );
	x.a = (int32_t)i;
	x.b = (int32_t)v;
	return x;
}

// b3ArcCanReach: whether an edge between faces of normals u and v (a = u . d, b = v . d, c = u . v, length = |d|)
// may give an axis whose separation's bound reaches `bound`
LPK_FN bool lpkArcCanReach( int32_t a, int32_t b, int32_t c, int32_t length, int32_t bound )
{
	int32_t s = lpkSubSat( LPK_ONE, lpkMul( c, c, LPK_S_Q ) );
	int64_t t = lpkSubWrap64( lpkAddWrap64( lpkMulWide( a, a ), lpkMulWide( b, b ) ),
							  lpkShl64( lpkMulWide( a, lpkMul( b, c, LPK_S_Q ) ), 1 ) ); // within 2^63: §8
	bool endpoint = lpkMax( a, b ) >= bound;
	bool interior = a >= lpkMul( c, b, LPK_S_Q ) && b >= lpkMul( c, a, LPK_S_Q ) && length >= bound;
	bool reach = bound <= 0 || s < LPK_ARC_PARALLEL;
	if ( interior && !reach )
	{
		reach = t >= lpkMulWide( bound, lpkMul( bound, s, LPK_S_Q ) );
	}
	return endpoint || ( interior && reach );
}

// A's faces against B's vertices, B's faces against A's, then the edge pairs that make a Minkowski face, each culled
// by the bound the inner radii give. `early` stops at the first axis past `spec`, the culls starting from floors then
LPK_FN lpkAxes lpkSat( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape sa, lpkShape sb, lpkFrame f, int32_t ep, int32_t spec,
					   bool early )
{
	lpkAxes q;
	q.faceA = lpkNoAxis();
	q.faceB = lpkNoAxis();
	q.edge = lpkNoAxis();
	q.separated = LPK_AXIS_NONE;
	lpkFrame g = lpkInvert( f );
	lpkV3 dc = lpkSubSat3( lpkToFrame( f, lpkRescale3( sb.center, ep - sb.eR ) ), lpkRescale3( sa.center, ep - sa.eR ) );
	int32_t dist = lpkLen3( dc );
	int32_t radius = lpkAddSat( lpkRescale( sa.radius, ep - sa.eR ), lpkRescale( sb.radius, ep - sb.eR ) );
	int32_t slack = lpkAddSat( lpkRescale( LPK_SLOP, ep - 2 ), lpkMul( LPK_MILLI, lpkAddSat( dist, radius ), LPK_S_Q ) );
	int32_t rb = lpkSubSat( radius, slack );

	LPK_ARRAY( int32_t, dotA, LPK_HULL_FACES );
	LPK_ARRAY( int32_t, dotB, LPK_HULL_FACES );
	uint32_t seed = 0u;
	for ( uint32_t i = 0u; i < sa.faceCount; ++i )
	{
		dotA[i] = lpkDot3( lpkNormal( LPK_ARGS_PASS sa, i ), dc, LPK_S_Q );
		seed = dotA[i] > dotA[seed] ? i : seed;
	}
	int32_t floor = LPK_MIN32;
	if ( early )
	{
		floor = lpkMin( lpkFaceAxis( LPK_ARGS_PASS sa, sb, f, seed, ep ).sep, spec );
	}
	for ( uint32_t i = 0u; i < sa.faceCount; ++i )
	{
		if ( lpkSubSat( dotA[i], rb ) >= lpkMax( floor, q.faceA.sep ) )
		{
			lpkAxis x = lpkFaceAxis( LPK_ARGS_PASS sa, sb, f, i, ep );
			if ( x.sep > q.faceA.sep )
			{
				q.faceA = x;
				if ( x.sep > spec && early )
				{
					q.separated = LPK_AXIS_FACE_A;
					return q;
				}
			}
		}
	}

	lpkV3 dcB = lpkNeg3( lpkMulTV( f.r, dc ) );
	seed = 0u;
	for ( uint32_t i = 0u; i < sb.faceCount; ++i )
	{
		dotB[i] = lpkDot3( lpkNormal( LPK_ARGS_PASS sb, i ), dcB, LPK_S_Q );
		seed = dotB[i] > dotB[seed] ? i : seed;
	}
	floor = LPK_MIN32;
	if ( early )
	{
		floor = lpkMin( lpkMax( lpkFaceAxis( LPK_ARGS_PASS sb, sa, g, seed, ep ).sep, q.faceA.sep ), spec );
	}
	for ( uint32_t i = 0u; i < sb.faceCount; ++i )
	{
		if ( lpkSubSat( dotB[i], rb ) >= lpkMax( floor, q.faceB.sep ) )
		{
			lpkAxis x = lpkFaceAxis( LPK_ARGS_PASS sb, sa, g, i, ep );
			if ( x.sep > q.faceB.sep )
			{
				q.faceB.normal = lpkNeg3( lpkMulMV( f.r, x.normal ) );
				q.faceB.sep = x.sep;
				q.faceB.a = x.b;
				q.faceB.b = x.a;
				if ( x.sep > spec && early )
				{
					q.separated = LPK_AXIS_FACE_B;
					return q;
				}
			}
		}
	}

	// the edges whose arc on the Gauss map may beat the faces (all of them when not stopping early)
	int32_t bound = early ? lpkAddSat( lpkMax( q.faceA.sep, q.faceB.sep ), rb ) : LPK_MIN32;
	LPK_ARRAY( uint32_t, edgesA, LPK_HULL_FACES );
	LPK_ARRAY( uint32_t, edgesB, LPK_HULL_FACES );
	LPK_ARRAY( lpkV3, originA, LPK_HULL_FACES );
	LPK_ARRAY( lpkV3, dirA, LPK_HULL_FACES );
	LPK_ARRAY( int32_t, tolA, LPK_HULL_FACES );
	uint32_t na = 0u;
	for ( uint32_t i = 0u; i < sa.edgeCount; i += 2u )
	{
		uint32_t w = lpkEdge( LPK_ARGS_PASS sa, i );
		uint32_t wt = lpkEdge( LPK_ARGS_PASS sa, i + 1u );
		int32_t c = lpkDot3( lpkNormal( LPK_ARGS_PASS sa, lpkFaceOf( w ) ), lpkNormal( LPK_ARGS_PASS sa, lpkFaceOf( wt ) ),
							 LPK_S_Q );
		if ( lpkArcCanReach( dotA[lpkFaceOf( w )], dotA[lpkFaceOf( wt )], c, dist, bound ) )
		{
			edgesA[na] = i;
			originA[na] = lpkVertex( LPK_ARGS_PASS sa, lpkOrigin( w ), ep );
			dirA[na] = lpkSubSat3( lpkVertex( LPK_ARGS_PASS sa, lpkOrigin( wt ), ep ), originA[na] );
			tolA[na] = lpkMul( LPK_PARALLEL, lpkLen3( dirA[na] ), LPK_S_Q );
			na = na + 1u;
		}
	}
	uint32_t nb = 0u;
	for ( uint32_t i = 0u; i < sb.edgeCount; i += 2u )
	{
		uint32_t f1 = lpkFaceOf( lpkEdge( LPK_ARGS_PASS sb, i ) );
		uint32_t f2 = lpkFaceOf( lpkEdge( LPK_ARGS_PASS sb, i + 1u ) );
		int32_t c = lpkDot3( lpkNormal( LPK_ARGS_PASS sb, f1 ), lpkNormal( LPK_ARGS_PASS sb, f2 ), LPK_S_Q );
		edgesB[nb] = i;
		nb = nb + ( lpkArcCanReach( dotB[f1], dotB[f2], c, dist, bound ) ? 1u : 0u );
	}

	// B's edges outer, A's inner: the Minkowski-face tests (products against -1e-4 m^2), the parallel test, then the
	// separation along the normal between B's two face normals (C, D: negated, in A's frame)
	int64_t eps = lpkAsr64( lpkShl64( (int64_t)27487791, 10 ), 2 * ep );
	for ( uint32_t j = 0u; j < nb; ++j )
	{
		uint32_t w = lpkEdge( LPK_ARGS_PASS sb, edgesB[j] );
		uint32_t wt = lpkEdge( LPK_ARGS_PASS sb, edgesB[j] + 1u );
		lpkV3 c = lpkNeg3( lpkMulMV( f.r, lpkNormal( LPK_ARGS_PASS sb, lpkFaceOf( w ) ) ) );
		lpkV3 d = lpkNeg3( lpkMulMV( f.r, lpkNormal( LPK_ARGS_PASS sb, lpkFaceOf( wt ) ) ) );
		lpkV3 v0 = lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, lpkOrigin( w ), ep ) );
		lpkV3 dcEdge = lpkSubSat3( v0, lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, lpkOrigin( wt ), ep ) ) );
		for ( uint32_t i = 0u; i < na; ++i )
		{
			int32_t cba = lpkDot3( c, dirA[i], LPK_S_Q );
			int32_t dba = lpkDot3( d, dirA[i], LPK_S_Q );
			if ( lpkMulWide( cba, dba ) >= -eps )
			{
				continue;
			}
			int32_t adc = lpkDot3( lpkNormal( LPK_ARGS_PASS sa, lpkFaceOf( lpkEdge( LPK_ARGS_PASS sa, edgesA[i] ) ) ),
								   dcEdge, LPK_S_Q );
			int32_t bdc = lpkDot3( lpkNormal( LPK_ARGS_PASS sa, lpkFaceOf( lpkEdge( LPK_ARGS_PASS sa, edgesA[i] + 1u ) ) ),
								   dcEdge, LPK_S_Q );
			if ( lpkMulWide( adc, bdc ) >= -eps || lpkMulWide( cba, bdc ) >= -eps ||
				 lpkMax( lpkAbs( cba ), lpkAbs( dba ) ) <= tolA[i] )
			{
				continue;
			}
			int32_t t = lpkDivQ31( lpkAbs( cba ), lpkAddSat( lpkAbs( cba ), lpkAbs( dba ) ), LPK_S_Q );
			int32_t t1 = LPK_ONE - t;
			lpkV3 n = lpkUnit3( lpkV3Make( lpkSum2( t1, c.x, t, d.x, LPK_S_Q ), lpkSum2( t1, c.y, t, d.y, LPK_S_Q ),
										   lpkSum2( t1, c.z, t, d.z, LPK_S_Q ) ) );
			int32_t sep = lpkDot3( n, lpkSubSat3( v0, originA[i] ), LPK_S_Q );
			if ( sep > q.edge.sep )
			{
				q.edge.normal = n;
				q.edge.sep = sep;
				q.edge.a = (int32_t)edgesA[i];
				q.edge.b = (int32_t)edgesB[j];
				if ( sep > spec && early )
				{
					q.separated = LPK_AXIS_EDGE;
					return q;
				}
			}
		}
	}
	return q;
}

// ---------------------------------------------------------------------------------------------------------------------
// Contacts: the face contact (incident face, polygon, clipping, reduction) and the edge contact
// ---------------------------------------------------------------------------------------------------------------------

// a polygon being clipped (b3ClipVertex): points in the reference body's frame, separations, feature ids
LPK_STRUCT( lpkPoly )
{
	LPK_ARRAY( lpkV3, pos, LPK_CLIP_MAX );
	LPK_ARRAY( int32_t, sep, LPK_CLIP_MAX );
	LPK_ARRAY( uint32_t, id, LPK_CLIP_MAX );
	uint32_t count;
};

// a manifold in one body's frame (b3LocalManifold), and the SAT cache it leaves (none: LPK_AXIS_NONE)
LPK_STRUCT( lpkLocal )
{
	LPK_ARRAY( lpkV3, point, 4 );
	LPK_ARRAY( int32_t, sep, 4 );
	LPK_ARRAY( uint32_t, id, 4 );
	lpkV3 normal;
	uint32_t count;
	uint32_t satType;
	uint32_t satA;
	uint32_t satB;
	int32_t satSep;
	uint32_t tie;
};

LPK_FN lpkLocal lpkNoLocal( void )
{
	lpkLocal m;
	for ( uint32_t k = 0u; k < 4u; ++k )
	{
		m.point[k] = lpkV3Make( 0, 0, 0 );
		m.sep[k] = 0;
		m.id[k] = 0u;
	}
	m.normal = lpkV3Make( 0, LPK_ONE, 0 );
	m.count = 0u;
	m.satType = LPK_AXIS_NONE;
	m.satA = 0u;
	m.satB = 0u;
	m.satSep = 0;
	m.tie = 0u;
	return m;
}

// b3FindIncidentFace: of the edges leaving the support vertex v, the one most perpendicular to the reference normal n
// (the hull's frame), then of its two faces the one most against n
LPK_FN uint32_t lpkIncident( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 n, uint32_t v )
{
	uint32_t first = LPK_BUF( vertices )[s.vertexStart + v].edge;
	lpkV3 o = lpkRaw( LPK_ARGS_PASS s, v );
	uint32_t e = first;
	uint32_t minEdge = first;
	int32_t minProj = LPK_MAX32;
	for ( uint32_t g = 0u; g < LPK_HULL_EDGES; ++g )
	{
		uint32_t tw = lpkEdge( LPK_ARGS_PASS s, lpkTwin( lpkEdge( LPK_ARGS_PASS s, e ) ) );
		lpkV3 axis = lpkUnit3( lpkSubSat3( lpkRaw( LPK_ARGS_PASS s, lpkOrigin( tw ) ), o ) );
		int32_t proj = lpkAbs( lpkDot3( axis, n, LPK_S_Q ) );
		if ( proj < minProj )
		{
			minEdge = e;
			minProj = proj;
		}
		e = lpkNext( tw );
		if ( e == first )
		{
			break;
		}
	}
	uint32_t w = lpkEdge( LPK_ARGS_PASS s, minEdge );
	uint32_t f1 = lpkFaceOf( w );
	uint32_t f2 = lpkFaceOf( lpkEdge( LPK_ARGS_PASS s, lpkTwin( w ) ) );
	int32_t d1 = lpkDot3( lpkNormal( LPK_ARGS_PASS s, f1 ), n, LPK_S_Q );
	int32_t d2 = lpkDot3( lpkNormal( LPK_ARGS_PASS s, f2 ), n, LPK_S_Q );
	return d1 < d2 ? f1 : f2;
}

// b3ClipPolygon (Sutherland-Hodgman): p against the plane through v1 of normal bn, kept where bn . (x - v1) <= 0; a new
// point takes the reference half-edge `edge` into its id and its separation from the plane (n, offset)
LPK_FN lpkPoly lpkClip( lpkPoly p, lpkV3 bn, lpkV3 v1, uint32_t edge, lpkV3 n, int32_t offset )
{
	lpkPoly o = p;
	o.count = 0u;
	uint32_t last = p.count - 1u;
	lpkV3 x1 = p.pos[last];
	uint32_t id1 = p.id[last];
	int32_t d1 = lpkDot3( bn, lpkSubSat3( x1, v1 ), LPK_S_Q );
	for ( uint32_t i = 0u; i < p.count; ++i )
	{
		lpkV3 x2 = p.pos[i];
		int32_t d2 = lpkDot3( bn, lpkSubSat3( x2, v1 ), LPK_S_Q );
		if ( ( d1 <= 0 ) != ( d2 <= 0 ) && o.count < LPK_CLIP_MAX )
		{
			int32_t frac = lpkDivQ31( d1, lpkSubSat( d1, d2 ), LPK_S_Q );
			lpkV3 x = lpkAddSat3( x1, lpkMulSV( frac, lpkSubSat3( x2, x1 ), LPK_S_Q ) );
			o.pos[o.count] = x;
			o.sep[o.count] = lpkSubSat( lpkDot3( n, x, LPK_S_Q ), offset );
			o.id[o.count] = d1 <= 0 ? ( p.id[i] & 0xffff0000u ) | edge : ( id1 & 0x0000ffffu ) | edge << 16u;
			o.count = o.count + 1u;
		}
		if ( d2 <= 0 && o.count < LPK_CLIP_MAX )
		{
			o.pos[o.count] = x2;
			o.sep[o.count] = p.sep[i];
			o.id[o.count] = p.id[i];
			o.count = o.count + 1u;
		}
		x1 = x2;
		id1 = p.id[i];
		d1 = d2;
	}
	return o;
}

// b3ArbitraryPerp, Q1.30
LPK_FN lpkV3 lpkArbitraryPerp( lpkV3 n )
{
	int32_t a = 719407022;	// 0.67
	int32_t b = -450971566; // -0.42
	int32_t h = 1 << 29;	// 0.5
	lpkV3 p = lpkV3Make( lpkMul( a, n.z, LPK_S_Q ), lpkMul( b, n.z, LPK_S_Q ), lpkDif2( -a, n.x, b, n.y, LPK_S_Q ) );
	if ( n.x < -h || h < n.x )
	{
		p = lpkV3Make( lpkSum2( a, n.y, b, n.z, LPK_S_Q ), lpkMul( -a, n.x, LPK_S_Q ), lpkMul( -b, n.x, LPK_S_Q ) );
	}
	else if ( n.y < -h || h < n.y )
	{
		p = lpkV3Make( lpkMul( a, n.y, LPK_S_Q ), lpkSum2( -a, n.x, b, n.z, LPK_S_Q ), lpkMul( -b, n.y, LPK_S_Q ) );
	}
	return lpkUnit3( p );
}

// b3ReduceManifoldPoints, its four steps with the 0.95 pecking-order bias: the deepest point within the margin extreme
// along an arbitrary tangent, the farthest from it, the largest triangle, the most area outside it; up to four points
// pass as they are. In the plane's coordinates (x along the tangent u, y along n x u), where Box3D's in-plane lengths
// and the normal components of its cross products are the same numbers. tolSq: the squared speculative distance
LPK_FN lpkLocal lpkReduce( lpkPoly p, lpkV3 n, int32_t margin, int64_t tolSq )
{
	lpkLocal m = lpkNoLocal();
	m.normal = n;
	LPK_ARRAY( uint32_t, pick, 4 );
	for ( uint32_t k = 0u; k < 4u; ++k )
	{
		pick[k] = k;
	}
	uint32_t picked = p.count < 4u ? p.count : 4u;
	if ( p.count > 4u )
	{
		lpkV3 u = lpkArbitraryPerp( n );
		lpkV3 v = lpkCross3( n, u, LPK_S_Q );
		LPK_ARRAY( int32_t, x, LPK_CLIP_MAX );
		LPK_ARRAY( int32_t, y, LPK_CLIP_MAX );
		LPK_ARRAY( uint32_t, at, LPK_CLIP_MAX );
		uint32_t count = p.count;
		for ( uint32_t k = 0u; k < count; ++k )
		{
			x[k] = lpkDot3( u, p.pos[k], LPK_S_Q );
			y[k] = lpkDot3( v, p.pos[k], LPK_S_Q );
			at[k] = k;
		}
		picked = 0u;
		bool flip = false; // the triangle's area negative
		for ( uint32_t step = 0u; step < 4u; ++step )
		{
			int32_t best = -1;
			int64_t bestScore = step == 1u ? 0 : tolSq;
			int64_t bestArea = 0;
			uint32_t a = pick[0];
			uint32_t b = pick[1];
			uint32_t c = pick[2];
			for ( uint32_t k = 0u; k < count; ++k )
			{
				uint32_t i = at[k];
				int64_t score = 0;
				int64_t area = 0;
				bool better = false;
				if ( step == 0u )
				{
					score = (int64_t)x[i] - p.sep[i];
					better = p.sep[i] <= margin && ( best < 0 || lpkBias( score ) > bestScore );
				}
				else if ( step == 1u )
				{
					int32_t dx = lpkSubSat( x[i], x[a] );
					int32_t dy = lpkSubSat( y[i], y[a] );
					int32_t d = lpkMax( 0, -p.sep[i] );
					score = lpkAddWrap64( lpkAddWrap64( lpkMulWide( dx, dx ), lpkMulWide( dy, dy ) ),
										  lpkShl64( lpkMulWide( d, d ), 2 ) ); // within 2^63: §8
					better = lpkBias( score ) > bestScore;
				}
				else if ( step == 2u )
				{
					area = lpkArea( x[b], y[b], x[a], y[a], x[i], y[i] );
					score = area < 0 ? -area : area;
					better = lpkBias( score ) >= bestScore;
				}
				else
				{
					int64_t u1 = lpkArea( x[i], y[i], x[a], y[a], x[b], y[b] );
					int64_t u2 = lpkArea( x[i], y[i], x[b], y[b], x[c], y[c] );
					int64_t u3 = lpkArea( x[i], y[i], x[c], y[c], x[a], y[a] );
					u1 = flip ? -u1 : u1;
					u2 = flip ? -u2 : u2;
					u3 = flip ? -u3 : u3;
					score = u1 > u2 ? ( u1 > u3 ? u1 : u3 ) : ( u2 > u3 ? u2 : u3 );
					better = lpkBias( score ) > bestScore;
				}
				if ( better )
				{
					best = (int32_t)k;
					bestScore = score;
					bestArea = area;
				}
			}
			if ( best < 0 || ( step == 1u && bestScore < tolSq ) )
			{
				break;
			}
			// Box3D's removal: the last remaining point takes the pick's place
			pick[step] = at[best];
			at[best] = at[count - 1u];
			count = count - 1u;
			picked = step + 1u;
			flip = step == 2u ? bestArea < 0 : flip;
		}
	}
	for ( uint32_t k = 0u; k < picked; ++k )
	{
		m.point[k] = p.pos[pick[k]];
		m.sep[k] = p.sep[pick[k]];
		m.id[k] = p.id[pick[k]];
	}
	m.count = picked;
	return m;
}

LPK_FN lpkPoly lpkNoPoly( void )
{
	lpkPoly p;
	for ( uint32_t k = 0u; k < LPK_CLIP_MAX; ++k )
	{
		p.pos[k] = lpkV3Make( 0, 0, 0 );
		p.sep[k] = 0;
		p.id[k] = 0u;
	}
	p.count = 0u;
	return p;
}

// b3BuildFaceAContact: r's face `ref` against o's incident face (o's frame into r's by f; v o's support vertex),
// clipped to the reference face's sides, each point halfway between the faces, reduced. In r's frame, owner 0 r's
// features; touching (the least separation under the margin), its cache is FACE_A (ref, v, that separation)
LPK_FN lpkLocal lpkFaceContact( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape r, lpkShape o, lpkFrame f, uint32_t ref,
								uint32_t v, int32_t ep, int32_t margin, int64_t tolSq )
{
	lpkLocal m = lpkNoLocal();
	lpkV3 n = lpkNormal( LPK_ARGS_PASS r, ref );
	int32_t offset = lpkOffset( LPK_ARGS_PASS r, ref, ep );
	uint32_t inc = lpkIncident( LPK_ARGS_PASS o, lpkMulTV( f.r, n ), v );

	// b3BuildPolygon: each half-edge of the incident face gives the vertex it ends at
	lpkPoly p = lpkNoPoly();
	uint32_t start = LPK_BUF( faces )[o.faceStart + inc].edge;
	uint32_t e = start;
	for ( uint32_t k = 0u; k < LPK_CLIP_MAX; ++k )
	{
		uint32_t nx = lpkNext( lpkEdge( LPK_ARGS_PASS o, e ) );
		lpkV3 x = lpkToFrame( f, lpkVertex( LPK_ARGS_PASS o, lpkOrigin( lpkEdge( LPK_ARGS_PASS o, nx ) ), ep ) );
		p.pos[k] = x;
		p.sep[k] = lpkSubSat( lpkDot3( n, x, LPK_S_Q ), offset );
		p.id[k] = lpkPair( 1u, e, 1u, nx );
		p.count = k + 1u;
		e = nx;
		if ( e == start )
		{
			break;
		}
	}

	uint32_t rs = LPK_BUF( faces )[r.faceStart + ref].edge;
	e = rs;
	bool kept = true;
	for ( uint32_t k = 0u; k < LPK_HULL_EDGES; ++k )
	{
		uint32_t nx = lpkNext( lpkEdge( LPK_ARGS_PASS r, e ) );
		lpkV3 v1 = lpkVertex( LPK_ARGS_PASS r, lpkOrigin( lpkEdge( LPK_ARGS_PASS r, e ) ), ep );
		lpkV3 v2 = lpkVertex( LPK_ARGS_PASS r, lpkOrigin( lpkEdge( LPK_ARGS_PASS r, nx ) ), ep );
		lpkV3 bn = lpkCross3( lpkUnit3( lpkSubSat3( v2, v1 ) ), n, LPK_S_Q );
		p = lpkClip( p, bn, v1, e, n, offset );
		if ( p.count < 3u )
		{
			kept = false;
			break;
		}
		e = nx;
		if ( e == rs )
		{
			break;
		}
	}
	if ( kept )
	{
		int32_t least = LPK_MAX32;
		for ( uint32_t k = 0u; k < p.count; ++k )
		{
			p.pos[k] = lpkSubSat3( p.pos[k], lpkMulSV( p.sep[k], n, LPK_S_Q + 1 ) );
			least = lpkMin( least, p.sep[k] );
		}
		if ( least < margin )
		{
			m = lpkReduce( p, n, margin, tolSq );
			m.satType = LPK_AXIS_FACE_A;
			m.satA = ref;
			m.satB = v;
			m.satSep = least;
		}
	}
	return m;
}

// b3BuildFaceBContact: B's face `ref` as the reference, v A's support vertex; back in A's frame, the normal from A to
// B, the ids flipped (the same pair either way round)
LPK_FN lpkLocal lpkFaceContactB( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape sa, lpkShape sb, lpkFrame f, uint32_t ref,
								 uint32_t v, int32_t ep, int32_t margin, int64_t tolSq )
{
	lpkLocal m = lpkFaceContact( LPK_ARGS_PASS sb, sa, lpkInvert( f ), ref, v, ep, margin, tolSq );
	if ( m.satType != LPK_AXIS_NONE )
	{
		m.normal = lpkNeg3( lpkMulMV( f.r, m.normal ) );
		for ( uint32_t k = 0u; k < m.count; ++k )
		{
			m.point[k] = lpkToFrame( f, m.point[k] );
			m.id[k] = lpkFlipPair( m.id[k] );
		}
		m.satType = LPK_AXIS_FACE_B;
		m.satA = v;
		m.satB = ref;
	}
	return m;
}

// b3BuildEdgeContact: A's half-edge ea and B's eb along the normal n (A's frame): one point halfway between the lines'
// closest points when both lie within their edges (b3LineDistance, b3IsWithinSegments); its cache EDGE
LPK_FN lpkLocal lpkEdgeContact( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape sa, lpkShape sb, lpkFrame f, uint32_t ea,
								uint32_t eb, lpkV3 n, int32_t ep )
{
	lpkLocal m = lpkNoLocal();
	uint32_t wa = lpkEdge( LPK_ARGS_PASS sa, ea );
	uint32_t wb = lpkEdge( LPK_ARGS_PASS sb, eb );
	lpkV3 pA = lpkVertex( LPK_ARGS_PASS sa, lpkOrigin( wa ), ep );
	lpkV3 dA =
		lpkSubSat3( lpkVertex( LPK_ARGS_PASS sa, lpkOrigin( lpkEdge( LPK_ARGS_PASS sa, lpkTwin( wa ) ) ), ep ), pA );
	lpkV3 pB = lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, lpkOrigin( wb ), ep ) );
	lpkV3 dB = lpkSubSat3(
		lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, lpkOrigin( lpkEdge( LPK_ARGS_PASS sb, lpkTwin( wb ) ) ), ep ) ), pB );
	int32_t la = lpkLen3( dA );
	int32_t lb = lpkLen3( dB );
	lpkV3 ua = lpkUnit3( dA );
	lpkV3 ub = lpkUnit3( dB );
	lpkV3 w = lpkSubSat3( pB, pA );
	int32_t b = lpkDot3( ua, ub, LPK_S_Q );
	int32_t d = lpkDot3( ua, w, LPK_S_Q );
	int32_t c = lpkDot3( ub, w, LPK_S_Q );
	int32_t den = lpkSubSat( LPK_ONE, lpkMul( b, b, LPK_S_Q ) );
	int32_t s1 = d; // parallel lines: B's origin onto A's line
	int32_t s2 = 0;
	if ( den > 0 )
	{
		s1 = lpkDivClamp( lpkDif2( d, LPK_ONE, b, c, LPK_S_Q ), den, LPK_S_Q, lpkAddSat( lpkAddSat( la, la ), 1 ) );
		s2 = lpkDivClamp( lpkDif2( b, d, c, LPK_ONE, LPK_S_Q ), den, LPK_S_Q, lpkAddSat( lpkAddSat( lb, lb ), 1 ) );
	}
	if ( s1 >= 0 && s1 <= la && s2 >= 0 && s2 <= lb )
	{
		lpkV3 p1 = lpkAddSat3( pA, lpkMulSV( s1, ua, LPK_S_Q ) );
		lpkV3 p2 = lpkAddSat3( pB, lpkMulSV( s2, ub, LPK_S_Q ) );
		m.point[0] = lpkMid3( p1, p2 );
		m.sep[0] = lpkDot3( n, lpkSubSat3( p2, p1 ), LPK_S_Q );
		m.id[0] = lpkPair( 0u, ea, 1u, eb );
		m.normal = n;
		m.count = 1u;
		m.satType = LPK_AXIS_EDGE;
		m.satA = ea;
		m.satB = eb;
		m.satSep = m.sep[0];
	}
	return m;
}

// b3CollideHulls in A's frame: last tick's axis first (b3SATCache: separated still, or its contact rebuilt within the
// linear slop of its separation keeps the cache), else the full SAT, the face contact on the better face, and the edge
// contact when the face gives no point or the edge is better by the linear slop
LPK_FN lpkLocal lpkHulls( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape sa, lpkShape sb, lpkFrame f, int32_t ep,
						  int32_t margin, lpkLocal cache )
{
	int32_t slop = lpkRescale( LPK_SLOP, ep - 2 );
	int32_t spec = lpkRescale( LPK_SPECULATIVE, ep - 2 );
	int64_t tolSq = lpkMulWide( spec, spec );
	lpkLocal m = lpkNoLocal();
	bool tried = false;		// a contact rebuilt on last tick's axis
	bool separated = false; // separated along it past the margin
	if ( cache.satType == LPK_AXIS_FACE_A )
	{
		lpkV3 n = lpkNormal( LPK_ARGS_PASS sa, cache.satA );
		uint32_t v = lpkSupport( LPK_ARGS_PASS sb, lpkNeg3( lpkMulTV( f.r, n ) ) );
		int32_t sep = lpkSubSat( lpkDot3( n, lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, v, ep ) ), LPK_S_Q ),
								 lpkOffset( LPK_ARGS_PASS sa, cache.satA, ep ) );
		m = sep < margin ? lpkFaceContact( LPK_ARGS_PASS sa, sb, f, cache.satA, v, ep, margin, tolSq ) : m;
		tried = sep < margin;
		separated = !tried;
	}
	else if ( cache.satType == LPK_AXIS_FACE_B )
	{
		lpkV3 n = lpkNormal( LPK_ARGS_PASS sb, cache.satB );
		uint32_t v = lpkSupport( LPK_ARGS_PASS sa, lpkNeg3( lpkMulMV( f.r, n ) ) );
		int32_t sep = lpkSubSat( lpkDot3( n, lpkToFrame( lpkInvert( f ), lpkVertex( LPK_ARGS_PASS sa, v, ep ) ), LPK_S_Q ),
								 lpkOffset( LPK_ARGS_PASS sb, cache.satB, ep ) );
		m = sep < margin ? lpkFaceContactB( LPK_ARGS_PASS sa, sb, f, cache.satB, v, ep, margin, tolSq ) : m;
		tried = sep < margin;
		separated = !tried;
	}
	else if ( cache.satType == LPK_AXIS_EDGE )
	{
		uint32_t wa = lpkEdge( LPK_ARGS_PASS sa, cache.satA );
		uint32_t wb = lpkEdge( LPK_ARGS_PASS sb, cache.satB );
		lpkV3 qA = lpkVertex( LPK_ARGS_PASS sa, lpkOrigin( lpkEdge( LPK_ARGS_PASS sa, lpkTwin( wa ) ) ), ep );
		lpkV3 eA = lpkSubSat3( qA, lpkVertex( LPK_ARGS_PASS sa, lpkOrigin( wa ), ep ) );
		lpkV3 qB =
			lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, lpkOrigin( lpkEdge( LPK_ARGS_PASS sb, lpkTwin( wb ) ) ), ep ) );
		lpkV3 eB = lpkSubSat3( qB, lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, lpkOrigin( wb ), ep ) ) );
		lpkV3 uB = lpkMulMV( f.r, lpkNormal( LPK_ARGS_PASS sb, lpkFaceOf( wb ) ) );
		lpkV3 vB = lpkMulMV( f.r, lpkNormal( LPK_ARGS_PASS sb, lpkFaceOf( lpkEdge( LPK_ARGS_PASS sb, lpkTwin( wb ) ) ) ) );
		int32_t cba = lpkDot3( uB, eA, LPK_S_Q );
		int32_t dba = lpkDot3( vB, eA, LPK_S_Q );
		int32_t adc = -lpkDot3( lpkNormal( LPK_ARGS_PASS sa, lpkFaceOf( wa ) ), eB, LPK_S_Q );
		int32_t bdc = -lpkDot3( lpkNormal( LPK_ARGS_PASS sa, lpkFaceOf( lpkEdge( LPK_ARGS_PASS sa, lpkTwin( wa ) ) ) ), eB,
								LPK_S_Q );
		if ( lpkMulWide( cba, dba ) < 0 && lpkMulWide( adc, bdc ) < 0 && lpkMulWide( cba, bdc ) > 0 &&
			 lpkMax( lpkAbs( cba ), lpkAbs( dba ) ) >= lpkMul( LPK_PARALLEL, lpkLen3( eA ), LPK_S_Q ) )
		{
			int32_t t = lpkDivQ31( lpkAbs( cba ), lpkAddSat( lpkAbs( cba ), lpkAbs( dba ) ), LPK_S_Q );
			int32_t t1 = LPK_ONE - t;
			lpkV3 axis = lpkUnit3( lpkV3Make( lpkSum2( t1, uB.x, t, vB.x, LPK_S_Q ), lpkSum2( t1, uB.y, t, vB.y, LPK_S_Q ),
											  lpkSum2( t1, uB.z, t, vB.z, LPK_S_Q ) ) );
			int32_t sep = lpkDot3( axis, lpkSubSat3( qA, qB ), LPK_S_Q );
			m = sep <= margin ? lpkEdgeContact( LPK_ARGS_PASS sa, sb, f, cache.satA, cache.satB, lpkNeg3( axis ), ep ) : m;
			tried = sep <= margin;
			separated = !tried;
		}
	}
	if ( separated )
	{
		return cache; // separated along last tick's axis
	}
	if ( tried && m.satType != LPK_AXIS_NONE && lpkAbs( lpkSubSat( cache.satSep, m.satSep ) ) < slop )
	{
		m.satType = cache.satType; // Box3D keeps the cache as it was
		m.satA = cache.satA;
		m.satB = cache.satB;
		m.satSep = cache.satSep;
		m.tie = cache.tie; // a choice kept from a tie stays one
		return m;
	}

	lpkAxes q = lpkSat( LPK_ARGS_PASS sa, sb, f, ep, margin, true );
	m = lpkNoLocal();
	if ( q.separated != LPK_AXIS_NONE )
	{
		lpkAxis x = q.separated == LPK_AXIS_FACE_A ? q.faceA : ( q.separated == LPK_AXIS_FACE_B ? q.faceB : q.edge );
		m.satType = q.separated;
		m.satA = (uint32_t)x.a;
		m.satB = (uint32_t)x.b;
		m.satSep = x.sep;
		return m;
	}
	if ( q.faceA.sep > q.faceB.sep )
	{
		m = lpkFaceContact( LPK_ARGS_PASS sa, sb, f, (uint32_t)q.faceA.a, (uint32_t)q.faceA.b, ep, margin, tolSq );
	}
	else
	{
		m = lpkFaceContactB( LPK_ARGS_PASS sa, sb, f, (uint32_t)q.faceB.b, (uint32_t)q.faceB.a, ep, margin, tolSq );
	}
	lpkAxis edge = q.edge;
	if ( m.count == 0u && edge.sep < lpkMax( q.faceA.sep, q.faceB.sep ) )
	{
		edge = lpkSat( LPK_ARGS_PASS sa, sb, f, ep, margin, false ).edge;
	}
	bool tie = q.faceA.sep == q.faceB.sep || ( edge.a >= 0 && m.count > 0u && edge.sep == lpkAddSat( m.satSep, slop ) );
	if ( edge.a >= 0 && ( m.count == 0u || edge.sep > lpkAddSat( m.satSep, slop ) ) )
	{
		lpkLocal em = lpkEdgeContact( LPK_ARGS_PASS sa, sb, f, (uint32_t)edge.a, (uint32_t)edge.b, edge.normal, ep );
		m = em.count == 1u ? em : m;
	}
	m.tie = tie ? 1u : 0u;
	return m;
}

// b3CollideHullAndSphere: the centre c (the hull's frame, P units) against the hull, its closest point by the closest
// feature (Box3D's GJK: a face it projects into, else the nearest edge or vertex); within 100 FLT_EPSILON of the hull
// or inside it, the face of greatest separation. The point halfway between the hull and the sphere's deepest point
LPK_FN lpkLocal lpkHullSphere( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 c, int32_t rad, int32_t ep,
							   int32_t margin )
{
	lpkLocal m = lpkNoLocal();
	LPK_ARRAY( int32_t, sepF, LPK_HULL_FACES );
	int32_t best = LPK_MIN32;
	uint32_t bestFace = 0u;
	for ( uint32_t i = 0u; i < s.faceCount; ++i )
	{
		sepF[i] = lpkSubSat( lpkDot3( lpkNormal( LPK_ARGS_PASS s, i ), c, LPK_S_Q ), lpkOffset( LPK_ARGS_PASS s, i, ep ) );
		bestFace = sepF[i] > best ? i : bestFace;
		best = lpkMax( best, sepF[i] );
	}
	lpkV3 closest = c;
	int32_t dist = 0;
	int32_t face = -1;
	for ( uint32_t i = 0u; i < s.faceCount && best > 0 && face < 0; ++i )
	{
		lpkV3 n = lpkNormal( LPK_ARGS_PASS s, i );
		lpkV3 x = lpkSubSat3( c, lpkMulSV( sepF[i], n, LPK_S_Q ) );
		uint32_t start = LPK_BUF( faces )[s.faceStart + i].edge;
		uint32_t e = start;
		bool inside = sepF[i] > 0;
		for ( uint32_t k = 0u; k < LPK_HULL_EDGES && inside; ++k )
		{
			uint32_t nx = lpkNext( lpkEdge( LPK_ARGS_PASS s, e ) );
			lpkV3 v1 = lpkVertex( LPK_ARGS_PASS s, lpkOrigin( lpkEdge( LPK_ARGS_PASS s, e ) ), ep );
			lpkV3 v2 = lpkVertex( LPK_ARGS_PASS s, lpkOrigin( lpkEdge( LPK_ARGS_PASS s, nx ) ), ep );
			lpkV3 bn = lpkCross3( lpkUnit3( lpkSubSat3( v2, v1 ) ), n, LPK_S_Q );
			inside = lpkDot3( bn, lpkSubSat3( x, v1 ), LPK_S_Q ) <= 0;
			e = nx;
			k = e == start ? LPK_HULL_EDGES : k;
		}
		closest = inside ? x : closest;
		dist = inside ? sepF[i] : dist;
		face = inside ? (int32_t)i : face;
	}
	if ( best > 0 && face < 0 )
	{
		dist = LPK_MAX32;
		for ( uint32_t i = 0u; i < s.edgeCount; i += 2u )
		{
			uint32_t w = lpkEdge( LPK_ARGS_PASS s, i );
			uint32_t wt = lpkEdge( LPK_ARGS_PASS s, i + 1u );
			if ( sepF[lpkFaceOf( w )] > 0 || sepF[lpkFaceOf( wt )] > 0 )
			{
				lpkV3 v1 = lpkVertex( LPK_ARGS_PASS s, lpkOrigin( w ), ep );
				lpkV3 d = lpkSubSat3( lpkVertex( LPK_ARGS_PASS s, lpkOrigin( wt ), ep ), v1 );
				lpkV3 u = lpkUnit3( d );
				lpkV3 x = lpkAddSat3( v1, lpkMulSV( lpkClamp( lpkDot3( u, lpkSubSat3( c, v1 ), LPK_S_Q ), 0, lpkLen3( d ) ), u,
													 LPK_S_Q ) );
				int32_t dx = lpkLen3( lpkSubSat3( c, x ) );
				closest = dx < dist ? x : closest;
				dist = lpkMin( dist, dx );
			}
		}
	}
	if ( dist <= lpkAddSat( rad, margin ) )
	{
		bool deep = dist <= lpkRescale( LPK_DEEP, ep );
		lpkV3 n = lpkNormal( LPK_ARGS_PASS s, deep ? bestFace : (uint32_t)lpkMax( face, 0 ) );
		n = deep || face >= 0 ? n : lpkUnit3( lpkSubSat3( c, closest ) );
		lpkV3 ca = lpkSubSat3( c, lpkMulSV( lpkDot3( lpkSubSat3( c, closest ), n, LPK_S_Q ), n, LPK_S_Q ) );
		lpkV3 cb = lpkSubSat3( c, lpkMulSV( rad, n, LPK_S_Q ) );
		m.point[0] = lpkMid3( ca, cb );
		m.sep[0] = lpkSubSat( deep ? best : dist, rad );
		m.normal = n;
		m.count = 1u;
	}
	return m;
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
		c.base[i] = 0;
	}
	c.normal = lpkV3Make( 0, 0, LPK_ONE );
	c.pointCount = 0u;
	c.recycled = 0u;
	c.qA = lpkQ4Make( 0, 0, 0, LPK_ONE );
	c.qB = c.qA;
	c.relP = lpkV3Make( 0, 0, 0 );
	c.relQ = c.qA;
	c.satType = LPK_AXIS_NONE;
	c.satA = 0u;
	c.satB = 0u;
	c.satSep = 0;
	c.tie = 0u;
	return c;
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
	lpkV3 h = lpkRescale3( lpkV3Make( lpkAddSat( s.ext.x, lpkAbs( s.mid.x ) ), lpkAddSat( s.ext.y, lpkAbs( s.mid.y ) ),
									  lpkAddSat( s.ext.z, lpkAbs( s.mid.z ) ) ),
						   ep - s.eR );
	lpkV3 e = s.type == LPK_SHAPE_SPHERE ? lpkV3Make( r, r, r ) : h;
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

// ---------------------------------------------------------------------------------------------------------------------
// The hull sweep (§4, §8): conservative advancement on the SAT's separation
// ---------------------------------------------------------------------------------------------------------------------

// The gap along n (A's frame) between hull A and hull B (B's frame in A's by f): the least of B's vertices' projections
// less the largest of A's, each exact in 64 bits (n Q1.30, points below 2^31 P units: sums below 2^63), floored
LPK_FN int32_t lpkGapAlong( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape sa, lpkShape sb, lpkFrame f, lpkV3 n, int32_t ep )
{
	int64_t hiA = 0;
	int64_t loB = 0;
	for ( uint32_t v = 0u; v < LPK_HULL_VERTICES; ++v )
	{
		if ( v < sa.vertexCount )
		{
			int64_t x = lpkDot64( n, lpkVertex( LPK_ARGS_PASS sa, v, ep ) );
			hiA = v == 0u || x > hiA ? x : hiA;
		}
		if ( v < sb.vertexCount )
		{
			int64_t x = lpkDot64( n, lpkToFrame( f, lpkVertex( LPK_ARGS_PASS sb, v, ep ) ) );
			loB = v == 0u || x < loB ? x : loB;
		}
	}
	return lpkSat32( lpkAsr64( lpkSubWrap64( loB, hiA ), LPK_S_Q ) );
}

// A lower bound on the distance between hulls A and B: the largest gap along the SAT's best face of A, face of B and
// edge pair (Box3D's culls and the choice only pick them), each exact on the vertices given (lpkGapAlong), a positive
// gap less 2^-23 of it and one unit (|n| <= 1 + 2^-24: an axis past it is not used), less err (the frame's rounding)
LPK_FN int32_t lpkSweepGap( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape sa, lpkShape sb, lpkFrame f, int32_t ep,
							int32_t err )
{
	lpkAxes q = lpkSat( LPK_ARGS_PASS sa, sb, f, ep, LPK_MIN32, false );
	int32_t best = LPK_MIN32;
	for ( uint32_t k = 0u; k < 3u; ++k )
	{
		lpkAxis x = k == 0u ? q.faceA : ( k == 1u ? q.faceB : q.edge );
		lpkV3 n = x.normal;
		int64_t n2 = lpkDot64( n, n );
		if ( x.sep != LPK_MIN32 && n2 <= lpkAddWrap64( lpkShl64( 1, 60 ), lpkShl64( 1, 37 ) ) )
		{
			int32_t g = lpkGapAlong( LPK_ARGS_PASS sa, sb, f, n, ep );
			g = g > 0 ? g - lpkAsr32( g, 23 ) - 1 : g;
			best = lpkMax( best, g );
		}
	}
	return best == LPK_MIN32 ? best : lpkSubSat( best, err );
}

// nlerp from q0 to q1 at t (Q1.30), q0 on q1's side (b3NLerp)
LPK_FN lpkQ4 lpkNLerp( lpkQ4 q0, lpkQ4 q1, int32_t t )
{
	return lpkQuatNormalize( lpkQ4Make( lpkAddSat( q0.x, lpkMul( t, lpkSubSat( q1.x, q0.x ), LPK_S_Q ) ),
										lpkAddSat( q0.y, lpkMul( t, lpkSubSat( q1.y, q0.y ), LPK_S_Q ) ),
										lpkAddSat( q0.z, lpkMul( t, lpkSubSat( q1.z, q0.z ), LPK_S_Q ) ),
										lpkAddSat( q0.s, lpkMul( t, lpkSubSat( q1.s, q0.s ), LPK_S_Q ) ) ) );
}

// The hull sweep (§4): the fast body B over its tick (its centre along dp, its rotation by nlerp to q1: Box3D's
// b3GetSweepTransform) against the static A by conservative advancement. From a gap g at t no point of B comes nearer
// than g - L (t' - t) by t', L the approach bound: |dp| and the turn at B's farthest point r, 2 r c (1 + c^2 / 4) for
// c = |q1 - q0| (nlerp's rate is at most c / sqrt( 1 - c^2 / 4 ), §8), rounded up. So B advances by (g - target) / L,
// floored, until the gap is within Box3D's target and tolerance (b3TimeOfImpact: the linear slop and a quarter of it):
// its time of impact. Touching at the start is no impact (Box3D's fraction 0); Box3D's 25 iterations, at the cap B
// stays at the last safe time. Out: the fraction (1 for none), and the pose change to it
LPK_KERNEL( lpkSweep, lpkCollideArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSweepItem it = LPK_BUF( sweeps )[LPK_START + LPK_INDEX];
	lpkShape sa = LPK_BUF( shapes )[it.other];
	lpkShape sb = LPK_BUF( shapes )[it.fast];
	lpkPose pa = LPK_BUF( poses )[it.other];
	lpkPose pb = LPK_BUF( poses )[it.fast];
	int32_t ep = lpkMax( sa.eR, sb.eR ) + 2;
	lpkV3 dw = lpkV3Make( lpkDeltaAt( pa.p.x, pb.p.x, 8 + ep ), lpkDeltaAt( pa.p.y, pb.p.y, 8 + ep ),
						  lpkDeltaAt( pa.p.z, pb.p.z, 8 + ep ) );
	lpkV3 d = lpkRescale3( it.dp, LPK_S_DP - LPK_S_R + ep );
	it.fraction = LPK_ONE;
	it.iterations = 0u;
	it.capped = 0u;
	if ( lpkMax( lpkMax( lpkAbs( dw.x ), lpkAbs( dw.y ) ), lpkAbs( dw.z ) ) < 1 << 28 &&
		 lpkMax( lpkMax( lpkAbs( d.x ), lpkAbs( d.y ) ), lpkAbs( d.z ) ) < 1 << 28 )
	{
		lpkQ4 q0 = pb.q;
		int64_t dot = lpkAddWrap64( lpkAddWrap64( lpkMulWide( q0.x, it.q1.x ), lpkMulWide( q0.y, it.q1.y ) ),
									lpkAddWrap64( lpkMulWide( q0.z, it.q1.z ), lpkMulWide( q0.s, it.q1.s ) ) );
		q0 = dot < 0 ? lpkQ4Make( -q0.x, -q0.y, -q0.z, -q0.s ) : q0;
		lpkV3 dv = lpkV3Make( lpkSubSat( it.q1.x, q0.x ), lpkSubSat( it.q1.y, q0.y ), lpkSubSat( it.q1.z, q0.z ) );
		int32_t ds = lpkSubSat( it.q1.s, q0.s );
		int64_t c2 = lpkAddWrap64( lpkAddWrap64( lpkMulWide( dv.x, dv.x ), lpkMulWide( dv.y, dv.y ) ),
								   lpkAddWrap64( lpkMulWide( dv.z, dv.z ), lpkMulWide( ds, ds ) ) ); // Q2.60, <= 2^61
		int32_t c = (int32_t)lpkIsqrt64( (uint64_t)c2 ) + 1;										 // Q1.30, rounded up
		int32_t r = lpkAddSat( lpkAddSat( lpkLen3( lpkRescale3( sb.ext, ep - sb.eR ) ),
										  lpkLen3( lpkRescale3( sb.mid, ep - sb.eR ) ) ), 2 );
		int32_t turn = lpkSat32( lpkAsr64( lpkMulWide( r, c ), LPK_S_Q ) ) + 1; // r c, then times 1 + c^2 / 4
		turn = lpkAddSat( turn, lpkSat32( lpkAsr64( lpkMulWide( turn, (int32_t)lpkAsr64( c2, 32 ) ), LPK_S_Q ) ) + 1 );
		int32_t bound = lpkAddSat( lpkAddSat( lpkLen3( d ), 2 ), lpkAddSat( turn, turn ) );
		int32_t target = lpkRescale( LPK_SLOP, ep - 2 );
		int32_t err = 8 + lpkAsr32( lpkAddSat( lpkAddSat( r, lpkLen3( dw ) ), lpkLen3( d ) ), 22 ); // §8
		int32_t t = 0;
		for ( uint32_t i = 0u; i < 25u; ++i )
		{
			lpkQ4 q = lpkNLerp( q0, it.q1, t );
			lpkFrame f;
			f.r = lpkMatrix( lpkQuatMul( lpkConj( pa.q ), q ) );
			f.t = lpkInvRotate( pa.q, lpkAddSat3( dw, lpkMulSV( t, d, LPK_S_Q ) ) );
			int32_t g = lpkSweepGap( LPK_ARGS_PASS sa, sb, f, ep, err );
			it.iterations = i + 1u;
			if ( g <= lpkAddSat( target, lpkAsr32( target, 2 ) ) )
			{
				it.fraction = i == 0u ? LPK_ONE : t;
				break;
			}
			if ( i == 24u )
			{
				it.fraction = t;
				it.capped = 1u;
				break;
			}
			t = lpkAddSat( t, lpkDivClamp( lpkSubSat( g, target ), bound, LPK_S_Q, LPK_ONE ) );
			if ( t >= LPK_ONE )
			{
				break;
			}
		}
		it.dp = lpkMulSV( it.fraction, it.dp, LPK_S_Q );
		it.dq = lpkQuatMul( lpkNLerp( q0, it.q1, it.fraction ), lpkConj( q0 ) );
	}
	LPK_BUF( sweeps )[LPK_START + LPK_INDEX] = it;
}

// ---------------------------------------------------------------------------------------------------------------------
// Ghost edges (§4): a contact with a static hull refused where a static neighbour covers the hull's face
// ---------------------------------------------------------------------------------------------------------------------

// Whether a point x (the static's frame, P units) lies on a covered patch: within the band of the face's plane and
// inside every side, and the contact is the face's: face, the static's face that the contact is on (its reference
// face, or the face the normal is closest to when the other body's face is the reference), is the patch's; or for
// face LPK_HULL_FACES (an edge pair, a sphere), the normal n (out of the static, Q1.30) leans towards the neighbour
// (n . g past 2^-20): the patch's first plane + 1 (in s's patches), else 0. Exact in 64 bits (|x| below 2^30, unit
// normals: sums below 2^62)
LPK_FN uint32_t lpkGhost( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 x, lpkV3 n, uint32_t face, int32_t ep,
						  int32_t band )
{
	uint32_t left = 0u;
	uint32_t head = 0u;
	bool inside = false;
	for ( uint32_t k = 0u; k < LPK_PATCH_MAX; ++k )
	{
		if ( k < s.patchCount )
		{
			lpkHullFace h = LPK_BUF( patches )[s.patchStart + k];
			int64_t at = lpkSubWrap64( lpkDot64( h.normal, x ), lpkMulWide( lpkRescale( h.offset, ep - s.eR ), LPK_ONE ) );
			if ( left == 0u )
			{
				int64_t d = lpkAsr64( at, LPK_S_Q );
				bool its = face == LPK_HULL_FACES ? lpkDot64( h.normal, n ) > ( (int64_t)1 << 40 ) : ( h.edge >> 8 ) == face;
				inside = its && d <= (int64_t)band && -d <= (int64_t)band;
				left = h.edge & 255u;
				head = k;
			}
			else
			{
				inside = inside && at <= 0;
				left -= 1u;
				if ( left == 0u && inside )
				{
					return head + 1u;
				}
			}
		}
	}
	return 0u;
}

// How far the other body o reaches through the outer surface at s's patch at head: the least, over the patch's flat
// sides (a seam's, where the faces on both sides are one plane: the surface a body slides on across it), of the side's
// offset less o's least projection on its normal (o's frame fo in s's; a sphere: its centre fo.t and radius rad), each
// exact in 64 bits as lpkGhost's; P units, floored; LPK_MAX32 for a patch without a flat side
LPK_FN int32_t lpkReach( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, uint32_t head, lpkShape o, lpkFrame fo,
						 int32_t rad, int32_t ep )
{
	uint32_t sides = LPK_BUF( patches )[s.patchStart + head].edge & 255u;
	int64_t least = 0;
	bool none = true;
	for ( uint32_t k = 1u; k < LPK_PATCH_MAX; ++k )
	{
		uint32_t at = head + ( k < sides ? k : sides );
		lpkHullFace h = LPK_BUF( patches )[s.patchStart + ( at < s.patchCount ? at : head )];
		if ( k <= sides && at < s.patchCount && h.edge != 0u )
		{
			int64_t lo = lpkSubWrap64( lpkDot64( h.normal, fo.t ), lpkMulWide( rad, LPK_ONE ) );
			if ( o.type != LPK_SHAPE_SPHERE )
			{
				lpkV3 d = lpkMulTV( fo.r, h.normal );
				int64_t low = 0;
				for ( uint32_t v = 0u; v < LPK_HULL_VERTICES; ++v )
				{
					int64_t y = v < o.vertexCount ? lpkDot64( d, lpkVertex( LPK_ARGS_PASS o, v, ep ) ) : 0;
					low = v < o.vertexCount && ( v == 0u || y < low ) ? y : low;
				}
				lo = lpkAddWrap64( low, lpkDot64( h.normal, fo.t ) );
			}
			int64_t d = lpkSubWrap64( lpkMulWide( lpkRescale( h.offset, ep - s.eR ), LPK_ONE ), lo );
			least = none || d < least ? d : least;
			none = false;
		}
	}
	return none ? LPK_MAX32 : lpkSat32( lpkAsr64( least, LPK_S_Q ) );
}

// m's points less those on a covered patch of the static s while the other body o is at the outer surface, reaching
// through it (lpkReach) no deeper than band: a body deeper, or on a patch without a flat side, is in the neighbour or
// wedged between the two, and keeps its points (Box3D's). other: s is B and f is B's frame in A's (m's frame A's), else
// m is in s's frame; n is m's normal out of s in s's frame; face as lpkGhost's, LPK_HULL_FACES + 1: the face n is
// closest to (the first of equals); fo: o's frame in s's (rad: a sphere's radius, P units)
LPK_FN lpkLocal lpkUnghost( LPK_ARGS_PARAM( lpkCollideArgs ) lpkLocal m, lpkShape s, lpkFrame f, bool other, lpkV3 n,
							uint32_t face, int32_t ep, int32_t band, lpkShape o, lpkFrame fo, int32_t rad )
{
	if ( face == LPK_HULL_FACES + 1u )
	{
		int64_t best = 0;
		face = 0u;
		for ( uint32_t k = 0u; k < LPK_HULL_FACES; ++k )
		{
			int64_t d = k < s.faceCount ? lpkDot64( lpkNormal( LPK_ARGS_PASS s, k ), n ) : 0;
			face = k < s.faceCount && ( k == 0u || d > best ) ? k : face;
			best = k < s.faceCount && ( k == 0u || d > best ) ? d : best;
		}
	}
	lpkLocal r = m;
	r.count = 0u;
	uint32_t last = 0u;
	int32_t reach = 0;
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		lpkV3 x = other ? lpkToFrame( lpkInvert( f ), m.point[i] ) : m.point[i];
		uint32_t head = i < m.count ? lpkGhost( LPK_ARGS_PASS s, x, n, face, ep, band ) : 0u;
		reach = head != 0u && head != last ? lpkReach( LPK_ARGS_PASS s, head - 1u, o, fo, rad, ep ) : reach;
		last = head != 0u ? head : last;
		if ( i < m.count && ( head == 0u || reach > band ) )
		{
			r.point[r.count] = m.point[i];
			r.sep[r.count] = m.sep[i];
			r.id[r.count] = m.id[i];
			r.count += 1u;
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
	lpkLocal cache = lpkNoLocal();
	if ( pr.prev != 0u )
	{
		lpkContactOut last = LPK_BUF( prev )[pr.prev - 1u];
		lpkV3 ea = lpkExtentP( sa, ep );
		lpkV3 eb = lpkExtentP( sb, ep );
		lpkV3 e = lpkV3Make( lpkMax( ea.x, eb.x ), lpkMax( ea.y, eb.y ), lpkMax( ea.z, eb.z ) );
		bool keep = false;
		if ( pr.recycle != 0u )
		{
			// Box3D tests a hull and a sphere with the hull as A whichever came first (contact.c:132, 159: sphere-hull
			// not primary, flipped; sphere-sphere and hull-hull primary), so a sphere as A is tested as B: the cache's
			// bodies swapped, A's centre in B's frame (a box is a hull)
			bool flip = sa.type == LPK_SHAPE_SPHERE && sb.type != LPK_SHAPE_SPHERE;
			keep = !flip && lpkRecycleTest( last, pa, pb, rel, e, ep );
			if ( flip )
			{
				lpkContactOut swap = last;
				swap.qA = last.qB;
				swap.qB = last.qA;
				swap.relP = lpkNeg3( lpkInvRotate( last.qB, lpkRotate( last.qA, last.relP ) ) );
				swap.relQ = lpkConj( last.relQ );
				keep = lpkRecycleTest( swap, pb, pa, lpkNeg3( lpkInvRotate( pb.q, dw ) ), e, ep );
			}
		}
		if ( keep )
		{
			LPK_BUF( contacts )[k] = lpkRecycle( last, pa, pb, sa, sb, dw, ep );
			return;
		}
		cache.satType = last.satType;
		cache.satA = last.satA;
		cache.satB = last.satB;
		cache.satSep = last.satSep;
		cache.tie = last.tie;
	}

	// the frame body F: the hull against a sphere, else A (a sphere pair works in the world frame)
	bool frameB = sa.type == LPK_SHAPE_SPHERE && sb.type != LPK_SHAPE_SPHERE;
	lpkQ4 qf = frameB ? pb.q : pa.q;
	lpkLocal m = lpkNoLocal();
	if ( sa.type != LPK_SHAPE_SPHERE && sb.type != LPK_SHAPE_SPHERE )
	{
		lpkFrame f;
		f.r = lpkMatrix( lpkQuatMul( lpkConj( pa.q ), pb.q ) );
		f.t = rel;
		m = lpkHulls( LPK_ARGS_PASS sa, sb, f, ep, margin, cache );
		if ( sa.patchCount != 0u || sb.patchCount != 0u )
		{
			bool other = sa.patchCount == 0u; // the static is B
			lpkV3 n = other ? lpkMulTV( f.r, lpkNeg3( m.normal ) ) : m.normal;
			uint32_t own = other ? LPK_AXIS_FACE_B : LPK_AXIS_FACE_A;
			uint32_t face = m.satType == own ? ( other ? m.satB : m.satA ) : LPK_HULL_FACES + 1u;
			face = m.satType == LPK_AXIS_EDGE ? LPK_HULL_FACES : face;
			m = lpkUnghost( LPK_ARGS_PASS m, other ? sb : sa, f, other, n, face, ep, margin, other ? sa : sb,
							other ? lpkInvert( f ) : f, 0 );
		}
	}
	else if ( sa.type == LPK_SHAPE_SPHERE && sb.type == LPK_SHAPE_SPHERE )
	{
		qf = lpkQ4Make( 0, 0, 0, LPK_ONE );
		int32_t ra = lpkRescale( sa.radius, ep - sa.eR );
		int32_t rb = lpkRescale( sb.radius, ep - sb.eR );
		lpkV3 n = lpkV3Make( 0, LPK_ONE, 0 );
		if ( dw.x != 0 || dw.y != 0 || dw.z != 0 )
		{
			n = lpkUnit3( dw );
		}
		int32_t sep = lpkSubSat( lpkSubSat( lpkLen3( dw ), ra ), rb );
		m.point[0] = lpkMulSV( lpkAddSat( ra, lpkAsr32( sep, 1 ) ), n, LPK_S_Q );
		m.sep[0] = sep;
		m.normal = n;
		m.count = sep <= 0 ? 1u : 0u; // overlap only, as Box3D's b3CollideSpheres (convex_manifold.c:445): no speculation
	}
	else
	{
		// the sphere's centre in the hull's frame; the normal from the hull to the sphere, so from A to B when A is the hull
		lpkShape hull = frameB ? sb : sa;
		lpkShape ball = frameB ? sa : sb;
		m = lpkHullSphere( LPK_ARGS_PASS hull, lpkInvRotate( qf, frameB ? lpkNeg3( dw ) : dw ),
						   lpkRescale( ball.radius, ep - ball.eR ), ep, margin );
		m.normal = frameB ? lpkNeg3( m.normal ) : m.normal;
		if ( hull.patchCount != 0u )
		{
			lpkFrame none; // unused: m is in the hull's frame
			none.r = lpkMatrix( qf );
			none.t = lpkV3Make( 0, 0, 0 );
			lpkFrame at = none; // the ball's centre in the hull's frame
			at.t = lpkInvRotate( qf, frameB ? lpkNeg3( dw ) : dw );
			m = lpkUnghost( LPK_ARGS_PASS m, hull, none, false, frameB ? lpkNeg3( m.normal ) : m.normal, LPK_HULL_FACES, ep,
							margin, ball, at, lpkRescale( ball.radius, ep - ball.eR ) );
		}
	}

	// to the world: anchors from each centre at each body's exponent, separations in Q9.22
	lpkContactOut r = lpkEmptyContact();
	r.normal = lpkRotate( qf, m.normal );
	r.pointCount = m.count;
	for ( uint32_t i = 0u; i < 4u; ++i )
	{
		if ( i < m.count )
		{
			lpkV3 fromF = lpkRotate( qf, m.point[i] );
			lpkV3 fromOther = frameB ? lpkAddSat3( fromF, dw ) : lpkSubSat3( fromF, dw );
			lpkPointOut o;
			o.anchorA = lpkRescale3( frameB ? fromOther : fromF, sa.eR - ep );
			o.anchorB = lpkRescale3( frameB ? fromF : fromOther, sb.eR - ep );
			o.separation = lpkRescale( m.sep[i], 2 - ep );
			o.id = m.id[i];
			r.points[i] = o;
			r.base[i] = o.separation;
		}
	}
	r.qA = pa.q;
	r.qB = pb.q;
	r.relP = rel;
	r.relQ = lpkQuatMul( lpkConj( pa.q ), pb.q );
	r.satType = m.satType;
	r.satA = m.satA;
	r.satB = m.satB;
	r.satSep = m.satSep;
	r.tie = m.tie;
	LPK_BUF( contacts )[k] = r;
}

// A seam (2e, §4): a dynamic body's manifolds with two statics that meet flat on one plane, as one face's. The loser
// l's points move to the winner w's static (its centre from the poses, at its e_r) and its ids are tagged (bit 30);
// the union is reduced as one face's (lpkReduce, in the world frame on the dynamic body's anchors). dw, dl: 1 when the
// dynamic body is B in that pair; eD, eW, eL: the dynamic body's, the winner's and the loser's static e_r
LPK_FN lpkContactOut lpkMergeSeam( lpkContactOut w, lpkContactOut l, uint32_t dw, uint32_t dl, lpkPose sw, lpkPose sl,
								   int32_t eD, int32_t eW, int32_t eL )
{
	lpkV3 shift = lpkV3Make( lpkDeltaAt( sw.p.x, sl.p.x, 8 + eW ), lpkDeltaAt( sw.p.y, sl.p.y, 8 + eW ),
							 lpkDeltaAt( sw.p.z, sl.p.z, 8 + eW ) ); // the loser's centre from the winner's
	LPK_ARRAY( lpkPointOut, all, 8 );
	lpkPoly p = lpkNoPoly();
	p.count = w.pointCount + l.pointCount;
	for ( uint32_t k = 0u; k < 8u; ++k )
	{
		lpkPointOut o = w.points[k & 3u];
		if ( k >= w.pointCount && k < p.count )
		{
			lpkPointOut x = l.points[( k - w.pointCount ) & 3u];
			lpkV3 dyn = dl != 0u ? x.anchorB : x.anchorA;
			lpkV3 moved = lpkAddSat3( lpkRescale3( dl != 0u ? x.anchorA : x.anchorB, eW - eL ), shift );
			o.anchorA = dw != 0u ? moved : dyn;
			o.anchorB = dw != 0u ? dyn : moved;
			o.separation = x.separation;
			o.id = x.id | ( 1u << 30u );
		}
		all[k] = o;
		p.pos[k] = dw != 0u ? o.anchorB : o.anchorA;
		p.sep[k] = lpkRescale( o.separation, eD - 2 );
		p.id[k] = k;
	}
	int32_t spec = lpkRescale( LPK_SPECULATIVE, eD - 2 );
	lpkLocal m = lpkReduce( p, w.normal, LPK_MAX32, lpkMulWide( spec, spec ) );
	for ( uint32_t k = 0u; k < 4u; ++k )
	{
		if ( k < m.count )
		{
			w.points[k] = all[m.id[k] & 7u];
			w.base[k] = w.points[k].separation;
		}
	}
	w.pointCount = m.count;
	return w;
}

#if !defined( __SLANG__ )
lpkContactOut lpkSeam( lpkContactOut w, lpkContactOut l, uint32_t dw, uint32_t dl, lpkPose sw, lpkPose sl, int32_t eD,
					   int32_t eW, int32_t eL )
{
	return lpkMergeSeam( w, l, dw, dl, sw, sl, eD, eW, eL );
}

// lpkHullSphere for query.c's cast: the point c's distance to the hull (offset) and its normal, as a plane
lpkHullFace lpkPointHull( LPK_ARGS_PARAM( lpkCollideArgs ) lpkShape s, lpkV3 c, int32_t ep )
{
	lpkLocal m = lpkHullSphere( LPK_ARGS_PASS s, c, 0, ep, LPK_MAX32 );
	lpkHullFace f = { m.normal, m.sep[0], 0u };
	return f;
}

uint32_t lpkFlipId( uint32_t id ) // lpkFlipPair, for the host (lpIw_Remake's flipped rows)
{
	return lpkFlipPair( id );
}
#endif
