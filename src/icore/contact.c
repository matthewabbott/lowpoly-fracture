// SPDX-License-Identifier: MIT
// contact.c: the contact solve and the body kernels (contact.h), kernels of the subset (lpk.h): the twin compiles them
// as C, slangc as Slang. Ported from the GPU lab's toy (solve.slang, kernels.slang), with the anchors at each body's
// exponent and every sum of state saturating (lpkAddSat).
#include "contact.h"

#define LPK_ONE ( 1 << LPK_S_Q )

// A body solved as static is Box3D's identity state
LPK_FN lpkBodyState lpkStaticState( void )
{
	lpkBodyState s;
	s.v = lpkV3Make( 0, 0, 0 );
	s.w = lpkV3Make( 0, 0, 0 );
	s.dp = lpkV3Make( 0, 0, 0 );
	s.dq = lpkQ4Make( 0, 0, 0, LPK_ONE );
	return s;
}

// The relative velocity of the anchors: vB + wB x rB - vA - wA x rA
LPK_FN lpkV3 lpkRelativeVelocity( lpkBodyState a, lpkBodyState b, lpkManifold m, lpkV3 ra, lpkV3 rb )
{
	lpkV3 va = lpkAddSat3( a.v, lpkCross3( a.w, ra, LPK_S_W + m.shRA - LPK_S_V ) );
	lpkV3 vb = lpkAddSat3( b.v, lpkCross3( b.w, rb, LPK_S_W + m.shRB - LPK_S_V ) );
	return lpkSubSat3( vb, va );
}

LPK_FN int32_t lpkNormalVelocity( lpkBodyState a, lpkBodyState b, lpkManifold m, lpkContactPoint cp )
{
	return lpkDot3( lpkRelativeVelocity( a, b, m, cp.anchorA, cp.anchorB ), m.normal, LPK_S_Q );
}

// An impulse p (e_P) at the anchors: v -= mA p, wA -= IA (rA x p), and the same added for B. Angular impulses are at
// e_P - e_r (§2: the anchor's exponent joins the angular terms, so every bound holds in units as at e_r = 0)
LPK_FN lpkBodyState lpkImpulseA( lpkBodyState a, lpkManifold m, lpkV3 ra, lpkV3 p )
{
	lpkBodyState r = a;
	if ( ( m.flags & LPK_SOLVE_A ) != 0u )
	{
		r.w = lpkSubSat3( a.w, lpkMulSym( m.invIA, lpkCross3( ra, p, LPK_S_R ), m.shIA ) );
		r.v = lpkSubSat3( a.v, lpkMulSV( m.invMassA, p, m.shMA ) );
	}
	return r;
}

LPK_FN lpkBodyState lpkImpulseB( lpkBodyState b, lpkManifold m, lpkV3 rb, lpkV3 p )
{
	lpkBodyState r = b;
	if ( ( m.flags & LPK_SOLVE_B ) != 0u )
	{
		r.w = lpkAddSat3( b.w, lpkMulSym( m.invIB, lpkCross3( rb, p, LPK_S_R ), m.shIB ) );
		r.v = lpkAddSat3( b.v, lpkMulSV( m.invMassB, p, m.shMB ) );
	}
	return r;
}

// An angular impulse at e_P taken to e_P - e_r (the anchors' shift shR is LPK_S_R - e_r)
LPK_FN lpkV3 lpkAngularAt( lpkV3 l, int32_t shR )
{
	int32_t e = LPK_S_R - shR;
	return lpkV3Make( lpkRescale( l.x, e ), lpkRescale( l.y, e ), lpkRescale( l.z, e ) );
}

// An angular impulse l (e_P): wA -= IA l, wB += IB l
LPK_FN lpkBodyState lpkAngularA( lpkBodyState a, lpkManifold m, lpkV3 l )
{
	lpkBodyState r = a;
	if ( ( m.flags & LPK_SOLVE_A ) != 0u )
	{
		r.w = lpkSubSat3( a.w, lpkMulSym( m.invIA, lpkAngularAt( l, m.shRA ), m.shIA ) );
	}
	return r;
}

LPK_FN lpkBodyState lpkAngularB( lpkBodyState b, lpkManifold m, lpkV3 l )
{
	lpkBodyState r = b;
	if ( ( m.flags & LPK_SOLVE_B ) != 0u )
	{
		r.w = lpkAddSat3( b.w, lpkMulSym( m.invIB, lpkAngularAt( l, m.shRB ), m.shIB ) );
	}
	return r;
}

// The current separation at a point: base + n . (dpB - dpA) + (n_B . rB - n_A . rA), n_X the normal in X's delta frame
LPK_FN int32_t lpkSeparationAt( lpkManifold m, lpkContactPoint cp, int32_t normalSeparation, lpkV3 na, lpkV3 nb )
{
	int32_t sb = lpkDot3( nb, cp.anchorB, LPK_S_Q + m.shRB - LPK_S_S );
	int32_t sa = lpkDot3( na, cp.anchorA, LPK_S_Q + m.shRA - LPK_S_S );
	return lpkAddSat( lpkAddSat( normalSeparation, lpkSubSat( sb, sa ) ), cp.baseSeparation );
}

// The bodies of a row: a body solved as static reads as the identity state and is never written; a copied one reads
// its colour's copy and is never written either (its share is gathered)
LPK_FN lpkBodyState lpkLoadSide( LPK_ARGS_PARAM( lpkSolveArgs ) uint32_t body, bool solve, bool copy )
{
	lpkBodyState s = lpkStaticState();
	if ( solve )
	{
		s = copy ? LPK_BUF( copies )[body] : LPK_BUF( bodies )[body];
	}
	return s;
}

LPK_FN lpkBodyState lpkLoadA( LPK_ARGS_PARAM( lpkSolveArgs ) lpkManifold m )
{
	return lpkLoadSide( LPK_ARGS_PASS m.bodyA, ( m.flags & LPK_SOLVE_A ) != 0u, ( m.flags & LPK_COPY_A ) != 0u );
}

LPK_FN lpkBodyState lpkLoadB( LPK_ARGS_PARAM( lpkSolveArgs ) lpkManifold m )
{
	return lpkLoadSide( LPK_ARGS_PASS m.bodyB, ( m.flags & LPK_SOLVE_B ) != 0u, ( m.flags & LPK_COPY_B ) != 0u );
}

// A row's accumulated impulses (a kernel's start, so its change can be gathered)
LPK_STRUCT( lpkImpulses )
{
	LPK_ARRAY( int32_t, normal, LPK_MANIFOLD_POINTS );
	int32_t friction1;
	int32_t friction2;
	int32_t twist;
};

LPK_FN lpkImpulses lpkImpulsesIn( lpkManifold m )
{
	lpkImpulses r;
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		r.normal[j] = m.points[j].normalImpulse;
	}
	r.friction1 = m.frictionImpulse1;
	r.friction2 = m.frictionImpulse2;
	r.twist = m.twistImpulse;
	return r;
}

LPK_FN lpkImpulses lpkImpulsesNone( void )
{
	lpkImpulses r;
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		r.normal[j] = 0;
	}
	r.friction1 = 0;
	r.friction2 = 0;
	r.twist = 0;
	return r;
}

// What one side's impulse reads of a row: its points' anchors on that side, the normal and tangents, its friction
// centre and anchor shift, and the row's impulses (a fraction of the manifold, which C would copy whole)
LPK_STRUCT( lpkLever )
{
	LPK_ARRAY( lpkV3, anchor, LPK_MANIFOLD_POINTS );
	lpkV3 normal;
	lpkV3 tangent1;
	lpkV3 tangent2;
	lpkV3 center;
	lpkImpulses now;
	uint32_t pointCount;
	int32_t shR;
};

// Read from row k's stored manifold field by field
LPK_FN lpkLever lpkLeverOf( LPK_ARGS_PARAM( lpkSolveArgs ) uint32_t k, bool b )
{
	lpkLever l;
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		l.anchor[j] = b ? LPK_BUF( manifolds )[k].points[j].anchorB : LPK_BUF( manifolds )[k].points[j].anchorA;
		l.now.normal[j] = LPK_BUF( manifolds )[k].points[j].normalImpulse;
	}
	l.now.friction1 = LPK_BUF( manifolds )[k].frictionImpulse1;
	l.now.friction2 = LPK_BUF( manifolds )[k].frictionImpulse2;
	l.now.twist = LPK_BUF( manifolds )[k].twistImpulse;
	l.normal = LPK_BUF( manifolds )[k].normal;
	l.tangent1 = LPK_BUF( manifolds )[k].tangent1;
	l.tangent2 = LPK_BUF( manifolds )[k].tangent2;
	l.center = b ? LPK_BUF( manifolds )[k].centerB : LPK_BUF( manifolds )[k].centerA;
	l.pointCount = LPK_BUF( manifolds )[k].pointCount;
	l.shR = b ? LPK_BUF( manifolds )[k].shRB : LPK_BUF( manifolds )[k].shRA;
	return l;
}

// The linear impulse of a row's impulses less base's (normal, friction, twist) and its angular impulse on one side (at
// e_P - e_r)
LPK_STRUCT( lpkRowImpulse )
{
	lpkV3 linear;
	lpkV3 angular;
};

LPK_FN lpkRowImpulse lpkImpulseOf( lpkLever l, lpkImpulses base )
{
	int32_t total = 0;
	lpkV3 moment = lpkV3Make( 0, 0, 0 );
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		if ( j < l.pointCount )
		{
			int32_t p = lpkSubSat( l.now.normal[j], base.normal[j] );
			total = lpkAddSat( total, p );
			moment = lpkAddSat3( moment, lpkMulSV( p, l.anchor[j], LPK_S_R ) ); // e_P - e_r
		}
	}
	lpkV3 n = l.normal;
	int32_t f1 = lpkSubSat( l.now.friction1, base.friction1 );
	int32_t f2 = lpkSubSat( l.now.friction2, base.friction2 );
	lpkV3 friction = lpkMulAddSV( lpkMulSV( f1, l.tangent1, LPK_S_Q ), f2, l.tangent2, LPK_S_Q );
	lpkV3 twist = lpkMulSV( lpkSubSat( l.now.twist, base.twist ), n, LPK_S_Q );
	lpkRowImpulse r;
	r.linear = lpkMulAddSV( friction, total, n, LPK_S_Q );
	r.angular = lpkAddSat3( lpkAddSat3( lpkCross3( moment, n, LPK_S_Q ), lpkCross3( l.center, friction, LPK_S_R ) ),
							lpkAngularAt( twist, l.shR ) );
	return r;
}

// floor( x 2^-sh ), the shift clamped to [0, 62] and the result to +-( 2^47 - 1 ), each counted when it acts (§2: a
// share's term; LPK_GATHER_MAX of them stay below 2^59; e_M and e_P are independent, so nothing else bounds it)
LPK_FN int64_t lpkFloorTerm( int64_t x, int32_t sh )
{
	int32_t s = sh;
	if ( sh < 0 || sh > 62 )
	{
		LPK_SATURATED();
		s = sh < 0 ? 0 : 62;
	}
	int64_t most = ( (int64_t)1 << 47 ) - 1;
	int64_t r = lpkAsr64( x, s );
	if ( r > most || r < -most )
	{
		LPK_SATURATED();
		r = r > most ? most : -most;
	}
	return r;
}

// A share's term, lpkFloorTerm( a b + c d + e f, sh ). The sum stays in int64 for |a| + |c| + |e| < 2^32 (§8: a mass
// mantissa below 2^31 alone, a row of the world inverse inertia's three entries, each below 2^30 + 2^8)
LPK_FN int64_t lpkFloorSum( int32_t a, int32_t b, int32_t c, int32_t d, int32_t e, int32_t f, int32_t sh )
{
	return lpkFloorTerm( lpkMulWide( a, b ) + lpkMulWide( c, d ) + lpkMulWide( e, f ), sh );
}

// A copied body's share of an impulse: its velocity change with the true inverse mass and inertia, at LPK_GATHER_BITS
// more fraction bits, floored (§5: each term floored, the sum rounded once)
LPK_FN lpkGather lpkShare( lpkGather g, lpkBodyMass bm, int32_t eP, lpkV3 p, lpkV3 l, bool b )
{
	int32_t shM = bm.eM + eP - LPK_S_V - LPK_GATHER_BITS;
	int32_t shI = bm.eI + eP - bm.eR - LPK_S_W - LPK_GATHER_BITS;
	lpkSym3 i = bm.invIw;
	lpkWide3 v;
	v.x = lpkFloorSum( bm.invMass, p.x, 0, 0, 0, 0, shM );
	v.y = lpkFloorSum( bm.invMass, p.y, 0, 0, 0, 0, shM );
	v.z = lpkFloorSum( bm.invMass, p.z, 0, 0, 0, 0, shM );
	lpkWide3 w;
	w.x = lpkFloorSum( i.xx, l.x, i.xy, l.y, i.xz, l.z, shI );
	w.y = lpkFloorSum( i.xy, l.x, i.yy, l.y, i.yz, l.z, shI );
	w.z = lpkFloorSum( i.xz, l.x, i.yz, l.y, i.zz, l.z, shI );
	lpkGather r = g;
	if ( b )
	{
		r.vB = v;
		r.wB = w;
	}
	else
	{
		r.vA = v;
		r.wA = w;
	}
	return r;
}

LPK_FN lpkWide3 lpkWideZero( void )
{
	lpkWide3 z;
	z.x = 0;
	z.y = 0;
	z.z = 0;
	return z;
}

// A copied side's share of a row's impulse r (A's negated)
LPK_FN lpkGather lpkGatherSide( LPK_ARGS_PARAM( lpkSolveArgs ) lpkGather g, uint32_t body, int32_t eP, lpkRowImpulse r,
								bool b )
{
	lpkV3 p = b ? r.linear : lpkV3Make( -r.linear.x, -r.linear.y, -r.linear.z );
	lpkV3 l = b ? r.angular : lpkV3Make( -r.angular.x, -r.angular.y, -r.angular.z );
	return lpkShare( g, LPK_BUF( masses )[body], eP, p, l, b );
}

LPK_FN lpkGather lpkGatherZero( void )
{
	lpkGather g;
	g.vA = lpkWideZero();
	g.wA = g.vA;
	g.vB = g.vA;
	g.wB = g.vA;
	return g;
}

// A row's live bodies stored
LPK_FN void lpkStoreBodies( LPK_ARGS_PARAM( lpkSolveArgs ) uint32_t flags, uint32_t bodyA, uint32_t bodyB,
							lpkBodyState a, lpkBodyState b )
{
	if ( ( flags & ( LPK_SOLVE_A | LPK_COPY_A ) ) == LPK_SOLVE_A )
	{
		LPK_BUF( bodies )[bodyA] = a;
	}
	if ( ( flags & ( LPK_SOLVE_B | LPK_COPY_B ) ) == LPK_SOLVE_B )
	{
		LPK_BUF( bodies )[bodyB] = b;
	}
}

// A row's end, after its manifold is stored: its live bodies stored, and its copied sides' shares of its impulses now
// less before gathered (each side's lever read from the stored manifold)
LPK_FN void lpkFinish( LPK_ARGS_PARAM( lpkSolveArgs ) uint32_t k, lpkImpulses before, uint32_t flags, uint32_t bodyA,
					   uint32_t bodyB, int32_t eP, lpkBodyState a, lpkBodyState b )
{
	lpkStoreBodies( LPK_ARGS_PASS flags, bodyA, bodyB, a, b );
	if ( ( flags & ( LPK_COPY_A | LPK_COPY_B ) ) != 0u )
	{
		lpkGather g = lpkGatherZero();
		lpkRowImpulse r;
		if ( ( flags & LPK_COPY_A ) != 0u )
		{
			r = lpkImpulseOf( lpkLeverOf( LPK_ARGS_PASS k, false ), before );
			g = lpkGatherSide( LPK_ARGS_PASS g, bodyA, eP, r, false );
		}
		if ( ( flags & LPK_COPY_B ) != 0u )
		{
			r = lpkImpulseOf( lpkLeverOf( LPK_ARGS_PASS k, true ), before );
			g = lpkGatherSide( LPK_ARGS_PASS g, bodyB, eP, r, true );
		}
		LPK_BUF( gathers )[k] = g;
	}
}

// A row with copied bodies that applied nothing: its shares are zero
LPK_FN lpkGather lpkNoGather( lpkGather g, lpkManifold m )
{
	lpkGather r = g;
	if ( ( m.flags & ( LPK_COPY_A | LPK_COPY_B ) ) != 0u )
	{
		r.vA = lpkWideZero();
		r.wA = r.vA;
		r.vB = r.vA;
		r.wB = r.vA;
	}
	return r;
}


// b3PerpW: a unit vector perpendicular to n
LPK_FN lpkV3 lpkPerp( lpkV3 n )
{
	bool big = n.x < -( 1 << 29 ) || n.x > ( 1 << 29 );
	return lpkUnit3( big ? lpkV3Make( n.y, -n.x, 0 ) : lpkV3Make( 0, n.z, -n.y ) );
}

// A body's share of an effective mass: r . (invI r) for the lever r (below 2^29 units at e_r), in format ek (invI's
// mantissa in eI, row sums below 2^30): u = invI r >> 29 stays below 2^30 at format eI - 5 - e_r, whatever the lever
LPK_FN int32_t lpkLeverMass( lpkSym3 invI, lpkV3 r, int32_t eR, int32_t eI, int32_t ek )
{
	lpkV3 u = lpkMulSym( invI, r, 29 );
	return lpkDot3( r, u, lpkShiftOf( 2 * LPK_S_R - 29 - 2 * eR + eI - ek ) );
}

// A body's inverse mass and inertia times n (mass splitting, §5): the mantissas times n 2^-c, c the bits of n - 1, the
// exponents c less; unchanged for n <= 1
LPK_FN lpkBodyMass lpkSplitMass( lpkBodyMass bm, uint32_t n )
{
	lpkBodyMass r = bm;
	if ( n > 1u )
	{
		int32_t c = 32 - lpkClz( n - 1u );
		int32_t f = (int32_t)n << ( 30 - c );
		r.invMass = lpkMul( bm.invMass, f, 30 );
		r.invIw.xx = lpkMul( bm.invIw.xx, f, 30 );
		r.invIw.xy = lpkMul( bm.invIw.xy, f, 30 );
		r.invIw.xz = lpkMul( bm.invIw.xz, f, 30 );
		r.invIw.yy = lpkMul( bm.invIw.yy, f, 30 );
		r.invIw.yz = lpkMul( bm.invIw.yz, f, 30 );
		r.invIw.zz = lpkMul( bm.invIw.zz, f, 30 );
		r.eM = bm.eM - c;
		r.eI = bm.eI - c;
	}
	return r;
}

// ---------------------------------------------------------------------------------------------------------------------
// lpkPrepareContacts (b3PrepareContacts_Convex): the row from this tick's manifold (anchors, separations, normal and
// the impulses carried by feature id at last tick's e_P, set by the caller), its exponents and shifts; a split body's
// effective mass and in-row updates take its inverse mass and inertia times its count, e_P its true mass
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkPrepareContacts, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	bool dynA = ( m.flags & LPK_SOLVE_A ) != 0u;
	bool dynB = ( m.flags & LPK_SOLVE_B ) != 0u;
	if ( m.pointCount == 0u || !( dynA || dynB ) )
	{
		return;
	}
	m.flags = ( m.flags & ( LPK_SOLVE_A | LPK_SOLVE_B | LPK_COPY_A | LPK_COPY_B ) ) |
			  ( dynA && dynB ? 0u : LPK_SOFT_STATIC );
	lpkBodyMass trueA = LPK_BUF( masses )[m.bodyA];
	lpkBodyMass trueB = LPK_BUF( masses )[m.bodyB];
	lpkBodyMass ma = lpkSplitMass( trueA, m.split & 65535u );
	lpkBodyMass mb = lpkSplitMass( trueB, m.split >> 16u );
	m.shRA = LPK_S_R - ma.eR;
	m.shRB = LPK_S_R - mb.eR;

	// the material (m.friction, m.restitution) is the host's: its colliders' (Box3D's mixing, iworld.c's MakeRows)
	m.invMassA = dynA ? ma.invMass : 0;
	m.invMassB = dynB ? mb.invMass : 0;
	lpkSym3 zero;
	zero.xx = 0;
	zero.xy = 0;
	zero.xz = 0;
	zero.yy = 0;
	zero.yz = 0;
	zero.zz = 0;
	m.invIA = dynA ? ma.invIw : zero;
	m.invIB = dynB ? mb.invIw : zero;

	// the impulses' e_P from the lighter solved body (the smaller eM), the effective-mass sums in eK, 8 bits under the
	// larger inverse mass (headroom for the angular terms) and a compound's lever bits under that (§2)
	int32_t eP = 51 - ( dynA ? ( dynB ? lpkMin( trueA.eM, trueB.eM ) : trueA.eM ) : trueB.eM );
	int32_t kA = ma.eM - ma.eL, kB = mb.eM - mb.eL;
	int32_t eK = ( dynA ? ( dynB ? lpkMin( kA, kB ) : kA ) : kB ) - 8;
	int32_t ePold = m.eP;
	m.eP = eP;
	m.shMA = dynA ? lpkShiftOf( ma.eM + eP - LPK_S_V ) : 0;
	m.shMB = dynB ? lpkShiftOf( mb.eM + eP - LPK_S_V ) : 0;
	m.shIA = dynA ? lpkShiftOf( ma.eI + eP - ma.eR - LPK_S_W ) : 0; // angular impulses at e_P - e_r
	m.shIB = dynB ? lpkShiftOf( mb.eI + eP - mb.eR - LPK_S_W ) : 0;
	int32_t mak = dynA ? lpkRescale( ma.invMass, lpkShiftOf( ma.eM - eK ) ) : 0;
	int32_t mbk = dynB ? lpkRescale( mb.invMass, lpkShiftOf( mb.eM - eK ) ) : 0;

	lpkV3 n = m.normal;
	m.tangent1 = lpkPerp( n );
	m.tangent2 = lpkCross3( m.tangent1, n, LPK_S_Q );

	// the warm start (Box3D's scale 1) from last tick's exponent to this one's; a manifold that carried nothing has e_P 0
	int32_t shP = lpkMax( ePold == 0 ? 0 : ePold - eP, -30 );
	m.frictionImpulse1 = lpkRescale( lpkDot3( m.frictionImpulse, m.tangent1, LPK_S_Q ), shP );
	m.frictionImpulse2 = lpkRescale( lpkDot3( m.frictionImpulse, m.tangent2, LPK_S_Q ), shP );
	m.twistImpulse = lpkRescale( m.twistImpulse, shP );

	lpkBodyState a = lpkLoadSide( LPK_ARGS_PASS m.bodyA, dynA, false );
	lpkBodyState b = lpkLoadSide( LPK_ARGS_PASS m.bodyB, dynB, false );

	// the points; the friction centre's weights clamp( 2 - s / speculativeDistance, minWeight, 1 ), Q9.22
	LPK_ARRAY( int32_t, weight, LPK_MANIFOLD_POINTS );
	int32_t wmax = 0;
	for ( uint32_t i = 0u; i < LPK_MANIFOLD_POINTS; ++i )
	{
		weight[i] = 0;
		if ( i < m.pointCount )
		{
			lpkContactPoint cp = m.points[i];
			int32_t s = cp.separation;
			int32_t sb = lpkDot3( n, cp.anchorB, LPK_S_Q + m.shRB - LPK_S_S );
			int32_t sa = lpkDot3( n, cp.anchorA, LPK_S_Q + m.shRA - LPK_S_S );
			cp.baseSeparation = lpkSubSat( s, lpkSubSat( sb, sa ) );
			cp.normalImpulse = lpkRescale( cp.normalImpulse, shP );
			cp.totalNormalImpulse = 0;
			cp.restitutionImpulse = 0;
			int32_t x = lpkMul( s, sp.invSpeculative, LPK_S_BR );
			int32_t w = lpkClamp( lpkSubSat( 2 << LPK_S_S, x ), sp.minFrictionWeight, 1 << LPK_S_S );
			weight[i] = w;
			wmax = lpkMax( wmax, w );

			// kNormal = mA + mB + rnA . IA rnA + rnB . IB rnB (format eK), normalMass = 1 / kNormal
			lpkV3 rna = lpkCross3( cp.anchorA, n, LPK_S_Q );
			lpkV3 rnb = lpkCross3( cp.anchorB, n, LPK_S_Q );
			int32_t ka = dynA ? lpkLeverMass( m.invIA, rna, ma.eR, ma.eI, eK ) : 0;
			int32_t kb = dynB ? lpkLeverMass( m.invIB, rnb, mb.eR, mb.eI, eK ) : 0;
			lpkMantissa nm = lpkRecipE( lpkAddSat( lpkAddSat( lpkAddSat( mak, mbk ), ka ), kb ), eK );
			cp.normalMass = nm.m;
			cp.shN = lpkShiftOf( nm.e + LPK_S_V - eP );
			cp.relativeVelocity = m.restitution > 0 ? lpkNormalVelocity( a, b, m, cp ) : 0;
			m.points[i] = cp;
		}
	}

	// the friction centre: the anchors' mean weighted by w / max w
	lpkV3 sumA = lpkV3Make( 0, 0, 0 );
	lpkV3 sumB = lpkV3Make( 0, 0, 0 );
	int32_t sumW = 0;
	for ( uint32_t i = 0u; i < LPK_MANIFOLD_POINTS; ++i )
	{
		if ( i < m.pointCount )
		{
			int32_t wn = lpkDivClamp( weight[i], wmax, LPK_S_MS, LPK_ONE ); // Q1.30, 1 for the largest
			sumA = lpkAddSat3( sumA, lpkMulSV( wn, m.points[i].anchorA, LPK_S_MS ) );
			sumB = lpkAddSat3( sumB, lpkMulSV( wn, m.points[i].anchorB, LPK_S_MS ) );
			sumW = lpkAddSat( sumW, lpkRescale( wn, LPK_S_MS - LPK_S_S ) );
		}
	}
	m.centerA = lpkV3Make( lpkDivClamp( sumA.x, sumW, LPK_S_S, LPK_MAX32 ),
						   lpkDivClamp( sumA.y, sumW, LPK_S_S, LPK_MAX32 ),
						   lpkDivClamp( sumA.z, sumW, LPK_S_S, LPK_MAX32 ) );
	m.centerB = lpkV3Make( lpkDivClamp( sumB.x, sumW, LPK_S_S, LPK_MAX32 ),
						   lpkDivClamp( sumB.y, sumW, LPK_S_S, LPK_MAX32 ),
						   lpkDivClamp( sumB.z, sumW, LPK_S_S, LPK_MAX32 ) );
	for ( uint32_t i = 0u; i < LPK_MANIFOLD_POINTS; ++i )
	{
		if ( i < m.pointCount )
		{
			m.points[i].leverArm = lpkLen3( lpkSubSat3( m.points[i].anchorA, m.centerA ) );
		}
	}

	// the tangent mass K = [kxx kxy; kxy kyy] at the centres (format eK), inverted: the three shifted together so the
	// larger diagonal entry has its top bit at 30, the determinant keeps up to 30 bits, the adjugate over it in a format
	// where every entry of the inverse stays below 2^30
	{
		lpkV3 rta1 = lpkCross3( m.centerA, m.tangent1, LPK_S_Q );
		lpkV3 rta2 = lpkCross3( m.centerA, m.tangent2, LPK_S_Q );
		lpkV3 rtb1 = lpkCross3( m.centerB, m.tangent1, LPK_S_Q );
		lpkV3 rtb2 = lpkCross3( m.centerB, m.tangent2, LPK_S_Q );
		int32_t kxx = lpkAddSat( mak, mbk );
		int32_t kyy = kxx;
		int32_t kxy = 0;
		if ( dynA )
		{
			lpkV3 u1 = lpkMulSym( m.invIA, rta1, 29 ); // as lpkLeverMass
			lpkV3 u2 = lpkMulSym( m.invIA, rta2, 29 );
			int32_t sh = lpkShiftOf( 2 * LPK_S_R - 29 - 2 * ma.eR + ma.eI - eK );
			kxx = lpkAddSat( kxx, lpkDot3( rta1, u1, sh ) );
			kyy = lpkAddSat( kyy, lpkDot3( rta2, u2, sh ) );
			kxy = lpkAddSat( kxy, lpkDot3( rta1, u2, sh ) );
		}
		if ( dynB )
		{
			lpkV3 u1 = lpkMulSym( m.invIB, rtb1, 29 );
			lpkV3 u2 = lpkMulSym( m.invIB, rtb2, 29 );
			int32_t sh = lpkShiftOf( 2 * LPK_S_R - 29 - 2 * mb.eR + mb.eI - eK );
			kxx = lpkAddSat( kxx, lpkDot3( rtb1, u1, sh ) );
			kyy = lpkAddSat( kyy, lpkDot3( rtb2, u2, sh ) );
			kxy = lpkAddSat( kxy, lpkDot3( rtb1, u2, sh ) );
		}
		int32_t kmax = lpkMax( kxx, kyy );
		int32_t s = kmax > 0 ? lpkMax( 30 - lpkMsb( kmax ), 0 ) : 0;
		int32_t xx = lpkRescale( kxx, -s );
		int32_t yy = lpkRescale( kyy, -s );
		int32_t xy = lpkRescale( kxy, -s );
		int32_t det = lpkDif2( xx, yy, xy, xy, 31 ); // format 2 (eK + s) - 31
		int32_t kd = lpkClamp( lpkMsb( det ) - 1, 0, 32 );
		m.tangentMassXX = 0;
		m.tangentMassYY = 0;
		m.tangentMassXY = 0;
		if ( det > 0 )
		{
			m.tangentMassXX = lpkDivClamp( yy, det, kd, LPK_MAX32 );
			m.tangentMassYY = lpkDivClamp( xx, det, kd, LPK_MAX32 );
			m.tangentMassXY = -lpkDivClamp( xy, det, kd, LPK_MAX32 );
		}
		m.shT = lpkShiftOf( 31 - eK - s + kd + LPK_S_V - eP );
	}

	// the twist mass 1 / (n . (IA + IB) n): each body's share in its own format, then together in the larger inertia's
	// format less a bit
	{
		int32_t eT = ( dynA ? ( dynB ? lpkMin( ma.eI, mb.eI ) : ma.eI ) : mb.eI ) - 1;
		int32_t ta = dynA ? lpkRescale( lpkDot3( n, lpkMulSym( m.invIA, n, LPK_S_Q ), LPK_S_Q ), lpkShiftOf( ma.eI - eT ) )
						  : 0;
		int32_t tb = dynB ? lpkRescale( lpkDot3( n, lpkMulSym( m.invIB, n, LPK_S_Q ), LPK_S_Q ), lpkShiftOf( mb.eI - eT ) )
						  : 0;
		lpkMantissa tm = lpkRecipE( lpkAddSat( ta, tb ), eT );
		m.twistMass = tm.m;
		m.shTw = lpkShiftOf( tm.e + LPK_S_W - eP );
	}
	LPK_BUF( manifolds )[k] = m;
}

// ---------------------------------------------------------------------------------------------------------------------
// lpkWarmStart (b3WarmStartContacts_Convex)
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkWarmStart, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	lpkBodyState a = lpkLoadA( LPK_ARGS_PASS m );
	lpkBodyState b = lpkLoadB( LPK_ARGS_PASS m );
	lpkGather g = lpkGatherZero();
	if ( ( m.flags & LPK_SOLVE_A ) != 0u )
	{
		lpkRowImpulse r = lpkImpulseOf( lpkLeverOf( LPK_ARGS_PASS k, false ), lpkImpulsesNone() );
		a.w = lpkSubSat3( a.w, lpkMulSym( m.invIA, r.angular, m.shIA ) );
		a.v = lpkSubSat3( a.v, lpkMulSV( m.invMassA, r.linear, m.shMA ) );
		g = ( m.flags & LPK_COPY_A ) != 0u ? lpkGatherSide( LPK_ARGS_PASS g, m.bodyA, m.eP, r, false ) : g;
	}
	if ( ( m.flags & LPK_SOLVE_B ) != 0u )
	{
		lpkRowImpulse r = lpkImpulseOf( lpkLeverOf( LPK_ARGS_PASS k, true ), lpkImpulsesNone() );
		b.w = lpkAddSat3( b.w, lpkMulSym( m.invIB, r.angular, m.shIB ) );
		b.v = lpkAddSat3( b.v, lpkMulSV( m.invMassB, r.linear, m.shMB ) );
		g = ( m.flags & LPK_COPY_B ) != 0u ? lpkGatherSide( LPK_ARGS_PASS g, m.bodyB, m.eP, r, true ) : g;
	}
	lpkStoreBodies( LPK_ARGS_PASS m.flags, m.bodyA, m.bodyB, a, b );
	if ( ( m.flags & ( LPK_COPY_A | LPK_COPY_B ) ) != 0u )
	{
		LPK_BUF( gathers )[k] = g;
	}
}

// ---------------------------------------------------------------------------------------------------------------------
// lpkPushContacts (b3PushContacts_Convex): Box3D's soft step, the normal rows with the soft bias (speculative points:
// s / h when apart); a point keeps its birth allowance of overlap
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkPushContacts, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	lpkImpulses m0 = lpkImpulsesIn( m );
	lpkBodyState a = lpkLoadA( LPK_ARGS_PASS m );
	lpkBodyState b = lpkLoadB( LPK_ARGS_PASS m );
	bool soft = ( m.flags & LPK_SOFT_STATIC ) != 0u;
	int32_t biasRate = soft ? sp.staBiasRate : sp.dynBiasRate;
	int32_t massScale = soft ? sp.staMassScale : sp.dynMassScale;
	int32_t impulseScale = soft ? sp.staImpulseScale : sp.dynImpulseScale;
	int32_t normalSeparation = lpkDot3( m.normal, lpkSubSat3( b.dp, a.dp ), LPK_S_Q + LPK_S_DP - LPK_S_S );
	lpkV3 na = lpkInvRotate( a.dq, m.normal );
	lpkV3 nb = lpkInvRotate( b.dq, m.normal );
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		if ( j < m.pointCount )
		{
			lpkContactPoint cp = m.points[j];
			int32_t s = lpkSeparationAt( m, cp, normalSeparation, na, nb );
			int32_t over = lpkMin( lpkSubSat( s, m.allowance ), 0 );
			int32_t bias = s > 0 ? lpkMul( s, sp.invH, LPK_S_S + LPK_S_IH - LPK_S_V )
								 : lpkMax( lpkMul( biasRate, over, LPK_S_BR + LPK_S_S - LPK_S_V ), sp.negContactSpeed );
			int32_t pointMassScale = s > 0 ? LPK_ONE : massScale;
			int32_t pointImpulseScale = s > 0 ? 0 : impulseScale;
			int32_t vn = lpkNormalVelocity( a, b, m, cp );
			int32_t x = lpkAddSat( lpkMul( pointMassScale, vn, LPK_S_Q ), bias );
			int32_t neg =
				lpkAddSat( lpkMul( cp.normalMass, x, cp.shN ), lpkMul( pointImpulseScale, cp.normalImpulse, LPK_S_Q ) );
			int32_t impulse = lpkMax( lpkSubSat( cp.normalImpulse, neg ), 0 );
			lpkV3 p = lpkMulSV( lpkSubSat( impulse, cp.normalImpulse ), m.normal, LPK_S_Q );
			m.points[j].normalImpulse = impulse;
			a = lpkImpulseA( a, m, cp.anchorA, p );
			b = lpkImpulseB( b, m, cp.anchorB, p );
		}
	}
	LPK_BUF( manifolds )[k] = m;
	lpkFinish( LPK_ARGS_PASS k, m0, m.flags, m.bodyA, m.bodyB, m.eP, a, b );
}

// ---------------------------------------------------------------------------------------------------------------------
// lpkSolveContacts (b3SolveContacts_Convex without bias, Box3D's relax): rigid normal rows (speculative where apart),
// twist friction, central friction with the disc clamp
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkSolveContacts, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	lpkImpulses m0 = lpkImpulsesIn( m );
	lpkBodyState a = lpkLoadA( LPK_ARGS_PASS m );
	lpkBodyState b = lpkLoadB( LPK_ARGS_PASS m );
	lpkV3 n = m.normal;
	int32_t normalSeparation = lpkDot3( n, lpkSubSat3( b.dp, a.dp ), LPK_S_Q + LPK_S_DP - LPK_S_S );
	lpkV3 na = lpkInvRotate( a.dq, n );
	lpkV3 nb = lpkInvRotate( b.dq, n );
	int32_t total = 0;
	int32_t twistLimit = 0;
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		if ( j < m.pointCount )
		{
			lpkContactPoint cp = m.points[j];
			int32_t s = lpkSeparationAt( m, cp, normalSeparation, na, nb );
			int32_t bias = lpkMax( 0, lpkMul( s, sp.invH, LPK_S_S + LPK_S_IH - LPK_S_V ) );
			int32_t vn = lpkNormalVelocity( a, b, m, cp );
			int32_t neg = lpkMul( cp.normalMass, lpkAddSat( vn, bias ), cp.shN );
			int32_t impulse = lpkMax( lpkSubSat( cp.normalImpulse, neg ), 0 );
			lpkV3 p = lpkMulSV( lpkSubSat( impulse, cp.normalImpulse ), n, LPK_S_Q );
			m.points[j].normalImpulse = impulse;
			m.points[j].totalNormalImpulse = lpkAddSat( cp.totalNormalImpulse, impulse );
			total = lpkAddSat( total, impulse );
			twistLimit = lpkAddSat( twistLimit, lpkMul( cp.leverArm, impulse, m.shRA ) );
			a = lpkImpulseA( a, m, cp.anchorA, p );
			b = lpkImpulseB( b, m, cp.anchorB, p );
		}
	}

	// central twist friction
	{
		int32_t speed = lpkDot3( n, lpkSubSat3( b.w, a.w ), LPK_S_Q );
		int32_t limit = lpkMul( m.friction, twistLimit, LPK_S_MS );
		int32_t old = m.twistImpulse;
		m.twistImpulse = lpkClamp( lpkSubSat( old, lpkMul( m.twistMass, speed, m.shTw ) ), -limit, limit );
		lpkV3 l = lpkMulSV( lpkSubSat( m.twistImpulse, old ), n, LPK_S_Q );
		a = lpkAngularA( a, m, l );
		b = lpkAngularB( b, m, l );
	}

	// central friction at the friction centre: the 2x2 tangent mass, the disc clamp
	{
		lpkV3 vr = lpkRelativeVelocity( a, b, m, m.centerA, m.centerB );
		int32_t vt1 = lpkDot3( vr, m.tangent1, LPK_S_Q );
		int32_t vt2 = lpkDot3( vr, m.tangent2, LPK_S_Q );
		int32_t d1 = lpkSum2( m.tangentMassXX, vt1, m.tangentMassXY, vt2, m.shT );
		int32_t d2 = lpkSum2( m.tangentMassXY, vt1, m.tangentMassYY, vt2, m.shT );
		int32_t new1 = lpkSubSat( m.frictionImpulse1, d1 );
		int32_t new2 = lpkSubSat( m.frictionImpulse2, d2 );
		int32_t limit = lpkMul( m.friction, total, LPK_S_MS );
		int32_t scale = lpkDiscScale( new1, new2, limit, LPK_ONE );
		new1 = lpkMul( scale, new1, LPK_S_MS );
		new2 = lpkMul( scale, new2, LPK_S_MS );
		lpkV3 p = lpkAddSat3( lpkMulSV( lpkSubSat( new1, m.frictionImpulse1 ), m.tangent1, LPK_S_Q ),
							  lpkMulSV( lpkSubSat( new2, m.frictionImpulse2 ), m.tangent2, LPK_S_Q ) );
		m.frictionImpulse1 = new1;
		m.frictionImpulse2 = new2;
		a = lpkImpulseA( a, m, m.centerA, p );
		b = lpkImpulseB( b, m, m.centerB, p );
	}
	LPK_BUF( manifolds )[k] = m;
	lpkFinish( LPK_ARGS_PASS k, m0, m.flags, m.bodyA, m.bodyB, m.eP, a, b );
}

// ---------------------------------------------------------------------------------------------------------------------
// lpkRestitution (b3ApplyRestitution_Convex): after the substeps. A point is armed when its approach at prepare was
// faster than the threshold and it carried a compression impulse; its bias is then restitution x that velocity, and
// Poisson's limit caps the bounce at restitution x the compression impulse (no energy gain).
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkRestitution, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	if ( m.restitution <= 0 )
	{
		LPK_BUF( gathers )[k] = lpkNoGather( LPK_BUF( gathers )[k], m );
		return;
	}
	lpkImpulses m0 = lpkImpulsesIn( m );
	lpkBodyState a = lpkLoadA( LPK_ARGS_PASS m );
	lpkBodyState b = lpkLoadB( LPK_ARGS_PASS m );
	int32_t normalSeparation = lpkDot3( m.normal, lpkSubSat3( b.dp, a.dp ), LPK_S_Q + LPK_S_DP - LPK_S_S );
	lpkV3 na = lpkInvRotate( a.dq, m.normal );
	lpkV3 nb = lpkInvRotate( b.dq, m.normal );
	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		if ( j < m.pointCount )
		{
			lpkContactPoint cp = m.points[j];
			int32_t compression = lpkSubSat( cp.totalNormalImpulse, cp.restitutionImpulse );
			bool armed = cp.relativeVelocity < sp.negRestitutionThreshold && compression > 0;
			int32_t s = lpkSeparationAt( m, cp, normalSeparation, na, nb );
			int32_t spec = lpkMax( 0, lpkMul( s, sp.invH, LPK_S_S + LPK_S_IH - LPK_S_V ) );
			int32_t bias = armed ? lpkMul( m.restitution, cp.relativeVelocity, LPK_S_MS ) : spec;
			int32_t vn = lpkNormalVelocity( a, b, m, cp );
			int32_t neg = lpkMul( cp.normalMass, lpkAddSat( vn, bias ), cp.shN );
			int32_t next = lpkMax( lpkSubSat( cp.normalImpulse, neg ), 0 );
			int32_t impulse = lpkSubSat( next, cp.normalImpulse );
			int32_t approach = lpkMin( lpkMax( -lpkMul( cp.normalMass, vn, cp.shN ), 0 ), lpkMax( impulse, 0 ) );
			int32_t allowance =
				lpkSubSat( lpkMul( m.restitution, lpkAddSat( compression, approach ), LPK_S_MS ), cp.restitutionImpulse );
			int32_t most = lpkAddSat( approach, lpkMax( allowance, 0 ) );
			impulse = armed ? lpkMin( impulse, most ) : impulse;
			m.points[j].normalImpulse = lpkAddSat( cp.normalImpulse, impulse );
			m.points[j].restitutionImpulse = lpkAddSat( cp.restitutionImpulse, lpkSubSat( impulse, approach ) );
			m.points[j].totalNormalImpulse = lpkAddSat( cp.totalNormalImpulse, impulse );
			lpkV3 p = lpkMulSV( impulse, m.normal, LPK_S_Q );
			a = lpkImpulseA( a, m, cp.anchorA, p );
			b = lpkImpulseB( b, m, cp.anchorB, p );
		}
	}
	LPK_BUF( manifolds )[k] = m;
	lpkFinish( LPK_ARGS_PASS k, m0, m.flags, m.bodyA, m.bodyB, m.eP, a, b );
}

// lpkStoreImpulses (b3StoreImpulses_Convex): the friction impulse as a world vector, so a new tangent basis reads it
LPK_KERNEL( lpkStoreImpulses, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	m.frictionImpulse = lpkV3Make( lpkSum2( m.frictionImpulse1, m.tangent1.x, m.frictionImpulse2, m.tangent2.x, LPK_S_Q ),
								   lpkSum2( m.frictionImpulse1, m.tangent1.y, m.frictionImpulse2, m.tangent2.y, LPK_S_Q ),
								   lpkSum2( m.frictionImpulse1, m.tangent1.z, m.frictionImpulse2, m.tangent2.z, LPK_S_Q ) );
	LPK_BUF( manifolds )[k] = m;
}

// ---------------------------------------------------------------------------------------------------------------------
// The body kernels
// ---------------------------------------------------------------------------------------------------------------------

// The world inverse inertia R invIl R^T (the mantissa keeps eI), from the body's rotation
LPK_KERNEL( lpkPrepareBodies, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t i = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkQ4 q = LPK_BUF( rotations )[i];
	lpkBodyMass bm = LPK_BUF( masses )[i];
	// R's rows (b3MakeMatrixFromQuat)
	lpkV3 r0 = lpkV3Make( lpkSubSat( LPK_ONE, lpkSum2( q.y, q.y, q.z, q.z, 29 ) ), lpkDif2( q.x, q.y, q.s, q.z, 29 ),
						  lpkSum2( q.x, q.z, q.s, q.y, 29 ) );
	lpkV3 r1 = lpkV3Make( lpkSum2( q.x, q.y, q.s, q.z, 29 ), lpkSubSat( LPK_ONE, lpkSum2( q.x, q.x, q.z, q.z, 29 ) ),
						  lpkDif2( q.y, q.z, q.s, q.x, 29 ) );
	lpkV3 r2 = lpkV3Make( lpkDif2( q.x, q.z, q.s, q.y, 29 ), lpkSum2( q.y, q.z, q.s, q.x, 29 ),
						  lpkSubSat( LPK_ONE, lpkSum2( q.x, q.x, q.y, q.y, 29 ) ) );
	lpkV3 a0 = lpkMulSym( bm.invIl, r0, LPK_S_Q ); // row i of R S is S r_i (S symmetric)
	lpkV3 a1 = lpkMulSym( bm.invIl, r1, LPK_S_Q );
	lpkV3 a2 = lpkMulSym( bm.invIl, r2, LPK_S_Q );
	bm.invIw.xx = lpkDot3( a0, r0, LPK_S_Q );
	bm.invIw.xy = lpkDot3( a0, r1, LPK_S_Q );
	bm.invIw.xz = lpkDot3( a0, r2, LPK_S_Q );
	bm.invIw.yy = lpkDot3( a1, r1, LPK_S_Q );
	bm.invIw.yz = lpkDot3( a1, r2, LPK_S_Q );
	bm.invIw.zz = lpkDot3( a2, r2, LPK_S_Q );
	LPK_BUF( masses )[i] = bm;
}

// Column c of the gyroscopic step's J = n + skew(h w) n - skew(h n w) (lpkIntegrateVelocities), Q5.26: n_c + e_c x
// h n w + h w x n_c, from w (Q11.20, any), h (Q0.32) and the normalised inertia n (Q1.30). Nothing saturates for h at
// most 1/240 s (lpIw_Create's contract) and |n_ij| <= 2^29 + 64 (half the largest diagonal: a physical inertia), any
// w (ProveGyroColumn); past them it saturates, counted (a lower step rate needs J scaled by h)
LPK_FN lpkV3 lpkGyroColumn( lpkSym3 n, lpkV3 w, int32_t h, int32_t c )
{
	lpkV3 u = lpkMulSV( h, w, LPK_S_H + LPK_S_W - LPK_S_DP ); // h w: below 8.6 at h <= 1/240 s
	lpkV3 nc = c == 0 ? lpkV3Make( n.xx, n.xy, n.xz ) : lpkV3Make( n.xz, n.yz, n.zz );
	nc = c == 1 ? lpkV3Make( n.xy, n.yy, n.yz ) : nc;
	lpkV3 e = lpkV3Make( c == 0 ? 1 : 0, c == 1 ? 1 : 0, c == 2 ? 1 : 0 );
	lpkV3 j = lpkAddSat3( lpkRescale3( nc, 4 ), lpkCross3( e, lpkMulSym( n, u, LPK_S_Q ), 0 ) );
	return lpkAddSat3( j, lpkCross3( u, nc, LPK_S_Q ) );
}

// b3IntegrateVelocitiesTask: gravity, and the gyroscopic term's one Newton step on I (w2 - w1) + h w2 x I w2 = 0 in
// the body's frame (w1 its w, I its normalised inertia): w2 = w1 - J^-1 b, b = h w1 x I w1 (exact, then narrowed: 0 on
// an isotropic body), J = I + skew(h w1) I - skew(h I w1) (lpkGyroColumn), J^-1 b turned to the world and taken
// from w (Box3D turns w to the body and back; the delta keeps w's bits when b or det J is 0)
LPK_KERNEL( lpkIntegrateVelocities, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t i = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkBodyState s = LPK_BUF( bodies )[i];
	lpkSym3 n = LPK_BUF( masses )[i].inertia;
	s.v = lpkAddSat3( sp.gravityDelta, s.v );
	lpkQ4 q = lpkQuatMul( s.dq, LPK_BUF( rotations )[i] );
	lpkV3 w = lpkInvRotate( q, s.w );
	lpkV3 iw = lpkMulSym( n, w, LPK_S_Q );
	int32_t ec = lpkMax( lpkCrossMsb( w, iw ) - 28, 0 ); // w x I w, Q22.40 2^-ec; b in 2^(ec - 46)
	lpkV3 b = lpkMulSV( sp.h, lpkCrossNarrow( w, iw, ec ), 26 );
	lpkV3 j0 = lpkGyroColumn( n, w, sp.h, 0 );
	lpkV3 j1 = lpkGyroColumn( n, w, sp.h, 1 );
	lpkV3 d = lpkSolve3( j0, j1, lpkGyroColumn( n, w, sp.h, 2 ), b, ec + LPK_S_DP + LPK_S_W - 46 ); // J^-1 b, Q11.20
	s.w = lpkSubSat3( s.w, lpkRotate( q, d ) );
	LPK_BUF( bodies )[i] = s;
}

// u = |a / maxSpeed|^2 and, above 1, a / sqrt(u): Box3D's speed caps without sqrt or division
LPK_FN lpkV3 lpkCapSpeed( lpkV3 a, int32_t invMax, int32_t s )
{
	lpkV3 an = lpkMulSV( invMax, a, LPK_S_MS );
	int32_t u = lpkDot3( an, an, 2 * s - LPK_S_U );
	lpkV3 r = a;
	if ( u > ( 1 << LPK_S_U ) )
	{
		r = lpkMulSV( lpkRsqrt( u, LPK_S_U, LPK_S_MS ), a, LPK_S_MS );
	}
	return r;
}

// b3IntegratePositionsTask: the speed caps, dp += h v, dq = b3IntegrateRotation( dq, h w )
LPK_KERNEL( lpkIntegratePositions, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t i = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkBodyState s = LPK_BUF( bodies )[i];
	s.v = lpkCapSpeed( s.v, sp.invMaxLinearSpeed, LPK_S_V );
	s.w = lpkCapSpeed( s.w, sp.invMaxAngularSpeed, LPK_S_W );
	s.dp = lpkAddSat3( s.dp, lpkMulSV( sp.h, s.v, LPK_S_H + LPK_S_V - LPK_S_DP ) );
	// b3IntegrateRotation: qd = (h w / 2, 0) dq; dq = normalize( dq + qd )
	lpkV3 hw = lpkMulSV( 1 << ( LPK_S_MS - 1 ), lpkMulSV( sp.h, s.w, LPK_S_H + LPK_S_W - LPK_S_Q ), LPK_S_MS );
	lpkQ4 qd = lpkQuatMul( lpkQ4Make( hw.x, hw.y, hw.z, 0 ), s.dq );
	s.dq = lpkQuatNormalize( lpkQ4Make( lpkAddSat( s.dq.x, qd.x ), lpkAddSat( s.dq.y, qd.y ), lpkAddSat( s.dq.z, qd.z ),
										lpkAddSat( s.dq.s, qd.s ) ) );
	LPK_BUF( bodies )[i] = s;
}

// ---------------------------------------------------------------------------------------------------------------------
// The hubs (§5): a colour's copied bodies copied before its rows, their gathered shares summed after (integers, so in
// any order) and added once, rounded half away from zero
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkCopyHubs, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t body = LPK_BUF( hubs )[LPK_START + LPK_INDEX].body;
	LPK_BUF( copies )[body] = LPK_BUF( bodies )[body];
}

LPK_FN int32_t lpkRoundWide( int64_t x )
{
	int64_t offset = lpkAsr64( ( (int64_t)1 << LPK_GATHER_BITS ) + lpkAsr64( x, 63 ), 1 );
	return lpkSat32( lpkAsr64( x + offset, LPK_GATHER_BITS ) );
}

LPK_FN lpkV3 lpkAddWide( lpkV3 v, lpkWide3 d )
{
	return lpkAddSat3( v, lpkV3Make( lpkRoundWide( d.x ), lpkRoundWide( d.y ), lpkRoundWide( d.z ) ) );
}

LPK_FN lpkWide3 lpkSumWide( lpkWide3 a, lpkWide3 b )
{
	lpkWide3 r;
	r.x = lpkAddWrap64( a.x, b.x );
	r.y = lpkAddWrap64( a.y, b.y );
	r.z = lpkAddWrap64( a.z, b.z );
	return r;
}

LPK_KERNEL( lpkGatherHubs, lpkSolveArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkHub h = LPK_BUF( hubs )[LPK_START + LPK_INDEX];
	lpkWide3 v = lpkWideZero();
	lpkWide3 w = v;
	for ( uint32_t j = 0u; j < LPK_GATHER_MAX; ++j )
	{
		if ( j >= h.count )
		{
			break;
		}
		uint32_t e = LPK_BUF( entries )[h.begin + j];
		lpkGather g = LPK_BUF( gathers )[e >> 1u];
		v = lpkSumWide( v, ( e & 1u ) != 0u ? g.vB : g.vA );
		w = lpkSumWide( w, ( e & 1u ) != 0u ? g.wB : g.wA );
	}
	lpkBodyState s = LPK_BUF( bodies )[h.body];
	s.v = lpkAddWide( s.v, v );
	s.w = lpkAddWide( s.w, w );
	LPK_BUF( bodies )[h.body] = s;
}
