// SPDX-License-Identifier: MIT
// joint.c: the joint kernels (joint.h), kernels of the subset (lpk.h): Box3D's joint.c, weld_joint.c,
// revolute_joint.c, spherical_joint.c and distance_joint.c in the contacts' formats (contact.c), every sum of state
// saturating (lpkAddSat).
#include "joint.h"

// A joint's two bodies while it is solved, and what it applied to each (for a copied body's share, §5): the linear
// impulses at e_P, their moments and the angular impulses at e_P - e_r, B's sign (A took their negatives)
LPK_STRUCT( lpkJointPair )
{
	lpkBodyState a;
	lpkBodyState b;
	lpkV3 pA;
	lpkV3 lA;
	lpkV3 pB;
	lpkV3 lB;
};

// The bodies of a joint: a body solved as static reads as the identity state; a copied one reads its colour's copy
LPK_FN lpkJointPair lpkJointLoad( LPK_ARGS_PARAM( lpkJointArgs ) lpkJoint j )
{
	lpkJointPair r;
	r.a = lpkStaticState();
	r.b = r.a;
	if ( ( j.flags & LPK_SOLVE_A ) != 0u )
	{
		r.a = ( j.flags & LPK_COPY_A ) != 0u ? LPK_BUF( copies )[j.bodyA] : LPK_BUF( bodies )[j.bodyA];
	}
	if ( ( j.flags & LPK_SOLVE_B ) != 0u )
	{
		r.b = ( j.flags & LPK_COPY_B ) != 0u ? LPK_BUF( copies )[j.bodyB] : LPK_BUF( bodies )[j.bodyB];
	}
	r.pA = lpkV3Make( 0, 0, 0 );
	r.lA = r.pA;
	r.pB = r.pA;
	r.lB = r.pA;
	return r;
}

// A linear impulse p (e_P) at the anchors rA and rB (each at its body's e_r) and an angular impulse l (e_P) on B, their
// negatives on A: v -= mA p, wA -= IA (rA x p + l), and B's added (Box3D's joint solves end so)
LPK_FN lpkJointPair lpkJointApply( lpkJointPair s, lpkJoint j, lpkV3 rA, lpkV3 rB, lpkV3 p, lpkV3 l )
{
	lpkJointPair r = s;
	if ( ( j.flags & LPK_SOLVE_A ) != 0u )
	{
		lpkV3 m = lpkAddSat3( lpkCross3( rA, p, LPK_S_R ), lpkRescale3( l, j.eRA ) ); // e_P - e_r
		r.a.w = lpkSubSat3( s.a.w, lpkMulSym( j.invIA, m, j.shIA ) );
		r.a.v = lpkSubSat3( s.a.v, lpkMulSV( j.invMassA, p, j.shMA ) );
		r.pA = lpkAddSat3( s.pA, p );
		r.lA = lpkAddSat3( s.lA, m );
	}
	if ( ( j.flags & LPK_SOLVE_B ) != 0u )
	{
		lpkV3 m = lpkAddSat3( lpkCross3( rB, p, LPK_S_R ), lpkRescale3( l, j.eRB ) );
		r.b.w = lpkAddSat3( s.b.w, lpkMulSym( j.invIB, m, j.shIB ) );
		r.b.v = lpkAddSat3( s.b.v, lpkMulSV( j.invMassB, p, j.shMB ) );
		r.pB = lpkAddSat3( s.pB, p );
		r.lB = lpkAddSat3( s.lB, m );
	}
	return r;
}

// A joint's end: its live bodies stored, its copied sides' shares of what it applied gathered
LPK_FN void lpkJointFinish( LPK_ARGS_PARAM( lpkJointArgs ) lpkJoint j, lpkJointPair s )
{
	if ( ( j.flags & ( LPK_SOLVE_A | LPK_COPY_A ) ) == LPK_SOLVE_A )
	{
		LPK_BUF( bodies )[j.bodyA] = s.a;
	}
	if ( ( j.flags & ( LPK_SOLVE_B | LPK_COPY_B ) ) == LPK_SOLVE_B )
	{
		LPK_BUF( bodies )[j.bodyB] = s.b;
	}
	if ( ( j.flags & ( LPK_COPY_A | LPK_COPY_B ) ) != 0u )
	{
		lpkGather g = lpkGatherZero();
		if ( ( j.flags & LPK_COPY_A ) != 0u )
		{
			lpkV3 p = lpkV3Make( -s.pA.x, -s.pA.y, -s.pA.z );
			lpkV3 l = lpkV3Make( -s.lA.x, -s.lA.y, -s.lA.z );
			g = lpkShare( g, LPK_BUF( masses )[j.bodyA], j.eP, p, l, false );
		}
		if ( ( j.flags & LPK_COPY_B ) != 0u )
		{
			g = lpkShare( g, LPK_BUF( masses )[j.bodyB], j.eP, s.pB, s.lB, true );
		}
		LPK_BUF( gathers )[j.gather] = g;
	}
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

// ---------------------------------------------------------------------------------------------------------------------
// lpkPrepareJoints (b3PrepareJoint and the types' prepares): the frames and anchors in the world, the masses (a split
// body's times its count, e_P from the true ones), the exponents and shifts, last tick's impulses taken to this e_P
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkPrepareJoints, lpkJointArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkJoint j = LPK_BUF( joints )[k];
	bool dynA = ( j.flags & LPK_SOLVE_A ) != 0u;
	bool dynB = ( j.flags & LPK_SOLVE_B ) != 0u;
	lpkBodyMass trueA = LPK_BUF( masses )[j.bodyA];
	lpkBodyMass trueB = LPK_BUF( masses )[j.bodyB];
	lpkBodyMass ma = lpkSplitMass( trueA, j.split & 65535u );
	lpkBodyMass mb = lpkSplitMass( trueB, j.split >> 16u );
	lpkPose pa = LPK_BUF( poses )[j.bodyA];
	lpkPose pb = LPK_BUF( poses )[j.bodyB];
	j.frameQA = lpkQuatMul( pa.q, j.localQA );
	j.frameQB = lpkQuatMul( pb.q, j.localQB );
	j.frameA = lpkRotate( pa.q, j.localA );
	j.frameB = lpkRotate( pb.q, j.localB );
	j.deltaCenter = lpkPosDelta( pa.p, pb.p );

	lpkSym3 zero;
	zero.xx = 0;
	zero.xy = 0;
	zero.xz = 0;
	zero.yy = 0;
	zero.yz = 0;
	zero.zz = 0;
	j.invMassA = dynA ? ma.invMass : 0;
	j.invMassB = dynB ? mb.invMass : 0;
	j.invIA = dynA ? ma.invIw : zero;
	j.invIB = dynB ? mb.invIw : zero;
	j.eRA = ma.eR;
	j.eRB = mb.eR;
	j.eIA = ma.eI;
	j.eIB = mb.eI;
	j.shRA = LPK_S_R - ma.eR;
	j.shRB = LPK_S_R - mb.eR;

	// e_P, eK and the shifts as the contacts' (lpkPrepareContacts); eT for the angular blocks (IA + IB)
	int32_t eP = 51 - ( dynA ? ( dynB ? lpkMin( trueA.eM, trueB.eM ) : trueA.eM ) : trueB.eM );
	int32_t kA = ma.eM - ma.eL;
	int32_t kB = mb.eM - mb.eL;
	j.eK = ( dynA ? ( dynB ? lpkMin( kA, kB ) : kA ) : kB ) - 8;
	j.eT = ( dynA ? ( dynB ? lpkMin( ma.eI, mb.eI ) : ma.eI ) : mb.eI ) - 1;
	j.shMA = dynA ? lpkShiftOf( ma.eM + eP - LPK_S_V ) : 0;
	j.shMB = dynB ? lpkShiftOf( mb.eM + eP - LPK_S_V ) : 0;
	j.shIA = dynA ? lpkShiftOf( ma.eI + eP - ma.eR - LPK_S_W ) : 0;
	j.shIB = dynB ? lpkShiftOf( mb.eI + eP - mb.eR - LPK_S_W ) : 0;
	j.shLA = dynA ? lpkShiftOf( 2 * LPK_S_R - 29 - 2 * ma.eR + ma.eI - j.eK ) : 0;
	j.shLB = dynB ? lpkShiftOf( 2 * LPK_S_R - 29 - 2 * mb.eR + mb.eI - j.eK ) : 0;
	j.invISum = dynA ? lpkSymRescale( ma.invIw, lpkShiftOf( ma.eI - j.eT ) ) : zero;
	j.invISum = dynB ? lpkSymAdd( j.invISum, lpkSymRescale( mb.invIw, lpkShiftOf( mb.eI - j.eT ) ) ) : j.invISum;
	int32_t mak = dynA ? lpkRescale( ma.invMass, lpkShiftOf( ma.eM - j.eK ) ) : 0;
	int32_t mbk = dynB ? lpkRescale( mb.invMass, lpkShiftOf( mb.eM - j.eK ) ) : 0;
	j.massK = lpkAddSat( mak, mbk );

	// the warm start (Box3D's, scale 1) from last tick's exponent to this one's
	int32_t shP = lpkMax( j.eP == 0 ? 0 : j.eP - eP, -30 );
	j.eP = eP;
	j.linearImpulse = lpkRescale3( j.linearImpulse, shP );
	j.angularImpulse = lpkRescale3( j.angularImpulse, shP );
	LPK_BUF( joints )[k] = j;
}

// ---------------------------------------------------------------------------------------------------------------------
// lpkWarmStartJoints (b3WarmStartJoint): the carried impulses applied at the substep's anchors
// ---------------------------------------------------------------------------------------------------------------------

LPK_KERNEL( lpkWarmStartJoints, lpkJointArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkJoint j = LPK_BUF( joints )[k];
	lpkJointPair s = lpkJointLoad( LPK_ARGS_PASS j );
	lpkV3 rA = lpkRotate( s.a.dq, j.frameA );
	lpkV3 rB = lpkRotate( s.b.dq, j.frameB );
	s = lpkJointApply( s, j, rA, rB, j.linearImpulse, j.angularImpulse );
	lpkJointFinish( LPK_ARGS_PASS j, s );
}

// ---------------------------------------------------------------------------------------------------------------------
// The solves (b3SolveJoint): Box3D's order within each type, every block's mass from the substep's anchors
// ---------------------------------------------------------------------------------------------------------------------

// A column of the point block's lever share -[r] I [r] (format eK): (I (r x e)) x r for the basis vector e (r x e = u)
LPK_FN lpkV3 lpkLeverColumn( lpkSym3 invI, lpkV3 r, lpkV3 u, int32_t sh )
{
	return lpkCross3( lpkMulSym( invI, u, 29 ), r, sh );
}

// The point-to-point block's impulse (e_P) for the velocity c (Q9.22): K^-1 c with K = (mA + mB) 1 - [rA] IA [rA] -
// [rB] IB [rB] (Box3D's b3Solve3: block-scaled Cramer, lpkSolve3)
LPK_FN lpkV3 lpkPointBlock( lpkJoint j, lpkV3 rA, lpkV3 rB, lpkV3 c )
{
	lpkV3 c0 = lpkV3Make( j.massK, 0, 0 );
	lpkV3 c1 = lpkV3Make( 0, j.massK, 0 );
	lpkV3 c2 = lpkV3Make( 0, 0, j.massK );
	if ( ( j.flags & LPK_SOLVE_A ) != 0u )
	{
		c0 = lpkAddSat3( c0, lpkLeverColumn( j.invIA, rA, lpkV3Make( 0, rA.z, -rA.y ), j.shLA ) );
		c1 = lpkAddSat3( c1, lpkLeverColumn( j.invIA, rA, lpkV3Make( -rA.z, 0, rA.x ), j.shLA ) );
		c2 = lpkAddSat3( c2, lpkLeverColumn( j.invIA, rA, lpkV3Make( rA.y, -rA.x, 0 ), j.shLA ) );
	}
	if ( ( j.flags & LPK_SOLVE_B ) != 0u )
	{
		c0 = lpkAddSat3( c0, lpkLeverColumn( j.invIB, rB, lpkV3Make( 0, rB.z, -rB.y ), j.shLB ) );
		c1 = lpkAddSat3( c1, lpkLeverColumn( j.invIB, rB, lpkV3Make( -rB.z, 0, rB.x ), j.shLB ) );
		c2 = lpkAddSat3( c2, lpkLeverColumn( j.invIB, rB, lpkV3Make( rB.y, -rB.x, 0 ), j.shLB ) );
	}
	return lpkSolve3( c0, c1, c2, c, j.eP + j.eK - LPK_S_V );
}

// The velocity of B's anchor less A's (Q9.22)
LPK_FN lpkV3 lpkAnchorVelocity( lpkJointPair s, lpkJoint j, lpkV3 rA, lpkV3 rB )
{
	lpkV3 va = lpkAddSat3( s.a.v, lpkCross3( s.a.w, rA, LPK_S_W + j.shRA - LPK_S_V ) );
	lpkV3 vb = lpkAddSat3( s.b.v, lpkCross3( s.b.w, rB, LPK_S_W + j.shRB - LPK_S_V ) );
	return lpkSubSat3( vb, va );
}

// The anchors' gap, B's less A's (Q8.24): dpB - dpA + rB - rA + the centres' (Box3D's separation)
LPK_FN lpkV3 lpkAnchorGap( lpkJointPair s, lpkJoint j, lpkV3 rA, lpkV3 rB )
{
	lpkV3 d = lpkRescale3( lpkSubSat3( s.b.dp, s.a.dp ), LPK_S_DP - LPK_S_R );
	lpkV3 r = lpkSubSat3( lpkRescale3( rB, -j.eRB ), lpkRescale3( rA, -j.eRA ) );
	return lpkAddSat3( lpkAddSat3( d, r ), j.deltaCenter );
}

// The soft step's constants: Box3D's joint softness, a soft weld's own, or rigid (no bias: mass scale 1)
LPK_STRUCT( lpkSoft )
{
	int32_t biasRate;
	int32_t massScale;
	int32_t impulseScale;
};

LPK_FN lpkSoft lpkSoftOf( lpkJointParams p, lpkJoint j, bool useBias )
{
	lpkSoft r;
	bool spring = ( j.flags & LPK_JOINT_SPRING ) != 0u;
	r.biasRate = spring ? j.springBiasRate : useBias ? p.biasRate : 0;
	r.massScale = spring ? j.springMassScale : useBias ? p.massScale : LPK_ONE;
	r.impulseScale = spring ? j.springImpulseScale : useBias ? p.impulseScale : 0;
	return r;
}

// The impulse -massScale x - impulseScale old (e_P)
LPK_FN lpkV3 lpkSoftImpulse( lpkSoft f, lpkV3 x, lpkV3 old )
{
	return lpkSubSat3( lpkMulSV( -f.massScale, x, LPK_S_Q ), lpkMulSV( f.impulseScale, old, LPK_S_Q ) );
}

LPK_FN lpkQ4 lpkConj( lpkQ4 q )
{
	return lpkQ4Make( -q.x, -q.y, -q.z, q.s );
}

// A joint being solved: its record (impulses updated) and its bodies
LPK_STRUCT( lpkJointRun )
{
	lpkJoint j;
	lpkJointPair s;
};

// b3SolveWeldJoint: the angular block (IA + IB)^-1 (lpkSolve3 each solve, as the point block), then the point block;
// a soft weld's bias in both stages. The rotation error: relQ = conj( qA ) qB on one hemisphere, its rotation vector
// from the identity (b3DeltaQuatToRotation: 2 (diff conj( s )).v) in A's frame turned to the world, Q2.29
LPK_FN lpkJointRun lpkSolveWeld( lpkJointParams p, lpkJointRun r, bool useBias )
{
	lpkJoint j = r.j;
	lpkJointPair s = r.s;
	lpkSoft f = lpkSoftOf( p, j, useBias );
	bool biased = useBias || ( j.flags & LPK_JOINT_SPRING ) != 0u;
	lpkQ4 qA = lpkQuatMul( s.a.dq, j.frameQA );
	lpkQ4 qB = lpkQuatMul( s.b.dq, j.frameQB );
	int64_t dot = lpkMulWide( qA.x, qB.x ) + lpkMulWide( qA.y, qB.y ) + lpkMulWide( qA.z, qB.z ) +
				  lpkMulWide( qA.s, qB.s );
	qB = dot < 0 ? lpkQ4Make( -qB.x, -qB.y, -qB.z, -qB.s ) : qB;
	lpkQ4 rel = lpkQuatMul( lpkConj( qA ), qB );
	lpkV3 bias = lpkV3Make( 0, 0, 0 );
	if ( biased )
	{
		lpkQ4 q = rel.s < 0 ? lpkQ4Make( -rel.x, -rel.y, -rel.z, -rel.s ) : rel;
		lpkQ4 d = lpkQuatMul( lpkQ4Make( -q.x, -q.y, -q.z, lpkSubSat( LPK_ONE, q.s ) ), lpkConj( q ) );
		lpkV3 c = lpkRotate( qA, lpkV3Make( -d.x, -d.y, -d.z ) ); // Q2.29: 2 d.v in Q1.30's bits
		bias = lpkMulSV( f.biasRate, c, LPK_S_BR + LPK_S_A - LPK_S_W );
	}
	lpkV3 cdot = lpkAddSat3( lpkSubSat3( s.b.w, s.a.w ), bias );
	lpkV3 x = lpkSolve3( lpkV3Make( j.invISum.xx, j.invISum.xy, j.invISum.xz ),
						 lpkV3Make( j.invISum.xy, j.invISum.yy, j.invISum.yz ),
						 lpkV3Make( j.invISum.xz, j.invISum.yz, j.invISum.zz ), cdot, j.eP + j.eT - LPK_S_W );
	lpkV3 impulse = lpkSoftImpulse( f, x, j.angularImpulse );
	j.angularImpulse = lpkAddSat3( j.angularImpulse, impulse );
	lpkV3 none = lpkV3Make( 0, 0, 0 );
	s = lpkJointApply( s, j, none, none, none, impulse );

	lpkV3 rA = lpkRotate( s.a.dq, j.frameA );
	lpkV3 rB = lpkRotate( s.b.dq, j.frameB );
	lpkV3 lin = biased ? lpkMulSV( f.biasRate, lpkAnchorGap( s, j, rA, rB ), LPK_S_BR + LPK_S_R - LPK_S_V ) : none;
	lpkV3 v = lpkAddSat3( lpkAnchorVelocity( s, j, rA, rB ), lin );
	impulse = lpkSoftImpulse( f, lpkPointBlock( j, rA, rB, v ), j.linearImpulse );
	j.linearImpulse = lpkAddSat3( j.linearImpulse, impulse );
	r.s = lpkJointApply( s, j, rA, rB, impulse, none );
	r.j = j;
	return r;
}

LPK_FN void lpkSolveJoint( LPK_ARGS_PARAM( lpkJointArgs ) uint32_t k, bool useBias )
{
	lpkJointRun r;
	r.j = LPK_BUF( joints )[k];
	r.s = lpkJointLoad( LPK_ARGS_PASS r.j );
	lpkJointParams p = LPK_BUF( params )[0u];
	if ( r.j.type == LPK_JOINT_WELD )
	{
		r = lpkSolveWeld( p, r, useBias );
	}
	LPK_BUF( joints )[k] = r.j;
	lpkJointFinish( LPK_ARGS_PASS r.j, r.s );
}

LPK_KERNEL( lpkPushJoints, lpkJointArgs )
{
	if ( LPK_INDEX < LPK_COUNT )
	{
		lpkSolveJoint( LPK_ARGS_PASS LPK_BUF( list )[LPK_START + LPK_INDEX], true );
	}
}

LPK_KERNEL( lpkRelaxJoints, lpkJointArgs )
{
	if ( LPK_INDEX < LPK_COUNT )
	{
		lpkSolveJoint( LPK_ARGS_PASS LPK_BUF( list )[LPK_START + LPK_INDEX], false );
	}
}
