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

LPK_FN lpkQ4 lpkConj( lpkQ4 q )
{
	return lpkQ4Make( -q.x, -q.y, -q.z, q.s );
}

// A hinge's axis block Jacobian (b3PrepareRevoluteJoint's perpAxisX, Y): half of qA turning rel.s e + rel.v x e, for e
// the x axis or (y) the y axis, Q1.30
LPK_FN lpkV3 lpkPerpAxis( lpkQ4 qA, lpkQ4 rel, bool y )
{
	lpkV3 v = y ? lpkV3Make( -rel.z, rel.s, rel.x ) : lpkV3Make( rel.s, rel.z, -rel.y );
	return lpkRescale3( lpkRotate( qA, v ), 1 );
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
	// (a wheel's from the chassis alone, as wheel.c's tyre masses are, wheel.c:456: B only takes its reaction)
	bool both = dynA && dynB && j.type != LPK_JOINT_WHEEL;
	int32_t eP = 51 - ( dynA ? ( both ? lpkMin( trueA.eM, trueB.eM ) : trueA.eM ) : trueB.eM );
	int32_t kA = ma.eM - ma.eL;
	int32_t kB = mb.eM - mb.eL;
	j.eK = ( dynA ? ( both ? lpkMin( kA, kB ) : kA ) : kB ) - 8;
	int32_t eKR = ( dynA ? lpkMin( kA, kB ) : kB ) - 8; // B's reaction (lpkWheelReact): its mass in the format
	j.eT = ( dynA ? ( dynB ? lpkMin( ma.eI, mb.eI ) : ma.eI ) : mb.eI ) - 1;
	j.shMA = dynA ? lpkShiftOf( ma.eM + eP - LPK_S_V ) : 0;
	j.shMB = dynB ? lpkShiftOf( mb.eM + eP - LPK_S_V ) : 0;
	j.shIA = dynA ? lpkShiftOf( ma.eI + eP - ma.eR - LPK_S_W ) : 0;
	j.shIB = dynB ? lpkShiftOf( mb.eI + eP - mb.eR - LPK_S_W ) : 0;
	j.shLA = dynA ? lpkShiftOf( 2 * LPK_S_R - 29 - 2 * ma.eR + ma.eI - j.eK ) : 0;
	j.shLB = dynB ? lpkShiftOf( 2 * LPK_S_R - 29 - 2 * mb.eR + mb.eI - j.eK ) : 0;
	j.invISum = dynA ? lpkSymRescale( ma.invIw, lpkShiftOf( ma.eI - j.eT ) ) : zero;
	j.invISum = dynB ? lpkSymAdd( j.invISum, lpkSymRescale( mb.invIw, lpkShiftOf( mb.eI - j.eT ) ) ) : j.invISum;
	bool react = j.type == LPK_JOINT_WHEEL && dynB; // a wheel's dynamic ground: the tick's reaction from zero
	int32_t mak = dynA ? lpkRescale( ma.invMass, lpkShiftOf( ma.eM - j.eK ) ) : 0;
	int32_t mbk = dynB && !react ? lpkRescale( mb.invMass, lpkShiftOf( mb.eM - j.eK ) ) : 0;
	j.massK = lpkAddSat( mak, mbk );

	// the warm start (Box3D's, scale 1) from last tick's exponent to this one's (a wheel's reaction: the tick's own)
	int32_t shP = lpkClamp( j.eP == 0 ? 0 : j.eP - eP, -30, 62 );
	bool wheel = j.type == LPK_JOINT_WHEEL;
	j.eP = eP;
	j.linearImpulse = lpkRescale3( j.linearImpulse, shP );
	j.angularImpulse = wheel ? lpkV3Make( 0, 0, 0 ) : lpkRescale3( j.angularImpulse, shP );
	j.perpX = lpkRescale( wheel ? 0 : j.perpX, shP );
	j.perpY = lpkRescale( wheel ? 0 : j.perpY, shP );
	j.motorImpulse = lpkRescale( wheel ? 0 : j.motorImpulse, shP );
	j.lowerImpulse = lpkRescale( j.lowerImpulse, shP );
	j.upperImpulse = lpkRescale( wheel ? 0 : j.upperImpulse, shP );

	// the types' own: a hinge's axis (A's z; a ball's cone axis) and the warm start's axis block (a ball's swing axis,
	// A's z x B's z, zero when they line up); the axial mass 1 / u (IA + IB) u on the hinge's axis or the ball's swing
	// axis (as the contact's twist mass), a rope's on its line (as a contact's normal mass); the motor's cap a substep
	lpkQ4 rel = lpkQuatMul( lpkConj( j.frameQA ), j.frameQB );
	bool ball = j.type == LPK_JOINT_BALL;
	j.axisZ = lpkRotate( j.frameQA, lpkV3Make( 0, 0, LPK_ONE ) );
	lpkV3 twist = lpkCross3( j.axisZ, lpkRotate( j.frameQB, lpkV3Make( 0, 0, LPK_ONE ) ), LPK_S_Q );
	j.perpAxisX = ball ? lpkUnit3( twist ) : lpkPerpAxis( j.frameQA, rel, false );
	j.perpAxisY = lpkPerpAxis( j.frameQA, rel, true );
	lpkV3 u = ball ? j.perpAxisX : j.axisZ;
	lpkMantissa am = lpkRecipE( lpkDot3( u, lpkMulSym( j.invISum, u, LPK_S_Q ), LPK_S_Q ), j.eT );
	int32_t shAm = LPK_S_W;
	if ( j.type == LPK_JOINT_ROPE )
	{
		lpkV3 sep = lpkSubSat3( lpkRescale3( j.frameB, -j.eRB ), lpkRescale3( j.frameA, -j.eRA ) );
		lpkV3 n = lpkUnit3( lpkAddSat3( sep, j.deltaCenter ) );
		int32_t ka = dynA ? lpkLeverMass( j.invIA, lpkCross3( j.frameA, n, LPK_S_Q ), j.eRA, j.eIA, j.eK ) : 0;
		int32_t kb = dynB ? lpkLeverMass( j.invIB, lpkCross3( j.frameB, n, LPK_S_Q ), j.eRB, j.eIB, j.eK ) : 0;
		am = lpkRecipE( lpkAddSat( lpkAddSat( j.massK, ka ), kb ), j.eK );
		shAm = LPK_S_V;
	}
	j.axialMass = am.m;
	j.shAx = j.type == LPK_JOINT_WELD || am.m == 0 ? 1 : lpkShiftOf( am.e + shAm - eP );
	j.invISum = react ? zero : j.invISum;
	if ( j.type == LPK_JOINT_WHEEL ) // the ground's normal; the spring's zero n . (mount - contact) - (L - rest) n . up
	{
		j.axisZ = lpkRotate( j.frameQB, lpkV3Make( 0, LPK_ONE, 0 ) );
		lpkV3 g = lpkSubSat3( lpkRescale3( j.frameB, -j.eRB ), lpkRescale3( j.frameA, -j.eRA ) );
		int32_t nu = lpkDot3( j.axisZ, lpkRotate( j.frameQA, lpkV3Make( 0, LPK_ONE, 0 ) ), LPK_S_Q );
		int32_t l = lpkMul( lpkSubSat( j.upper, j.lower ), nu, LPK_S_Q );
		j.angle = lpkSubSat( -lpkDot3( lpkAddSat3( g, j.deltaCenter ), j.axisZ, LPK_S_Q ), l );
		lpkV3 hd = lpkRotate( j.frameQA, lpkV3Make( 0, 0, LPK_ONE ) ); // along: the heading in the ground's plane
		j.perpAxisX = lpkUnit3( lpkSubSat3( hd, lpkMulSV( lpkDot3( hd, j.axisZ, LPK_S_Q ), j.axisZ, LPK_S_Q ) ) );
		j.perpAxisY = lpkCross3( j.axisZ, j.perpAxisX, LPK_S_Q );
		lpkBodyState sa = LPK_BUF( bodies )[j.bodyA]; // the reaction's most: the chassis's speed at the contact + 5
		lpkV3 c = lpkAddSat3( lpkRescale3( j.frameB, -j.eRB ), j.deltaCenter );
		j.motorImpulse = lpkAddSat( lpkLen3( lpkAddSat3( sa.v, lpkCross3( sa.w, c, 22 ) ) ), 5 << LPK_S_V );
		lpkBodyState sb = react ? LPK_BUF( bodies )[j.bodyB] : lpkStaticState(); // B's, zero when static (wheel.c:441)
		lpkV3 vb = lpkAddSat3( sb.v, lpkCross3( sb.w, j.frameB, LPK_S_W + j.shRB - LPK_S_V ) );
		j.invISum.yz = react ? vb.x : j.invISum.yz;
		j.invISum.zz = react ? vb.y : j.invISum.zz;
		j.shLB = react ? vb.z : j.shLB;
		j.eT = react ? eKR : j.eT;
	}
	int32_t shT = ( j.flags & LPK_JOINT_MOTOR ) != 0u ? lpkShiftOf( j.torqueE + LPK_S_H - eP ) : 1;
	j.maxImpulse = lpkMul( j.torque, LPK_BUF( params )[0u].h, shT );
	LPK_BUF( joints )[k] = j;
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

// A joint being solved: its record (impulses updated) and its bodies
LPK_STRUCT( lpkJointRun )
{
	lpkJoint j;
	lpkJointPair s;
};

// The relative rotation of the substep's frames, conj( qA ) qB with qB on qA's hemisphere (b3DotQuat < 0: negated)
LPK_FN lpkQ4 lpkRelative( lpkQ4 qA, lpkQ4 qB )
{
	int64_t dot = lpkMulWide( qA.x, qB.x ) + lpkMulWide( qA.y, qB.y ) + lpkMulWide( qA.z, qB.z ) +
				  lpkMulWide( qA.s, qB.s );
	lpkQ4 b = dot < 0 ? lpkQ4Make( -qB.x, -qB.y, -qB.z, -qB.s ) : qB;
	return lpkQuatMul( lpkConj( qA ), b );
}

// The point-to-point block (every type but the rope): the anchors' relative velocity and, biased, the soft step's push
// on their gap
LPK_FN lpkJointRun lpkSolvePoint( lpkJointRun r, lpkSoft f, bool biased )
{
	lpkV3 none = lpkV3Make( 0, 0, 0 );
	lpkV3 rA = lpkRotate( r.s.a.dq, r.j.frameA );
	lpkV3 rB = lpkRotate( r.s.b.dq, r.j.frameB );
	lpkV3 lin = biased ? lpkMulSV( f.biasRate, lpkAnchorGap( r.s, r.j, rA, rB ), LPK_S_BR + LPK_S_R - LPK_S_V ) : none;
	lpkV3 v = lpkAddSat3( lpkAnchorVelocity( r.s, r.j, rA, rB ), lin );
	lpkV3 impulse = lpkSoftImpulse( f, lpkPointBlock( r.j, rA, rB, v ), r.j.linearImpulse );
	r.j.linearImpulse = lpkAddSat3( r.j.linearImpulse, impulse );
	r.s = lpkJointApply( r.s, r.j, rA, rB, impulse, none );
	return r;
}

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
	lpkQ4 rel = lpkRelative( qA, lpkQuatMul( s.b.dq, j.frameQB ) );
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
	r.s = lpkJointApply( s, j, none, none, none, impulse );
	r.j = j;
	return lpkSolvePoint( r, f, biased );
}

// A one-sided limit (Box3D's: a hinge's angles, a ball's cone, a rope's length): the gap c (format sc, exact: two
// int32s' difference; > 0 apart: speculative, c / h), soft with the bias when past, rigid in the relax; the rate cdot
// (format sv) and the accumulated impulse old (e_P, the joint's axial mass); returns the new accumulated impulse, at
// least 0. The rate and its bias are summed in 64 bits; apart, the gap and the sum are clamped from above (a larger
// one only lowers the impulse: lpkMul is monotone, the axial mass >= 0), counted only where an impulse is left
LPK_FN int32_t lpkLimit( lpkJointParams p, lpkJoint j, bool useBias, int64_t c, int32_t sc, int32_t cdot, int32_t sv,
						 int32_t old )
{
	int64_t s = cdot;
	int32_t ms = LPK_ONE;
	int32_t is = 0;
	bool clamped = c > LPK_MAX32;
	if ( c > 0 )
	{
		int32_t sh = sc + LPK_S_IH - sv;
		s += lpkAsr64( lpkMulWide( clamped ? LPK_MAX32 : (int32_t)c, p.invH ) + ( (int64_t)1 << ( sh - 1 ) ), sh );
	}
	else if ( useBias )
	{
		s += lpkMul( p.biasRate, lpkSat32( c ), LPK_S_BR + sc - sv );
		ms = p.massScale;
		is = p.impulseScale;
	}
	clamped = clamped || s > LPK_MAX32;
	int32_t x = lpkMul( j.axialMass, s > LPK_MAX32 ? LPK_MAX32 : ( s < -LPK_MAX32 ? -LPK_MAX32 : (int32_t)s ), j.shAx );
	int32_t r = lpkMax( lpkAddSat( old, lpkSubSat( lpkMul( -ms, x, LPK_S_Q ), lpkMul( is, old, LPK_S_Q ) ) ), 0 );
	if ( s < -LPK_MAX32 || ( clamped && r > 0 ) )
	{
		LPK_SATURATED();
	}
	return r;
}

// An angular impulse d (e_P) along the axis u on B, its negative on A
LPK_FN lpkJointPair lpkAxial( lpkJointPair s, lpkJoint j, lpkV3 u, int32_t d )
{
	lpkV3 none = lpkV3Make( 0, 0, 0 );
	return lpkJointApply( s, j, none, none, none, lpkMulSV( d, u, LPK_S_Q ) );
}

// b3SolveRevoluteJoint: the motor (the servo's speed from the substep's angle, §3: gain (target - angle) + feed within
// +-top, as link.c's lpDriveMotors; the torque cap), the limits, the axis block (a 2x2 by lpkSolve3 with a decoupled
// third row), the point block. Box3D's spring and fixed rotation test are not used (phys.h has neither).
LPK_FN lpkJointRun lpkSolveHinge( lpkJointParams p, lpkJointRun r, bool useBias )
{
	lpkJoint j = r.j;
	lpkJointPair s = r.s;
	lpkSoft f = lpkSoftOf( p, j, useBias );
	lpkQ4 qA = lpkQuatMul( s.a.dq, j.frameQA );
	lpkQ4 rel = lpkRelative( qA, lpkQuatMul( s.b.dq, j.frameQB ) );
	j.angle = lpkTwist( rel );
	if ( ( j.flags & LPK_JOINT_MOTOR ) != 0u )
	{
		int32_t speed = lpkMul( j.gain, lpkSubSat( j.target, j.angle ), LPK_S_BR + LPK_S_A - LPK_S_W );
		speed = lpkClamp( lpkAddSat( speed, j.feed ), -j.top, j.top );
		int32_t cdot = lpkSubSat( lpkDot3( lpkSubSat3( s.b.w, s.a.w ), j.axisZ, LPK_S_Q ), speed );
		int32_t old = j.motorImpulse;
		j.motorImpulse = lpkClamp( lpkSubSat( old, lpkMul( j.axialMass, cdot, j.shAx ) ), -j.maxImpulse, j.maxImpulse );
		s = lpkAxial( s, j, j.axisZ, lpkSubSat( j.motorImpulse, old ) );
	}
	if ( ( j.flags & LPK_JOINT_LIMIT ) != 0u )
	{
		int32_t old = j.lowerImpulse;
		int32_t cdot = lpkDot3( lpkSubSat3( s.b.w, s.a.w ), j.axisZ, LPK_S_Q );
		j.lowerImpulse = lpkLimit( p, j, useBias, (int64_t)j.angle - j.lower, LPK_S_A, cdot, LPK_S_W, old );
		s = lpkAxial( s, j, j.axisZ, lpkSubSat( j.lowerImpulse, old ) );
		old = j.upperImpulse;
		cdot = lpkDot3( lpkSubSat3( s.a.w, s.b.w ), j.axisZ, LPK_S_Q );
		j.upperImpulse = lpkLimit( p, j, useBias, (int64_t)j.upper - j.angle, LPK_S_A, cdot, LPK_S_W, old );
		s = lpkAxial( s, j, j.axisZ, lpkSubSat( old, j.upperImpulse ) );
	}
	lpkV3 bias = lpkV3Make( 0, 0, 0 );
	if ( useBias )
	{
		bias.x = lpkMul( f.biasRate, rel.x, LPK_S_BR + LPK_S_Q - LPK_S_W );
		bias.y = lpkMul( f.biasRate, rel.y, LPK_S_BR + LPK_S_Q - LPK_S_W );
	}
	j.perpAxisX = lpkPerpAxis( qA, rel, false );
	j.perpAxisY = lpkPerpAxis( qA, rel, true );
	lpkV3 ux = lpkMulSym( j.invISum, j.perpAxisX, LPK_S_Q );
	lpkV3 uy = lpkMulSym( j.invISum, j.perpAxisY, LPK_S_Q );
	int32_t kxx = lpkDot3( j.perpAxisX, ux, LPK_S_Q );
	int32_t kxy = lpkDot3( j.perpAxisX, uy, LPK_S_Q );
	int32_t kyy = lpkDot3( j.perpAxisY, uy, LPK_S_Q );
	lpkV3 w = lpkSubSat3( s.b.w, s.a.w );
	lpkV3 cdot = lpkV3Make( lpkDot3( w, j.perpAxisX, LPK_S_Q ), lpkDot3( w, j.perpAxisY, LPK_S_Q ), 0 );
	lpkV3 x = lpkSolve3( lpkV3Make( kxx, kxy, 0 ), lpkV3Make( kxy, kyy, 0 ), lpkV3Make( 0, 0, lpkMax( kxx, kyy ) ),
						 lpkAddSat3( cdot, bias ), j.eP + j.eT - LPK_S_W );
	lpkV3 d = lpkSoftImpulse( f, x, lpkV3Make( j.perpX, j.perpY, 0 ) );
	j.perpX = lpkAddSat( j.perpX, d.x );
	j.perpY = lpkAddSat( j.perpY, d.y );
	lpkV3 none = lpkV3Make( 0, 0, 0 );
	lpkV3 l = lpkAddSat3( lpkMulSV( d.x, j.perpAxisX, LPK_S_Q ), lpkMulSV( d.y, j.perpAxisY, LPK_S_Q ) );
	r.s = lpkJointApply( s, j, none, none, none, l );
	r.j = j;
	return lpkSolvePoint( r, f, useBias );
}

// b3SolveSphericalJoint: the motor (the host's angular velocity, its impulse capped by length: lpkClampLen3), the cone
// limit on the swing angle 2 atan2( |rel.xy|, |rel.zs| ) about the prepared swing axis, then the point block
LPK_FN lpkJointRun lpkSolveBall( lpkJointParams p, lpkJointRun r, bool useBias )
{
	lpkJoint j = r.j;
	lpkJointPair s = r.s;
	lpkSym3 k = j.invISum;
	if ( ( j.flags & LPK_JOINT_MOTOR ) != 0u )
	{
		lpkV3 cdot = lpkSubSat3( lpkSubSat3( s.b.w, s.a.w ), j.motorW );
		lpkV3 x = lpkSolve3( lpkV3Make( k.xx, k.xy, k.xz ), lpkV3Make( k.xy, k.yy, k.yz ), lpkV3Make( k.xz, k.yz, k.zz ),
							 cdot, j.eP + j.eT - LPK_S_W );
		lpkV3 old = j.angularImpulse;
		j.angularImpulse = lpkClampLen3( lpkSubSat3( old, x ), j.maxImpulse );
		lpkV3 none = lpkV3Make( 0, 0, 0 );
		s = lpkJointApply( s, j, none, none, none, lpkSubSat3( j.angularImpulse, old ) );
	}
	if ( ( j.flags & LPK_JOINT_LIMIT ) != 0u )
	{
		lpkQ4 rel = lpkQuatMul( lpkConj( lpkQuatMul( s.a.dq, j.frameQA ) ), lpkQuatMul( s.b.dq, j.frameQB ) );
		int32_t swing = lpkAtan2( lpkLen3( lpkV3Make( rel.x, rel.y, 0 ) ), lpkLen3( lpkV3Make( rel.z, rel.s, 0 ) ) );
		int32_t old = j.upperImpulse;
		int32_t cdot = lpkDot3( lpkSubSat3( s.a.w, s.b.w ), j.perpAxisX, LPK_S_Q );
		j.upperImpulse = lpkLimit( p, j, useBias, (int64_t)j.upper - lpkAddSat( swing, swing ), LPK_S_A, cdot,
								   LPK_S_W, old );
		s = lpkAxial( s, j, j.perpAxisX, lpkSubSat( old, j.upperImpulse ) );
	}
	r.j = j;
	r.s = s;
	return lpkSolvePoint( r, lpkSoftOf( p, j, useBias ), useBias );
}

// b3SolveDistanceJoint as phys_box3d.c makes the rope (hertz 0, limits [0, length]): only the upper limit, on the
// substep's line between the anchors, so a slack rope pushes nothing (the lower limit at 0 is not solved)
LPK_FN lpkJointRun lpkSolveRope( lpkJointParams p, lpkJointRun r, bool useBias )
{
	lpkJoint j = r.j;
	lpkJointPair s = r.s;
	lpkV3 rA = lpkRotate( s.a.dq, j.frameA );
	lpkV3 rB = lpkRotate( s.b.dq, j.frameB );
	lpkV3 sep = lpkAnchorGap( s, j, rA, rB );
	lpkV3 n = lpkUnit3( sep );
	int32_t old = j.upperImpulse;
	int32_t cdot = -lpkDot3( lpkAnchorVelocity( s, j, rA, rB ), n, LPK_S_Q );
	j.upperImpulse = lpkLimit( p, j, useBias, (int64_t)j.upper - lpkDot3( sep, n, LPK_S_Q ), LPK_S_R, cdot, LPK_S_V,
							   old );
	r.s = lpkJointApply( s, j, rA, rB, lpkMulSV( lpkSubSat( old, j.upperImpulse ), n, LPK_S_Q ), lpkV3Make( 0, 0, 0 ) );
	j.perpAxisY = n; // the line, for the host's read of the load
	r.j = j;
	return r;
}

// A wheel's velocity at the contact, the ground's less the chassis's (Q9.22): the ground's as read at the prepare
// (wheel.c:441-442's groundVelocity, once a tick), the chassis's now
LPK_FN lpkV3 lpkWheelVelocity( lpkJointPair s, lpkJoint j, lpkV3 rA )
{
	bool dynB = ( j.flags & LPK_SOLVE_B ) != 0u;
	lpkV3 g = dynB ? lpkV3Make( j.invISum.yz, j.invISum.zz, j.shLB ) : lpkV3Make( 0, 0, 0 );
	return lpkSubSat3( g, lpkAddSat3( s.a.v, lpkCross3( s.a.w, rA, LPK_S_W + j.shRA - LPK_S_V ) ) );
}

// A wheel's lever on A: the contact from A's centre at the prepare (B's anchor and the centres' gap), turned with A
LPK_FN lpkV3 lpkWheelArm( lpkJointPair s, lpkJoint j )
{
	lpkV3 c = lpkAddSat3( lpkRescale3( j.frameB, -j.eRB ), j.deltaCenter ); // Q8.24
	return lpkRotate( s.a.dq, lpkRescale3( c, j.eRA ) );
}

// A wheel row's inverse mass along d (format eK): the chassis's alone (wheel.c:456's lpEffectiveMass), its mass and
// levers (rA x d) . IA (pA x d) (the across row's impulse acts at the raised point pA, its velocity read at the contact
// rA; lpkLeverMass's when pA = rA)
LPK_FN int32_t lpkWheelK( lpkJoint j, lpkV3 rA, lpkV3 pA, lpkV3 d )
{
	int32_t k = j.massK;
	if ( ( j.flags & LPK_SOLVE_A ) != 0u )
	{
		lpkV3 u = lpkMulSym( j.invIA, lpkCross3( pA, d, LPK_S_Q ), 29 );
		int32_t sh = lpkShiftOf( 2 * LPK_S_R - 29 - 2 * j.eRA + j.eIA - j.eK );
		k = lpkAddSat( k, lpkDot3( lpkCross3( rA, d, LPK_S_Q ), u, sh ) );
	}
	return k;
}

// The across row's point on A: the contact raised toward the centre by (1 - rollFactor) of its height along A's up
// (wheel.c's: the side force rolls the body less)
LPK_FN lpkV3 lpkWheelSide( lpkJointPair s, lpkJoint j, lpkV3 cA )
{
	lpkV3 up = lpkRotate( lpkQuatMul( s.a.dq, j.frameQA ), lpkV3Make( 0, LPK_ONE, 0 ) );
	int32_t h = lpkMul( LPK_ONE - j.motorW.z, lpkDot3( cA, up, LPK_S_Q ), LPK_S_Q );
	return lpkSubSat3( cA, lpkMulSV( h, up, LPK_S_Q ) );
}

// lpGroundReaction (wheel.c): B, a dynamic ground, is given the wheel's impulses on A over the substep (S, p added)
// capped so that its speed at the contact changes by at most a substep's share of the chassis's there at the tick's
// start + LP_WHEEL_KICK (most): |S| K_B( S / |S| ) <= most share; less what it was given (R). wheel.c's force reaches
// the ground in the same step, h F a substep (wheel.c:568-569, solver.c:98-102), so the share is the substep's
LPK_FN lpkJointRun lpkWheelReact( lpkJointPair s, lpkJoint j, lpkV3 rB, lpkV3 p, int32_t share )
{
	lpkJointRun r;
	r.s = s;
	j.angularImpulse = lpkAddSat3( j.angularImpulse, p );
	if ( ( j.flags & LPK_SOLVE_B ) != 0u )
	{
		lpkV3 u = lpkCross3( rB, lpkUnit3( j.angularImpulse ), LPK_S_Q );
		int32_t k = lpkRescale( j.invMassB, lpkShiftOf( j.shMB - j.eP + LPK_S_V - j.eT ) );
		lpkMantissa m = lpkRecipE( lpkAddSat( k, lpkLeverMass( j.invIB, u, j.eRB, j.eIB, j.eT ) ), j.eT );
		int32_t most = lpkMul( j.motorImpulse, share, LPK_S_Q );
		lpkV3 c = lpkClampLen3( j.angularImpulse, lpkMul( m.m, most, lpkShiftOf( m.e + LPK_S_V - j.eP ) ) );
		lpkJoint b = j;
		b.flags = b.flags & ~LPK_SOLVE_A;
		u = lpkSubSat3( c, lpkV3Make( j.perpX, j.perpY, j.upperImpulse ) );
		r.s = lpkJointApply( s, b, rB, rB, u, lpkV3Make( 0, 0, 0 ) );
		j.perpX = c.x;
		j.perpY = c.y;
		j.upperImpulse = c.z;
	}
	r.j = j;
	return r;
}

// A wheel (lpSolveTyres as the arbiter of graveyard e5bcc53 runs it per substep): the normal mass from the substep's
// levers; the spring along the ground's normal, soft at k / (c + h k) with G = h (c + h k) (is = 1 / (1 + G K), ms =
// 1 - is), push-only, its gap from the mount less the spring's zero; the bottom-out stop (lpkLimit at the spring's
// gap + rest (n . up)). The impulses push A off the ground at the contact (B, the ground, takes their negatives).
LPK_FN lpkJointRun lpkSolveWheel( lpkJointParams p, lpkJointRun r, bool useBias )
{
	lpkJoint j = r.j;
	lpkJoint ja = j; // the impulses on A here, B's capped at the end (lpkWheelReact)
	ja.flags = ja.flags & ~LPK_SOLVE_B;
	lpkJointPair s = r.s;
	lpkV3 none = lpkV3Make( 0, 0, 0 );
	lpkV3 n = j.axisZ;
	lpkV3 f0 = lpkV3Make( lpkAddSat( j.linearImpulse.x, j.lowerImpulse ), j.linearImpulse.y, j.linearImpulse.z );
	lpkV3 cA = lpkWheelArm( s, j );
	lpkV3 rB = lpkRotate( s.b.dq, j.frameB );
	int32_t gap = lpkSubSat( -lpkDot3( lpkAnchorGap( s, j, lpkRotate( s.a.dq, j.frameA ), rB ), n, LPK_S_Q ), j.angle );
	int32_t k = lpkWheelK( j, cA, cA, n );
	lpkMantissa mn = lpkRecipE( k, j.eK );
	j.axialMass = mn.m;
	j.shAx = lpkShiftOf( mn.e + LPK_S_V - j.eP );
	int32_t gk = lpkMul( j.motorW.x, k, lpkShiftOf( j.motorW.y + j.eK - LPK_S_R ) ); // G K, Q8.24
	int32_t is = lpkRecip( lpkAddSat( 1 << LPK_S_R, gk ), LPK_S_R, LPK_S_Q );
	int32_t cdot = -lpkDot3( lpkWheelVelocity( s, j, cA ), n, LPK_S_Q );
	int32_t x = lpkMul( j.axialMass, lpkAddSat( cdot, lpkMul( j.springBiasRate, gap, LPK_S_BR + LPK_S_R - LPK_S_V ) ),
						 j.shAx );
	int32_t old = j.linearImpulse.x;
	int32_t soft = lpkSubSat( lpkMul( is - LPK_ONE, x, LPK_S_Q ), lpkMul( is, old, LPK_S_Q ) );
	j.linearImpulse.x = lpkMax( lpkAddSat( old, soft ), 0 );
	s = lpkJointApply( s, ja, cA, rB, lpkMulSV( old - j.linearImpulse.x, n, LPK_S_Q ), none );
	old = j.lowerImpulse;
	cdot = -lpkDot3( lpkWheelVelocity( s, j, cA ), n, LPK_S_Q );
	int32_t nu = lpkDot3( n, lpkRotate( j.frameQA, lpkV3Make( 0, LPK_ONE, 0 ) ), LPK_S_Q );
	int64_t c = (int64_t)gap + lpkMul( j.lower, nu, LPK_S_Q );
	j.lowerImpulse = lpkLimit( p, j, useBias, c, LPK_S_R, cdot, LPK_S_V, old );
	s = lpkJointApply( s, ja, cA, rB, lpkMulSV( old - j.lowerImpulse, n, LPK_S_Q ), none );

	// the tyre (lpSolveTyres' iteration): across at the raised point within its share of the circle, along by the
	// motor (driven or braked: its cap over the substep) or unpowered (feed: rolling or locked), then the circle
	lpkV3 rS = lpkWheelSide( s, j, cA );
	int32_t load = lpkAddSat( j.linearImpulse.x, j.lowerImpulse );
	int32_t limit = lpkMul( j.gain, load, LPK_S_BR );
	int32_t side = lpkMul( j.top, limit, LPK_S_Q );
	int32_t cap = ( j.flags & LPK_JOINT_MOTOR ) != 0u ? j.maxImpulse : lpkMul( j.feed, load, LPK_S_BR );
	lpkV3 v = lpkWheelVelocity( s, j, cA ); // the ground's less the chassis's
	lpkMantissa ms = lpkRecipE( lpkWheelK( j, cA, rS, j.perpAxisY ), j.eK );
	lpkMantissa mf = lpkRecipE( lpkWheelK( j, cA, cA, j.perpAxisX ), j.eK );
	lpkV3 f = j.linearImpulse;
	int32_t vs = lpkDot3( v, j.perpAxisY, LPK_S_Q );
	int32_t vf = lpkAddSat( j.target, lpkDot3( v, j.perpAxisX, LPK_S_Q ) );
	f.z = lpkClamp( lpkAddSat( f.z, lpkMul( ms.m, vs, lpkShiftOf( ms.e + LPK_S_V - j.eP ) ) ), -side, side );
	f.y = lpkClamp( lpkAddSat( f.y, lpkMul( mf.m, vf, lpkShiftOf( mf.e + LPK_S_V - j.eP ) ) ), -cap, cap );
	lpkV3 c2 = lpkClampLen3( lpkV3Make( f.y, f.z, 0 ), limit );
	f.y = c2.x;
	f.z = c2.y;
	s = lpkJointApply( s, ja, cA, rB, lpkMulSV( j.linearImpulse.y - f.y, j.perpAxisX, LPK_S_Q ), none );
	s = lpkJointApply( s, ja, rS, rB, lpkMulSV( j.linearImpulse.z - f.z, j.perpAxisY, LPK_S_Q ), none );
	j.linearImpulse = f;
	f0 = lpkSubSat3( f0, lpkV3Make( lpkAddSat( f.x, j.lowerImpulse ), f.y, f.z ) ); // A given: normal, along, across
	lpkV3 pt = lpkAddSat3( lpkMulSV( f0.y, j.perpAxisX, LPK_S_Q ), lpkMulSV( f0.z, j.perpAxisY, LPK_S_Q ) );
	return lpkWheelReact( s, j, rB, lpkAddSat3( lpkMulSV( f0.x, n, LPK_S_Q ), pt ), p.share );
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
	lpkV3 l = j.angularImpulse;
	lpkV3 p = j.linearImpulse;
	if ( j.type == LPK_JOINT_HINGE )
	{
		int32_t axial = lpkSubSat( lpkAddSat( j.motorImpulse, j.lowerImpulse ), j.upperImpulse );
		l = lpkAddSat3( lpkMulSV( j.perpX, j.perpAxisX, LPK_S_Q ), lpkMulSV( j.perpY, j.perpAxisY, LPK_S_Q ) );
		l = lpkAddSat3( l, lpkMulSV( axial, j.axisZ, LPK_S_Q ) );
	}
	if ( j.type == LPK_JOINT_BALL ) // the motor's, less the swing limit's
	{
		l = lpkSubSat3( l, lpkMulSV( j.upperImpulse, j.perpAxisX, LPK_S_Q ) );
	}
	if ( j.type == LPK_JOINT_ROPE ) // along the substep's line
	{
		p = lpkMulSV( -j.upperImpulse, lpkUnit3( lpkAnchorGap( s, j, rA, rB ) ), LPK_S_Q );
	}
	if ( j.type == LPK_JOINT_WHEEL ) // at the contact, A pushed off the ground and along; across at the raised point
	{
		rA = lpkWheelArm( s, j );
		p = lpkMulSV( -lpkAddSat( j.linearImpulse.x, j.lowerImpulse ), j.axisZ, LPK_S_Q );
		p = lpkSubSat3( p, lpkMulSV( j.linearImpulse.y, j.perpAxisX, LPK_S_Q ) );
		lpkV3 across = lpkMulSV( -j.linearImpulse.z, j.perpAxisY, LPK_S_Q );
		if ( ( j.flags & LPK_SOLVE_B ) != 0u ) // the last substep's share into the tick's; this one's from zero
		{
			bool capped = j.perpX != j.angularImpulse.x || j.perpY != j.angularImpulse.y ||
						  j.upperImpulse != j.angularImpulse.z;
			j.invISum.xx = lpkAddSat( j.invISum.xx, j.perpX );
			j.invISum.xy = lpkAddSat( j.invISum.xy, j.perpY );
			j.invISum.xz = lpkAddSat( j.invISum.xz, j.upperImpulse );
			j.invISum.yy = lpkAddSat( j.invISum.yy, capped ? 1 : 0 );
			j.angularImpulse = lpkV3Make( 0, 0, 0 );
			j.perpX = j.perpY = j.upperImpulse = 0;
		}
		lpkJointRun q = lpkWheelReact( s, j, rB, lpkAddSat3( p, across ), LPK_BUF( params )[0u].share );
		LPK_BUF( joints )[k] = q.j;
		l = lpkV3Make( 0, 0, 0 );
		j.flags = j.flags & ~LPK_SOLVE_B;
		s = lpkJointApply( q.s, j, lpkWheelSide( s, j, rA ), rB, across, l );
	}
	s = lpkJointApply( s, j, rA, rB, p, l );
	lpkJointFinish( LPK_ARGS_PASS LPK_BUF( joints )[k], s ); // (a wheel's flags as they were)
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
	if ( r.j.type == LPK_JOINT_HINGE )
	{
		r = lpkSolveHinge( p, r, useBias );
	}
	if ( r.j.type == LPK_JOINT_BALL )
	{
		r = lpkSolveBall( p, r, useBias );
	}
	if ( r.j.type == LPK_JOINT_ROPE )
	{
		r = lpkSolveRope( p, r, useBias );
	}
	if ( r.j.type == LPK_JOINT_WHEEL )
	{
		r = lpkSolveWheel( p, r, useBias );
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
