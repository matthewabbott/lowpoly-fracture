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
