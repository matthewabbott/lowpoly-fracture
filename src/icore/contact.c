// SPDX-License-Identifier: MIT
// contact.c: the contact push (Box3D's b3SolveContact with the soft bias, the substep's first solve), a kernel of the
// subset (lpk.h): the twin compiles it as C, slangc as Slang. Ported from the GPU lab's toy (solve.slang's
// pushContacts), with the anchors at each body's exponent.
#include "contact.h"

// A body solved as static is Box3D's identity state
LPK_FN lpkBodyState lpkStaticState( void )
{
	lpkBodyState s;
	s.v = lpkV3Make( 0, 0, 0 );
	s.w = lpkV3Make( 0, 0, 0 );
	s.dp = lpkV3Make( 0, 0, 0 );
	s.dq = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );
	return s;
}

// The relative normal velocity at the anchors: (vB + wB x rB - vA - wA x rA) . n. Sums of state saturate (lpkAddSat):
// a saturated velocity stays one, and nothing wraps.
LPK_FN int32_t lpkNormalVelocity( lpkBodyState a, lpkBodyState b, lpkManifold m, lpkContactPoint cp )
{
	lpkV3 va = lpkAddSat3( a.v, lpkCross3( a.w, cp.anchorA, LPK_S_W + m.shRA - LPK_S_V ) );
	lpkV3 vb = lpkAddSat3( b.v, lpkCross3( b.w, cp.anchorB, LPK_S_W + m.shRB - LPK_S_V ) );
	return lpkDot3( lpkSubSat3( vb, va ), m.normal, LPK_S_Q );
}

// An impulse along the normal at a point: v -= mA P, wA -= IA (rA x P), and the same added for B
LPK_FN lpkBodyState lpkPushA( lpkBodyState a, lpkManifold m, lpkContactPoint cp, lpkV3 p )
{
	if ( ( m.flags & LPK_SOLVE_A ) != 0u )
	{
		a.w = lpkSubSat3( a.w, lpkMulSym( m.invIA, lpkCross3( cp.anchorA, p, m.shRA ), m.shIA ) );
		a.v = lpkSubSat3( a.v, lpkMulSV( m.invMassA, p, m.shMA ) );
	}
	return a;
}

LPK_FN lpkBodyState lpkPushB( lpkBodyState b, lpkManifold m, lpkContactPoint cp, lpkV3 p )
{
	if ( ( m.flags & LPK_SOLVE_B ) != 0u )
	{
		b.w = lpkAddSat3( b.w, lpkMulSym( m.invIB, lpkCross3( cp.anchorB, p, m.shRB ), m.shIB ) );
		b.v = lpkAddSat3( b.v, lpkMulSV( m.invMassB, p, m.shMB ) );
	}
	return b;
}

LPK_KERNEL( lpkPushContacts, lpkPushArgs )
{
	if ( LPK_INDEX >= LPK_COUNT )
	{
		return;
	}
	lpkSolveParams sp = LPK_BUF( params )[0u];
	uint32_t k = LPK_BUF( list )[LPK_START + LPK_INDEX];
	lpkManifold m = LPK_BUF( manifolds )[k];
	lpkBodyState a = lpkStaticState();
	lpkBodyState b = lpkStaticState();
	if ( ( m.flags & LPK_SOLVE_A ) != 0u )
	{
		a = LPK_BUF( bodies )[m.bodyA];
	}
	if ( ( m.flags & LPK_SOLVE_B ) != 0u )
	{
		b = LPK_BUF( bodies )[m.bodyB];
	}

	uint32_t soft = m.flags & LPK_SOFT_STATIC;
	int32_t biasRate = soft != 0u ? sp.staBiasRate : sp.dynBiasRate;
	int32_t massScale = soft != 0u ? sp.staMassScale : sp.dynMassScale;
	int32_t impulseScale = soft != 0u ? sp.staImpulseScale : sp.dynImpulseScale;

	// the separation's change over the step: n . (dpB - dpA), and each anchor's turn in its body's frame
	int32_t normalSeparation = lpkDot3( m.normal, lpkSubSat3( b.dp, a.dp ), LPK_S_Q + LPK_S_DP - LPK_S_S );
	lpkV3 normalA = lpkInvRotate( a.dq, m.normal );
	lpkV3 normalB = lpkInvRotate( b.dq, m.normal );

	for ( uint32_t j = 0u; j < LPK_MANIFOLD_POINTS; ++j )
	{
		if ( j < m.pointCount )
		{
			lpkContactPoint cp = m.points[j];
			int32_t sb = lpkDot3( normalB, cp.anchorB, LPK_S_Q + m.shRB - LPK_S_S );
			int32_t sa = lpkDot3( normalA, cp.anchorA, LPK_S_Q + m.shRA - LPK_S_S );
			int32_t s = lpkAddSat( lpkAddSat( normalSeparation, lpkSubSat( sb, sa ) ), cp.baseSeparation );

			// speculative (s > 0): bias s / h, full mass, no impulse scale; else soft: the bias rate, capped
			int32_t bias = s > 0 ? lpkMul( s, sp.invH, LPK_S_S + LPK_S_IH - LPK_S_V )
								 : lpkMax( lpkMul( biasRate, s, LPK_S_BR + LPK_S_S - LPK_S_V ), sp.negContactSpeed );
			int32_t pointMassScale = s > 0 ? 1 << LPK_S_Q : massScale;
			int32_t pointImpulseScale = s > 0 ? 0 : impulseScale;

			int32_t vn = lpkNormalVelocity( a, b, m, cp );
			int32_t x = lpkAddSat( lpkMul( pointMassScale, vn, LPK_S_Q ), bias );
			int32_t negImpulse =
				lpkAddSat( lpkMul( cp.normalMass, x, cp.shN ), lpkMul( pointImpulseScale, cp.normalImpulse, LPK_S_Q ) );
			int32_t newImpulse = lpkMax( lpkSubSat( cp.normalImpulse, negImpulse ), 0 );
			lpkV3 p = lpkMulSV( newImpulse - cp.normalImpulse, m.normal, LPK_S_Q );
			m.points[j].normalImpulse = newImpulse;
			a = lpkPushA( a, m, cp, p );
			b = lpkPushB( b, m, cp, p );
		}
	}

	LPK_BUF( manifolds )[k] = m;
	if ( ( m.flags & LPK_SOLVE_A ) != 0u )
	{
		LPK_BUF( bodies )[m.bodyA] = a;
	}
	if ( ( m.flags & LPK_SOLVE_B ) != 0u )
	{
		LPK_BUF( bodies )[m.bodyB] = b;
	}
}
