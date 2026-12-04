// SPDX-License-Identifier: MIT
// contact.h: the contact rows' layout (shared by the twin, the Slang kernels and their callers) and the solve's
// kernels. Box3D's convex contact solve (contact_solver.c: b3PrepareContacts_Convex, b3WarmStartContacts_Convex,
// b3SolveContacts_Convex with and without bias, b3ApplyRestitution_Convex, b3StoreImpulses_Convex) in V4 formats
// (lpnum.h), ported from the GPU lab's toy (solve.slang): a manifold of up to four points between two bodies, its
// anchors at each body's exponent e_r (§2: Q8.24 x 2^e_r, so a shift LPK_S_R - e_r), impulses at the manifold's e_P,
// inverse masses and inertias as mantissas whose exponents prepare folds into the shifts below. Overlap is pushed out
// by Box3D's soft step (the bias on the velocity rows, §4), less the birth allowance, at most negContactSpeed.
#ifndef LPK_CONTACT_H
#define LPK_CONTACT_H

#include "lpnum.h"

#define LPK_MANIFOLD_POINTS 4
#define LPK_SOLVE_A 1u		// the row moves body A (an awake dynamic body); else A is solved as static
#define LPK_SOLVE_B 2u
#define LPK_SOFT_STATIC 4u // the static softness (a pair with a static or kinematic body)
#define LPK_COPY_A 8u	   // A read from its colour's copy, its share gathered (a hub's deferred row, §5; the remainder)
#define LPK_COPY_B 16u
#define LPK_GATHER_BITS 16 // a gathered share's fraction bits below the body's velocity unit
#define LPK_GATHER_MAX 4096 // a hub's rows a colour (§2's bound: 2^47 a row, 2^59 summed)

#define LPK_S_MS 30 // dimensionless scales: mass scale, friction, restitution (Q1.30)
#define LPK_S_H 32	// the substep and the step: Q0.32
#define LPK_S_U 20	// (speed / max speed)^2 in the speed caps
#define LPK_S_VV 30 // squared speeds near rest (the still test)

// A body's state while it is solved (Box3D's b3BodyState)
LPK_STRUCT( lpkBodyState )
{
	lpkV3 v;  // Q9.22
	lpkV3 w;  // Q11.20
	lpkV3 dp; // the position change over the step, Q5.26
	lpkQ4 dq; // the rotation over the step, Q1.30
};

// A body's forces over a substep (Box3D's force and torque: h F / m and h I_w^-1 tau at the step's start), Q9.22 and
// Q11.20; zero for a body without
LPK_STRUCT( lpkBodyPush )
{
	lpkV3 dv;
	lpkV3 dw;
};

// Inverse mass and inertia (mantissas: the value is m 2^-e), the material
LPK_STRUCT( lpkBodyMass )
{
	lpkSym3 invIl;		 // about the centre of mass, the body's frame
	lpkSym3 invIw;		 // the world frame (lpkPrepareBodies)
	int32_t invMass;	 // 2^-eM
	int32_t friction;	 // Q1.30
	int32_t restitution; // Q1.30
	int32_t eM;
	int32_t eI;
	int32_t eR; // the anchors' exponent
	int32_t eL; // a compound's lever bits: its rows' eK that much lower (§2; 0 for one shape)
	lpkSym3 inertia; // the inertia about the centre of mass, the body's frame, over its largest diagonal entry: Q1.30
	int32_t gravity; // h g_y times its gravity scale (Box3D's per body), Q9.22: gravityDelta's y at scale 1
};

LPK_STRUCT( lpkContactPoint )
{
	lpkV3 anchorA;				// from A's centre of mass, world frame, at A's e_r
	lpkV3 anchorB;				// at B's e_r
	int32_t separation;			// Q9.22, from the narrowphase
	int32_t baseSeparation;		// Q9.22: separation - (rB - rA) . n
	int32_t normalImpulse;		// e_P
	int32_t totalNormalImpulse; // e_P, over the substeps
	int32_t restitutionImpulse; // e_P
	int32_t normalMass;			// 1 / k, a mantissa (its exponent folded into shN)
	int32_t shN;				// normalMass x velocity (Q9.22) -> impulse (e_P)
	int32_t leverArm;			// |anchorA - centerA|, at A's e_r (twist friction's limit)
	int32_t relativeVelocity;	// the normal velocity at prepare, Q9.22 (restitution)
	uint32_t id;				// the features (narrow.h)
};

LPK_STRUCT( lpkManifold )
{
	LPK_ARRAY( lpkContactPoint, points, LPK_MANIFOLD_POINTS );
	lpkV3 normal; // Q1.30, from A to B
	lpkV3 tangent1;
	lpkV3 tangent2;
	lpkV3 centerA;		   // the friction centre, from A's centre at A's e_r
	lpkV3 centerB;		   // at B's e_r
	lpkV3 frictionImpulse; // the friction impulse as a world vector, kept between ticks (e_P)
	lpkSym3 invIA;		   // the world inverse inertia, a mantissa; zero for a body solved as static
	lpkSym3 invIB;
	int32_t invMassA; // a mantissa; zero for a body solved as static
	int32_t invMassB;
	int32_t tangentMassXX;
	int32_t tangentMassXY;
	int32_t tangentMassYY;
	int32_t twistMass;
	int32_t frictionImpulse1; // e_P
	int32_t frictionImpulse2;
	int32_t twistImpulse;
	int32_t friction;	 // Q1.30
	int32_t restitution; // Q1.30
	int32_t allowance;	 // the birth allowance: the overlap the push leaves alone (Q9.22, <= 0; 0: none)
	lpkV3 rollingImpulse; // rolling resistance's angular impulse on B (A's negated), kept between ticks (e_P)
	int32_t rolling;	  // its resistance, the host's every tick (Box3D's: a length, Q8.24); <= 0: no rolling stage
	uint32_t bodyA;
	uint32_t bodyB;
	uint32_t pointCount;
	uint32_t flags; // LPK_SOLVE_A, LPK_SOLVE_B, LPK_SOFT_STATIC
	int32_t eP;		// the impulses' exponent
	int32_t shMA;	// invMass x impulse -> velocity (Q9.22)
	int32_t shMB;
	int32_t shIA; // invI x angular impulse -> angular velocity (Q11.20)
	int32_t shIB;
	int32_t shRA; // the anchors' format: LPK_S_R - e_r
	int32_t shRB;
	int32_t shT;  // the tangent mass x velocity -> impulse
	int32_t shTw;	// the twist mass x angular velocity -> angular impulse
	uint32_t split; // mass splitting (§5): A's count in the low 16 bits, B's in the high (0 or 1: none), set by the host
};

// A body copied for a colour (a hub with deferred rows, or every body of the remainder): its index and its entries in
// the gather list (each a row index times 2, plus 1 for side B)
LPK_STRUCT( lpkHub )
{
	uint32_t body;
	uint32_t begin;
	uint32_t count;
	uint32_t pad;
};

LPK_STRUCT( lpkWide3 )
{
	int64_t x;
	int64_t y;
	int64_t z;
};

// A row's shares of its copied bodies' velocity changes (the true inverse mass and inertia applied to its impulse), at
// LPK_GATHER_BITS more fraction bits than Q9.22 and Q11.20, floored
LPK_STRUCT( lpkGather )
{
	lpkWide3 vA;
	lpkWide3 wA;
	lpkWide3 vB;
	lpkWide3 wB;
};

// The solve's constants for a step (Box3D's b3MakeSoft at the substep, the world's contact settings)
LPK_STRUCT( lpkSolveParams )
{
	int32_t invH;					 // substeps a second, Q23.8
	int32_t dynBiasRate;			 // massScale x biasRate, Q8.24
	int32_t dynMassScale;			 // Q1.30
	int32_t dynImpulseScale;		 // Q1.30
	int32_t staBiasRate;			 // the static softness's
	int32_t staMassScale;
	int32_t staImpulseScale;
	int32_t negContactSpeed;		 // the largest overlap bias (Box3D's -contactSpeed; the core's cap), Q9.22
	int32_t negRestitutionThreshold; // Q9.22
	int32_t invSpeculative;			 // 1 / speculative distance, Q8.24 (the friction centre's weights)
	int32_t minFrictionWeight;		 // Q9.22
	int32_t h;						 // the substep, Q0.32
	int32_t invMaxLinearSpeed;		 // Q1.30
	int32_t invMaxAngularSpeed;		 // Q1.30
	lpkV3 gravityDelta;				 // h g, Q9.22
};

// The solve's buffers, one set for every kernel here: the row kernels take a list of manifolds (a colour's: no two
// write one body live), the body kernels a list of awake dynamic bodies, the hub kernels a list of hubs
#if !( defined( __SLANG__ ) && defined( LPK_TYPES_ONLY ) ) // joint.h takes the types alone (Slang's globals)
LPK_ARGS_BEGIN( lpkSolveArgs )
LPK_RO( lpkSolveParams, params, 0 )
LPK_RO( uint32_t, list, 1 )
LPK_RW( lpkManifold, manifolds, 2 )
LPK_RW( lpkBodyState, bodies, 3 )
LPK_RW( lpkBodyMass, masses, 4 )
LPK_RO( lpkQ4, rotations, 5 )
LPK_RW( lpkBodyState, copies, 6 ) // by body: a copied body's state at its colour's start
LPK_RW( lpkGather, gathers, 7 )	  // by row
LPK_RO( lpkHub, hubs, 8 )
LPK_RO( uint32_t, entries, 9 )
LPK_RO( lpkBodyPush, pushes, 10 ) // by body
LPK_ARGS_END( lpkSolveArgs )
#endif

// ---- shared by the contact and joint kernels ----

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

LPK_FN lpkGather lpkGatherZero( void )
{
	lpkGather g;
	g.vA = lpkWideZero();
	g.wA = g.vA;
	g.vB = g.vA;
	g.wB = g.vA;
	return g;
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

// A body's share of an effective mass: r . (invI r) for the lever r (below 2^29 units at e_r), in format ek (invI's
// mantissa in eI, row sums below 2^30): u = invI r >> 29 stays below 2^30 at format eI - 5 - e_r, whatever the lever
LPK_FN int32_t lpkLeverMass( lpkSym3 invI, lpkV3 r, int32_t eR, int32_t eI, int32_t ek )
{
	lpkV3 u = lpkMulSym( invI, r, 29 );
	return lpkDot3( r, u, lpkShiftOf( 2 * LPK_S_R - 29 - 2 * eR + eI - ek ) );
}

#if !defined( __SLANG__ )
uint32_t lpkPrepareContacts( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkWarmStart( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkPushContacts( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkSolveContacts( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkRestitution( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkStoreImpulses( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkPrepareBodies( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkIntegrateVelocities( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkIntegratePositions( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkCopyHubs( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkGatherHubs( const lpkSolveArgs* args, uint32_t begin, uint32_t end );
#endif

#endif
