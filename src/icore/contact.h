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
	int32_t shTw; // the twist mass x angular velocity -> angular impulse
	int32_t pad;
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

// The solve's buffers, one set for every kernel here: the row kernels take a list of manifolds (a colour's, no two
// sharing a moved body, or in 2a every row in key order), the body kernels a list of awake dynamic bodies
LPK_ARGS_BEGIN( lpkSolveArgs )
LPK_RO( lpkSolveParams, params, 0 )
LPK_RO( uint32_t, list, 1 )
LPK_RW( lpkManifold, manifolds, 2 )
LPK_RW( lpkBodyState, bodies, 3 )
LPK_RW( lpkBodyMass, masses, 4 )
LPK_RO( lpkQ4, rotations, 5 )
LPK_ARGS_END( lpkSolveArgs )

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
#endif

#endif
