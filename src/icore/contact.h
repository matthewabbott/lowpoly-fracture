// SPDX-License-Identifier: MIT
// contact.h: the contact rows' layout (shared by the twin, the Slang kernels and their callers) and the push kernel's
// buffers. Box3D's soft step (contact_solver.c: b3PrepareContacts, b3SolveContact) in V4 formats (lpnum.h): a manifold
// of up to four points between two bodies, its anchors at each body's exponent e_r (§2: Q8.24 x 2^e_r, so a shift
// LPK_S_R - e_r), impulses at the manifold's e_P, inverse masses and inertias as mantissas whose exponents prepare
// folds into the shifts below.
#ifndef LPK_CONTACT_H
#define LPK_CONTACT_H

#include "lpnum.h"

#define LPK_MANIFOLD_POINTS 4
#define LPK_SOLVE_A 1u // the row moves body A (an awake dynamic body); else A is solved as static
#define LPK_SOLVE_B 2u
#define LPK_SOFT_STATIC 4u // the static softness (a pair with a static or kinematic body)

// A body's state while it is solved (Box3D's b3BodyState)
LPK_STRUCT( lpkBodyState )
{
	lpkV3 v;  // Q9.22
	lpkV3 w;  // Q11.20
	lpkV3 dp; // the position change over the step, Q5.26
	lpkQ4 dq; // the rotation over the step, Q1.30
};

LPK_STRUCT( lpkContactPoint )
{
	lpkV3 anchorA;			// from A's centre of mass, world frame, at A's e_r
	lpkV3 anchorB;			// at B's e_r
	int32_t baseSeparation; // Q9.22: separation - (rB - rA) . n
	int32_t normalImpulse;	// e_P
	int32_t normalMass;		// 1 / k, a mantissa (its exponent folded into shN)
	int32_t shN;			// normalMass x velocity (Q9.22) -> impulse (e_P)
};

LPK_STRUCT( lpkManifold )
{
	LPK_ARRAY( lpkContactPoint, points, LPK_MANIFOLD_POINTS );
	lpkV3 normal;  // Q1.30, from A to B
	lpkSym3 invIA; // the world inverse inertia, a mantissa; zero for a body solved as static
	lpkSym3 invIB;
	int32_t invMassA; // a mantissa; zero for a body solved as static
	int32_t invMassB;
	uint32_t bodyA;
	uint32_t bodyB;
	uint32_t pointCount;
	uint32_t flags; // LPK_SOLVE_A, LPK_SOLVE_B, LPK_SOFT_STATIC
	int32_t shMA;	// invMass x impulse -> velocity (Q9.22)
	int32_t shMB;
	int32_t shIA; // invI x angular impulse -> angular velocity (Q11.20)
	int32_t shIB;
	int32_t shRA; // the anchors' format: LPK_S_R - e_r
	int32_t shRB;
};

// The solve's constants for a step (Box3D's b3MakeSoft at the substep, the world's contact settings)
LPK_STRUCT( lpkSolveParams )
{
	int32_t invH;			 // substeps a second, Q23.8
	int32_t dynBiasRate;	 // massScale x biasRate, Q8.24
	int32_t dynMassScale;	 // Q1.30
	int32_t dynImpulseScale; // Q1.30
	int32_t staBiasRate;	 // the static softness's
	int32_t staMassScale;
	int32_t staImpulseScale;
	int32_t negContactSpeed; // -contactSpeed, the push's largest overlap bias, Q9.22
};

// The push: one colour's manifolds (no two share a moved body), by index list
LPK_ARGS_BEGIN( lpkPushArgs )
LPK_RO( lpkSolveParams, params, 0 )
LPK_RO( uint32_t, list, 1 )
LPK_RW( lpkManifold, manifolds, 2 )
LPK_RW( lpkBodyState, bodies, 3 )
LPK_ARGS_END( lpkPushArgs )

#if !defined( __SLANG__ )
uint32_t lpkPushContacts( const lpkPushArgs* args, uint32_t begin, uint32_t end );
#endif

#endif
