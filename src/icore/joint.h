// SPDX-License-Identifier: MIT
// joint.h: the joints' layout and kernels (step 3b, docs/research/m12-integer-core.md §13 [b]): Box3D's weld,
// revolute (the hinge), spherical (the ball) and distance (the rope) joints, only what phys.h's joints use, in the
// contacts' V4 formats (contact.h): anchors at each body's e_r, impulses at the joint's e_P, inverse masses and
// inertias as mantissas. A joint is a row of the colouring (§5, joints first); the host (iworld.c) lists the joints of
// the tick, prepares them all at once, then warm starts and solves them colour by colour beside the contacts.
#ifndef LPK_JOINT_H
#define LPK_JOINT_H

#define LPK_TYPES_ONLY
#include "contact.h"
#include "narrow.h"
#undef LPK_TYPES_ONLY

#define LPK_JOINT_WELD 0u
#define LPK_JOINT_HINGE 1u
#define LPK_JOINT_BALL 2u
#define LPK_JOINT_ROPE 3u
#define LPK_JOINT_WHEEL 4u // wheel.c's tyre (3c): A the chassis, B the ground its cast hit this tick

// A joint's flags beside contact.h's LPK_SOLVE_A, LPK_SOLVE_B, LPK_COPY_A and LPK_COPY_B
#define LPK_JOINT_SPRING 32u // a weld with its own stiffness (its spring's constants)
#define LPK_JOINT_LIMIT 64u	 // a hinge's angle limits
#define LPK_JOINT_MOTOR 128u // a hinge's servo (the motor's speed from its target each solve, §3); a wheel's force cap

LPK_STRUCT( lpkJoint )
{
	// the definition, the host's (a wheel's a tick: A's frame the tyre's at the mount, y up, z its heading; B's the
	// contact, y the ground's normal; the fields in brackets a wheel's)
	lpkQ4 localQA; // the joint frame's rotation in A's frame, Q1.30
	lpkQ4 localQB;
	lpkV3 localA; // the joint frame's origin from A's centre of mass, A's frame, at A's e_r
	lpkV3 localB;
	uint32_t bodyA;
	uint32_t bodyB;
	uint32_t type;	 // LPK_JOINT_*
	uint32_t flags;	 // LPK_SOLVE_A, LPK_SOLVE_B (set by the host a tick), LPK_COPY_*, LPK_JOINT_*
	uint32_t split;	 // mass splitting (§5), as lpkManifold's
	uint32_t gather; // its row in the gathers (the host's, a tick)
	int32_t springBiasRate; // a soft weld's (b3MakeSoft at its hertz and damping, the substep): Q8.24 [k / (c + h k)]
	int32_t springMassScale;	 // Q1.30
	int32_t springImpulseScale; // Q1.30
	int32_t lower;				// a hinge's limits, Q2.29
	int32_t upper;				// (a ball's cone, Q2.29; a rope's length, Q8.24) [lower, upper: rest and cast lengths]
	int32_t target; // the servo (§3): speed = clamp( gain (target - angle) + feed, +-top ); target Q2.29 [m/s, Q9.22]
	int32_t gain;	// 1/s, Q8.24 [grip, Q8.24]
	int32_t feed;	// rad/s, Q11.20 [unpowered, the cap along per unit normal impulse: rolling or locked, Q8.24]
	int32_t top;	// rad/s, Q11.20 (0: the motor holds still) [the circle's share across, Q1.30]
	int32_t torque; // the motor's torque cap, a mantissa: torque 2^-torqueE N m [drive or brake force, N]
	int32_t torqueE;
	lpkV3 motorW; // a ball motor's angular velocity, world frame, Q11.20 (the host's a tick) [h (c + h k) as x 2^-y kg;
				  // z rollFactor, Q1.30]

	// prepared a tick (b3Prepare*Joint)
	lpkQ4 frameQA; // the frames' rotations in the world, Q1.30
	lpkQ4 frameQB;
	lpkV3 frameA; // the anchors from the centres, world frame, at each body's e_r
	lpkV3 frameB;
	lpkV3 deltaCenter; // B's centre less A's, Q8.24
	lpkSym3 invIA;	   // the world inverse inertia, a mantissa (split); zero for a body solved as static
	lpkSym3 invIB;
	int32_t invMassA; // a mantissa (split); zero for a body solved as static
	int32_t invMassB;
	int32_t massK;	  // mA + mB in eK (the point block's diagonal)
	int32_t eRA;	  // A's anchor exponent e_r
	int32_t eRB;
	int32_t eIA; // A's inertia exponent (split)
	int32_t eIB;
	int32_t eK;	 // the point block's format (as the contacts' effective masses)
	int32_t eT;	 // the angular block's: the larger inverse inertia's format less a bit [a dynamic ground's: its
				 // reaction's eK, A's and B's least (lpkWheelReact)]
	int32_t shMA; // invMass x impulse -> velocity (Q9.22)
	int32_t shMB;
	int32_t shIA; // invI x angular impulse at e_P - e_r -> angular velocity (Q11.20)
	int32_t shIB;
	int32_t shRA; // LPK_S_R - e_r
	int32_t shRB;
	int32_t shLA; // a lever's share of the point block -> eK (lpkLeverMass's)
	int32_t shLB;	 // [a dynamic ground's: its velocity at the contact at the prepare, z (yz, zz of invISum: x, y)]
	lpkSym3 invISum; // IA + IB in eT (the angular blocks) [a dynamic ground's: given in the tick's earlier substeps, xx
					 // xy xz at e_P, and how many of them were capped, yy]
	lpkV3 axisZ;	 // a hinge's axis (A's frame's z in the world; a ball's cone axis), Q1.30 [the ground's normal]
	lpkV3 perpAxisX; // its axis block's Jacobians (half length; a ball's swing axis), Q1.30: the warm start's, then each
					 // solve's
	lpkV3 perpAxisY; // (a rope's line at its last solve) [X, Y: along, across]
	int32_t axialMass; // 1 / (z . (IA + IB) z), a mantissa, and its shift: x angular velocity -> impulse (e_P); a
					   // ball's on its swing axis; a rope's on its line (x velocity) [on the normal]
	int32_t shAx;
	int32_t maxImpulse; // the motor's cap over a substep, e_P
	int32_t angle;		// the hinge's angle at the last solve, Q2.29 (the host's read) [the spring's zero, Q8.24]

	// carried from tick to tick (Box3D's warm starting), at e_P
	int32_t eP; // the impulses' exponent (0: none yet)
	lpkV3 linearImpulse;  // [the spring, along and across; the stop's lowerImpulse]
	lpkV3 angularImpulse; // a weld's; a ball motor's [the substep's own (lpkWheelReact): the impulses on A, S]
	int32_t perpX;		  // a hinge's axis block [x, y and upperImpulse z: what a dynamic ground was given, R]
	int32_t perpY;
	int32_t motorImpulse; // [the reaction's most: the chassis's speed at the contact + LP_WHEEL_KICK, Q9.22]
	int32_t lowerImpulse;
	int32_t upperImpulse; // (a ball's cone, a rope's length)
};

// The joints' softness (Box3D's constraint hertz 60, at most a quarter of 1/h, damping ratio 2: b3PrepareJoint)
LPK_STRUCT( lpkJointParams )
{
	int32_t invH;		  // substeps a second, Q23.8
	int32_t h;			  // the substep, Q0.32
	int32_t biasRate;	  // Q8.24
	int32_t massScale;	  // Q1.30
	int32_t impulseScale; // Q1.30
	int32_t share;		  // a substep's share of the tick, 1 / substeps, Q1.30 (a wheel's reaction cap a substep)
};

// The joint kernels' buffers: the list is of joints (all the tick's for prepare, a colour's for the others)
LPK_ARGS_BEGIN( lpkJointArgs )
LPK_RO( lpkJointParams, params, 0 )
LPK_RO( uint32_t, list, 1 )
LPK_RW( lpkJoint, joints, 2 )
LPK_RW( lpkBodyState, bodies, 3 )
LPK_RO( lpkBodyMass, masses, 4 )
LPK_RO( lpkPose, poses, 5 )
LPK_RO( lpkBodyState, copies, 6 ) // by body: a copied body's state at its colour's start
LPK_RW( lpkGather, gathers, 7 )	  // by row: a joint's at its gather index
LPK_ARGS_END( lpkJointArgs )

#if !defined( __SLANG__ )
uint32_t lpkPrepareJoints( const lpkJointArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkWarmStartJoints( const lpkJointArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkPushJoints( const lpkJointArgs* args, uint32_t begin, uint32_t end );	// Box3D's solve with the bias
uint32_t lpkRelaxJoints( const lpkJointArgs* args, uint32_t begin, uint32_t end ); // and without
#endif

#endif
