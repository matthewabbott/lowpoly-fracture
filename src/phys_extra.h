// SPDX-License-Identifier: MIT
// Services of the Box3D backend that the engine does not use and that a physics backend need not provide, so they are
// not in phys.h: the GJK distance, and the bench's step profile and contact visit. Welds come from the exact weld test
// (xpoly.h); the weld census (check/wcensus.h) measures them against the GJK distance, and a test checks Box3D's own
// (extern/box3d/PATCHES.md). The profile and the contact visit serve lpf_bench's debris measurements (bench/debris.c).
// Nothing under src/, scenes/ or app/ may include it (the build's scan of includes, src/CMakeLists.txt). Implemented in
// phys_box3d.c.

#pragma once

#include "phys.h"

// GJK distance between two convex point sets (at most LP_PHYS_MAX_POINTS each) in one frame
float lpPhys_HullDistance( const lpVec3* a, int countA, const lpVec3* b, int countB );

// Where the last step's time went inside the engine, ms (wall clock, never read by the simulation), and its sizes
typedef struct lpPhysProfile
{
	float step, pairs, collide, solve, constraints, sleepIslands; // the step; broadphase; narrowphase; the solver
	int bodies, islands;
} lpPhysProfile;
lpPhysProfile lpPhys_GetProfile( const lpPhys* p );

// Every touching contact, once, in no particular order (counts, never acted on): its pieces (-1 for a shape that is
// none), whether each side's body is static, and its manifold points
typedef void lpPhysContactVisitFcn( int pieceA, int pieceB, bool staticA, bool staticB, int points, void* context );
void lpPhys_VisitContacts( const lpPhys* p, lpPhysContactVisitFcn* fcn, void* context );
