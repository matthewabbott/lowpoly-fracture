// SPDX-License-Identifier: MIT
// Services of the Box3D backend that the engine does not use and that a physics backend need not provide, so they are
// not in phys.h: the GJK distance, the bench's step profile and contact visit, and contact recycling's switch. Welds
// come from the exact weld test (xpoly.h); the weld census (check/wcensus.h) measures them against the GJK distance,
// and a test checks Box3D's own (extern/box3d/PATCHES.md). The profile and the contact visit serve lpf_bench's debris
// measurements (bench/debris.c). Nothing under src/, scenes/ or app/ may include it (the build's scan of includes,
// src/CMakeLists.txt). Implemented in phys_box3d.c, lpPhys_IntegerWorld in phys.c.

#pragma once

#include "phys.h"

// GJK distance between two convex point sets (at most LP_PHYS_MAX_POINTS each) in one frame
float lpPhys_HullDistance( const lpVec3* a, int countA, const lpVec3* b, int countB );

// Box3D's hulls of two point sets in one frame (b3CreateHull) collided by b3CollideHulls: the manifold's least
// separation (negative: overlap), FLT_MAX with no manifold; NAN when either hull drops a point (not that point set)
float lpPhys_HullSeparation( const lpVec3* a, int countA, const lpVec3* b, int countB );

// Where the last step's time went inside the engine, ms (wall clock, never read by the simulation), and its sizes
typedef struct lpPhysProfile
{
	float step, pairs, collide, solve, constraints, sleepIslands; // the step; broadphase; narrowphase; the solver
	int bodies, islands;
} lpPhysProfile;
lpPhysProfile lpPhys_GetProfile( const lpPhys* p );

// Every touching contact, once, in no particular order (counts, never acted on): its pieces (-1 for a shape that is
// none), whether each side's body is static, its manifold points, and a hull pair's reference feature (Box3D's SAT
// cache: 2 face A, 3 face B, 4 an edge pair; else 0)
typedef void lpPhysContactVisitFcn( int pieceA, int pieceB, bool staticA, bool staticB, int points, int feature,
									void* context );
void lpPhys_VisitContacts( const lpPhys* p, lpPhysContactVisitFcn* fcn, void* context );

// Box3D's contact caches, both on by default: recycling (a contact moved less than its recycle distance keeps last
// step's manifold) and the warm start. Off for the m12 range gauge's equivalence with the integer core
// (test/test_iworld.c): its pairs are born on other ticks than Box3D's enlarged boxes make them, so recycling's phase
// differs (m12-integer-core.md §14), and one row's carried impulses meet another point order (§5)
void lpPhys_SetContactCaches( lpPhys* p, bool recycle, bool warmStart );

// The integer backend's core and a body's index in it, the body built first (phys_int.c, for row 2's tables in
// test/test_iphys.c: phys.h's reads against lpIw_Get*); NULL on Box3D
typedef struct lpIWorld lpIWorld;
lpIWorld* lpPhys_IntegerWorld( const lpPhys* p, lpPhysBody body, int* index );
