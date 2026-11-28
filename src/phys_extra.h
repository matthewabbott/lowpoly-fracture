// SPDX-License-Identifier: MIT
// Two services of the Box3D backend that the engine does not use (milestone 11a's C8) and that a physics backend need
// not provide, so they are not in phys.h: quickhull and the GJK distance. Hulls come from the pieces' own faces
// (whull.h) and welds from the exact weld test (xpoly.h). Tests and the bench include this header, to test Box3D's own
// (extern/box3d/PATCHES.md) and to measure ours against it; nothing under src/, scenes/ or app/ may (the build's scan
// of includes, src/CMakeLists.txt). Implemented in phys_box3d.c.

#pragma once

#include "phys.h"

// Quickhull. NULL on failure (degenerate, or more than maxVertices). Thread-safe.
lpPhysHull* lpPhys_CreateHull( const lpVec3* points, int count, int maxVertices );

// GJK distance between two convex point sets (at most LP_PHYS_MAX_POINTS each) in one frame
float lpPhys_HullDistance( const lpVec3* a, int countA, const lpVec3* b, int countB );
