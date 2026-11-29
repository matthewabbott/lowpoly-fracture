// SPDX-License-Identifier: MIT
// A service of the Box3D backend that the engine does not use and that a physics backend need not provide, so it is
// not in phys.h: the GJK distance. Welds come from the exact weld test (xpoly.h); the weld census (check/wcensus.h)
// measures them against this, and a test checks Box3D's own (extern/box3d/PATCHES.md). Nothing under src/, scenes/ or
// app/ may include it (the build's scan of includes, src/CMakeLists.txt). Implemented in phys_box3d.c.

#pragma once

#include "phys.h"

// GJK distance between two convex point sets (at most LP_PHYS_MAX_POINTS each) in one frame
float lpPhys_HullDistance( const lpVec3* a, int countA, const lpVec3* b, int countB );
