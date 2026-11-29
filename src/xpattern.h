// SPDX-License-Identifier: MIT
// The fracture patterns, cut on a piece's exact form: every cut is an exact clip by a plane from one of geom.h's
// constructors, so the cells tile their parent exactly, a face two cells share lies on one plane and its negation, and
// shared vertices are the same points (and round to the same floats). Cells come out in the body frame.
//
// What is exact, pattern by pattern:
// - impact and grain: the exact Voronoi stage (xvoronoi.h): bisectors of grid sites (constructor a), or the grain's
//   metric bisectors of lattice sites (b);
// - masonry: the plan's joints as planes with a snapped normal through a grid point on the joint (c): the bed joints
//   level, the head joints across the run. The plan itself is fracture.c's, untouched (lpMasonryPlan_Make);
// - radial: the wedges' sides are planes about the piece's snapped axis through the grid point nearest the impact (d),
//   so they all meet in one line exactly; the rings have a snapped normal (c);
// - snap: one plane with a snapped normal through the grid point nearest the overloaded point (c);
// - chips: planes with a snapped normal (c), or about the snapped axis (d) for wood and glass.
// What stays in floats: the draws and the masonry plan are choices, not geometry (any deterministic choice will do, and
// each is rounded to the grid before it cuts); the cells' fates are read from their canonical floats.
#pragma once

#include "fracture.h"
#include "xmerge.h"
#include "xvoronoi.h"

enum
{
	lp_xpatternPolys = 8
};

struct lpFractureWork
{
	lpXVoronoiWork voronoi; // its cells are the Voronoi pattern's, kept for the merge
	lpXMergeWork merge;
	lpXPoly parent;					// the job's piece
	lpXPoly polys[lp_xpatternPolys]; // what the other patterns cut in
};

// Splits the job's piece by its pattern (or one tilted cut for a snap): writes up to `capacity` cells (the caller's)
// and their sites (LP_SITE_NONE and the rest for patterns without), returns the count (0: the piece does not split).
// *xcells: a Voronoi pattern's exact cells (in work), else NULL.
int lpXFracture( const lpFractureJob* job, const lpFractureInput* input, lpFractureWork* work, lpShape** cells, int* cellSites,
				 int capacity, lpFractureStats* stats, lpXPoly** xcells );

// Splits a small ejecta cell into up to 1 + splits chips by random planes near its centroid (a dirtier spray than the
// Voronoi budget gives), each snapped, or about the snapped axis when grain is given (NULL: none) so wood chips stay
// splinters. No chip is left smaller than minVolume. Writes the chips (the caller's) and returns their count; 0: whole.
int lpXChipCell( const lpShape* cell, int splits, lpVec3 grainAxis, const int8_t* grain, uint8_t material, float minVolume,
				 lpRandom* rng, lpShape** chips, int capacity, lpFractureStats* stats );
