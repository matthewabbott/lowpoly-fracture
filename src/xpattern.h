// SPDX-License-Identifier: MIT
// The exact fracture patterns (milestone 11a, C5): what lpFracture_RunJob cuts a piece with when the piece has its
// exact form (lpShape's planes and triples). Every cut is an exact clip (xpoly.h) by a canonical integer plane from one
// of geom.h's constructors, so the cells tile their parent exactly, a face two cells share lies on one plane and its
// negation, and the vertices they share are the same points (and round to the same floats). Cells come out in the
// body frame with their exact form.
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
// What stays in floats, and why: the draws (sites, wedge angles, ring radii, tilts, chip planes) and the masonry plan
// are choices, not geometry: any deterministic choice will do, and each is rounded to the grid before it cuts. The
// fates of cells (volumes and centroids against thresholds) are read from the cells' canonical floats, which every
// machine has bit for bit.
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

// As lpFracture, for a job with its exact form (job->exact): the cells in the body frame and their sites. input is the
// job's with its parent set. *xcells: the exact cells of a Voronoi pattern (in work, in the cells' order), else NULL.
int lpXFracture( const lpFractureJob* job, const lpFractureInput* input, lpFractureWork* work, lpShape** cells, int* cellSites,
				 int capacity, lpFractureStats* stats, lpXPoly** xcells );

// As lpChipCell, for a cell with its exact form: the same draws, each plane through the grid point nearest the float
// one's point under the chip's centroid, with a snapped normal, or about the snapped axis when grain is given (NULL:
// none). The chips tile the cell exactly.
int lpXChipCell( const lpShape* cell, int splits, lpVec3 grainAxis, const int8_t* grain, uint8_t material, float minVolume,
				 lpRandom* rng, lpShape** chips, int capacity, lpFractureStats* stats );
