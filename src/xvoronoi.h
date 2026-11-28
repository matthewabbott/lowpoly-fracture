// SPDX-License-Identifier: MIT
// The exact Voronoi stage (milestone 11a): the engine's impact and grain patterns, through xpattern.h. From a fracture
// job's input and its exact parent (in the object frame):
// - the sites drawn in floats (lpFracture_VoronoiSites, fracture.h) rounded to the grid, de-duplicated, and kept only
//   strictly inside the parent (exactly, in int64);
// - each cell the parent clipped exactly by its bisectors (lpIPlane_MakeBisector, tagged with the neighbour's site),
//   neighbours nearest first by exact int64 distance (index on ties), with an exact early out: the next bisector is
//   skipped, and the rest with it, once it lies beyond the cell's reach, which is the largest distance from the site
//   to a vertex (from the doubles, within 2^-50) plus a whole grid unit of margin;
// - each cell's vertices rounded to floats, its mass in doubles from them, and its shape from those; then slivers
//   absorbed: a cell beyond the damage radius and smaller than the input's absorbVolume loses its site, and the cells
//   are made again (up to three passes).
// A grain job (C5) takes the piece's snapped axis: the metric is made from it and the material's stretch
// (lpIMetric_MakeAxis), its lattice sized for the parent; the sites, unsquashed, go to the lattice's nearest points, the
// bisectors are the metric's, and neighbours are taken nearest first by its length (exact, in lattice steps), with the
// early out in it too. The cells are the metric's Voronoi cells of those sites: the axis and the stretch are quantised.
// The shapes carry their exact form (lpShape_CreateExactFrom).

#pragma once

#include "fracture.h"
#include "xpoly.h"

typedef struct lpXVoronoiStats
{
	int jobs;
	int sitesDrawn;		// the float draws (the first pass)
	int siteDraws;		// the draws they took, and the loops that gave up (lpFractureStats)
	int siteGiveUps;
	int siteDuplicates; // rounded onto an earlier site
	int sitesOutside;	// not strictly inside the exact parent
	int sitesUnbisected; // dropped for a bisector with an earlier site that cannot be made (a piece longer than 128 m)
	int planeRejects;	// bisectors the constructor refused all the same (never), and the partitions not used for one
	int partitionsDiscarded; // or for a clip out of room: the piece stays whole
	int metricRejects;	// grain jobs whose stretch the metric refused (past 11.3): cut with plain bisectors
	int sliversAbsorbed;
	int cellsEmpty;	  // never, for a site strictly inside
	int cellsDropped; // a shape refused (a float volume not positive)
	int cells;		  // what the stage returned
	int maxFaces;
	int maxVertices;
	int faceBins[LP_CELL_BINS];
	int vertexBins[LP_CELL_BINS];
	lpXClipStats clip;
	int poolMoves; // lpXPool_Reserve's (C2b; never on the recorded jobs)

	// The phases (when profile is set; timers per cell): sites (draw, rounding, sorts), clips, rounding to floats, mass
	// and shape
	bool profile;
	double sitesMs;
	double clipMs;
	double roundMs;
	double shapeMs;
} lpXVoronoiStats;

// The stage's room, about 1.9 MB: allocate it once per job (or thread). Each cell is clipped as an lpXCell in the pool,
// whose base is the parent's vertices (milestone 11a, C2b), and made a polyhedron once.
typedef struct lpXVoronoiWork
{
	lpXWork clip;
	lpXCell parent;				 // the parent as a cell, its vertices the pool's base
	lpXPoly cells[LP_MAX_SITES]; // the exact cells the stage returned, in its order
	int32_t sites[LP_MAX_SITES][3];
	int siteCount;
	lpVec3 rounded[LP_XPOLY_MAX_VERTICES];
	lpPoly poly;
} lpXVoronoiWork;

// The Voronoi pattern: writes up to `capacity` shapes (caller owns them, in the object frame) and their sites, and
// returns the count (0 with fewer than two sites). origin: the job frame's origin in the object frame (the
// job's centre). grain: the piece's snapped axis for a grain job (NULL: plain bisectors). Counted into stats.
int lpXVoronoi_Run( const lpXPoly* parent, const lpFractureInput* input, lpVec3 origin, const int8_t* grain,
					lpXVoronoiWork* work, lpShape** cells, int* cellSites, int capacity, lpXVoronoiStats* stats );
