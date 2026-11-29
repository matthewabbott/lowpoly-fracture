// SPDX-License-Identifier: MIT
// The exact Voronoi stage (the impact and grain patterns), from a job's input and its exact parent in the object frame:
// - the float sites (lpFracture_VoronoiSites) rounded to the grid, de-duplicated, kept only strictly inside the parent;
// - each cell the parent clipped by its bisectors (tagged with the neighbour's site), neighbours nearest first by exact
//   int64 distance (index on ties), stopping once the next bisector lies beyond the cell's reach (the farthest vertex
//   from the site, from the doubles, plus a whole grid unit);
// - each cell's shape from its rounded vertices; then slivers absorbed: a cell beyond the damage radius and smaller
//   than absorbVolume loses its site, and the cells are made again (up to three passes).
// A grain job cuts by the metric of the piece's snapped axis and the material's stretch (lpIMetric_MakeAxis): sites on
// its lattice, its bisectors, neighbours nearest by its length; the cells are that metric's Voronoi cells.

#pragma once

#include "fracture.h"
#include "xpoly.h"

typedef struct lpXVoronoiStats
{
	int sitesDrawn; // as lpFractureStats's
	int siteDraws;
	int siteGiveUps;
	int siteDuplicates;
	int sitesOutside;
	int sitesUnbisected;
	int planeRejects;
	int partitionsDiscarded;
	int metricRejects;	// grain jobs whose stretch the metric refused (past 11.3): cut with plain bisectors
	int sliversAbsorbed;
	int cellsEmpty;	  // never, for a site strictly inside
	int cellsDropped; // a shape refused (a float volume not positive)
	lpXClipStats clip;
} lpXVoronoiStats;

// The stage's room, about 1.9 MB: once per job or thread
typedef struct lpXVoronoiWork
{
	lpXWork clip;
	lpXCell parent;				 // the parent as a cell, its vertices the pool's base
	lpXPoly cells[LP_MAX_SITES]; // the exact cells the stage returned, in its order
	int32_t sites[LP_MAX_SITES][3];
	lpVec3 rounded[LP_XPOLY_MAX_VERTICES];
	lpPoly poly;
} lpXVoronoiWork;

// Writes up to `capacity` shapes (the caller's, in the object frame) and their sites; returns the count (0 with fewer
// than two sites). origin: the job's centre in the object frame; grain: the snapped axis (NULL: plain bisectors).
int lpXVoronoi_Run( const lpXPoly* parent, const lpFractureInput* input, lpVec3 origin, const int8_t* grain,
					lpXVoronoiWork* work, lpShape** cells, int* cellSites, int capacity, lpXVoronoiStats* stats );
