// SPDX-License-Identifier: MIT
// The keeper merge of the Voronoi patterns' keepers: touching cells that stay on the piece merge while the convex hull
// of their union stays within (1 + slack) of their volume: fewer, chunkier pieces for the same look. The hull never
// covers the centroid of a cell of another class (the ejecta) or the impact point, so knocked-out notches stay open
// and a snapped beam stays snapped. Cells are exact polyhedra in the object frame (xpoly.h).
//
// A pair: the exact hull (xhull.h) of the grid points nearest the two cells' vertices decides (its volume against the
// allowance, no keep-out point strictly inside), on its triangulation; faces are made only for a pair taken. The
// merged piece is then
// - the cells' faces whose planes hold the other cell exactly: the union's own faces, keeping tag and material;
// - and bridges for the hull's facets no such face explains (one face's plane holds a vertex nearest each corner, or
//   every corner lies within LP_XPART_FLAT units of it). The rest join where near-coplanar, each group one bridge: its
//   area-weighted normal snapped, its offset the least that holds every vertex of both (lpIPlane_MakeSupport), a cut
//   face of the interior material.
// Every plane holds every vertex of both, so the piece (lpXPoly_FromPlanes of them) holds both cells exactly. A bridge
// misses the vertices by a fraction of a unit, so where it meets kept faces the vertex splits into a cluster; clusters
// compound over generations, so a piece past LP_MERGE_MAX_EDGES edges (or xpoly's limits) is refused and stays two.

#pragma once

#include "fracture.h"
#include "xhull.h"

// The most edges (V + F - 2) a merged piece may have: what a physics hull holds (Box3D's 128), so pieces hit again
// generation after generation do not grow past it (lpf_bench --growth). A cell cut from a piece at the bound can pass
// it; its hull is held to the hull's own limit after its welds (whull.h).
#define LP_MERGE_MAX_EDGES 128

typedef struct lpXMergeStats
{
	int jobs;
	int tried;
	int tooBig;		 // more than LP_HULL_MAX_POINTS vertices between the two (a hull's limit)
	int prerejected; // a float lower bound on the hull's volume shows it too big (a filter)
	int hulls;		 // exact hulls taken
	int flat;		 // the grid points of both lie on one plane (never for cells with volume; counted)
	int tooFull;	 // the hull's volume past the allowance
	int keptOut;	 // a keep-out point strictly inside the hull
	int overflows;	 // the piece past xpoly's limits
	int tooManyEdges; // the piece past LP_MERGE_MAX_EDGES
	int unbounded;	 // the planes left the piece unbounded (never: counted)
	int accepted;
	int planesKept;	 // the cells' faces whose planes hold both, over the accepted merges
	int bridges;	 // bridge faces of the accepted pieces
	int64_t faces, vertices; // of the accepted pieces
	int maxFaces, maxVertices;
	double maxExcess; // the largest of an accepted piece's volume over its hull's, less one (the bridges' slack)
	bool measure; // maxExcess too (a precise volume per accepted piece)
} lpXMergeStats;

// Room for a job's merge, about 2.4 MB: allocate it once
typedef struct lpXMergeWork
{
	lpHullTriangulation triangulation; // the decision's (faces only for the pairs taken)
	lpGeomHull hull;
	lpHullFlat flat;
	lpXWork clip; // lpXPoly_FromPlanes's pool and cells
	lpXPoly piece;
	int32_t points[LP_HULL_MAX_POINTS][3];
	lpIVertex vertices[LP_HULL_MAX_POINTS];
	int32_t grid[LP_MAX_SITES][LP_XPOLY_MAX_VERTICES][3]; // each cell's vertices to the grid, made when it changes
	uint8_t order[LP_MAX_SITES][LP_XPOLY_MAX_VERTICES]; // and their order for the hull (lpGeom_SortPoints), with them
	bool gridValid[LP_MAX_SITES];
	float area[LP_MAX_SITES][LP_XPOLY_MAX_FACES]; // each cell's face areas (the pre-reject's), made when it changes
	bool areaValid[LP_MAX_SITES];
	uint16_t refused[LP_MAX_SITES][LP_MAX_SITES][2]; // [low][high]: the two cells' states when the hull refused the pair
	lpVec3 rounded[LP_XPOLY_MAX_VERTICES];
	lpPoly poly;
} lpXMergeWork;

// What a pair's merge came to: taken, or why not. The hull's own refusals (flat, too full, a keep-out point inside)
// hold while both cells stay as they are; the others are the limits of the points and of the piece.
typedef enum lpXMergeResult
{
	lp_xMergeTaken,
	lp_xMergeTooBig,	   // more than LP_HULL_MAX_POINTS vertices between the two
	lp_xMergeFlat,		   // the grid points of both lie on one plane
	lp_xMergeTooFull,	   // the hull's volume past the allowance
	lp_xMergeKeptOut,	   // a keep-out point strictly inside the hull
	lp_xMergeOverflow,	   // the piece past xpoly's limits
	lp_xMergeUnbounded,	   // the planes left the piece unbounded (never)
	lp_xMergeTooManyEdges, // the piece past LP_MERGE_MAX_EDGES
} lpXMergeResult;

// One pair (allowedVolume in m^3, keep-out points on the grid): lp_xMergeTaken with the merged piece in work->piece,
// else why not (counted into stats too). gridA and gridB: each cell's vertices rounded to the grid; orderA and orderB:
// their lpGeom_SortPoints (NULL: sorted here).
lpXMergeResult lpXMerge_PairSorted( const lpXPoly* a, const int32_t ( *gridA )[3], const uint8_t* orderA,
						  const lpXPoly* b, const int32_t ( *gridB )[3], const uint8_t* orderB,
						  double allowedVolume, const int32_t ( *keepOut )[3], int keepOutCount,
						  uint8_t interiorMaterial, lpXMergeWork* work, lpXMergeStats* stats );

// Merges the cells of class mergeClass: cells, their float shapes (the same faces in the same order), sites and classes
// compacted in place; returns the new count. Pairs are tried in cell and face order. groupOf (or NULL): for each cell
// as it came in, the cell it ended in.
int lpXMerge_Cells( lpXPoly* cells, lpShape** shapes, int* cellSites, uint8_t* classes, int count, uint8_t mergeClass,
					float slack, uint8_t interiorMaterial, lpVec3 impact, lpXMergeWork* work, int* groupOf,
					lpXMergeStats* stats );

// True if every vertex of inner is inside or on every face plane of outer (exactly)
bool lpXPoly_Contains( const lpXPoly* outer, const lpXPoly* inner );
