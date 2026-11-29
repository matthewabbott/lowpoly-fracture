// SPDX-License-Identifier: MIT
// The keeper merge: lpFracture_RunJob merges the Voronoi patterns' keepers with it. Touching cells that stay on the
// piece merge while the convex hull of their union stays within (1 + slack) of the volume the cells really had: fewer,
// chunkier pieces for the same look. The hull spills into neighbouring cells' space by at most the slack, and never
// over the centroid of a cell of another class (the ejecta) or over the impact point itself, so knocked-out notches
// stay open and a snapped beam stays snapped. Cells are exact polyhedra in the object frame (xpoly.h).
//
// A pair: the exact hull (xhull.h) of the grid points nearest the two cells' vertices decides: its volume against the
// allowance, and no keep-out point strictly inside it (both on the hull's triangulation, its faces made only for a pair
// taken). The merged piece is then
// - the cells' faces whose planes hold the other cell (every vertex inside or on, exactly): the union's own faces,
//   which keep their tag and material by provenance; a face between the two never holds the other;
// - and bridges for the hull's facets that no such face explains. A facet is explained when one face's plane holds a
//   vertex nearest each of its corners, or when every corner lies within LP_XPART_FLAT grid units of one face's plane.
//   The facets left join where near-coplanar (lpGeomHull_MergeFlat), and each group is one bridge: its area-weighted
//   normal snapped (k = 23), its offset the least integer that holds every vertex of both cells (lpIPlane_MakeSupport).
//   Bridges are cut faces of the interior material.
// The piece holds both cells exactly, by construction: every plane holds every vertex of both. It is the intersection
// of those half-spaces (lpXPoly_FromPlanes); past xpoly's limits the merge is refused (counted). A bridge misses the
// cells' vertices by a fraction of a unit, so where it meets kept faces the vertex splits into a cluster, as authored
// parts' do. The clusters compound over generations, so a merge whose piece would have more than LP_MERGE_MAX_EDGES
// edges is refused too, and the two cells stay two pieces.

#pragma once

#include "fracture.h"
#include "xhull.h"

// The most edges (V + F - 2) a merged piece may have: what a physics hull holds (Box3D's 128), so that the merge never
// makes a piece that cannot have one (without it, pieces hit again generation after generation grow past it: lpf_bench
// --growth). The bound is on the pieces the merge makes: a cell cut from a piece at the bound has the cut's faces more
// and can pass it; its hull is asked the hull's own limit after its welds (whull.h).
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

// One pair, as above (allowedVolume in m^3, keep-out points on the grid): true with the merged piece in work->piece.
// gridA and gridB: each cell's vertices rounded to the grid (lpIVertex_RoundToGrid); orderA and orderB: each cell's
// points in the hull's order (lpGeom_SortPoints of its grid; NULL: sorted here). Counted into stats.
bool lpXMerge_PairSorted( const lpXPoly* a, const int32_t ( *gridA )[3], const uint8_t* orderA, const lpXPoly* b,
						  const int32_t ( *gridB )[3], const uint8_t* orderB, double allowedVolume,
						  const int32_t ( *keepOut )[3], int keepOutCount, uint8_t interiorMaterial, lpXMergeWork* work,
						  lpXMergeStats* stats );

// Merges the cells of class mergeClass as above: cells and their float shapes (each cell's rounded, lpXPoly_ToPoly:
// the same faces in the same order; for the pre-reject, the volumes and the keep-out centroids, and made again for
// each merged piece), sites and classes, compacted in place; returns the new count. Deterministic: pairs are tried in
// cell and face order. groupOf (NULL: not written): for each cell as it came in,
// the index of the cell it ended in.
int lpXMerge_Cells( lpXPoly* cells, lpShape** shapes, int* cellSites, uint8_t* classes, int count, uint8_t mergeClass,
					float slack, uint8_t interiorMaterial, lpVec3 impact, lpXMergeWork* work, int* groupOf,
					lpXMergeStats* stats );

// True if every vertex of inner is inside or on every face plane of outer (exactly)
bool lpXPoly_Contains( const lpXPoly* outer, const lpXPoly* inner );
