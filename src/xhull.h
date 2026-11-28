// SPDX-License-Identifier: MIT
// Exact convex hulls of grid points, and authored parts made exact with them (milestone 11a, C3). Since C5 the engine
// uses both: authored parts are converted when their object is made (world.c), and fracture cells merge through the
// hull (xmerge.h).
//
// The hull (lpGeom_Hull). Points are int32 grid coordinates within the grid's range (geom.h). Every decision is the
// sign of an orientation, det[b - a; c - a; d - a], computed exactly; nothing is estimated. Incremental (beneath and
// beyond) over the points in a total order: duplicates dropped, a point strictly beyond some facet added, one on or
// inside the hull skipped; triangles that are exactly coplanar across an edge then merge into one face, and loop
// vertices where the boundary goes straight on (points on an edge or inside a face) are dropped, so the faces are the
// hull's true faces and its vertices its true corners. The output is a function of the set of points alone: the points
// are sorted first (x, then y, then z), the vertices come out in that order, the faces by their first edge, and each loop
// starts at its lowest vertex.
//
// The bit budget. For points within a span S on every axis (the largest coordinate less the smallest), the orientation
// is affine in each coordinate, so its largest magnitude over the box is at a corner, where each column of b - a,
// c - a, d - a has one sign (a coordinate of a at the box's low side makes its column >= 0, at the high side <= 0):
// up to the signs it is S times a 0/1 matrix, whose determinant is at most 2. So
//   a normal (b - a) x (c - a): each component a difference of two products of one sign  |n_i| <= S^2
//   n.(d - a): terms <= S^3, partial sums <= 2 S^3, the determinant itself              |det| <= 2 S^3
// int64 holds every step for S <= LP_HULL_SPAN64 = 1,664,510 u (25.4 m: 2 S^3 < 2^63); wider point sets take the
// int128 products (the grid's range gives S <= 2^24: normals below 2^48, determinants below 2^73). An offset n.p for a
// grid point p is below 3 2^71: int128. Every bound is reached (a = 0, b = (S, S, 0), c = (0, S, S), d = (S, 0, S)),
// and TestHullBudget checks the int64 path there against the int128 one.

#pragma once

#include "geom.h"
#include "xpoly.h"

#define LP_HULL_MAX_POINTS 128
#define LP_HULL_MAX_FACES ( 2 * LP_HULL_MAX_POINTS - 4 )
#define LP_HULL_MAX_INDICES ( 6 * LP_HULL_MAX_POINTS - 12 )
#define LP_HULL_SPAN64 1664510 // the widest span whose orientations fit int64

typedef enum lpHullKind
{
	lp_hullSolid,
	lp_hullFlat,	 // every point on one plane (three or more not on one line)
	lp_hullLine,	 // two points or more, all on one line
	lp_hullPoint,	 // one distinct point
	lp_hullEmpty,	 // no points
	lp_hullTooMany,	 // more than LP_HULL_MAX_POINTS points
	lp_hullOffGrid,	 // a point outside the grid's range
	lp_hullFailed,	 // an inconsistency (never: every test is exact; asserted)
} lpHullKind;

typedef struct lpHullFace
{
	int64_t n[3];	// outward, (b - a) x (c - a) of its loop's first corners a, b, c, not reduced: |n_i| <= S^2 < 2^48
	lpI128 d;		// n.p for every vertex p of the face: the hull is n.x <= d
	uint16_t first; // first index into the index array
	uint8_t count;	// its loop's vertex count
} lpHullFace;

typedef struct lpGeomHull
{
	lpHullKind kind;
	bool wide; // the points span more than LP_HULL_SPAN64 on some axis: orientations took int128
	int vertexCount;
	int faceCount;
	int indexCount;
	int32_t points[LP_HULL_MAX_POINTS][3]; // the vertices, sorted by x, then y, then z
	int source[LP_HULL_MAX_POINTS];		   // the lowest input index holding each
	lpHullFace faces[LP_HULL_MAX_FACES];   // sorted by their loops' first two vertices (an edge is in one face only)
	uint8_t indices[LP_HULL_MAX_INDICES];  // loops counter clockwise from outside, each from its lowest vertex
} lpGeomHull;

// The convex hull of count grid points (any order, repeats allowed). Writes hull->kind and returns it; vertices and
// faces are written for a solid hull only.
lpHullKind lpGeom_Hull( const int32_t ( *points )[3], int count, lpGeomHull* hull );

// ---- the hull in two steps (milestone 11a, C2b) ----
//
// lpGeom_Hull is a triangulation of the points (incremental, every decision an orientation) and then its faces (the
// triangles exactly coplanar across an edge joined, the corners found, everything sorted). The merge decides most pairs
// against it on the triangulation alone, whose volume and inside are the hull's (the triangles tile the faces, on their
// planes, facing out), and makes the faces only for the pairs it takes.

#define LP_HULL_MAX_TRIS LP_HULL_MAX_FACES // 2 V - 4 for the V points a triangulation can hold

typedef struct lpHullTri
{
	int64_t n[3];  // (v1 - v0) x (v2 - v0), outward
	uint8_t v[3];  // sorted point indices, counter clockwise from outside
	int16_t nb[3]; // the triangle across edge v[k] -> v[k + 1]
	bool alive;
	bool visible;
} lpHullTri;

// About 15 KB
typedef struct lpHullTriangulation
{
	lpHullKind kind;
	bool wide;	 // as lpGeomHull's
	int count;	 // the distinct points, sorted (x, then y, then z)
	int32_t p[LP_HULL_MAX_POINTS][3];
	int source[LP_HULL_MAX_POINTS]; // the lowest input index holding each
	lpHullTri tris[LP_HULL_MAX_TRIS];
	int triCount; // slots used so far (the dead ones are free)
	int16_t free[LP_HULL_MAX_TRIS];
	int freeCount;
	uint32_t mark[LP_HULL_MAX_TRIS]; // the insertion that last tested each slot
	uint32_t stamp;
	int16_t recent[LP_HULL_MAX_POINTS]; // the triangles the last insertion made
	int recentCount;
} lpHullTriangulation;

// The triangulation of a solid hull (writes t->kind and returns it: lp_hullSolid, or what lpGeom_Hull would return)
lpHullKind lpGeom_HullTriangulate( const int32_t ( *points )[3], int count, lpHullTriangulation* t );

// The hull's order of two grid points: by x, then y, then z (-1, 0 or 1)
static inline int lpGeom_ComparePoints( const int32_t a[3], const int32_t b[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		if ( a[i] != b[i] )
		{
			return a[i] < b[i] ? -1 : 1;
		}
	}
	return 0;
}

// The points' indices in the hull's order: by x, then y, then z, then index (count at most LP_HULL_MAX_POINTS)
void lpGeom_SortPoints( const int32_t ( *points )[3], int count, uint8_t* order );

// lpGeom_HullTriangulate for a caller that has that order already (the merge keeps each cell's and merges two): the
// same triangulation, slot for slot. The order is the caller's to get right (asserted).
lpHullKind lpGeom_HullTriangulateSorted( const int32_t ( *points )[3], int count, const uint8_t* order,
										 lpHullTriangulation* t );

// A solid triangulation's faces, vertices and loops: lpGeom_Hull's hull
lpHullKind lpGeom_HullFaces( const lpHullTriangulation* t, lpGeomHull* hull );

// lpGeomHull_Volume6 of its hull, exactly, from the triangles
lpI128 lpHullTriangulation_Volume6( const lpHullTriangulation* t );

// True when the grid point is strictly inside its hull: below every triangle's plane (the faces' planes)
bool lpHullTriangulation_HoldsStrictly( const lpHullTriangulation* t, const int32_t p[3] );

// Six times the hull's volume in cubic grid units, exactly (tetrahedra from its first vertex)
lpI128 lpGeomHull_Volume6( const lpGeomHull* hull );

// Face f's plane as an lpIPlane: its normal made primitive (gcd 1, so the plane is canonical) through its first
// corner. False when the normal does not fit (|n_i| > A): points less than about 4.4 cm apart always fit, as do faces on
// simple slopes.
bool lpGeomHull_FacePlane( const lpGeomHull* hull, int f, lpIPlane* plane );

// ---- near-coplanar faces ----
//
// Merged as the authoring path merges them, and the merge's bridges: adjacent faces, least deviation first (the largest
// distance of either's vertices from the other's plane; face indices on ties), join while the joined face's vertices
// fit in a slab `thickness` grid units thick normal to the area-weighted mean of their unit normals. Decisions in
// deterministic doubles from the exact integers (a design tolerance, not a topology decision).

typedef struct lpFlatCandidate
{
	double deviation;
	int16_t f, g;
} lpFlatCandidate;

typedef struct lpHullFlat
{
	int16_t group[LP_HULL_MAX_FACES];	   // the lowest face of each face's group
	int members[LP_HULL_MAX_FACES];		   // for a group's lowest face: its faces
	double normal[LP_HULL_MAX_FACES][3];   // and its normal: its own (exact) for one face, else the area-weighted sum
	uint64_t mask[LP_HULL_MAX_FACES][2];   // and its vertices, a bit per hull vertex
	int joins;							   // faces joined to another
	double widest;						   // the thickest slab joined (grid units)
	// Work
	int16_t owner[LP_HULL_MAX_POINTS * LP_HULL_MAX_POINTS]; // the face holding edge a -> b
	double unit[LP_HULL_MAX_FACES][3];
	double area[LP_HULL_MAX_FACES];
	uint64_t faceMask[LP_HULL_MAX_FACES][2];
	lpFlatCandidate candidates[LP_HULL_MAX_INDICES];
} lpHullFlat;

// Merges a solid hull's near-coplanar faces into flat (about 60 KB: keep it in a work struct). Only faces with
// eligible[f] join (NULL: all).
void lpGeomHull_MergeFlat( const lpGeomHull* hull, double thickness, const bool* eligible, lpHullFlat* flat );

// The orientation of d against the triangle a, b, c: the sign of det[b - a; c - a; d - a], positive when d is on the
// side the normal (b - a) x (c - a) points to. wide: in int128; otherwise in int64, which is exact for points within
// LP_HULL_SPAN64 of each other on every axis (the budget above)
int lpGeom_Orient( const int32_t a[3], const int32_t b[3], const int32_t c[3], const int32_t d[3], bool wide );

// ---- authored parts made exact ----
//
// A part authored as points (scenes' lpHull, lpPartDef.points) becomes an exact polyhedron at creation: the points
// rounded to the grid in the object frame, their exact hull, its near-coplanar faces merged, each face's plane made, and
// the polyhedron the intersection of those half-spaces (lpXPoly_FromPlanes). Boxes take lpXPoly_MakeBox's six snapped
// planes (always eight corners of three faces each).
//
// Near-coplanar faces. Authored points that are coplanar in float (a log's sides, a frustum's) come off the grid up to
// 0.87 u from their plane, so their exact hull splits such a face into facets a unit or two out of plane. Adjacent faces
// merge, those with the least deviation first, while the merged face's vertices fit in a slab LP_XPART_FLAT grid units
// thick (61 um; normal to the area-weighted mean of the faces' normals): the one tolerance of the authoring path.
//
// Planes. A face that merged nothing and whose primitive normal fits an lpIPlane keeps its exact plane: every vertex of
// it stays on it, exactly. Any other face is snapped (lpIPlane_MakeSnappedD at LP_XPOLY_SNAP_BITS) through one of its
// vertices, its anchor, which stays on it exactly; its other vertices move off by up to 8.4e-8 times their distance
// from the anchor (a fraction of a micrometre), or up to the slab for a merged face. Three planes always meet in one
// point, but four or more meet in one only if each passes through it: a hull vertex of d >= 4 faces becomes a cluster of
// up to d - 2 vertices a tiny distance apart unless every snapped face through it is anchored there. Anchors are chosen
// for that, as a weighted independent set (a face has one anchor, so two vertices on one snapped face cannot both keep):
// greedily, the vertex saving the most (d - 3) per vertex it blocks first, the lowest index on ties; a face left over is
// anchored at its vertex of most faces. The clusters left are counted. A triangulated hull (a rock, a canopy: random
// points) keeps few: about one vertex in four, so its exact form has about twice Box3D's vertices. A cluster's spread is
// about the snap's 8.4e-8 times the face's size over the angle between its nearly parallel faces (TestAuthoredHulls:
// up to 9 u on the scenes' 35 cm rocks); prisms, frustums and boxes have three faces a corner and none.

#define LP_XPART_FLAT 4.0 // grid units: the slab near-coplanar faces merge within

typedef struct lpXPartStats
{
	int parts;
	int boxes;
	int failures;		// parts that made no polyhedron (counted, as lpCreateObject skips them)
	int hullFaces;		// the exact hulls' faces
	int hullVertices;
	int merged;			// faces merged into a near-coplanar neighbour
	double widestSlab;	// the thickest merged face's slab (grid units)
	int exactPlanes;	// faces on their exact plane
	int snappedPlanes;	// faces snapped through an anchor
	int lostFaces;		// faces whose plane did not bound the polyhedron
	int corners4;		// hull vertices of four faces or more
	int kept4;			// of those, every face through it: one vertex
	int clusters;		// hull vertices that became several
	int clusterVertices; // the vertices they became
	double widestCluster; // the largest distance between two vertices of one cluster (grid units)
	int stray;			// vertices of the polyhedron at no hull vertex (topology the snap changed)
	double shortestEdge;  // grid units, of any part (0: none yet): inside a cluster, a tiny fraction of a unit
	double shortestSpan;  // the shortest edge between vertices at two different hull vertices
} lpXPartStats;

// The points (object frame, metres) made exact as above, with material on every face and LP_TAG_EXTERIOR. Counted into
// stats (NULL: not counted). lp_xEmpty also for points that make no solid (flat, a line, a point); lp_xBadPlane for a
// point off the grid; lp_xOverflow for more than LP_HULL_MAX_POINTS points or a polyhedron past xpoly's limits.
lpXBuild lpXPoly_FromPoints( const lpVec3* points, int count, uint8_t material, lpXPoly* out, lpXWork* work,
							 lpXPartStats* stats );

// A part as lpCreateObject makes it: a box by lpXPoly_MakeBox, points by lpXPoly_FromPoints
lpXBuild lpXPoly_FromPart( const lpPartDef* part, lpXPoly* out, lpXWork* work, lpXPartStats* stats );

// The polyhedron of a hull's exact faces, when every face's primitive normal fits an lpIPlane (points less than about
// 4.4 cm apart always do; so do faces on simple slopes): lp_xBadPlane otherwise. Its vertices are the hull's, exactly.
lpXBuild lpXPoly_FromHull( const lpGeomHull* hull, lpXPoly* out, lpXWork* work );
