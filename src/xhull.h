// SPDX-License-Identifier: MIT
// Exact convex hulls of grid points, and authored parts made exact with them when their object is made (world.c);
// fracture cells merge through the hull (xmerge.h).
//
// The hull (lpGeom_Hull). Points are int32 grid coordinates within the grid's range (geom.h). Every decision is the
// sign of an orientation, det[b - a; c - a; d - a], computed exactly; nothing is estimated. Incremental (beneath and
// beyond) over the points sorted (x, then y, then z): a point strictly beyond some facet is added, one on or inside
// skipped; triangles exactly coplanar across an edge merge into one face and points on an edge or inside a face are
// dropped, so the faces are the hull's true faces and its vertices its true corners. The output is a function of the
// set of points alone: vertices sorted, faces by their first edge, each loop from its lowest vertex.
//
// The bit budget. For points within a span S on every axis (the largest coordinate less the smallest), the orientation
// is affine in each coordinate, so its largest magnitude over the box is at a corner, where each column of b - a,
// c - a, d - a has one sign (a coordinate of a at the box's low side makes its column >= 0, at the high side <= 0):
// up to the signs it is S times a 0/1 matrix, whose determinant is at most 2. So
//   a normal (b - a) x (c - a): each component a difference of two products of one sign  |n_i| <= S^2
//   n.(d - a): terms <= S^3, partial sums <= 2 S^3, the determinant itself              |det| <= 2 S^3
// int64 holds every step for S <= LP_HULL_SPAN64 = 1,664,510 u (25.4 m: 2 S^3 < 2^63); wider point sets take the
// int128 products (the grid's range gives S <= 2^24: normals below 2^48, determinants below 2^73). An offset n.p for a
// grid point p is below 3 2^71: int128. Every bound is reached (a = 0, b = (S, S, 0), c = (0, S, S), d = (S, 0, S)):
// the static assert below pins 2 S^3 < 2^63 <= 2 (S + 1)^3, and TestHullFuzz checks the int64 path at that pattern
// against the int128 one.

#pragma once

#include "geom.h"
#include "xpoly.h"

#define LP_HULL_MAX_POINTS 128
#define LP_HULL_MAX_FACES ( 2 * LP_HULL_MAX_POINTS - 4 )
#define LP_HULL_MAX_INDICES ( 6 * LP_HULL_MAX_POINTS - 12 )
#define LP_HULL_SPAN64 1664510 // the widest span whose orientations fit int64
_Static_assert( 2ull * LP_HULL_SPAN64 * LP_HULL_SPAN64 * LP_HULL_SPAN64 < ( 1ull << 63 ) &&
					2ull * ( LP_HULL_SPAN64 + 1 ) * ( LP_HULL_SPAN64 + 1 ) * ( LP_HULL_SPAN64 + 1 ) >= ( 1ull << 63 ),
				"LP_HULL_SPAN64 is the widest span S with 2 S^3 < 2^63" );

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

// ---- the hull in two steps ----
//
// lpGeom_Hull is a triangulation of the points and then its faces. The merge decides most pairs on the triangulation
// alone, whose volume and inside are the hull's, and makes the faces only for the pairs it takes.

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

// lpGeom_HullTriangulate for a caller that has that order already: the same triangulation, slot for slot (asserted)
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
// For the authoring path and the merge's bridges: adjacent faces, least deviation first (face indices on ties), join
// while the joined face's vertices fit in a slab `thickness` grid units thick normal to their area-weighted mean
// normal. Deterministic doubles from the exact integers: a design tolerance, not a topology decision.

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
// A part authored as points becomes an exact polyhedron at creation: the points rounded to the grid in the object
// frame, their exact hull, its near-coplanar faces merged, each face's plane made, and the intersection of those
// half-spaces. Boxes take lpXPoly_MakeBox's six snapped planes.
//
// Near-coplanar faces: points coplanar in float (a log's sides) come off the grid up to 0.87 u from their plane, so
// the exact hull splits such a face into facets; they merge within a slab LP_XPART_FLAT units thick, the one tolerance
// of the authoring path.
//
// Planes: a face that merged nothing and whose primitive normal fits keeps its exact plane; any other is snapped
// (LP_XPOLY_SNAP_BITS) through one of its vertices, its anchor. Four or more planes meet in one point only if each
// passes through it, so a hull vertex of d >= 4 faces becomes a cluster of up to d - 2 vertices unless every snapped
// face through it is anchored there. Anchors are chosen greedily as a weighted independent set: the vertex saving the
// most (d - 3) per vertex it blocks first, the lowest index on ties; a face left over is anchored at its vertex of
// most faces.

#define LP_XPART_FLAT 4.0 // grid units: the slab near-coplanar faces merge within

// The points (object frame, metres) made exact as above, material on every face. lp_xEmpty for points that make no
// solid, lp_xBadPlane for a point off the grid, lp_xOverflow past LP_HULL_MAX_POINTS or xpoly's limits.
lpXBuild lpXPoly_FromPoints( const lpVec3* points, int count, uint8_t material, lpXPoly* out, lpXWork* work );

// A part as lpCreateObject makes it: a box by lpXPoly_MakeBox, points by lpXPoly_FromPoints
lpXBuild lpXPoly_FromPart( const lpPartDef* part, lpXPoly* out, lpXWork* work );

// The polyhedron of a hull's exact faces, its vertices the hull's; lp_xBadPlane when a face's normal does not fit
lpXBuild lpXPoly_FromHull( const lpGeomHull* hull, lpXPoly* out, lpXWork* work );
