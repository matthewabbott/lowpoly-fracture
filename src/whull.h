// SPDX-License-Identifier: MIT
// A piece's physics hull from its own faces, without quickhull (milestone 11a, C6). Since C6b it is the engine's:
// lpShape_CreateHull, for every fracture cell that needs a hull and every authored part.
//
// An exact shape's floats carry clusters: where four or more of its planes pass within a fraction of a micrometre of
// one point, the polyhedron has several vertices there, joined by edges far shorter than anything physics can use (a
// quarter of them of length zero in floats). A hull made of the faces as they are would carry them into collision, and
// a cell could pass the physics engine's 128 edges on them alone. So the hull is made in two steps, each of them ours
// and a function of the shape alone (index order, constants of ours, no tolerance of the physics engine's):
//
// 1. Its own faces, welded (lp_hullPathFaces). Vertices are joined along loop edges shorter than LP_HULL_WELD (0.1 mm:
//    the render mesh's LP_FACET_WELD, a fiftieth of Box3D's linear slop), each class standing at its lowest vertex,
//    whose float it keeps: nothing is averaged, so the hull's vertices are vertices of the shape and their hull lies
//    inside it. Only the vertices of one corner are joined: the vertex that stands for a class must be within
//    LP_HULL_WELD_PLANE (10 um) of the plane of every face any member is on, and within LP_HULL_WELD_REACH weld widths
//    of every member. The faces keep their planes, so no face's plane is farther than 10 um from its own vertices
//    (contact clipping takes a face's plane and its polygon together), and an edge that is short because the shape is
//    thin there (a plate a tenth of a millimetre thick, a needle) is not welded. Loops drop repeated vertices, a face
//    left with fewer than three goes, and so does a vertex left on two faces only (it is on their edge). Then
//    lpPhys_CreateHullFromFaces: vertex order, face order and each face's first edge are ours. A welded hull whose
//    volume is not its shape's to LP_HULL_WELD_LOSS is not used: the faces as they are, then, clusters and all.
// 2. Fewer of its vertices (lp_hullPathReduced), when step 1 is refused (more than LP_PHYS_MAX_HULL_EDGES edges after
//    the weld, or a surface that does not close up: never seen within LP_MERGE_MAX_EDGES). The shape's vertices on a
//    grid of its own (the fracture grid's 15 um about the shape's lowest corner, made finer by a power of two while
//    the shape spans under 2^20 units of it, down to 59 nm: a shape near the thin limit is only six fracture units
//    wide), and of them: a starting simplex (the lowest vertex, the one farthest from it, the one farthest from their
//    line, the one farthest from their plane: solid whenever the shape is), the support points along the 26
//    directions of a cube's faces, edges and corners (so the shape's extents along them are kept), and then, one at a
//    time, the vertex farthest outside the hull of those chosen so far, while one is more than LP_HULL_WELD outside;
//    ties go to the lowest index. Their exact hull (xhull.h, lpGeom_HullTriangulate at every step), its near-coplanar
//    triangles joined into faces (lpGeomHull_MergeFlat, in a slab LP_HULL_WELD thick: grid points of one flat face
//    are never exactly coplanar), goes to lpPhys_CreateHullFromFaces.
//    The first LP_HULL_REDUCED_POINTS of that order always fit: a triangulated hull of V points has 3 V - 6 edges, 114
//    for 40, under the 128 the physics engine takes, whatever the points are. More are taken while the hull still
//    fits (LP_HULL_REDUCED_STEP at a time, the step halved on a refusal), so a cell usually keeps every vertex that is
//    more than the weld's width outside the others' hull.
//    The hull's vertices are grid points nearest vertices of the shape, so it is inside the shape to within half a
//    grid unit an axis (13 um on the fracture grid; the shape's own grid is that or finer), and no plane of it is
//    farther than the slab from its own vertices. It loses volume (counted: expected never), and it is slow (0.3 to
//    2 ms for a cell of 120 vertices).
//    Two guards, for shapes little thicker than the weld. Joined faces whose hull has not the exact hull's volume (to
//    LP_HULL_WELD_LOSS: a face joined one round the corner from it) are not used: the exact hull's own triangles,
//    then. And a reduced hull that loses more than LP_HULL_REDUCED_LOSS of the shape is made again from every vertex
//    that is outside at all, and whichever holds more is kept.
//    A fixed set of directions alone would not do: a low pyramid's apex (base 1 m, 1 cm high) is the extreme vertex
//    only within 1.1 degrees of its base's normal (its side faces' slope), and the 26 directions leave gaps of 18.8
//    degrees, so its support points are its base and their hull is flat. The greedy step always takes the apex.
//
// A doubling of the weld (0.2 mm, 0.4 mm, ...) with the faces rebuilt as in step 2 was measured as a middle step and
// dropped: on the 31 cells found that step 1 refuses it lost no volume that step 2 does not also keep to 1e-4, and it
// left out more (up to 2.8 mm against 0.25; docs/research/m11a-exact-fracture.md, "C6a").
//
// What gets no hull:
// - A thin shape (lpShape_IsThin, under 0.1 mm), by rule, as before.
// - Nothing else that was found. (Until Box3D summed a hull's volume in double, extern/box3d/PATCHES.md, it refused
//   needles past 4000 times as long as wide now and then, whoever built their faces; none since, up to 512,000 to 1.)
//   If both steps are ever refused the caller gets NULL and counts it (lpFractureStats.hullFailVolume, which must
//   stay 0).
//
// A float shape (no planes: a piece that reaches past the grid's +-128 m, or an authored part that could not be made
// exact) has no faces to trust and keeps quickhull (lpShape_CreateHullQuick, poly.h).

#pragma once

#include "facet.h"
#include "poly.h"
#include "xhull.h"

#define LP_HULL_WELD LP_FACET_WELD // metres: loop edges shorter than this are welded
#define LP_HULL_WELD_REACH 3.0f	   // weld widths: the farthest a vertex may be from the one that stands for it
#define LP_HULL_WELD_PLANE 1e-5f   // metres: and the farthest it may be from the planes of the faces that vertex is on
#define LP_HULL_WELD_LOSS 1e-3f	   // of the shape's volume: a weld that changes the hull's by more is not used
#define LP_HULL_REDUCED_LOSS 1e-2f // of the shape's volume: a reduced hull that loses more is made again from every vertex
#define LP_HULL_REDUCED_POINTS 40  // 3 * 40 - 6 = 114 edges at most, under LP_PHYS_MAX_HULL_EDGES
#define LP_HULL_REDUCED_STEP 8	   // points more at a time past those, while the physics engine takes the hull

typedef enum lpHullPath
{
	lp_hullPathNone,	// no hull: a thin shape (by rule), or every step refused (a defect: counted)
	lp_hullPathFaces,	// its own faces, welded at LP_HULL_WELD
	lp_hullPathReduced, // fewer of its vertices, faces rebuilt
	lp_hullPathQuick,	// quickhull of its vertices: a float shape only (lpShape_CreateHull)
} lpHullPath;

// What a hull is against the shape it was made for (lpPhysHull_Measure), and how it was made
typedef struct lpHullReport
{
	lpHullPath path;
	bool welded;	 // lp_hullPathFaces: some vertex was welded to another
	int vertexCount; // the hull's
	int faceCount;
	int edgeCount;
	float volume;	// the hull's, m^3
	float offPlane; // the farthest a vertex of a face lies from that face's plane, m (LP_HULL_WELD_PLANE at most; the
					// slab, LP_HULL_WELD, for a reduced hull: asserted, with room for the floats)
	float outside;	// the farthest a vertex of the hull lies outside any of its planes, m (convexity)
	float cut;		// the farthest a vertex of the shape lies outside the hull's planes, m (what the hull leaves out)
} lpHullReport;

// A piece's physics hull, the engine's one way to it (since C6b): the two steps above for an exact shape; quickhull, as
// before, for a float one (a piece that reaches past the grid's +-128 m in its body's frame, or an authored part that
// could not be made exact: lpWorld.floatParts, none in the scenes), which has no planes of its own to build from. NULL
// for a thin shape (by rule) or when nothing built one. path and welded (NULL: not wanted) say how it was made.
// Thread-safe; a function of the shape alone.
lpPhysHull* lpShape_CreateHull( const lpShape* shape, lpHullPath* path, bool* welded );

// The hull as above: step 1, then step 2. NULL for a thin shape, or if both steps are refused (a needle past what the
// physics engine can weigh, above). report (NULL: not wanted) is measured only when given. In builds with asserts,
// every hull is measured and its planes checked against the bounds above. Thread-safe.
lpPhysHull* lpShape_CreateHullWelded( const lpShape* shape, lpHullReport* report );

// The steps by themselves (tests and measurements). Step 1 with a weld of the caller's (0: the faces as they are);
// welded (NULL: not wanted) says whether any vertex was joined to another.
lpPhysHull* lpShape_CreateHullFaces( const lpShape* shape, float weld, bool* welded );
// Step 2 with a limit of the caller's on the points (4 to LP_HULL_MAX_POINTS, which is no limit)
lpPhysHull* lpShape_CreateHullReduced( const lpShape* shape, int maxPoints );
// Step 2's last stage: the exact hull of some points (LP_HULL_MAX_POINTS at most) on their own grid, its flat faces
// joined, as a physics hull. Every point is kept, so NULL when their hull has more edges than the physics engine
// takes (or the points are on one plane).
lpPhysHull* lpPhys_CreateHullOfPoints( const lpVec3* points, int count );

// A hull measured against the shape it stands for (path and welded are left alone)
void lpPhysHull_Measure( const lpPhysHull* hull, const lpShape* shape, lpHullReport* report );
