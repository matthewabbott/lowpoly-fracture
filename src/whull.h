// SPDX-License-Identifier: MIT
// A piece's physics hull from its own faces, without quickhull: lpShape_CreateHull, for every fracture cell that needs
// a hull and every authored part.
//
// An exact shape's floats carry clusters: where four or more of its planes pass within a fraction of a micrometre of
// one point, the polyhedron has several vertices there, joined by edges far shorter than physics can use. Hulls of the
// faces as they are would carry them into collision, and could pass the physics engine's 128 edges on them alone. So
// the hull is made in two steps, each a function of the shape alone (index order, our own constants):
//
// 1. Its own faces, welded (lp_hullPathFaces). Vertices are joined along loop edges shorter than LP_HULL_WELD, each
//    class standing at its lowest vertex, whose float it keeps: nothing is averaged, so the hull's vertices are the
//    shape's and the hull lies inside it. Only the vertices of one corner are joined: the one that stands for a class
//    must be within LP_HULL_WELD_PLANE of the plane of every face a member is on, and within LP_HULL_WELD_REACH weld
//    widths of every member. Faces keep their planes, so no plane is farther than LP_HULL_WELD_PLANE from its own
//    vertices, and an edge short because the shape is thin there (a plate, a needle) is not welded. Loops drop
//    repeated vertices, a face left with fewer than three goes, and so does a vertex left on two faces. Then
//    lpPhys_CreateHullFromFaces, in our vertex, face and edge order. A weld that changes the volume by more than
//    LP_HULL_WELD_LOSS is not used: the faces as they are, then.
// 2. Fewer of its vertices (lp_hullPathReduced), when step 1 is refused (over LP_PHYS_MAX_HULL_EDGES after the weld,
//    or a surface that does not close). The shape's vertices on a grid of its own (the fracture grid about its lowest
//    corner, made finer by powers of two while it spans under 2^20 units), and of them: a starting simplex (the lowest
//    vertex, the farthest from it, the farthest from their line, the farthest from their plane), the support points
//    along a cube's 26 directions, then one at a time the vertex farthest outside the hull so far while one is more
//    than LP_HULL_WELD outside, lowest index on ties. (The greedy step is needed: a low pyramid's apex is extreme only
//    near its base's normal, between the 26 directions.) Their exact hull (lpGeom_HullTriangulate), its near-coplanar
//    triangles joined in a slab LP_HULL_WELD thick (lpGeomHull_MergeFlat), goes to lpPhys_CreateHullFromFaces. The
//    first LP_HULL_REDUCED_POINTS always fit (a triangulated hull of V points has 3 V - 6 edges, 114 for 40); more are
//    taken LP_HULL_REDUCED_STEP at a time while it fits, the step halved on a refusal. The hull is inside the shape to
//    within half a grid unit an axis. Two guards for shapes little thicker than the weld: joined faces whose hull
//    misses the exact hull's volume by LP_HULL_WELD_LOSS are not used (the exact triangles, then), and a reduced hull
//    losing more than LP_HULL_REDUCED_LOSS of the shape is made again from every vertex outside at all, the larger
//    kept.
//
// A thin shape (lpShape_IsThin) gets no hull, by rule; if both steps are refused the caller gets NULL and counts it
// (lpFractureStats.hullFailVolume, which must stay 0). A float shape (tests make them) goes through the same steps,
// its planes not asserted.

#pragma once

#include "poly.h"
#include "xhull.h"

#define LP_HULL_WELD 1e-4f		   // metres: loop edges shorter than this are welded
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

// A piece's physics hull, the engine's one way to it: the two steps above. NULL for a thin shape (by rule) or when
// neither step built one. path and welded (NULL: not wanted) say how it was made. Thread-safe; a function of the shape
// alone.
lpPhysHull* lpShape_CreateHull( const lpShape* shape, lpHullPath* path, bool* welded );

// The hull as above: step 1, then step 2. NULL for a thin shape, or if both steps are refused. report (NULL: not
// wanted) is measured only when given. In builds with asserts, every hull is measured and its planes checked against
// the bounds above. Thread-safe.
lpPhysHull* lpShape_CreateHullWelded( const lpShape* shape, lpHullReport* report );

// The steps by themselves (tests and measurements). Step 1 with a weld of the caller's (0: the faces as they are);
// welded (NULL: not wanted) says whether any vertex was joined to another.
lpPhysHull* lpShape_CreateHullFaces( const lpShape* shape, float weld, bool* welded );
// Step 2 with a limit of the caller's on the points (4 to LP_HULL_MAX_POINTS, which is no limit)
lpPhysHull* lpShape_CreateHullReduced( const lpShape* shape, int maxPoints );

// A hull measured against the shape it stands for (path and welded are left alone)
void lpPhysHull_Measure( const lpPhysHull* hull, const lpShape* shape, lpHullReport* report );
