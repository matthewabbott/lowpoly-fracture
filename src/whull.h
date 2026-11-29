// SPDX-License-Identifier: MIT
// A piece's physics hull from its own faces, without quickhull: lpShape_CreateHull, for every fracture cell that needs
// a hull and every authored part.
//
// An exact shape's floats carry clusters: where four or more planes pass within a fraction of a micrometre of one
// point, several vertices sit there, joined by edges far shorter than physics can use (and that alone could pass the
// physics engine's 128 edges). So the hull is made in two steps, each a function of the shape alone:
//
// 1. Its own faces, welded (lp_hullPathFaces). Vertices are joined along loop edges shorter than LP_HULL_WELD, each
//    class standing at its lowest vertex, whose float it keeps: the hull's vertices are the shape's and it lies inside.
//    Only one corner's vertices join: the one standing for a class must be within LP_HULL_WELD_PLANE of the plane of
//    every face a member is on and within LP_HULL_WELD_REACH weld widths of every member, so an edge short because the
//    shape is thin there (a plate, a needle) is not welded. Faces keep their planes; repeated vertices, faces left with
//    fewer than three and vertices left on two faces go. A weld that changes the volume by more than LP_HULL_WELD_LOSS
//    is not used.
// 2. Fewer of its vertices (lp_hullPathReduced), when step 1 is refused: on a grid of the shape's own, a starting
//    simplex, the support points along a cube's 26 directions, then greedily the vertex farthest outside while one is
//    more than LP_HULL_WELD out (a low pyramid's apex lies between the 26 directions). Their exact hull, near-coplanar
//    triangles joined in a slab LP_HULL_WELD thick, goes to the physics engine: the first LP_HULL_REDUCED_POINTS always
//    fit (3 V - 6 edges), more are taken LP_HULL_REDUCED_STEP at a time while it fits. Guards for shapes little thicker
//    than the weld: joined faces that miss the exact hull's volume by LP_HULL_WELD_LOSS are not used, and a hull losing
//    more than LP_HULL_REDUCED_LOSS of the shape is made again from every vertex outside at all.
//
// A thin shape (lpShape_IsThin) gets no hull, by rule; if both steps are refused the caller gets NULL and counts it
// (lpFractureStats.hullFailVolume, which must stay 0).

#pragma once

#include "poly.h"
#include "xhull.h"

// LP_HULL_WELD is 0.1 mm: the render mesh's LP_FACET_WELD (facet.h), a fiftieth of Box3D's linear slop (5 mm).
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
	float offPlane; // the farthest a face's vertex lies from its plane, m (LP_HULL_WELD_PLANE; LP_HULL_WELD reduced)
	float outside;	// the farthest a hull vertex lies outside any of its planes, m (convexity)
	float cut;		// the farthest a shape vertex lies outside the hull's planes, m (what the hull leaves out)
} lpHullReport;

// A piece's physics hull, the engine's one way to it: the two steps above. NULL for a thin shape or when neither step
// built one; path and welded (or NULL) say how it was made. Thread-safe.
lpPhysHull* lpShape_CreateHull( const lpShape* shape, lpHullPath* path, bool* welded );

// The same, measured into report (or NULL); assert builds measure every hull and check it against the bounds above
lpPhysHull* lpShape_CreateHullWelded( const lpShape* shape, lpHullReport* report );

// The steps by themselves. Step 1 with the caller's weld (0: the faces as they are); welded (or NULL): any joined.
lpPhysHull* lpShape_CreateHullFaces( const lpShape* shape, float weld, bool* welded );
// Step 2 with the caller's limit on the points (4 to LP_HULL_MAX_POINTS, which is no limit)
lpPhysHull* lpShape_CreateHullReduced( const lpShape* shape, int maxPoints );

// A hull measured against the shape it stands for (path and welded are left alone)
void lpPhysHull_Measure( const lpPhysHull* hull, const lpShape* shape, lpHullReport* report );
