// SPDX-License-Identifier: MIT
// narrow.h: the narrowphase (docs/research/m12-integer-core.md §4), spheres and convex hulls, in the kernel subset.
// A pair is solved in body A's frame at the pair's scale e_p = max( e_rA, e_rB ) + 2 (Q8.24 x 2^e_p, §2). Hull against
// hull is Box3D's (convex_manifold.c as vendored: b3CollideHulls with its SAT cache, b3ComputeSeparatingAxis with its
// culls, b3BuildPolygon, b3ClipPolygon, the 4-point reduction, the edge contact; ids, point order and ties as Box3D's);
// sphere against hull by the closest feature; sphere against sphere. Every point is a point with its separation, a
// feature id that persists while the same features touch (Box3D's), and its anchors from each centre in the world
// frame at the body's own e_r. A box is a hull (its faces as b3CreateHullFromFaces numbers them).
#ifndef LPK_NARROW_H
#define LPK_NARROW_H

#include "lpnum.h"

#define LPK_SHAPE_SPHERE 0
#define LPK_SHAPE_BOX 1 // a body definition's box: its shape is a hull
#define LPK_SHAPE_HULL 2
#define LPK_HULL_VERTICES 128 // a hull's limits: vertices, faces and half-edges (Box3D's, phys.h's)
#define LPK_HULL_FACES 128
#define LPK_HULL_EDGES 256
#define LPK_CLIP_MAX 64 // b3BuildPolygon's and b3ClipPolygon's points (B3_MAX_CLIP_POINTS)

#define LPK_AXIS_NONE 0 // the SAT cache's kinds (b3SeparatingFeature)
#define LPK_AXIS_FACE_A 2
#define LPK_AXIS_FACE_B 3
#define LPK_AXIS_EDGE 4

// A body's shape about its centre of mass, at its anchor exponent e_r (Q8.24 x 2^e_r). A hull's vertices, faces and
// half-edges are ranges of the hull buffers
LPK_STRUCT( lpkShape )
{
	lpkV3 ext;		// the local bounding box's half extents (a sphere: its radius on each axis)
	lpkV3 mid;		// its centre (a sphere: 0)
	lpkV3 center;	// a hull's centroid (the SAT's culls)
	int32_t radius; // a sphere's radius; a hull's inner radius (the centroid's least depth under a face)
	int32_t type;	// LPK_SHAPE_SPHERE or LPK_SHAPE_HULL
	int32_t eR;		// 0 to 4
	int32_t fixed;	// 1 for a static body (no extent in the recycling test)
	uint32_t vertexStart;
	uint32_t vertexCount;
	uint32_t faceStart;
	uint32_t faceCount;
	uint32_t edgeStart;
	uint32_t edgeCount;	 // half-edges, twins at 2k and 2k + 1
	uint32_t patchStart; // a static hull's covered patches (lpkGhost): a range of the patch buffer
	uint32_t patchCount;
};

LPK_STRUCT( lpkHullVertex )
{
	lpkV3 p;	   // at e_r
	uint32_t edge; // the last half-edge leaving it (b3HullVertex.edge)
};

LPK_STRUCT( lpkHullFace )
{
	lpkV3 normal;	// outward, Q1.30
	int32_t offset; // normal . p on the face, at e_r
	uint32_t edge;	// its first half-edge
};

// A static hull's ghost patches (§4): where a static neighbour covers one of its faces. Each patch is a run of planes
// in the hull's frame at its e_r: first the covered face (its normal and offset; edge: the sides that follow, and the
// face's index << 8), then the sides of the shared polygon, outward (offsets moved out by the linear slop on a flat
// side, where the faces on both sides of the seam are one plane, in by it on the others)
#define LPK_PATCH_MAX 64 // a shape's planes in all its patches

// A half-edge is one word: next | twin << 8 | origin << 16 | face << 24 (b3HullHalfEdge, indices in its hull)

LPK_STRUCT( lpkPose )
{
	lpkPos3 p; // the centre of mass, Q32.32
	lpkQ4 q;   // Q1.30
};

LPK_STRUCT( lpkPointOut )
{
	lpkV3 anchorA;		// from A's centre, world frame, at A's e_r
	lpkV3 anchorB;		// at B's e_r
	int32_t separation; // Q9.22, negative when overlapping
	uint32_t id;		// the touching features (b3MakeFeatureId)
};

// What the narrowphase found for a pair, with Box3D's two caches: the poses at the last full narrowphase and its
// separations (recycling: a recycled contact keeps its normal, anchors and ids, only its separations follow the
// bodies), and the separating axis (b3SATCache: its kind, features and separation)
LPK_STRUCT( lpkContactOut )
{
	LPK_ARRAY( lpkPointOut, points, 4 );
	lpkV3 normal; // world, Q1.30, from A to B
	uint32_t pointCount;
	uint32_t recycled;			// 1 when last tick's was kept
	LPK_ARRAY( int32_t, base, 4 ); // the cache's separations, Q9.22
	lpkQ4 qA;					// the bodies' rotations at the cache
	lpkQ4 qB;
	lpkV3 relP; // B's centre in A's frame at the cache, P units
	lpkQ4 relQ; // qA* qB at the cache
	uint32_t satType; // LPK_AXIS_*
	uint32_t satA;	  // A's feature: a face, a vertex or a half-edge
	uint32_t satB;
	int32_t satSep; // P units
	uint32_t tie;	// 1 when the reference choice (face A or B, or the edge) was an exact tie, or kept from one: unhashed
};

// The pairs to collide: body indices, each pair's margin (Q9.22: the speculative distance grown by the approach), its
// last contact (1 + its index in prev, 0 for none) and whether that may be recycled (not a fast body, recycling on)
LPK_STRUCT( lpkPairIn )
{
	uint32_t bodyA;
	uint32_t bodyB;
	int32_t margin;
	uint32_t prev;
	uint32_t recycle;
};

// A fast hull's sweep against a static hull (lpkSweep). In: the bodies, the fast body's position change over the tick
// (Q5.26, as its state's) and its rotation at the tick's end. Out: the time of impact (Q1.30, 1 for none), the gaps
// taken, 1 when the iterations ran out (the time is then the last safe one), and the pose change to the time (dp,
// and dq with dq q0 the rotation there)
LPK_STRUCT( lpkSweepItem )
{
	uint32_t fast;
	uint32_t other;
	lpkV3 dp;
	lpkQ4 q1;
	lpkQ4 dq;
	int32_t fraction;
	uint32_t iterations;
	uint32_t capped;
};
#if !( defined( __SLANG__ ) && defined( LPK_TYPES_ONLY ) ) // joint.h takes the types alone (Slang's globals)
LPK_ARGS_BEGIN( lpkCollideArgs )
LPK_RO( lpkShape, shapes, 0 ) // by body
LPK_RO( lpkPose, poses, 1 )	  // by body
LPK_RO( lpkPairIn, pairs, 2 )
LPK_RO( uint32_t, list, 3 )	   // into pairs
LPK_RW( lpkContactOut, contacts, 4 ) // by pair
LPK_RO( lpkContactOut, prev, 5 )	 // last tick's, by pair.prev - 1
LPK_RO( lpkHullVertex, vertices, 6 )
LPK_RO( lpkHullFace, faces, 7 )
LPK_RO( uint32_t, edges, 8 )
LPK_RW( lpkSweepItem, sweeps, 9 ) // lpkSweep's
LPK_RO( lpkHullFace, patches, 10 ) // the ghost patches' planes
LPK_ARGS_END( lpkCollideArgs )
#endif

#if !defined( __SLANG__ )
uint32_t lpkCollide( const lpkCollideArgs* args, uint32_t begin, uint32_t end );
uint32_t lpkSweep( const lpkCollideArgs* args, uint32_t begin, uint32_t end );
lpkContactOut lpkSeam( lpkContactOut w, lpkContactOut l, uint32_t dw, uint32_t dl, lpkPose sw, lpkPose sl, int32_t eD,
					   int32_t eW, int32_t eL ); // lpkMergeSeam (narrow.c), for the host
lpkHullFace lpkPointHull( const lpkCollideArgs* args, lpkShape s, lpkV3 c, int32_t ep ); // for query.c's cast
uint32_t lpkFlipId( uint32_t id ); // lpkFlipPair, for the host
#endif

#endif
