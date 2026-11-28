// SPDX-License-Identifier: MIT
// Convex polyhedra with convex polygon faces: the one geometric primitive of the fracture core.
// Every destructible piece is one of these, and so is every fracture cell (convex ∩ convex = convex).

#pragma once

#include "core.h"
#include "geom.h"

#include "lpf/lpmath.h"
#include "phys.h"

#define LP_POLY_MAX_VERTICES 128
#define LP_POLY_MAX_FACES 64
#define LP_POLY_MAX_INDICES 512

// Face tag for authored outer surface. Cut faces get a tag >= 0 naming the cut (site or plane id) while their
// fracture is being computed; afterwards they are normalised to LP_TAG_CUT so a later fracture of the same piece
// cannot mistake them for its own site indices.
#define LP_TAG_EXTERIOR ( -1 )
#define LP_TAG_CUT ( -2 )

typedef struct lpFace
{
	lpPlane plane;
	uint16_t first; // first index into the index array
	uint8_t count;	// vertex count of the face loop
	uint8_t material;
	int32_t tag;
} lpFace;

// Working polyhedron with fixed capacity, so clipping never allocates. Face loops are counter clockwise
// seen from outside.
typedef struct lpPoly
{
	int vertexCount;
	int faceCount;
	int indexCount;
	lpVec3 vertices[LP_POLY_MAX_VERTICES];
	lpFace faces[LP_POLY_MAX_FACES];
	uint8_t indices[LP_POLY_MAX_INDICES];
} lpPoly;

typedef enum lpClipResult
{
	lp_clipUnchanged,
	lp_clipCut,
	lp_clipEmpty,
	lp_clipOverflow,
	lp_clipFailed,
} lpClipResult;

void lpPoly_MakeBox( lpPoly* poly, lpVec3 halfExtents, lpTransform transform, uint8_t material );

// Convex hull of a point cloud (the physics backend's quickhull). Returns false if degenerate or too large.
bool lpPoly_MakeFromPoints( lpPoly* poly, const lpVec3* points, int count, uint8_t material );
bool lpPoly_MakeFromHull( lpPoly* poly, const lpPhysHull* hull, uint8_t material );

// Keep the part with dot(normal, x) <= offset. The new cap face gets material and tag.
// Degenerate cases (vertices within tolerance of the plane) are removed by pushing the plane outward by a
// sub-tolerance amount, which keeps the topology exact. `out` must not alias `in`.
lpClipResult lpPoly_Clip( const lpPoly* in, lpPlane plane, uint8_t material, int32_t tag, float tolerance, lpPoly* out );

// What the float clip did, for fracture's stats (never hashed; milestone 11a's before-numbers): clips, those that
// pushed the plane out of the way of a vertex (and the largest push, m), those whose answer only the tolerance decided
// (a vertex within it outside: unchanged, or inside: empty), and those that failed or overflowed
typedef struct lpClipStats
{
	int clips;
	int shifts;
	float maxShift;
	int toleranceOuts;
	int failures;
} lpClipStats;

// lpPoly_Clip, counted into stats (NULL: not counted)
lpClipResult lpPoly_ClipCounted( const lpPoly* in, lpPlane plane, uint8_t material, int32_t tag, float tolerance, lpPoly* out,
								 lpClipStats* stats );

void lpPoly_Translate( lpPoly* poly, lpVec3 translation );

// Apply a linear map (e.g. a non-uniform scale along the wood grain). Face planes are rebuilt with
// Newell's method. Convexity is preserved by any invertible linear map.
void lpPoly_ApplyLinear( lpPoly* poly, lpMatrix3 m );

void lpPoly_ComputeMass( const lpPoly* poly, float* volume, lpVec3* centroid );
lpAABB lpPoly_ComputeBounds( const lpPoly* poly );
float lpPoly_MaxDistanceSquared( const lpPoly* poly, lpVec3 point );

// max over face planes of the signed plane distance: exact inside and outside faces, a lower bound
// of the true distance near edges and corners.
float lpPoly_SignedDistance( const lpPoly* poly, lpVec3 point );

// lpPoly_SignedDistance( poly, point ) > -margin, decided at the first face plane less than margin above the point (the
// same face distances, so the same answer; milestone 11a, C2b): a point not inside by the margin
bool lpPoly_OutsideMargin( const lpPoly* poly, lpVec3 point, float margin );

// Topology and geometry checks for tests: closed 2-manifold with consistent orientation, planar faces,
// convex (every vertex behind every plane), Euler characteristic 2.
bool lpPoly_IsValid( const lpPoly* poly, float tolerance );

// Compact immutable copy owned by a piece. One allocation holds all arrays.
typedef struct lpShape
{
	lpVec3* vertices;
	lpFace* faces;
	uint8_t* indices;
	int vertexCount;
	int faceCount;
	int indexCount;
	lpAABB bounds;
	lpVec3 centroid;
	float volume;
	float radius; // max distance from centroid to a vertex
	uint64_t digest; // of its geometry (vertices, faces, indices, volume, centroid, the exact form), for the state hash

	// The exact form (milestone 11a, C5), in the object frame's grid (geom.h), or both NULL for a float shape: each
	// face's integer plane, and for each vertex three of its faces whose planes meet only there. The floats above are
	// then derived from it and never the other way: a vertex is the float nearest its exact point, a face's plane the
	// integer one's unit normal and offset in metres (lpShape_CreateExact, xpoly.h; lpShape_ToXPoly gives the exact
	// polyhedron back, value for value). Fracture cuts the exact form, so a piece's cells tile it exactly.
	lpIPlane* planes;
	uint8_t ( *triples )[3];
} lpShape;

// Returns NULL for a degenerate polyhedron (non-positive volume). A float shape (no exact form).
lpShape* lpShape_Create( const lpPoly* poly );

// lpShape_Create with the exact form copied in (a plane per face and a triple per vertex; both NULL: a float shape).
// lpShape_CreateExact (xpoly.h) is what calls it.
lpShape* lpShape_CreateWithPlanes( const lpPoly* poly, const lpIPlane* planes, const uint8_t ( *triples )[3] );
// A copy that owns its memory (a template's shape, copied for each object spawned from it)
lpShape* lpShape_Clone( const lpShape* shape );
void lpShape_Destroy( lpShape* shape );
void lpShape_ToPoly( const lpShape* shape, lpPoly* poly );
// Moves a float shape (an exact one stays in its object's grid: asserted)
void lpShape_Translate( lpShape* shape, lpVec3 translation );

// True if the shape has a face lying on the plane (same normal and offset within tolerance).
bool lpShape_HasFaceOnPlane( const lpShape* shape, lpPlane plane, float tolerance );
float lpShape_SignedDistance( const lpShape* shape, lpVec3 point );
float lpShape_FaceArea( const lpShape* shape, int faceIndex, lpVec3* centroid );

// True if the shapes overlap or come within `margin` of each other. Catches authored parts that meet at an angle
// (roof on a gable) where there is no shared coplanar face. In floats, with GJK behind its vertex tests: since
// milestone 11a's C7 the engine asks it only of a pair with a float piece (two exact pieces: lpShape_NearlyOverlapExact,
// xpoly.h), and the weld census of what it would have said.
bool lpShape_NearlyOverlap( const lpShape* a, const lpShape* b, float margin );

// True if the boxes overlap or are within `margin` of each other on every axis
static inline bool lpBoxesTouch( lpAABB a, lpAABB b, float margin )
{
	return !( a.lowerBound.x > b.upperBound.x + margin || b.lowerBound.x > a.upperBound.x + margin ||
			  a.lowerBound.y > b.upperBound.y + margin || b.lowerBound.y > a.upperBound.y + margin ||
			  a.lowerBound.z > b.upperBound.z + margin || b.lowerBound.z > a.upperBound.z + margin );
}

// Quickhull of the shape's vertices. Caller owns the result (lpPhys_DestroyHull). NULL on failure, and for a thin
// shape (lpShape_IsThin). Since milestone 11a's C6b this is the hull of a float shape only (and what tests compare
// against): a piece's hull is lpShape_CreateHull's (whull.h), from an exact shape's own faces.
#define LP_HULL_MIN_WIDTH 1e-4f
lpPhysHull* lpShape_CreateHullQuick( const lpShape* shape );

// Thinner than LP_HULL_MIN_WIDTH (0.1 mm): behind one of its faces the shape reaches no farther than that. Such a
// shape gets no physics hull, so a fracture cell that needs one turns to dust (a rule that removes volume, counted:
// lpFractureStats's hullFailsThin and thinVolume).
bool lpShape_IsThin( const lpShape* shape );

// The physics hull from the shape's own faces, planes and loops, without quickhull (milestone 11a: nothing calls it
// before C6). Vertex i is the shape's vertex i and face i its face i. NULL if the backend refuses them: over its limits
// (LP_PHYS_MAX_HULL_EDGES edges), or not one closed, consistently oriented surface with a volume.
lpPhysHull* lpShape_CreateHullFromFaces( const lpShape* shape );

// The least patch that bonds two pieces, m^2 (1 cm^2): a rule on a measured area, not a tolerance on a predicate
#define LP_BOND_MIN_AREA 1e-4f

// How far apart the bounds of two exact cells of one job can lie when the cells share a face: each bound is a vertex
// rounded to the nearest float (within 2^-18 m of the exact one inside the grid's +-128 m), so two that meet exactly
// are at most 2^-17 m apart as floats, and the sum in lpBoxesTouch rounds by 2^-18 m more: under one grid unit
// (2^-16 m). The filter in front of the exact face test never decides.
#define LP_BOND_BOUNDS ( 1.0f / 65536.0f )

// Where two pieces touch: the patch a bond sits on
typedef struct lpContact
{
	float area;
	lpVec3 centroid;
	lpVec3 normal; // unit, pointing from the first shape toward the second
	float h1, h2;  // half-extents of the patch along the tangents of lpContactBasis( normal )
} lpContact;

// Tangents for a contact normal. The same rule everywhere, so extents and bending axes agree.
static inline void lpContactBasis( lpVec3 n, lpVec3* t1, lpVec3* t2 )
{
	lpVec3 t = lpAbsFloat( n.x ) < 0.57f ? (lpVec3){ 1.0f, 0.0f, 0.0f } : (lpVec3){ 0.0f, 1.0f, 0.0f };
	*t1 = lpNormalize( lpCross( t, n ) );
	*t2 = lpCross( n, *t1 );
}

// Where a face of `a` lies on a face of `b` with opposite normals (the faces two pieces share): total area,
// area-weighted centroid, the normal of the largest patch and the extents of all patches. False if they share none.
bool lpShape_Contact( const lpShape* a, const lpShape* b, float tolerance, lpContact* contact );

// The same for two shapes with their exact forms, with no tolerance: the faces two pieces share are those on exactly
// opposite integer planes (a plane and its negation: one plane of the grid, seen from either side). The patch, its
// area, centroid and extents are measured as lpShape_Contact measures them, on the float loops. What a fracture job's
// cells are asked (milestone 11a, C7): siblings cut by one plane hold it exactly. Not what authored parts are asked:
// each part is made exact on its own, and two faces authored at one float position can land a grid unit apart.
bool lpShape_ContactExact( const lpShape* a, const lpShape* b, lpContact* contact );

// The contact a face of `shape` makes with whatever lies on it (Voronoi siblings share whole faces)
void lpShape_FaceContact( const lpShape* shape, int faceIndex, lpContact* contact );
