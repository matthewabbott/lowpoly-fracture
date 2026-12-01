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

// Face tag for authored outer surface. Cut faces carry a tag >= 0 naming the cut while their fracture runs, then
// LP_TAG_CUT, so a later fracture cannot mistake them for its own sites.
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

// A polyhedron's floats, fixed capacity. Face loops are counter clockwise seen from outside.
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

// A box in floats (a job's parent in tests; objects' parts are made exact). Nothing cuts an lpPoly: it is the exact
// clip's rounded result, which the draws, the plans and the render mesh read.
void lpPoly_MakeBox( lpPoly* poly, lpVec3 halfExtents, lpTransform transform, uint8_t material );

void lpPoly_Translate( lpPoly* poly, lpVec3 translation );

// Apply an invertible linear map (e.g. a scale along the grain); face planes rebuilt with Newell's method
void lpPoly_ApplyLinear( lpPoly* poly, lpMatrix3 m );

void lpPoly_ComputeMass( const lpPoly* poly, float* volume, lpVec3* centroid );
lpAABB lpPoly_ComputeBounds( const lpPoly* poly );
float lpPoly_MaxDistanceSquared( const lpPoly* poly, lpVec3 point );

// lpShape_SignedDistance > -margin on a polyhedron, decided at the first face that says so
bool lpPoly_OutsideMargin( const lpPoly* poly, lpVec3 point, float margin );

// For tests: a closed, consistently oriented 2-manifold of planar faces, convex, Euler characteristic 2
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

	// The exact form in the object frame's grid, or both NULL for a float shape: each face's integer plane and each
	// vertex's triple (xpoly.h). The floats above derive from it, never the other way; fracture cuts the exact form, so
	// a piece's cells tile it exactly.
	lpIPlane* planes;
	uint8_t ( *triples )[3];
} lpShape;

// A float shape (no piece has one; tests and tools make them); NULL for a non-positive volume
lpShape* lpShape_Create( const lpPoly* poly );

// lpShape_Create with the exact form copied in (both NULL: a float shape); lpShape_CreateExact calls it
lpShape* lpShape_CreateWithPlanes( const lpPoly* poly, const lpIPlane* planes, const uint8_t ( *triples )[3] );
// A copy that owns its memory (a template's shape, copied for each object spawned from it)
lpShape* lpShape_Clone( const lpShape* shape );
void lpShape_Destroy( lpShape* shape );
void lpShape_ToPoly( const lpShape* shape, lpPoly* poly );

// True if the shape has a face on exactly this plane (the same integer plane, facing the same way)
bool lpShape_HasFaceOn( const lpShape* shape, const lpIPlane* plane );
// The largest signed face-plane distance: exact inside and outside faces, a lower bound near edges and corners
float lpShape_SignedDistance( const lpShape* shape, lpVec3 point );
float lpShape_FaceArea( const lpShape* shape, int faceIndex, lpVec3* centroid );
// Where the plane n.x = d crosses the shape's edges (a vertex on it once for each of its edges), in no order: its
// section's corners, each at least once (at most capacity of them); the count
int lpShape_Section( const lpShape* shape, lpVec3 n, float d, lpVec3* out, int capacity );

// 2D polygons (convex, counterclockwise; at most LP_POLYGON2_MAX corners). lpHull2: the convex hull of n points as
// indices into p (order: n of scratch; hull: room for 2n), counterclockwise from the least x, then y; 0 if it has
// fewer than three corners. lpClipPolygon2: the part left of a -> b (right: sign -1). lpPolygonArea2: the signed area,
// and the centroid if not 0.
#define LP_POLYGON2_MAX 96
typedef struct lpVec2
{
	float x, y;
} lpVec2;
int lpHull2( const lpVec2* p, int n, int* order, int* hull );
int lpClipPolygon2( const lpVec2* in, int count, lpVec2 a, lpVec2 b, float sign, lpVec2* out );
float lpPolygonArea2( const lpVec2* p, int count, lpVec2* centroid );

// True if the boxes overlap or are within `margin` of each other on every axis
static inline bool lpBoxesTouch( lpAABB a, lpAABB b, float margin )
{
	return !( a.lowerBound.x > b.upperBound.x + margin || b.lowerBound.x > a.upperBound.x + margin ||
			  a.lowerBound.y > b.upperBound.y + margin || b.lowerBound.y > a.upperBound.y + margin ||
			  a.lowerBound.z > b.upperBound.z + margin || b.lowerBound.z > a.upperBound.z + margin );
}

#define LP_HULL_MIN_WIDTH 1e-4f
// Behind one of its faces the shape reaches no farther than LP_HULL_MIN_WIDTH. It gets no physics hull, so a fracture
// cell that needs one turns to dust (a counted rule: hullFailsThin, thinVolume).
bool lpShape_IsThin( const lpShape* shape );

// The physics hull of the shape's own faces as they are (lpShape_CreateHull welds first), vertex and face i the
// shape's i. NULL if the backend refuses them: past LP_PHYS_MAX_HULL_EDGES, or not one closed oriented surface.
lpPhysHull* lpShape_CreateHullFromFaces( const lpShape* shape );

// The least patch that bonds two pieces, m^2 (1 cm^2): a rule on a measured area, not a tolerance on a predicate
#define LP_BOND_MIN_AREA 1e-4f

// How far apart the bounds of two exact cells sharing a face can lie: each bound is a vertex rounded to the nearest
// float (within 2^-18 m inside +-128 m), so two meeting exactly are within 2^-17 m, and lpBoxesTouch's sum rounds by
// 2^-18 m more: under one grid unit. The filter in front of the exact face test never decides.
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
// Two faces count when their normals are within 2.6 degrees of opposite and, at the centroid of the patch where they
// overlap (A's face and B's projected on it), B's plane is within `tolerance` of A's: the gap there, whatever the frame.
bool lpShape_Contact( const lpShape* a, const lpShape* b, float tolerance, lpContact* contact );

// The same for two exact shapes, with no tolerance: faces count on exactly opposite integer planes, the patch measured
// on the float loops as lpShape_Contact does. For a fracture job's cells (siblings cut by one plane hold it exactly),
// not authored parts (each made exact on its own: faces authored together can land a grid unit apart).
bool lpShape_ContactExact( const lpShape* a, const lpShape* b, lpContact* contact );

// The contact a face of `shape` makes with whatever lies on it (Voronoi siblings share whole faces)
void lpShape_FaceContact( const lpShape* shape, int faceIndex, lpContact* contact );

// Several faces of one shape as one patch (a merged piece's facets against one neighbour), measured as lpShape_Contact
// measures several patches; one face gives lpShape_FaceContact's, to the bit
void lpShape_FacesContact( const lpShape* shape, const int* faces, int count, lpContact* contact );
