// SPDX-License-Identifier: MIT
// The exact working polyhedron, which every cut in the engine is made on: faces on canonical integer planes (geom.h),
// each vertex the meeting point of three of its faces, cached in homogeneous int128. The clip is exact: no tolerance,
// no plane shift, no failure but capacity. The float lpPoly (poly.h) carries the rounded floats where floats are
// wanted: mass, render meshes, site draws, the masonry plan.
//
// Coordinates are the grid's (geom.h), every plane in range, so everything stays inside geom.h's bit budget. Floats
// only come out: each vertex rounded once to the nearest float (lpXPoly_Round), masses in doubles from those floats.
//
// The defining triple: each vertex keeps three of its faces whose planes meet only there, and the point they gave. A
// clip that drops a face through a kept vertex (only a vertex exactly on the cutting plane can lose one) picks the
// triple again: the cap and the two faces whose cap edges meet at the vertex (never collinear). The cached point stays
// as it was (the same point; the validator checks the incidence), so both halves of a clip keep the same values.

#pragma once

#include "geom.h"
#include "poly.h"

#define LP_XPOLY_MAX_VERTICES LP_POLY_MAX_VERTICES
#define LP_XPOLY_MAX_FACES LP_POLY_MAX_FACES
#define LP_XPOLY_MAX_INDICES LP_POLY_MAX_INDICES

// The faces of the range box lpXPoly_FromPlanes starts from: one surviving means the half-spaces were unbounded
#define LP_TAG_RANGE ( -3 )

typedef struct lpXFace
{
	lpIPlane plane; // canonical; the polyhedron is on its inside, n.x <= d
	uint16_t first; // first index into the index array
	uint8_t count;	// vertex count of the face loop
	uint8_t material;
	int32_t tag;
} lpXFace;

// Fixed capacity, so clipping never allocates. Face loops are counter clockwise from outside; every face holds exactly
// the vertices on its plane, and every vertex is strictly inside every other face's plane.
typedef struct lpXPoly
{
	int vertexCount;
	int faceCount;
	int indexCount;
	lpIVertex vertices[LP_XPOLY_MAX_VERTICES];	// the exact points, homogeneous (w > 0)
	double approx[LP_XPOLY_MAX_VERTICES][3];	// x / w in grid units (lpGeom_Ratio, within 2^-50): bounds and early outs
	uint8_t triples[LP_XPOLY_MAX_VERTICES][3];	// three faces through the vertex whose planes meet only there
	lpXFace faces[LP_XPOLY_MAX_FACES];
	uint8_t indices[LP_XPOLY_MAX_INDICES];
} lpXPoly;

// What exact clips did (counted, never branched on)
typedef struct lpXClipStats
{
	int64_t clips;
	int64_t cut;
	int64_t empty;
	int64_t overflows; // out of vertices, faces or indices: the clip did nothing
	int64_t touching;  // cuts with a vertex exactly on the plane (kept, and joining the cap)
	int64_t classifications;
	int64_t vertices; // made where an edge crosses the plane
	int64_t repicked; // kept vertices whose triple lost a face
} lpXClipStats;

void lpXPoly_Copy( lpXPoly* out, const lpXPoly* in );

// ---- clipping in a vertex pool ----
//
// A clip keeps most of its input's vertices, so a working polyhedron (lpXCell) names its vertices by their place in a
// pool (lpXPool) that holds each point once: a clip copies references and appends the vertices it makes. The builders
// clip cells; lpXCell_ToPoly gives the same lpXPoly, value for value, as lpXPoly_Clip's clips would have.
//
// A pool belongs to one job or thread, so nothing in it depends on scheduling. Its first `base` vertices (lpXPool_Load)
// outlive the cells made from them; lpXPool_Restart drops the rest. A cell's references increase along its vertex list,
// so lpXPool_Reserve can move them down to the base in place when the pool is nearly full, changing no value.
#define LP_XPOOL_CAPACITY 1024

typedef struct lpXPool
{
	int count;		 // vertices in use
	int base;		 // the first `base` outlive every cell made from them
	int compactions; // lpXPool_Reserve's moves since the pool was last loaded
	lpIVertex vertices[LP_XPOOL_CAPACITY];
	double approx[LP_XPOOL_CAPACITY][3]; // as lpXPoly's
} lpXPool;

// lpXPoly's topology, with each vertex a reference into a pool
typedef struct lpXCell
{
	int vertexCount;
	int faceCount;
	int indexCount;
	uint16_t refs[LP_XPOLY_MAX_VERTICES]; // the pool's vertex of each, increasing along the list
	uint8_t triples[LP_XPOLY_MAX_VERTICES][3];
	lpXFace faces[LP_XPOLY_MAX_FACES];
	uint8_t indices[LP_XPOLY_MAX_INDICES];
} lpXCell;

// Room for the builders below (about 100 KB): one per job or thread
typedef struct lpXWork
{
	lpXPool pool;
	lpXCell cells[2];
} lpXWork;

// The pool emptied and the polyhedron's vertices put in it as its base; cell refers to them
void lpXPool_Load( lpXPool* pool, const lpXPoly* poly, lpXCell* cell );

// Every vertex above the base dropped (cells that referred to them go stale)
static inline void lpXPool_Restart( lpXPool* pool )
{
	pool->count = pool->base;
}

// Room for one clip of cell: when fewer than LP_XPOLY_MAX_VERTICES are free, the cell's vertices above the base move
// down to it (other cells' references above the base go stale)
void lpXPool_Reserve( lpXPool* pool, lpXCell* cell );

// lpXPoly_ClipCounted on a cell, with the same decisions. Without room in the pool (lpXPool_Reserve) it does nothing
// and returns lp_clipOverflow. `out` must not alias `in`.
lpClipResult lpXCell_Clip( const lpXCell* in, lpXPool* pool, const lpIPlane* plane, uint8_t material, int32_t tag, lpXCell* out,
						   lpXClipStats* stats );

// The cell as a polyhedron: its vertices' points and doubles from the pool, in its order
void lpXCell_ToPoly( const lpXCell* cell, const lpXPool* pool, lpXPoly* out );

// Keep the part with n.x <= d, exactly: a vertex on the plane stays and joins the cap; an edge crossing it gets a new
// vertex (its two faces and the plane); a face touching the plane in a vertex or an edge is kept when it has a vertex
// strictly inside; nothing outside: unchanged, `out` not written; nothing strictly inside: empty. The cap is the last
// face. A plane and its negation give two halves whose caps hold the same vertices, value for value, in opposite
// orders. lp_clipOverflow at a limit (`out` is then garbage); lp_clipFailed only for an invalid input (asserted).
// `out` must not alias `in`.
lpClipResult lpXPoly_Clip( const lpXPoly* in, const lpIPlane* plane, uint8_t material, int32_t tag, lpXPoly* out );

// lpXPoly_Clip, counted into stats (or NULL)
lpClipResult lpXPoly_ClipCounted( const lpXPoly* in, const lpIPlane* plane, uint8_t material, int32_t tag, lpXPoly* out,
								  lpXClipStats* stats );

typedef enum lpXBuild
{
	lp_xBuilt,
	lp_xEmpty,	   // the half-spaces have no interior in common
	lp_xUnbounded, // a face of the range box survived: unbounded, or reaching past the grid's range
	lp_xOverflow,
	lp_xBadPlane, // a plane out of range or not canonical
} lpXBuild;

// The intersection of half-spaces: the range box clipped by each in turn. A face's material and tag are its plane's
// (NULL: 0 and LP_TAG_EXTERIOR), the first one's when planes repeat.
lpXBuild lpXPoly_FromPlanes( const lpIPlane* planes, const uint8_t* materials, const int32_t* tags, int count, lpXPoly* out,
							 lpXWork* work );

// The snap of a float normal: its largest component 2^23, within 8.4e-8 rad of the float one
#define LP_XPOLY_SNAP_BITS 23

// A box from six snapped planes (lpIPlane_MakeSnapped), each through the grid point nearest its face's centre in metres
lpXBuild lpXPoly_MakeBox( lpVec3 halfExtents, lpTransform transform, uint8_t material, lpXPoly* out, lpXWork* work );

// Each vertex rounded to the float nearest it, in metres (lpIVertex_RoundToFloat)
void lpXPoly_Round( const lpXPoly* poly, lpVec3* rounded );

// Volume (m^3) and centroid (metres) in doubles from the rounded vertices (the deterministic thresholds' mass)
void lpXPoly_ComputeMass( const lpXPoly* poly, const lpVec3* rounded, double* volume, double centroid[3] );

// Volume and centroid from the exact vertices relative to a grid point: precise to about 2^-50 of the size, for checks
void lpXPoly_ComputeMassPrecise( const lpXPoly* poly, double* volume, double centroid[3] );

// The float polyhedron of the rounded vertices, its face planes from the integer ones
void lpXPoly_ToPoly( const lpXPoly* poly, const lpVec3* rounded, lpPoly* out );

// ---- the exact form on a piece's shape ----

// The shape of an exact polyhedron: its floats (lpXPoly_Round, lpXPoly_ToPoly) measured as lpShape_Create measures
// them, and the exact form beside them (each face's plane, each vertex's triple). NULL for a float volume not positive.
lpShape* lpShape_CreateExact( const lpXPoly* poly );

// The same when the caller has the float polyhedron already
lpShape* lpShape_CreateExactFrom( const lpXPoly* poly, const lpPoly* rounded );

// The exact polyhedron of a shape with its exact form, each vertex its triple's meeting point again (a re-picked
// triple gives other homogeneous values for the same point). False for a float shape (out is not written).
bool lpShape_ToXPoly( const lpShape* shape, lpXPoly* out );

// The same from an exact form's parts held apart (a fracture job's snapshot)
void lpXPoly_FromForm( const lpFace* faces, int faceCount, const uint8_t* indices, int indexCount, int vertexCount,
					   const lpIPlane* planes, const uint8_t ( *triples )[3], lpXPoly* out );

// NULL when the polyhedron is valid, else what is wrong, decided exactly: counts in range, canonical planes, no two
// faces on one plane; faces of three vertices or more; a closed 2-manifold (each edge in two faces in opposite
// directions, V - E + F = 2); every vertex exactly on the faces whose loops hold it and strictly inside the others;
// every triple three such faces meeting in one point, the cached point; and a positive volume.
const char* lpXPoly_Validate( const lpXPoly* poly );

static inline bool lpXPoly_IsValid( const lpXPoly* poly )
{
	return lpXPoly_Validate( poly ) == NULL;
}

// True if vertex va of a and vertex vb of b are the same point, by incidence
bool lpXPoly_SamePoint( const lpXPoly* a, int va, const lpXPoly* b, int vb );

// The digest of the exact fields (not the doubles, which only estimate)
uint64_t lpXPoly_Digest( const lpXPoly* poly );

// ---- welds: the grown-plane test ----
//
// a reaches b when a, clipped by b's face planes each pushed outward by more than margin |n| (its "growth": the least
// integer t with t > margin |n|, exact), keeps a volume (lpXPoly_GrownInside). a and b nearly overlap when each reaches
// the other: no direction of either one's faces separates the two by more than the margin. Exact (clips and integer
// square roots only), and a superset of distance <= margin: for p in a and q in b at most margin apart, n.p - d <= n.q
// - d + |n| |p - q| <= margin |n| < t on every face of b, so p lies strictly inside b grown, and a, which has a volume,
// keeps one there; the same with the two exchanged. It takes more than distance <= margin only where an edge or corner
// of each faces the other, since grown planes meet margin / sin(theta / 2) out from an edge of dihedral angle theta
// (sqrt(2) margin for a right angle) and further at corners. Asked both ways on purpose: one way alone passes from far
// off where a vertex faces a knife edge.
//
// A grown plane that would leave the grid's range holds all of it and is skipped; so is a clip out of room (both keep a
// superset). margin in grid units, at most 2^20.
bool lpXPoly_GrownInside( const lpXPoly* a, const lpXPoly* b, int64_t margin, lpXWork* work );
bool lpXPoly_NearlyOverlap( const lpXPoly* a, const lpXPoly* b, int64_t margin, lpXWork* work );

// A plane's growth for a margin (grid units, at most 2^20): the least integer t > margin |n|
int64_t lpXPoly_Growth( const lpIPlane* plane, int64_t margin );

// The same answer for two shapes with their exact forms, mostly without a clip (lpTryBond's weld test, world.c). Each
// direction is first decided on a's exact vertices against b's grown planes:
//   - a vertex of a strictly inside every grown plane of b: a point of a in b's open grown region, so a keeps a volume
//     around it there. a reaches b;
//   - a grown plane of b with every vertex of a on it or beyond: a, the hull of its vertices, has no point strictly
//     inside that plane, so nothing of it is left there. a does not reach b, and the pair is refused;
//   - neither: the clip decides, by the planes some vertex of a is on or beyond (the others cut nothing of a, nor of
//     any part of it).
// No tolerance: the check and the clip make the same exact classifications, and assert builds run the clip behind every
// checked answer. `how` (or NULL) says what decided each direction.
typedef enum lpWeldHow
{
	lp_weldNotAsked, // the other direction had refused the pair already
	lp_weldCheckedYes,
	lp_weldCheckedNo,
	lp_weldClippedYes,
	lp_weldClippedNo,
} lpWeldHow;

// What the test did (counted, never branched on)
typedef struct lpWeldStats
{
	int64_t pairs;
	int64_t taken;
	int64_t directions[5]; // by lpWeldHow
	int64_t clips;		   // planes the clipped directions clipped by
	int64_t overflows;	   // of them, clips out of room (skipped: the direction may keep a volume it has not)
	uint64_t clipTicks;	   // lpGetTicks spent in the clipped directions (loading the cell included)
} lpWeldStats;

// Room for it (about 115 KB): one per world or thread
typedef struct lpWeldWork
{
	lpXWork x;
	lpIVertex vertices[LP_XPOLY_MAX_VERTICES];
	double approx[LP_XPOLY_MAX_VERTICES][3];
	lpIPlane grown[LP_XPOLY_MAX_FACES];
	lpDPlane doubles[LP_XPOLY_MAX_FACES];
	lpIPlane cutting[LP_XPOLY_MAX_FACES];
} lpWeldWork;

bool lpShape_NearlyOverlapExact( const lpShape* a, const lpShape* b, int64_t margin, lpWeldWork* work, lpWeldStats* stats,
								 lpWeldHow how[2] );
