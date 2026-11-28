// SPDX-License-Identifier: MIT
// The exact working polyhedron (milestone 11a), which every cut in the engine is made on: faces on canonical integer
// planes (geom.h), each vertex the meeting point of three of its faces with that point cached in homogeneous int128.
// The clip is exact: no tolerance, no plane shift, no failure but capacity. The float lpPoly (poly.h) carries a
// polyhedron's rounded floats where floats are wanted: mass, render meshes, site draws, the masonry plan.
//
// Coordinates are the grid's (geom.h): grid units of 2^-16 m in the object frame, every plane in range, so every
// vertex, classification and product stays inside geom.h's bit budget. Floats only come out of it: each vertex rounded
// once to the float nearest the exact point (lpXPoly_Round), and masses in doubles from those floats (the plan's rule
// 22: thresholds are deterministic doubles from canonical floats).
//
// The defining triple. Each vertex keeps three of its faces whose planes meet only there, and the point they gave when
// the vertex was made (Cramer's rule, so the triple's order does not matter). A clip that drops a face through a kept
// vertex (only a vertex exactly on the cutting plane can lose one) picks the triple again: the cap and the two faces
// whose cap edges meet at the vertex, which always meet in one point (the cap edges are not collinear). The cached
// point is kept as it was, not recomputed from the new triple: it is still the same point (the validator checks the
// incidence), and both halves of a clip, which may re-pick differently, keep the same values for it. The planes are not
// kept by value: a vertex always has three faces of its own to name (C5's lpShape stores face triples, not planes), and
// indices cost 3 bytes against 72.

#pragma once

#include "geom.h"
#include "poly.h"

#define LP_XPOLY_MAX_VERTICES LP_POLY_MAX_VERTICES
#define LP_XPOLY_MAX_FACES LP_POLY_MAX_FACES
#define LP_XPOLY_MAX_INDICES LP_POLY_MAX_INDICES

// The faces of the box at the grid's range that lpXPoly_FromPlanes starts from: one surviving means the half-spaces
// were unbounded (or reach past the grid's range)
#define LP_TAG_RANGE ( -3 )

typedef struct lpXFace
{
	lpIPlane plane; // canonical; the polyhedron is on its inside, n.x <= d
	uint16_t first; // first index into the index array
	uint8_t count;	// vertex count of the face loop
	uint8_t material;
	int32_t tag;
} lpXFace;

// Fixed capacity, so clipping never allocates. Face loops are counter clockwise seen from outside. Every face holds
// exactly the vertices on its plane, and every vertex is strictly inside every other face's plane.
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
	int64_t unchanged;
	int64_t cut;
	int64_t empty;
	int64_t overflows; // out of vertices, faces or indices: the clip did nothing
	int64_t touching;  // cuts with a vertex exactly on the plane (kept, and joining the cap)
	int64_t classifications;
	int64_t vertices; // made where an edge crosses the plane
	int64_t repicked; // kept vertices whose triple lost a face
} lpXClipStats;

// Copies the used part
void lpXPoly_Copy( lpXPoly* out, const lpXPoly* in );

// ---- clipping in a vertex pool (milestone 11a, C2b) ----
//
// A clip keeps most of its input's vertices, and copying each one (its point, doubles and triple: 91 bytes) into the
// output was most of the exact Voronoi stage's bookkeeping (C2). A working polyhedron (lpXCell) names its vertices by
// their place in a pool (lpXPool) that holds each point and its doubles once: a clip copies a 2-byte reference and the
// triple of each vertex it keeps, and appends the vertices it makes to the pool. Cells are what the builders clip
// (the Voronoi stage, lpXPoly_FromPlanes and through it the merge's pieces, the weld test); lpXPoly stays the result
// and the public form, and lpXCell_ToPoly makes it value for value as lpXPoly_Clip's sequence of clips would have.
//
// A pool belongs to one job or one thread, never shared, so nothing in it depends on scheduling. Its first `base`
// vertices (a job's parent: lpXPool_Load) outlive the cells made from them; lpXPool_Restart drops the rest, for the next
// cell. A clip needs room for LP_XPOLY_MAX_VERTICES new vertices: lpXPool_Reserve makes it before each clip, moving the
// cell's own vertices down to the base when the pool is nearly full (counted; another cell's references above the base
// go stale). A cell's references increase along its vertex list (a clip keeps vertices in order and appends new ones
// above every live one), so the move runs forward in place, and it changes no value.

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

// Room for the builders below that take one (about 100 KB): one per job or thread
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
// down to it (no value changes; other cells' references above the base go stale)
void lpXPool_Reserve( lpXPool* pool, lpXCell* cell );

// lpXPoly_ClipCounted on a cell: the same decisions, the same output once made a polyhedron. The pool needs room
// (lpXPool_Reserve): without it the clip does nothing and returns lp_clipOverflow (counted). `out` must not alias `in`.
lpClipResult lpXCell_Clip( const lpXCell* in, lpXPool* pool, const lpIPlane* plane, uint8_t material, int32_t tag, lpXCell* out,
						   lpXClipStats* stats );

// Copies the used part
void lpXCell_Copy( lpXCell* out, const lpXCell* in );

// The cell as a polyhedron: its vertices' points and doubles from the pool, in its order
void lpXCell_ToPoly( const lpXCell* cell, const lpXPool* pool, lpXPoly* out );

// Keep the part with n.x <= d. Exact in every case: a vertex on the plane stays and joins the cap; an edge crossing it
// gets a new vertex (its two faces and the plane); a face that meets the plane in a vertex or an edge only is kept when
// it has a vertex strictly inside, dropped otherwise; nothing outside the plane (a face may lie in it): unchanged, `out`
// not written; nothing strictly inside: empty. The cap (the plane, material, tag) is the last face, chained from the
// half-edges the plane left unmatched. Clipping by a plane and by its exact negation gives two halves whose caps hold
// the same vertices, value for value, in opposite orders. lp_clipOverflow when a limit is reached (`out` is then
// garbage); lp_clipFailed only for an input that is not a valid polyhedron (asserted). `out` must not alias `in`.
lpClipResult lpXPoly_Clip( const lpXPoly* in, const lpIPlane* plane, uint8_t material, int32_t tag, lpXPoly* out );

// lpXPoly_Clip, counted into stats (NULL: not counted)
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

// The intersection of half-spaces: the box at the grid's range clipped by each in turn, as a cell in work's pool
// (materials and tags NULL: 0 and LP_TAG_EXTERIOR). A face's material and tag are its plane's; of planes repeated, the
// first one's.
lpXBuild lpXPoly_FromPlanes( const lpIPlane* planes, const uint8_t* materials, const int32_t* tags, int count, lpXPoly* out,
							 lpXWork* work );

// The snap of the conversions below: a normal's largest component 2^23, within 8.4e-8 rad of the float one
#define LP_XPOLY_SNAP_BITS 23

// A box from six snapped planes (lpIPlane_MakeSnapped), each through the grid point nearest its face's centre in metres
lpXBuild lpXPoly_MakeBox( lpVec3 halfExtents, lpTransform transform, uint8_t material, lpXPoly* out, lpXWork* work );

// A float polyhedron converted (for tests and tools; authored parts take lpXPoly_FromPart, xhull.h):
// each face's plane snapped through the grid point nearest the mean of its vertices, which are offset by `origin` first
// (metres: the poly's frame in the grid's), then lpXPoly_FromPlanes. Faces keep their material and tag; a face whose
// snapped plane does not bound the result (redundant, or repeated) is lost.
lpXBuild lpXPoly_FromPoly( const lpPoly* poly, lpVec3 origin, lpXPoly* out, lpXWork* work );

// Each vertex rounded to the float nearest it, in metres (lpIVertex_RoundToFloat)
void lpXPoly_Round( const lpXPoly* poly, lpVec3* rounded );

// Volume (m^3) and centroid (metres) in doubles from the rounded vertices (the deterministic thresholds' mass)
void lpXPoly_ComputeMass( const lpXPoly* poly, const lpVec3* rounded, double* volume, double centroid[3] );

// Volume and centroid from the exact vertices taken relative to a grid point (each offset exact in int128, then one
// division in double): precise to about 2^-50 of the polyhedron's size, for checks (tiling to 1e-9 and better)
void lpXPoly_ComputeMassPrecise( const lpXPoly* poly, double* volume, double centroid[3] );

// The float polyhedron of the rounded vertices: face planes from the integer ones (unit normal, offset in metres), the
// same loops, materials and tags
void lpXPoly_ToPoly( const lpXPoly* poly, const lpVec3* rounded, lpPoly* out );

// ---- the exact form on a piece's shape (milestone 11a, C5) ----

// The shape of an exact polyhedron (poly.h): its vertices rounded (lpXPoly_Round), its float planes from the integer
// ones (lpXPoly_ToPoly), volume, centroid, bounds and radius from those floats as lpShape_Create computes them, and the
// exact form beside them (each face's plane, each vertex's triple). NULL when the float volume is not positive.
lpShape* lpShape_CreateExact( const lpXPoly* poly );

// The same when the caller has the float polyhedron already (lpXPoly_Round and lpXPoly_ToPoly: a stage that needs the
// floats for a decision before it makes the shape)
lpShape* lpShape_CreateExactFrom( const lpXPoly* poly, const lpPoly* rounded );

// The exact polyhedron of a shape that has its exact form: the same faces, loops, materials, tags and triples, each
// vertex the meeting point of its triple's planes again, with its doubles. The same points exactly; a vertex whose
// triple a clip re-picked comes back in that triple's homogeneous values, not the ones it was first made with (the
// same rational point, so every classification and rounding agrees). False for a float shape (out is not written).
bool lpShape_ToXPoly( const lpShape* shape, lpXPoly* out );

// The same from the parts of an exact form held apart (a fracture job's snapshot: its float polyhedron's faces and
// loops, with the planes and the triples beside it)
void lpXPoly_FromForm( const lpFace* faces, int faceCount, const uint8_t* indices, int indexCount, int vertexCount,
					   const lpIPlane* planes, const uint8_t ( *triples )[3], lpXPoly* out );

// NULL when the polyhedron is valid, else what is wrong. Topology is decided exactly: counts in range, canonical
// planes and no two faces on one plane; faces of three vertices or more, none repeated; a closed 2-manifold, each edge
// in two faces in opposite directions, V - E + F = 2; every vertex exactly on every face whose loop holds it and
// strictly inside every other face's plane; every vertex's triple three faces holding it whose planes meet in one point,
// with the cached point on all three. Then the orientation, counter clockwise from outside: a positive volume.
const char* lpXPoly_Validate( const lpXPoly* poly );

static inline bool lpXPoly_IsValid( const lpXPoly* poly )
{
	return lpXPoly_Validate( poly ) == NULL;
}

// True if vertex va of a and vertex vb of b are the same point: va is on the three planes of vb's triple (by
// incidence, never by cross-multiplying)
bool lpXPoly_SamePoint( const lpXPoly* a, int va, const lpXPoly* b, int vb );

// The exact polyhedron's digest, field by field: counts, the exact points, triples, face planes, loops, materials and
// tags (not the doubles, which only estimate)
uint64_t lpXPoly_Digest( const lpXPoly* poly );

// ---- welds: the grown-plane test (milestone 11a, C3; both ways and on shapes since C7) ----
//
// a reaches b when a, clipped by b's face planes each pushed outward by more than margin |n| (its "growth": the least
// integer t with t > margin |n|, exact), keeps a volume (lpXPoly_GrownInside). a and b nearly overlap when each reaches
// the other: no direction of either one's faces separates the two by more than the margin. Exact (clips and integer
// square roots only), and a superset of distance <= margin: for p in a and q in b at most margin apart,
// n.p - d <= n.q - d + |n| |p - q| <= margin |n| < t on every face of b, so p lies strictly inside b grown, and a,
// which has a volume, keeps one there; the same with the two exchanged. It takes more than distance <= margin only
// where an edge or corner of each faces the other, since grown planes meet margin / sin(theta / 2) out from an edge of
// dihedral angle theta (sqrt(2) margin for a right angle) and further at corners.
//
// C3 built it one way or the other, which held every pair the float weld test of the time took by its vertex tests (it
// went with milestone 11a's C8): a vertex of one within the margin of every face plane of the other is a grown-plane
// test of its own, and passes from far off where it faces a knife edge. Both ways gives that up on purpose. Over the ladder's twelve
// runs (2026-11-28, 16,984 pairs tried in the step, 9,565 welded by the float test) both ways leaves out 73 the float
// test took, every one by its vertex test and every one between 3.05 and 13.8 cm apart for a margin of 3 cm, and takes
// 51 it refused, between 3.06 and 9.2 cm (47 under 4.25 cm, edge to edge). All 9,432 pairs truly within the margin are
// taken by both; beyond it the float test took 133, both ways takes 111, one way or the other would take 640 (up to
// 16.7 cm). The rule is "within the margin", so what is lost was never right.
//
// A grown plane that would leave the grid's range holds all of it and is skipped; so is a clip out of room (both keep
// a superset). margin in grid units, at most 2^20.
bool lpXPoly_GrownInside( const lpXPoly* a, const lpXPoly* b, int64_t margin, lpXWork* work );
bool lpXPoly_NearlyOverlap( const lpXPoly* a, const lpXPoly* b, int64_t margin, lpXWork* work );

// A plane's growth for a margin (grid units, at most 2^20): the least integer t > margin |n|
int64_t lpXPoly_Growth( const lpIPlane* plane, int64_t margin );

// The same answer for two shapes with their exact forms, mostly without a clip: lpTryBond's weld test for two exact
// pieces (world.c; at 1,967 grid units, 3 cm) and lpWorld_ValidateBondGeometry's (at 3.5 cm) since C7b. Each
// direction is first decided on a's own exact vertices (its triples' meeting points) against b's grown planes, exactly:
//   - a vertex of a strictly inside every grown plane of b: a point of a in b's open grown region, so a keeps a volume
//     around it there. a reaches b;
//   - a grown plane of b with every vertex of a on it or beyond: a, the hull of its vertices, has no point strictly
//     inside that plane, so nothing of it is left there. a does not reach b, and the pair is refused;
//   - neither: the clip decides, by the planes some vertex of a is on or beyond (the others cut nothing of a, nor of
//     any part of it).
// No tolerance and no slack: the check and the clip are the same exact classifications (lpIVertex_ClassifyFrom), and
// builds with asserts run the clip behind every checked answer. The order the check asks in changes what it costs,
// never what it says. `how` (or NULL) says what decided each direction.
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
