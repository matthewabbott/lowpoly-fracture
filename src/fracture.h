// SPDX-License-Identifier: MIT
// Fracture patterns: split one convex piece into convex cells.
//
// Every cell is a pure function of the fracture input and its cell index, so cells can be computed in
// any order on any thread and the result is bit-identical.

#pragma once

#include "geom.h"
#include "poly.h"

typedef struct lpFractureInput
{
	// Piece to split, in a frame near the piece (for precision)
	const lpPoly* parent;

	lpVec3 impact;		// impact point in the parent frame
	float radius;		// damage radius
	float fragmentSize; // edge length of the smallest fragments, near the impact
	float plateSize;	// spacing of the few large cells away from the impact
	int maxCells;
	float absorbVolume; // cells smaller than this outside the damage radius are slivers and get absorbed (0: keep)

	lpPatternId pattern;
	lpVec3 axis;	 // grain axis (grain pattern) or pane normal (radial pattern), unit length
	float stretch;	 // grain pattern: how much longer cells are along the grain (e.g. 4)

	uint8_t interiorMaterial;
	uint64_t seed;

	bool snap; // overloaded beam: one tilted cut across `axis` through `impact` instead of the pattern
	// A cut (cut.c) instead of the pattern, its planes in the body frame: a slice's one plane, the piece clipped into
	// its two halves (kept, unbonded); or a chop's floor and roof, into the part inside the floor, the part outside it
	// and inside the roof (both kept, bonded where they meet), and the chip outside both (loose)
	int cutCount;
	lpIPlane cuts[2];

	// Masonry pattern: courses and bricks of this size, bricks running along `axis`, the grid anchored at gridOrigin
	// (the object frame's origin in the parent's frame) so every piece of a wall shares it
	float courseHeight;
	float brickLength;
	lpVec3 gridOrigin;
	// and the plan of its band zone, the same for every piece one impact refractures (impact.c): the impact in the grid's
	// frame (the body frame), the radius it damages bonds out to, and a seed drawn from the impact alone
	lpVec3 gridImpact;
	float outerRadius;
	uint64_t planSeed;
} lpFractureInput;

// Output cells binned by face count and by vertex count; a bin's upper limit (the last has none: INT_MAX)
#define LP_CELL_BINS 8

static inline int lpCellBinLimit( bool faces, int bin )
{
	static const int faceLimits[LP_CELL_BINS] = { 6, 8, 12, 16, 24, 32, 48, INT_MAX };
	static const int vertexLimits[LP_CELL_BINS] = { 8, 12, 16, 24, 32, 48, 64, INT_MAX };
	return faces ? faceLimits[bin] : vertexLimits[bin];
}

static inline int lpCellBin( bool faces, int count )
{
	int bin = 0;
	while ( count > lpCellBinLimit( faces, bin ) )
	{
		bin += 1;
	}
	return bin;
}

// What a fracture job did: counts (lpf_bench --check-fractures) and CPU times, never hashed or branched on
typedef struct lpFractureStats
{
	int failureCount; // cuts not made: a plane a constructor refused, or a clip out of room

	// The pattern
	int sitesDrawn;		  // Voronoi sites placed
	int siteDraws;		  // the draws they took (most are refused)
	int siteGiveUps;	  // draw loops that gave up: LP_SITE_FIRST_DRAWS draws and no site
	int leftWhole;		  // jobs under load whose pattern ejected nothing (lpFractureJob.underLoad)
	int leftWholeCells;	  // and the cells their patterns had made
	int sliversAbsorbed;  // sites dropped for a sliver cell outside the damage radius
	int cellsDropped;	  // cells of the last pass that came out empty or degenerate
	int cutsRefused;	  // radial cuts not made: a part they would leave could not be a cell
	int radialTrees;	  // radial jobs whose wedges were cut as a tree of splits, to lose no sliver
	int patternCells;	  // what the pattern returned
	int cellsRefractured; // cells left for the same impact to refracture at once (masonry over the cell limit)
	int cellsCrumbled;	  // keepers too small to carry load, made debris after the merge (crumbs)

	// Volume that leaves the simulation, by the rule that took it (m^3); only these rules delete volume
	float dustVolume;	  // ejecta below the particle volume
	float sliverVolume;	  // cells left on the piece below the absorb volume
	float noHullVolume;	  // cells that needed a physics hull and got none (impact.c)
	float hullFailVolume; // of it, cells whose hull failed (hullFailsOther): lost by no rule, so it must stay 0
	float droppedVolume;  // masonry cells that came out degenerate

	// The keeper merge (lpXMerge_Cells, xmerge.h)
	int mergeTried;		   // pairs tried
	int mergeTooBig;	   // with more vertices together than a polyhedron holds
	int mergeTooManyEdges; // the merged piece would pass LP_MERGE_MAX_EDGES (xmerge.h): left as two
	int mergePrerejected;  // rejected by the hull volume's lower bound, without a hull
	int mergeHulls;		   // exact hulls built
	int mergeAccepted;
	int mergeRetagged; // faces of merged pieces that are a cell's own, kept by their planes
	int mergeBridges;  // and the faces across the filled-in gap

	// Bonds between the cells (lpFindCellBonds)
	int bondsByTag;		  // through Voronoi face tags
	int bondFacetsJoined; // faces a pair shares past its first (a merged piece's facets), in the pair's one bond
	int bondsByContact;	  // by faces on one plane (lpShape_ContactExact): patterns without sites

	// Physics hulls of the cells that need one (whull.h); a cell that gets none turns to dust
	int hullsBuilt;
	int hullsFaces;		 // of them, from the cell's own faces
	int hullsWelded;	 // of those, with vertices of a corner welded
	int hullsReduced;	 // from fewer of the cell's vertices: expected none
	float reducedVolume; // m^3 the reduced hulls leave out of their cells (the piece keeps its exact shape)
	int hullFailsOther;	 // no hull for a cell that is not thin
	int hullFailsThin;	 // thinner than 0.1 mm (lpShape_IsThin): no hull is asked for
	float thinVolume;	 // their volume, m^3 (in noHullVolume too)

	// Chips
	int ghostsChipped;
	int chipsMade;
	int cascadeSplits; // of them, the finer fragments' (lpFractureJob.cascadeBudget)

	// The cuts
	int exactClips;			 // exact clips of the patterns and the chips
	int clipOverflows;		 // of those, out of room (the cut was not made; in failureCount too)
	int siteDuplicates;		 // Voronoi sites rounded onto an earlier one
	int sitesOutside;		 // and not strictly inside the exact parent
	int sitesUnbisected;	 // and dropped for a bisector that cannot be made (a piece over 128 m long)
	int planeRejects;		 // planes a constructor refused (in failureCount too)
	int partitionsDiscarded; // Voronoi partitions dropped for a cut not made: the piece stays whole

	// Output cells
	int outputCells;
	int maxFaces;
	int maxVertices;
	int faceBins[LP_CELL_BINS];
	int vertexBins[LP_CELL_BINS];

	float voronoiMs; // CPU time of the job's stages
	float mergeMs;
	float hullMs;
	float bondMs;
	float chipMs;
} lpFractureStats;

#define LP_MAX_SITES 128
// A loop of site draws that has placed no site gives up after this many draws (not this many misses in a row: the
// generator refuses most draws by design, its 1/d density), which touches only pieces the damage barely reaches
#define LP_SITE_FIRST_DRAWS 64

// A cell's site (the patterns' cellSites) is its Voronoi site, or one of these for patterns without sites
#define LP_SITE_NONE ( -1 )		  // classified by its distance from the impact (lpFracture_ClassifyCell)
#define LP_SITE_LOOSE ( -2 )	  // masonry: a loose brick or a chip of one, which flies (by its volume)
#define LP_SITE_KEEP ( -3 )		  // masonry: a band, a filler, a block or a plate, which stays on the piece
#define LP_SITE_REFRACTURE ( -4 ) // masonry over the cell limit: stays, and the same impact refractures it at once

// The Voronoi pattern's sites (impact and grain), at most LP_MAX_SITES, in the parent's frame; the exact Voronoi stage
// (xvoronoi.h) snaps them to the grid. Returns the count; tally (or NULL) gains siteDraws and siteGiveUps.
int lpFracture_VoronoiSites( const lpFractureInput* input, lpVec3* sites, int* tally );
// The same with another limit in place of LP_SITE_FIRST_DRAWS (INT_MAX: none), for tests of the rule
int lpFracture_VoronoiSitesWithin( const lpFractureInput* input, lpVec3* sites, int* tally, int firstDraws );

// A face two cells of one fracture share
typedef struct lpCellBond
{
	int a, b;		   // cell indices, a < b
	lpContact contact; // normal points from cell a to cell b
} lpCellBond;

// Shared faces between the cells of one fracture: Voronoi cells' through the face tags, other patterns' where two cells
// hold one plane and its negation (lpShape_ContactExact). Counted into stats (or NULL).
int lpFindCellBonds( lpShape* const* cells, const int* cellSites, int count, lpCellBond* bonds, int capacity,
					 lpFractureStats* stats );

// Fate of a cell after a fracture
typedef enum lpCellClass
{
	lp_cellKeep,  // stays on the parent body, bonded to its neighbours
	lp_cellPuff,  // particles only
	lp_cellGhost, // ejected as a ghost (no physics body)
	lp_cellLight, // ejected as a light debris body
	lp_cellFull,  // ejected as a full debris body
} lpCellClass;

// What a loose piece of this volume becomes against its material's tier volumes
static inline uint8_t lpLooseClass( float volume, float particle, float ghost, float light )
{
	return volume < particle ? lp_cellPuff : ( volume < ghost ? lp_cellGhost : ( volume < light ? lp_cellLight : lp_cellFull ) );
}

#define LP_MAX_CELL_BONDS ( LP_MAX_SITES * 24 )

// One piece to fracture during an impact: impact.c snapshots its input (phase 1), lpFracture_RunJob computes its
// cells, their fates, hulls and sibling bonds without the world (phase 2, in parallel), impact.c integrates them (3)
typedef struct lpFractureJob
{
	int piece;
	lpVec3 localImpact; // body frame
	lpVec3 center;		// piece centroid; the fracture runs in a frame centered here
	lpImpactDef impact; // what broke it: new bonds between its cells start with the damage it did there
	lpPoly poly;
	// The piece's exact form in the body frame's grid (planes and triples below), which the job cuts by; poly, its
	// floats in a frame at the piece's centre, is what the draws read
	int8_t grain[3]; // the piece's snapped axis
	// Under load (lpWorldDef.fullFractureJobsPerStep): a job whose pattern ejects nothing leaves the piece whole
	// (leftWhole, no cells); impact and grain patterns only, never a snap
	bool underLoad;
	lpIPlane planes[LP_POLY_MAX_FACES];
	uint8_t triples[LP_POLY_MAX_VERTICES][3];
	lpFractureInput input;
	float particleVolume; // tier thresholds of the piece's material, scaled
	float ghostVolume;
	float lightVolume;
	float mergeSlack; // and its merge slack and chip splits: the job runs without the world
	int chipSplits;
	// Finer fragments (lpWorldDef.finerFragments; off when cascadeBudget is 0): after the bonds each loose cell splits
	// in two by an exact plane with probability cascadeQ while its edge (cube root of its volume) is over cascadeFloor
	// grown by cascadeGrowth per break radius from the impact, nearest first, at most cascadeBudget splits a job; the
	// ghost chips are not made then
	float cascadeQ;
	float cascadeFloor;
	float cascadeGrowth;
	int cascadeBudget;

	int cellCount;
	bool leftWhole; // out: the job stopped under load (above); the piece is to be marked as weakened
	lpShape* cells[LP_MAX_SITES];
	int cellSites[LP_MAX_SITES];
	uint8_t cellClass[LP_MAX_SITES];
	lpPhysHull* hulls[LP_MAX_SITES];
	uint8_t hullPaths[LP_MAX_SITES]; // lpHullPath: how each hull was made (counted, and for the checks; never hashed)
	bool hullWelded[LP_MAX_SITES];
	int bondCount;
	lpCellBond* bonds; // LP_MAX_CELL_BONDS
	lpFractureStats stats;
} lpFractureJob;

// Room for one job (about 4.5 MB): one per worker thread, or one per job; nothing a job computes depends on what its
// room held before
typedef struct lpFractureWork lpFractureWork;
// Whether a job under load may stop after its pattern (lpFractureJob.underLoad)
bool lpFracture_HasCheapForm( int pattern, bool snap );
lpFractureWork* lpFractureWork_Create( void );
void lpFractureWork_Destroy( lpFractureWork* work );

// Phase 2 of an impact: the cells (in the body frame), their fates, the physics hulls of those that need one, and the
// bonds between those that stay. A pure function of the job's snapshot, which it leaves as it was; zeroes the stats
// first. A job the merge leaves with one cell that no chips will split stops there (the piece stays whole), as does a
// job under load whose pattern ejected nothing. lpFracture_RunJob makes its own room; lpFracture_RunJobIn takes one.
void lpFracture_RunJob( lpFractureJob* job );
void lpFracture_RunJobIn( lpFractureJob* job, lpFractureWork* work );

// A job's piece, world-free: its exact shape copied into the job's frame (at the shape's centroid; faces cut by an
// earlier fracture tagged LP_TAG_CUT), its grain, and the impact, in the piece's body frame, moved into the job's
// frame with the masonry grid's origin and the plan's point (the input's other fields are the caller's). impact.c
// sets a piece's job up with it, and the tests a polyhedron's (test_pattern.h).
void lpFractureJob_SetPiece( lpFractureJob* job, const lpShape* shape, const int8_t grain[3], lpVec3 localImpact );

// The job's pattern alone, as lpFracture_RunJob runs it: the cells in the body frame and their sites; returns the
// count. *xcells (or NULL) gets a Voronoi pattern's exact cells, inside work, or NULL for another pattern.
struct lpXPoly;
int lpFracture_RunPattern( const lpFractureJob* job, lpFractureWork* work, lpShape** cells, int* cellSites,
						   lpFractureStats* stats, struct lpXPoly** xcells );

// Frees the cells and hulls a job still owns
void lpFracture_FreeJob( lpFractureJob* job );

// The digest of a finished job's output, exact bits in order: every cell with its exact form and site, with two cells
// or more its class and physics hull, then every bond. A replay compares it with the recorded one.
uint64_t lpFractureJob_Digest( const lpFractureJob* job );

// ---- snapshots (read back by check/fcheck.h) ----

// A recording's digests are of this version; only this version reads
#define LP_JOB_SNAPSHOT_VERSION 8
#define LP_JOB_SNAPSHOT_MAX 8192 // bytes a snapshot takes at most

// Everything lpFracture_RunJob and the integration read of a job, little-endian with exact float bits, behind a magic
// and a version and followed by a checksum. Writes it when it fits in capacity (bytes may be NULL); returns its size.
int lpFractureJob_Write( const lpFractureJob* job, uint8_t* bytes, int capacity );

// The job's fields a snapshot holds before its polyhedron, in their order, and what a read takes: an int in [lo, hi], a
// float or each of a vector's within +-hi (m for coordinates and lengths)
typedef enum lpSnapKind
{
	lp_snapInt,
	lp_snapByte,
	lp_snapBool,
	lp_snapU64,
	lp_snapF32,
	lp_snapVec3,
} lpSnapKind;

typedef struct lpSnapField
{
	int offset;
	lpSnapKind kind;
	double lo, hi;
} lpSnapField;

#define LP_SNAP_FAR 1e4
extern const lpSnapField lp_snapFields[];
extern const int lp_snapFieldCount;

// The digest of what a job was given: its snapshot's checksum. The world asks it and lpFractureJob_Digest before and
// after a fracture hook (a hook may change nothing of a job).
uint64_t lpFractureJob_InputDigest( const lpFractureJob* job );

// What sees each finished job (lpWorld_SetFractureHook, world.h)
typedef void lpFractureHook( void* context, const lpFractureJob* job );

// Whether a cell leaves its piece (ejecta): a loose brick or a chip of one, or a cell with no masonry role whose
// centroid lies inside the break radius. One rule: the classification, the under-load test and the dust count ask it.
bool lpFracture_CellEjected( const lpFractureJob* job, const lpShape* cell, int site );
// Stages of lpFracture_RunJob the validators (check/fcheck.h) run again: a pattern cell's fate before the merge, in the
// body frame (ejecta go by volume, slivers that stay turn to dust, the rest stay);
uint8_t lpFracture_ClassifyCell( const lpFractureJob* job, const lpShape* cell, int site );
// and the chips of ghost cell `cell` while the job has `cellCount` cells (0: left whole; chips holds at most 4).
int lpFracture_ChipGhost( const lpFractureJob* job, int cell, int cellCount, lpShape** chips, lpFractureStats* stats );

// ---- the choices the patterns cut by (xpattern.c): draws and plans on canonical floats ----

// Uniform unit vector by rejection sampling: no trigonometry, so bit-identical everywhere
lpVec3 lpRandomUnitVector( lpRandom* rng );

// The masonry pattern's plan: which courses of the wall's grid an impact loosens and cracks, and how each row is cut. A
// function of the impact and the grid, and of the piece only through its extent on the grid.
enum
{
	lp_masonryMaxCourses = 96, // courses a band zone may span; a taller zone falls back to the impact pattern
	lp_masonryMaxSpans = 512,  // spans of one course's row
};

// One course of a plan, in bricks of that course: brick j spans u in [j l + offset, (j + 1) l + offset]
typedef struct lpMasonryCourse
{
	int k;			 // the course: y in [k h, (k + 1) h] on the grid
	int first, last; // its loose bricks (first > last: none)
	int left, right; // its band zone, between these head joints
} lpMasonryCourse;

typedef enum lpMasonryMode
{
	lp_rowBricks, // fillers, cracked bands and loose bricks
	lp_rowWhole,  // a course with loose bricks is one cell, refractured at once
} lpMasonryMode;

typedef struct lpMasonryPlan
{
	float h, l;
	float ui, yi;		// the impact on the grid: along the run and up
	float r;			// bricks whose centres lie inside the inner oval come loose
	float ru, ry;		// the outer oval's half-extents along the run and up
	float colLo, colHi; // the column (grid u) the zone stands in; -FLT_MAX or FLT_MAX: the wall's end, no block
	uint64_t seed;
	int count;
	lpMasonryCourse courses[lp_masonryMaxCourses];

	// How this piece is cut by it (lpMasonryPlan_Make)
	lpVec3 run;						  // the bricks' direction: the piece's axis, level
	bool blockLo, blockHi;			  // a block either side of the column
	bool plateLo, plateHi;			  // a plate below and above the zone
	lpMasonryMode mode;
	int group;	// loose bricks are cut in groups of this many
	bool chips; // and chipped near the centre
	bool slabs; // every course of the zone one cell
} lpMasonryPlan;

// A span of a course's row: it ends at `hi` (grid u) and starts where the one before it ended (the first at the
// column's side, the last at the column's other side)
typedef struct lpMasonrySpan
{
	float hi;
	int site; // LP_SITE_KEEP, LP_SITE_LOOSE or LP_SITE_REFRACTURE
	int brick;
	bool chip;
} lpMasonrySpan;

// Checked before the plan counts: course and brick indices stay under LP_MASONRY_INDEX_MAX, a row under
// LP_MASONRY_ROW_MAX bricks
#define LP_MASONRY_INDEX_MAX ( 1 << 20 )
#define LP_MASONRY_ROW_MAX 4096

// The plan for input's parent with room for `capacity` cells. 1: made. 0: the zone misses the piece. -1: past what the
// plan counts with (the impact pattern instead).
int lpMasonryPlan_Make( const lpFractureInput* input, int capacity, lpMasonryPlan* plan );

// Course c's row, left to right: writes its spans (room for lp_masonryMaxSpans) and returns their count
int lpMasonryPlan_Row( const lpMasonryPlan* plan, const lpMasonryCourse* c, lpMasonrySpan* spans );

// The seed of a loose brick's chips: any piece cut by the plan chips it alike
uint64_t lpMasonryPlan_BrickSeed( const lpMasonryPlan* plan, int k, int brick );
