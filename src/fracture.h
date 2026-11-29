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

// Output cells by face count (up to 6, 8, 12, 16, 24, 32, 48, and more) and by vertex count (up to 8, 12, 16, 24, 32, 48,
// 64, and more)
#define LP_CELL_BINS 8

// The upper limit of a bin (the last has none: INT_MAX)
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

// What a fracture job did. Counted and timed, never hashed and never branched on: deterministic counts (lpf_bench
// --check-fractures), CPU times that are not.
typedef struct lpFractureStats
{
	int failureCount; // cuts not made: a plane a constructor refused, or a clip out of room (never seen on the runs)

	// The pattern
	int sitesDrawn;		  // Voronoi sites placed (the first pass)
	int siteDraws;		  // the draws they took: three loops (inner, ring, far), most draws refused
	int siteGiveUps;	  // loops that gave up: LP_SITE_FIRST_DRAWS draws and no site
	int leftWhole;		  // jobs under load that stopped after the pattern: it ejected nothing (lpFractureJob.underLoad)
	int leftWholeCells;	  // and the cells their patterns had made
	int sliversAbsorbed;  // sites dropped because their cell was a sliver outside the damage radius
	int cellsDropped;	  // cells of the last pass that came out empty or degenerate
	int cutsRefused;	  // cuts of the radial pattern not made: a part they would leave could not be a cell (xpattern.c)
	int radialTrees;	  // radial jobs whose wedges were cut as a tree of splits, to lose no sliver (xpattern.c)
	int patternCells;	  // what the pattern returned
	int cellsRefractured; // cells left whole for the same impact to refracture at once (masonry over the cell limit)

	// Volume that leaves the simulation, by the rule that took it (m^3): only these rules delete volume, and a cell a
	// pattern has no room for is never dropped
	float dustVolume;	 // ejecta below the particle volume: a puff of particles
	float sliverVolume;	 // cells left on the piece below the absorb volume: dust
	float noHullVolume;	 // cells that needed a physics hull and got none: dust (impact.c)
	float hullFailVolume; // of it, cells whose hull was asked for and failed (hullFailsOther): volume lost by no rule,
						  // which must stay 0 (the rest is thinVolume, a rule's)
	float droppedVolume; // pattern cells that came out degenerate (cellsDropped of the masonry pattern)

	// The keeper merge (lpXMerge_Cells, xmerge.h)
	int mergeTried;		  // pairs tried
	int mergeTooBig;	  // with more vertices together than a polyhedron holds
	int mergeTooManyEdges; // the merged piece would have more edges than LP_MERGE_MAX_EDGES (xmerge.h): left as two
	int mergePrerejected; // rejected by the hull volume's lower bound, without a hull
	int mergeHulls;		  // exact hulls built
	int mergeAccepted;
	int mergeRetagged; // faces of merged pieces that are a cell's own, kept by their planes
	int mergeBridges;  // and the faces across the filled-in gap (cut faces)

	// Bonds between the cells (lpFindCellBonds)
	int bondsByTag;		// through Voronoi face tags
	int bondFacetsJoined; // faces a pair of cells shares past its first (a merged piece's facets): in the pair's one bond
	int bondsByContact; // by the faces two cells hold on one plane (lpShape_ContactExact): patterns without sites

	// Physics hulls of the cells that need one (lpShape_CreateHull, whull.h); a cell that gets none turns to dust
	int hullsBuilt;
	int hullsFaces;		 // of them, from the cell's own faces (the first step)
	int hullsWelded;	 // of those, with vertices of a corner welded
	int hullsReduced;	 // from fewer of the cell's vertices (the second step): expected none
	float reducedVolume; // m^3 the reduced hulls leave out of their cells (the piece keeps its exact shape: only its
						 // physics hull is smaller)
	int hullFailsOther; // no hull for a cell that is not thin: both steps were refused (never seen)
	int hullFailsThin;	// thinner than 0.1 mm (lpShape_IsThin): no hull is asked for
	float thinVolume;	// their volume, m^3 (in noHullVolume too)

	// Chips
	int ghostsChipped;
	int chipsMade;

	// The cuts (every one exact)
	int exactClips;		// exact clips of the patterns and the chips (no tolerance, no shift)
	int clipOverflows;	// of those, out of room for the result (the cut was not made; in failureCount too)
	int siteDuplicates; // Voronoi sites rounded onto an earlier one
	int sitesOutside;	// and not strictly inside the exact parent
	int sitesUnbisected; // and dropped for a bisector with an earlier site that cannot be made (a piece over 128 m long)
	int planeRejects;	// planes a constructor refused (a cut not made; in failureCount too)
	int partitionsDiscarded; // Voronoi partitions not used for a cut not made on one side of it: the piece stays whole

	// Output cells
	int outputCells;
	int maxFaces;
	int maxVertices;
	int faceBins[LP_CELL_BINS];
	int vertexBins[LP_CELL_BINS];

	float voronoiMs; // CPU time of a fracture job's stages (impact.c), measured and never branched on
	float mergeMs;
	float hullMs;
	float bondMs;
	float chipMs;
} lpFractureStats;

#define LP_MAX_SITES 128
// A loop of site draws that has placed no site gives up after this many draws. Not "this many refused in a row": the
// generator refuses most draws by design (its 1/d density), so misses in a row come up in jobs that are doing well;
// this rule touches only the pieces the damage barely reaches (docs/research/m11a-exact-fracture.md, "C5c").
#define LP_SITE_FIRST_DRAWS 64

// A cell's site (the patterns' cellSites) is its Voronoi site, or one of these for patterns without sites
#define LP_SITE_NONE ( -1 )		  // classified by its distance from the impact (lpFracture_ClassifyCell)
#define LP_SITE_LOOSE ( -2 )	  // masonry: a loose brick or a chip of one, which flies (by its volume)
#define LP_SITE_KEEP ( -3 )		  // masonry: a band, a filler, a block or a plate, which stays on the piece
#define LP_SITE_REFRACTURE ( -4 ) // masonry over the cell limit: stays, and the same impact refractures it at once

// The sites the Voronoi pattern (impact and grain) draws with a capacity of LP_MAX_SITES, in the parent's frame (a
// grain's unsquashed back from the frame it is drawn in): the exact Voronoi stage (xvoronoi.h) snaps them to the grid
// and cuts by them. Writes up to LP_MAX_SITES sites and returns the count. tally (may be NULL) gains the draws made
// and the loops that gave up (lpFractureStats's siteDraws and siteGiveUps).
int lpFracture_VoronoiSites( const lpFractureInput* input, lpVec3* sites, int* tally );
// The same with another limit in place of LP_SITE_FIRST_DRAWS (INT_MAX: none), for tests of the rule
int lpFracture_VoronoiSitesWithin( const lpFractureInput* input, lpVec3* sites, int* tally, int firstDraws );

// A face two cells of one fracture share
typedef struct lpCellBond
{
	int a, b;		   // cell indices, a < b
	lpContact contact; // normal points from cell a to cell b
} lpCellBond;

// Shared faces between the cells of one fracture. Voronoi cells' are found through the face tags (a lookup, no
// polygon clipping); other patterns' where two cells hold one plane and its negation (lpShape_ContactExact: no
// tolerance). Counted into stats (NULL: not).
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

// What a loose piece of this volume becomes, against its material's tier volumes (lpParticleVolume and the rest):
// particles below the first, a ghost below the second, light debris below the third, full debris above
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
	// The piece's exact form, in the body frame's grid: a plane for each face of poly and three faces for each of its
	// vertices (lpShape's own). The job cuts exactly by it
	// (xpattern.h) and its cells carry theirs; poly, its floats in a frame at the piece's centre, is what the draws read.
	int8_t grain[3]; // the piece's snapped axis (the grain's metric, the planes about an axis)
	// Under load (lpWorldDef.fullFractureJobsPerStep; impact.c sets it before the jobs run): a job whose pattern ejects
	// nothing stops there and leaves the piece whole (leftWhole, no cells). Only for the impact and grain patterns, and
	// never for a snap.
	bool underLoad;
	lpIPlane planes[LP_POLY_MAX_FACES];
	uint8_t triples[LP_POLY_MAX_VERTICES][3];
	lpFractureInput input;
	float particleVolume; // tier thresholds of the piece's material, scaled
	float ghostVolume;
	float lightVolume;
	float mergeSlack; // and its merge slack and chip splits: the job runs without the world
	int chipSplits;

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

// Room for one job (about 4.5 MB; xpattern.h): one per worker thread, or one per job. Nothing a job computes depends on
// what its room held before.
typedef struct lpFractureWork lpFractureWork;
// Whether a job under load may stop after its pattern (lpFractureJob.underLoad): the impact and grain patterns, whose
// cells all stay on the piece when none is thrown out. Not a snap, and not the patterns that cut by plan.
bool lpFracture_HasCheapForm( int pattern, bool snap );
lpFractureWork* lpFractureWork_Create( void );
void lpFractureWork_Destroy( lpFractureWork* work );

// Phase 2 of an impact: the cells, each one's fate, the physics hulls of the cells that need one, and the bonds between
// the ones that stay. A pure function of the job's snapshot, which it leaves as it was (the cells it writes are in the
// body frame; the poly and the input stay in the job's frame). Zeroes the job's stats first. A job the merge
// leaves with one cell that no chips will split stops there (the piece stays whole: no hull, bonds or chips), and so
// does a job under load whose pattern ejected nothing (leftWhole: no cells at all).
// lpFracture_RunJob makes its own room and frees it; lpFracture_RunJobIn takes a worker's.
void lpFracture_RunJob( lpFractureJob* job );
void lpFracture_RunJobIn( lpFractureJob* job, lpFractureWork* work );

// The job's pattern alone, as lpFracture_RunJob runs it: the cells in the body frame with their exact form, and their
// sites; returns the count. With xcells (NULL: not wanted), *xcells is set to the exact cells of a Voronoi pattern, in
// the cells' order and inside work (the merge takes them), or to NULL for another pattern.
struct lpXPoly;
int lpFracture_RunPattern( const lpFractureJob* job, lpFractureWork* work, lpShape** cells, int* cellSites,
						   lpFractureStats* stats, struct lpXPoly** xcells );

// Frees the cells and hulls a job still owns
void lpFracture_FreeJob( lpFractureJob* job );

// The digest of a finished job's output, exact bits in job order: every cell (vertices, faces with planes, tags and
// materials, loops, volume, centroid, radius, bounds, and its exact form: integer planes and triples), its site, and
// with two cells or more its class and its physics hull's points, planes and face loops; then every bond with its
// contact. A replay compares it with the recorded one (lpf_bench --replay-fractures).
uint64_t lpFractureJob_Digest( const lpFractureJob* job );
// ---- snapshots (read back by check/fcheck.h) ----

// Version 6: a recording's digests are of this version (they cover the exact form of the cells and the hulls' face
// loops). Only this version reads.
#define LP_JOB_SNAPSHOT_VERSION 6
#define LP_JOB_SNAPSHOT_MAX 8192 // bytes a snapshot takes at most

// Everything lpFracture_RunJob reads (the poly and its exact form, the input, the tier thresholds, the merge slack and
// the chip splits), the job's centre and local impact, and the impact that broke it (which the integration reads),
// little-endian with exact float bits, behind a magic and a version and followed by a checksum. Writes it when it fits
// in capacity (bytes may be NULL) and returns its size either way.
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

// The stages of lpFracture_RunJob that the validators (check/fcheck.h) run again on their own copies:
// a pattern cell's fate before the merge, once it is in the body frame (ejecta inside the break radius go by volume,
// slivers outside it turn to dust, the rest stay; a masonry cell's site says which it is);
uint8_t lpFracture_ClassifyCell( const lpFractureJob* job, const lpShape* cell, int site );
// and the chips of ghost cell `cell` while the job has `cellCount` cells (0: left whole; chips holds at most 4).
int lpFracture_ChipGhost( const lpFractureJob* job, int cell, int cellCount, lpShape** chips, lpFractureStats* stats );

// ---- the choices the patterns cut by (xpattern.c): draws and plans on canonical floats ----

// Uniform unit vector by rejection sampling: no trigonometry, so bit-identical everywhere
lpVec3 lpRandomUnitVector( lpRandom* rng );

// The masonry pattern's plan (fracture.c): which courses of the wall's grid an impact loosens and cracks, and how each
// course's row is cut. A function of the impact and the grid, and of the piece only through its extent on the grid.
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

// What the plan counts with, checked before it counts: a course or brick index (a position over the course height or
// the brick length) stays under LP_MASONRY_INDEX_MAX, and a course's row (its zone, in bricks) under LP_MASONRY_ROW_MAX
#define LP_MASONRY_INDEX_MAX ( 1 << 20 )
#define LP_MASONRY_ROW_MAX 4096

// The plan for input's parent with room for `capacity` cells. 1: made. 0: the zone misses the piece, which stays
// whole. -1: a zone too tall or too long for the plan, or a grid, an impact or a radius past what it counts with (the
// impact pattern instead).
int lpMasonryPlan_Make( const lpFractureInput* input, int capacity, lpMasonryPlan* plan );

// Course c's row, left to right, as the plan cuts it: writes the spans (lp_masonryMaxSpans of room) and returns how
// many there are
int lpMasonryPlan_Row( const lpMasonryPlan* plan, const lpMasonryCourse* c, lpMasonrySpan* spans );

// The seed of a loose brick's chips, from the plan and the brick: any piece cut by the plan chips it alike
uint64_t lpMasonryPlan_BrickSeed( const lpMasonryPlan* plan, int k, int brick );
