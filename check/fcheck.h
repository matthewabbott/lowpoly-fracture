// SPDX-License-Identifier: MIT
// Fracture jobs checked (milestone 11a): a job's snapshot to and from bytes and the validators that say what
// "fractures exactly" means, with the census of coordinates and edges the exact grid needs. A library of its own
// (lpf_check) for the tests and the bench: the engine does not link it (a job's digests, which the engine asks around
// a fracture hook, are beside the job in src/fracture.h).
// Pure (the validators re-run a job's pattern and stages on their own copies), but for the census of a world's parts.
// No file I/O: lpf_bench --check-fractures, --record-fractures and --replay-fractures do that (bench/fractures.c).
// Validators run sequentially (in phase 3, or in a replay); nothing they compute reaches the simulation. Every cell
// is judged on its exact form (the engine makes no shape without one: C8), exactly; a shape without it is not theirs
// to check (an assert). What a violation's floats show (how far, how much) only sizes it.

#pragma once

#include "fracture.h"

// ---- snapshots ----

// 2: the masonry plan's impact, outer radius and seed; 3: the piece's exact form; 4: whether the job is under load;
// 5: no float clip's tolerance and no flag for a job without its exact form (milestone 11a's C8: there is none);
// 6: the same bytes, and a job's digest covers more (the review of 11a: the exact form of its cells and its hulls'
// face loops), so a recording's digests are of this version. Only this version reads.
#define LP_JOB_SNAPSHOT_VERSION 6
#define LP_JOB_SNAPSHOT_MAX 8192 // bytes a snapshot takes at most

// Everything lpFracture_RunJob reads (the poly and its exact form, the input, the tier thresholds, the merge slack and the chip splits),
// the job's centre and local impact, and the impact that broke it (which the integration reads), little-endian with
// exact float bits, behind a magic and a version and followed by a checksum. Writes it when it fits in capacity
// (bytes may be NULL) and returns its size either way.
int lpFractureJob_Write( const lpFractureJob* job, uint8_t* bytes, int capacity );

// Parses a snapshot into job, ready to run: its bonds array must be allocated (lpFractureJob_Create) and it must own no
// cells. False, leaving the job empty, when the bytes are short or long, fail the checksum, are of another version, or
// hold a value out of range (counts past the polyhedron's limits, an index past its vertices, a float that is not finite).
bool lpFractureJob_Read( lpFractureJob* job, const uint8_t* bytes, int size );

// A job for replays and checks, with its bonds array and no cells; destroying it frees its cells and hulls too
lpFractureJob* lpFractureJob_Create( void );
void lpFractureJob_Destroy( lpFractureJob* job );

// ---- the counts, field by field ----

// How a field of lpFractureStats, lpFractureCheck or lpShapeCensus sums over jobs
typedef enum lpCountKind
{
	lp_countInt,	   // int, added
	lp_countIntMax,	   // int, the largest kept
	lp_countBins,	   // int[LP_CELL_BINS], added
	lp_countFloat,	   // float, added
	lp_countMs,		   // float, added: a CPU time, which differs from run to run (not a count)
	lp_countDouble,	   // double, added
	lp_countDoubleMax, // double, the largest kept
	lp_countDoubleMin, // double, the least kept (DBL_MAX: none yet)
} lpCountKind;

// One field: its key in lpf_bench's counts (JSON; a dotted key is one inside an object, "hulls.cells" for
// "hulls": {"cells": ...}, and the fields of one object are listed together), where it is, and how it sums
typedef struct lpCountField
{
	const char* name;
	int offset;
	lpCountKind kind;
} lpCountField;

extern const lpCountField lp_fractureStatsFields[];
extern const int lp_fractureStatsFieldCount;
extern const lpCountField lp_fractureCheckFields[]; // its census is lpShapeCensus's fields
extern const int lp_fractureCheckFieldCount;
extern const lpCountField lp_shapeCensusFields[];
extern const int lp_shapeCensusFieldCount;

// Sums one struct's fields into a total, as each field's kind says
void lpCountFields_Add( const lpCountField* fields, int count, void* total, const void* one );

// Sums one job's stats into a total (counts and times added, maxima kept)
void lpFractureStats_Add( lpFractureStats* total, const lpFractureStats* one );

// ---- validators ----

// The exact grid of milestone 11a: 2^-16 m, within +-128 m of the object's origin
#define LP_CHECK_GRID ( 1.0 / 65536.0 )
#define LP_CHECK_RANGE 128.0
// Volumes are summed in double from the exact points (each precise to about 2^-50 of its cell), so tiling is held to
// this, not to zero
#define LP_CHECK_TILING 1e-9

// Coordinates, edges and close vertices of some shapes, each in its object frame
typedef struct lpShapeCensus
{
	int shapes;
	double maxCoordinate; // the largest |x|, |y| or |z| of a vertex
	int beyondRange;	  // vertices past LP_CHECK_RANGE
	double minEdge;
	double minFaceArea;
	int closePairs;		// vertex pairs of one shape closer than the grid step
	int gridCollisions; // distinct vertices of one shape that round to the same grid point
	int maxFaces;
	int maxVertices;
} lpShapeCensus;

// What the validators found, summed over jobs. A violation is any nonzero error ("fractures exactly").
typedef struct lpFractureCheck
{
	int jobs;		  // validated: the jobs with two cells or more
	int patternCells; // what the pattern gave again
	int outputCells;

	// a. tiling: the pattern cells' volumes sum to the parent's
	int tilingViolations; // jobs off by more than LP_CHECK_TILING of the parent's volume
	int tilingGaps;		  // of those, jobs off by more than 1e-3: a cell missing, not rounding
	double tilingMaxError; // relative

	// b. overlap: pattern cells whose intersection has volume (one clipped by the other's planes, exactly)
	int overlapPairs; // pairs whose bounds meet
	int overlapViolations;
	double overlapMax; // m^3
	double overlapMaxRelative; // of the smaller cell
	double overlapTotal;

	// c. siblings: every cut face of a pattern cell (one on none of the parent's planes) against the faces of the other
	// cells on its exactly negated plane
	int siblingFaces;
	int siblingExact;	// its twin: one face on the exactly negated plane with the same vertices
	int siblingCovered; // covered by faces on the exactly negated plane that reach past it, or by several, which meet it
						// at T-junctions (a masonry plate under its bricks, radial rings across a wedge's side): all
						// they can do
	int siblingNear;	// neither, but covered in floats by faces on a near plane (normals within 0.9999, offsets within
						// 1 mm; uncovered under 1e-3 of it or 1e-8 m^2): a violation
	int siblingUnmatched; // a violation
	double siblingMaxDistance;	   // of a near face's vertex from the faces covering it, m
	double siblingUnmatchedArea;   // in total, m^2
	double siblingMaxUnmatchedArea;

	// d. validity of the output cells
	int invalidCells; // cells the exact validator refuses (lpXPoly_Validate)
	int exactCells;	  // output cells judged; of their floats (rounding: measured, not violations):
	int floatDegenerateFaces; // faces whose float vertices span no area
	int floatSameVertices;	  // pairs of distinct vertices that round to one float point
	double maxConvexExcess;	  // a float vertex outside one of its cell's float planes, m
	double maxPlanarity;	  // a float vertex off its own face's plane, m

	// e. merge containment: every keeper before the merge inside one cell after it
	int keepersChecked;
	int containViolations;
	double maxContainExcess; // of a keeper in no cell: a float vertex outside the best cell's planes, m

	// f. chips: they tile their ghost cell without overlap
	int chipSets;
	int chipViolations;
	double chipMaxTilingError; // relative
	double chipMaxOverlap;	   // m^3
	int chipMismatches;		   // chips made again that differ from the job's: never, the stage is pure

	// g. census of the output cells (in the object frame: the job's centre plus its poly)
	lpShapeCensus census;

	// h. hulls (milestone 11a, C6): the job's own hull of every cell that needs one and is not thin
	// (lpShape_CreateHull, src/whull.h), measured against its cell
	int hullCells;
	int hullsFaces;		// from the cell's own faces
	int hullsWelded;	// of those, with vertices welded
	int hullsReduced;	// from fewer of its vertices: expected none (tools/check-fractures.py --strict fails on one)
	int hullsNone;		// no hull: a violation
	int hullsInvalid;	// a hull the physics engine's validator refuses: a violation
	int hullMaxEdges;
	double hullReducedLoss;	 // m^3 the reduced hulls leave out
	double hullMaxOffPlane;	 // a face's vertex off that face's plane, m
	double hullMaxOutside;	 // a hull's vertex outside one of its planes, m (convexity)
	double hullMaxCut;		 // a cell's vertex outside its hull's planes, m
	double hullMaxVolumeOff; // the hull's volume against the cell's, relative
	int validatorOverflows; // measurements that ran out of room even in halves: checks not made, which are violations
	int measuresHalved;		// measurements made on a cell cut in halves, for the room (two many-sided cells; none expected)
} lpFractureCheck;

void lpFractureCheck_Init( lpFractureCheck* check );
void lpFractureCheck_Add( lpFractureCheck* total, const lpFractureCheck* one );
int lpFractureCheck_Violations( const lpFractureCheck* check );

// Validates a finished job (before it is integrated): runs its pattern again for a to c, the job again without chips
// for e and f when it chipped, and checks its own cells for d and g. Adds to check.
void lpFractureJob_Validate( const lpFractureJob* job, lpFractureCheck* check );

// The checks one by one, on cells in one frame (tests inject faults through these). Tiling returns the relative error.
// The cells are checked on their exact form (volumes from the exact points, overlap by exact clips, validity by
// lpXPoly_Validate, containment by classification); Tiling takes the exact parent.
struct lpXPoly;
double lpFractureCheck_Tiling( lpFractureCheck* check, const struct lpXPoly* parent, lpShape* const* cells, int count );
void lpFractureCheck_Overlap( lpFractureCheck* check, lpShape* const* cells, int count );
// With the parent's exact planes: a face on none of them is a cut face
void lpFractureCheck_Siblings( lpFractureCheck* check, const lpIPlane* planes, int planeCount, lpShape* const* cells,
							   int count );
void lpFractureCheck_Cells( lpFractureCheck* check, lpShape* const* cells, int count ); // d, and the census
// h, for one cell that needs a hull: the hull it got (NULL: none) and how it was made (lpHullPath, whull.h)
void lpFractureCheck_Hull( lpFractureCheck* check, const lpShape* cell, const lpPhysHull* hull, int path, bool welded );
void lpFractureCheck_Containment( lpFractureCheck* check, lpShape* const* inner, int innerCount, lpShape* const* outer,
								  int outerCount );
void lpFractureCheck_Chips( lpFractureCheck* check, const lpShape* cell, lpShape* const* chips, int count );

// ---- the parts a scene authored ----

typedef struct lpPartCensus
{
	int parts;
	int groundParts;
	lpShapeCensus all;
	lpShapeCensus noGround; // the ground is one big slab, far past any part
} lpPartCensus;

void lpShapeCensus_Init( lpShapeCensus* census );
void lpShapeCensus_Add( lpShapeCensus* census, const lpShape* shape );

// Every piece's shape as it stands (at scene build: every authored part before any fracture)
void lpWorld_CensusParts( const lpWorld* world, lpPartCensus* census );
