// SPDX-License-Identifier: MIT
// The weld census (lpf_bench --check-welds, and a test): every pair lpTryBond tries, seen through the world's bond
// hook: bonded by a shared face, or asked the weld test (lpShape_NearlyOverlapExact), with the pair's true distance
// (Box3D's GJK, from the backend's extras: the engine does not call it) and the test's time. It counts and never
// decides: a world with a census steps as one without. Also the text helper lpf_bench reports its checks with.
#pragma once

#include "fracture.h"
#include "world.h"
#include "xpoly.h"

#define LP_WELD_BINS 8 // true distances: to 0.1 mm, 1 mm, 1 cm, 3 cm, 3.5 cm, 4.25 cm, 6 cm, farther

typedef struct lpWeldPair
{
	uint64_t tick;
	int a, b;
	float distance; // metres
} lpWeldPair;

// How the two faces of a shared-face bond lie by their exact planes. lpTryBond's face test is in floats
// (lpShape_Contact: normals opposite within 2.6 degrees, the planes within 2 mm where the faces overlap), so it also
// takes faces that are not on one plane: the census counts which.
typedef enum lpFaceKind
{
	lp_faceExact,	 // on exactly opposite planes: what lpShape_ContactExact takes
	lp_faceUnit,	 // exactly antiparallel, a grid unit apart: two authored parts, each rounded to the grid on its own
	lp_faceApart,	 // exactly antiparallel, farther apart: across a sliver that became dust
	lp_faceTurned,	 // tilted by under 1e-6 rad: an authored quarter turn whose quaternion is rounded in floats
	lp_faceTilted,	 // tilted by more: a face a keeper merge bridged, against a neighbour's own
	LP_FACE_KINDS
} lpFaceKind;

typedef struct lpWeldTally
{
	int64_t tried;	  // pairs whose bounds come within the margin
	int64_t byFace;	  // bonded by a shared face
	// The shared faces by the exact planes of the two faces with the largest patch: on exactly opposite planes, or how
	// they miss that (lpFaceKind)
	int64_t faceKinds[LP_FACE_KINDS];
	int64_t examined; // the rest, asked the weld test
	int64_t welds;	  // of them, welded
	int64_t bins[LP_WELD_BINS]; // the welds by true distance
	lpWeldPair farthest;
	int64_t missed; // within the margin by the true distance (less 0.1 mm) and refused: none, by proof
	lpWeldPair firstMissed;
	// Pairs whose GJK distance differs by more than 0.1 mm with the two shapes exchanged (Box3D's GJK is not symmetric:
	// PATCHES.md); the census takes the larger for the true distance
	int64_t gjkTwoAnswers;
	// Welds across more than 0.1 mm of air in the step: [the fractured parent was bonded to this neighbour by a face,
	// by a weld where they touch, by a weld across more than 0.1 mm][to 1 mm, to 1 cm, to 3 cm, farther]
	int64_t gaps[3][4];
	lpWeldStats stats; // the weld test's: what decided each direction
	uint64_t ticks;
	uint64_t worstTicks, worstClipTicks; // in one step
	uint64_t worstTick;					 // the step of worstTicks
	int64_t disagreed; // the census's own run of the weld test against what lpTryBond did: none (the test is pure)
} lpWeldTally;

typedef struct lpBondMade
{
	uint32_t generation;
	uint8_t kind;
} lpBondMade;

typedef struct lpWeldCensus
{
	lpWeldTally at[2]; // when an object is made, and in the step (a fractured piece's cells against its neighbours)

	// The census's own, from here on. How each bond lpTryBond made was made (by its slot, with the slot's generation
	// then: a slot used again by a job's own bond, which is a face, no longer matches): 0 across a shared face, 1 a
	// weld where they touch, 2 a weld across more than 0.1 mm
	LP_ARRAY( lpBondMade ) made;
	const lpWorld* world;
	// The piece about to break and how it holds each neighbour (taken in the fracture hook, while its bonds live)
	int parent;
	int neighbors[256];
	uint8_t neighborKind[256];
	int neighborCount;
	lpWeldWork* work;
	uint64_t tick; // of the step being summed
	uint64_t stepTicks, stepClipTicks;
	lpFractureHook* nextHook; // the fracture hook that was set before the census: called first
	void* nextContext;
} lpWeldCensus;

// A census counting every pair lpTryBond tries in this world from now on (before its scene is built, to see the scene's
// own welds). It takes the world's bond hook, and its fracture hook too (for how a breaking piece held its neighbours),
// calling the one that was set; a fracture hook set after it must do the same (lpf_bench's does).
lpWeldCensus* lpWeldCensus_Create( lpWorld* world );
// The last step's times folded into the worst (call before reading them)
void lpWeldCensus_Finish( lpWeldCensus* census );
// Frees it. The world's hooks are the caller's to clear if the world lives on (lpWorld_SetBondHook, _SetFractureHook).
void lpWeldCensus_Destroy( lpWeldCensus* census );
// The counts as JSON members, the same whatever the worker count; times: the times instead. Returns the length.
int lpWeldCensus_Json( lpWeldCensus* census, bool times, char* out, int capacity );
// Printed: the counts, then the times
void lpWeldCensus_Print( lpWeldCensus* census );
// Pairs within the margin that the weld test refused (none, by its proof), and pairs the census's own run of the test
// decided otherwise than the engine's (none: the test is pure)
int lpWeldCensus_Violations( const lpWeldCensus* census );

// Text appended to a caller's buffer (JSON members, for lpf_bench): what does not fit is counted in length, not written
typedef struct lpCheckText
{
	char* data;
	int size;
	int length;
} lpCheckText;

void lpCheckText_Append( lpCheckText* text, const char* format, ... );
// Prints JSON members (a counts text) a few to a line (an object of them broken too), each line indented
void lpCheckText_Print( const char* members );

// Every live bond joins two pieces that touch (lpTryBond's weld test with 3.5 cm, LP_WELD_CHECK_GRID, where it takes
// 3 cm), and no two bonds join one pair. False, naming the first bond that does not, on stderr.
#define LP_WELD_CHECK_GRID 2294
bool lpWorld_ValidateBondGeometry( const lpWorld* world );
