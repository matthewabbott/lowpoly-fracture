// SPDX-License-Identifier: MIT
// lpf_bench --check-fractures, --record-fractures and --replay-fractures (fractures.h). The bench reaches into the
// core's internals here, as the tests do: the fracture job and its hook are not in lpf.h.

#include "fractures.h"

#include "world.h"
#include "xmerge.h"
#include "xvoronoi.h"

#include <float.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

// A recording: "LPFR", a version, a line of text (the run it came from), then one record per job in the run's order:
// the snapshot's size and bytes (lpFractureJob_Write), the digest of what the job made, the tick. Little-endian.
#define LP_RECORDING_VERSION 1

static void lpWriteU32( FILE* f, uint32_t v )
{
	uint8_t b[4] = { (uint8_t)v, (uint8_t)( v >> 8 ), (uint8_t)( v >> 16 ), (uint8_t)( v >> 24 ) };
	fwrite( b, 1, 4, f );
}

static void lpWriteU64( FILE* f, uint64_t v )
{
	lpWriteU32( f, (uint32_t)( v & 0xFFFFFFFFu ) );
	lpWriteU32( f, (uint32_t)( v >> 32 ) );
}

static const char* const lp_patternNames[5] = { "impact", "grain", "radial", "masonry", "snap" };

static int lpJobPattern( const lpFractureJob* job )
{
	int pattern = (int)job->input.pattern;
	return job->input.snap ? 4 : ( pattern >= 0 && pattern < 4 ? pattern : 0 );
}

static lpBenchFractures* lpBenchFractures_Create( bool check )
{
	lpBenchFractures* bf = calloc( 1, sizeof( lpBenchFractures ) );
	bf->check = check;
	lpFractureCheck_Init( &bf->total );
	for ( int k = 0; k < 5; ++k )
	{
		lpFractureCheck_Init( bf->byPattern + k );
	}
	bf->worstTiling = bf->worstOverlap = bf->worstSibling = bf->worstNear = bf->worstContain = bf->firstInvalid = -1;
	return bf;
}

// One job: its stats, and its checks when asked; index is its place in the run (or the recording)
static void lpBenchFractures_Take( lpBenchFractures* bf, const lpFractureJob* job, int index )
{
	bf->jobs += 1;
	bf->underLoad += job->underLoad ? 1 : 0;
	bf->patterns[lpJobPattern( job )] += 1;
	lpFractureStats_Add( &bf->stats, &job->stats );
	if ( bf->check == false )
	{
		return;
	}
	uint64_t ticks = lpGetTicks();
	lpFractureCheck one;
	lpFractureCheck_Init( &one );
	lpFractureJob_Validate( job, &one );
	lpFractureCheck_Add( &bf->total, &one );
	lpFractureCheck_Add( bf->byPattern + lpJobPattern( job ), &one );
	if ( one.tilingMaxError > bf->worstTilingError )
	{
		bf->worstTilingError = one.tilingMaxError;
		bf->worstTiling = index;
	}
	if ( one.overlapMax > bf->worstOverlapVolume )
	{
		bf->worstOverlapVolume = one.overlapMax;
		bf->worstOverlap = index;
	}
	if ( one.siblingUnmatchedArea > bf->worstSiblingArea )
	{
		bf->worstSiblingArea = one.siblingUnmatchedArea;
		bf->worstSibling = index;
	}
	if ( one.siblingMaxDistance > bf->worstNearDistance )
	{
		bf->worstNearDistance = one.siblingMaxDistance;
		bf->worstNear = index;
	}
	if ( one.maxContainExcess > bf->worstContainExcess )
	{
		bf->worstContainExcess = one.maxContainExcess;
		bf->worstContain = index;
	}
	if ( one.invalidCells > 0 && bf->firstInvalid < 0 )
	{
		bf->firstInvalid = index;
	}
	bf->validateMs += lpGetMilliseconds( ticks );
}

static void lpBenchFractureHook( void* context, const lpFractureJob* job )
{
	lpBenchFractures* bf = context;
	if ( bf->nextHook != NULL )
	{
		bf->nextHook( bf->nextContext, job );
	}
	int index = bf->jobs;
	lpBenchFractures_Take( bf, job, index );
	if ( bf->record != NULL )
	{
		uint8_t bytes[LP_JOB_SNAPSHOT_MAX];
		int size = lpFractureJob_Write( job, bytes, (int)sizeof( bytes ) );
		lpWriteU32( bf->record, (uint32_t)size );
		fwrite( bytes, 1, (size_t)size, bf->record );
		lpWriteU64( bf->record, lpFractureJob_Digest( job ) );
		lpWriteU32( bf->record, (uint32_t)bf->tick );
	}
}

lpBenchFractures* lpBenchFractures_Begin( lpWorld* world, bool check, const char* recordPath, const char* meta )
{
	lpBenchFractures* bf = lpBenchFractures_Create( check );
	if ( recordPath != NULL )
	{
		bf->record = fopen( recordPath, "wb" );
		if ( bf->record == NULL )
		{
			printf( "cannot write %s\n", recordPath );
		}
		else
		{
			size_t length = strlen( meta );
			fwrite( "LPFR", 1, 4, bf->record );
			lpWriteU32( bf->record, LP_RECORDING_VERSION );
			lpWriteU32( bf->record, (uint32_t)length );
			fwrite( meta, 1, length, bf->record );
		}
	}
	if ( check )
	{
		lpWorld_CensusParts( world, &bf->parts );
		bf->haveParts = true;
	}
	bf->nextHook = world->fractureHook;
	bf->nextContext = world->fractureHookContext;
	lpWorld_SetFractureHook( world, lpBenchFractureHook, bf );
	return bf;
}

void lpBenchFractures_End( lpBenchFractures* bf, lpWorld* world )
{
	lpWorld_SetFractureHook( world, bf->nextHook, bf->nextContext );
	if ( bf->record != NULL )
	{
		fclose( bf->record );
		bf->record = NULL;
	}
}

void lpBenchFractures_Free( lpBenchFractures* bf )
{
	free( bf );
}

// ---- printing ----

static void lpPrintBins( const char* name, const int* bins, bool faces, int max )
{
	printf( "%s max %d [", name, max );
	for ( int k = 0; k < LP_CELL_BINS; ++k )
	{
		if ( k < LP_CELL_BINS - 1 )
		{
			printf( "%s<=%d: %d", k > 0 ? ", " : "", lpCellBinLimit( faces, k ), bins[k] );
		}
		else
		{
			printf( ", more: %d", bins[k] );
		}
	}
	printf( "]" );
}

static double lpOrZero( double minimum )
{
	return minimum == DBL_MAX ? 0.0 : minimum;
}

static void lpPrintCensus( const lpShapeCensus* c )
{
	printf( "max |coordinate| %.3f m (%d vertices beyond %.0f m), min edge %.3g m, min face area %.3g m^2, faces max %d, vertices "
			"max %d, close pairs %d, grid collisions %d",
			c->maxCoordinate, c->beyondRange, LP_CHECK_RANGE, lpOrZero( c->minEdge ), lpOrZero( c->minFaceArea ), c->maxFaces,
			c->maxVertices, c->closePairs, c->gridCollisions );
}

void lpBenchFractures_Print( const lpBenchFractures* bf )
{
	const lpFractureStats* s = &bf->stats;
	printf( "        fracture jobs: %d (", bf->jobs );
	for ( int k = 0; k < 5; ++k )
	{
		printf( "%s%s %d", k > 0 ? ", " : "", lp_patternNames[k], bf->patterns[k] );
	}
	printf( "); pattern cells %d (sites %d from %d draws, %d loops gave up, slivers absorbed %d, dropped %d, left for "
			"refracturing %d), cells out %d; under load %d jobs, %d left their piece whole (%d cells)\n",
			s->patternCells, s->sitesDrawn, s->siteDraws, s->siteGiveUps, s->sliversAbsorbed, s->cellsDropped,
			s->cellsRefractured, s->outputCells, bf->underLoad, s->leftWhole, s->leftWholeCells );
	printf( "        volume to dust by rule (m^3): ejecta under the particle volume %.4g, slivers %.4g, cells thinner than "
			"0.1 mm %.4g (%d), degenerate cells %.4g; by no rule: a hull that failed %.4g (%d)\n",
			(double)s->dustVolume, (double)s->sliverVolume, (double)s->thinVolume, s->hullFailsThin, (double)s->droppedVolume,
			(double)s->hullFailVolume, s->hullFailsOther );
	printf( "        clips %d, all exact (out of room %d; cuts not made %d); sites rounded onto another %d, not inside the "
			"piece %d, with no bisector %d; planes a constructor refused %d; partitions not used %d\n",
			s->exactClips, s->clipOverflows, s->failureCount, s->siteDuplicates, s->sitesOutside, s->sitesUnbisected,
			s->planeRejects, s->partitionsDiscarded );
	printf( "        radial jobs cut as a tree of splits, to lose no sliver: %d (cuts refused for a part that is no cell %d)\n",
			s->radialTrees, s->cutsRefused );
	printf( "        merge: %d tried, %d too big, %d past %d edges, %d pre-rejected, %d hulls, %d accepted (own faces kept "
			"%d, bridges %d) | bonds: %d by tag (%d more facets in them), %d by contact | chips: %d ghosts into %d\n",
			s->mergeTried, s->mergeTooBig, s->mergeTooManyEdges, LP_MERGE_MAX_EDGES, s->mergePrerejected, s->mergeHulls,
			s->mergeAccepted, s->mergeRetagged, s->mergeBridges, s->bondsByTag, s->bondFacetsJoined, s->bondsByContact,
			s->ghostsChipped, s->chipsMade );
	printf( "        hulls: %d built: %d from their cell's faces (%d welded), %d reduced (%.4g m^3 left out); none for %d "
			"thin cells, %d failed\n",
			s->hullsBuilt, s->hullsFaces, s->hullsWelded, s->hullsReduced, (double)s->reducedVolume, s->hullFailsThin,
			s->hullFailsOther );
	printf( "        cells out: " );
	lpPrintBins( "faces", s->faceBins, true, s->maxFaces );
	printf( "; " );
	lpPrintBins( "vertices", s->vertexBins, false, s->maxVertices );
	printf( "\n        job cpu ms: pattern %.0f, merge %.0f, hulls %.0f, bonds %.0f, chips %.0f\n", (double)s->voronoiMs,
			(double)s->mergeMs, (double)s->hullMs, (double)s->bondMs, (double)s->chipMs );
	if ( bf->haveParts )
	{
		printf( "        parts at build: %d (%d ground); all: ", bf->parts.parts, bf->parts.groundParts );
		lpPrintCensus( &bf->parts.all );
		printf( "\n                                 without the ground: " );
		lpPrintCensus( &bf->parts.noGround );
		printf( "\n" );
	}
	if ( bf->check == false )
	{
		return;
	}
	const lpFractureCheck* c = &bf->total;
	printf( "        checks of %d jobs (%.0f ms): %d exactness violations (%d of them checks that could not be made; %d measures "
			"made in halves)\n",
			c->jobs, bf->validateMs, lpFractureCheck_Violations( c ), c->validatorOverflows, c->measuresHalved );
	printf( "          a tiling: %d jobs off, %d by more than 1e-3 (max relative error %.3g)\n", c->tilingViolations, c->tilingGaps,
			c->tilingMaxError );
	printf( "          b overlap: %d of %d pairs (max %.3g m^3, %.3g of the smaller cell; total %.3g m^3)\n", c->overlapViolations,
			c->overlapPairs, c->overlapMax, c->overlapMaxRelative, c->overlapTotal );
	printf( "          c siblings: %d cut faces: %d exact, %d covered (T-junctions), %d near (max distance %.3g m), %d unmatched "
			"(%.3g m^2, max %.3g m^2)\n",
			c->siblingFaces, c->siblingExact, c->siblingCovered, c->siblingNear, c->siblingMaxDistance, c->siblingUnmatched,
			c->siblingUnmatchedArea, c->siblingMaxUnmatchedArea );
	printf( "          d cells: %d invalid of %d, judged on their exact form\n", c->invalidCells, c->exactCells );
	printf( "            their floats (rounding, not violations): a vertex %.3g m outside a plane of its cell and %.3g m off "
			"its own face's at most, %d faces of no area, %d vertex pairs on one float point\n",
			c->maxConvexExcess, c->maxPlanarity, c->floatDegenerateFaces, c->floatSameVertices );
	printf( "          e merge: %d keepers, %d outside their cell (max excess %.3g m)\n", c->keepersChecked, c->containViolations,
			c->maxContainExcess );
	printf( "          f chips: %d sets, %d off (max tiling error %.3g, max overlap %.3g m^3), %d mismatches\n", c->chipSets,
			c->chipViolations, c->chipMaxTilingError, c->chipMaxOverlap, c->chipMismatches );
	printf( "          g census of %d cells: ", c->census.shapes );
	lpPrintCensus( &c->census );
	printf( "\n" );
	printf( "          h the jobs' hulls (C6), of %d cells that need one: %d from their faces (%d welded), %d reduced "
			"(%.3g m^3 left out), %d none, %d invalid; most edges %d\n",
			c->hullCells, c->hullsFaces, c->hullsWelded, c->hullsReduced, c->hullReducedLoss, c->hullsNone, c->hullsInvalid,
			c->hullMaxEdges );
	printf( "            a face's vertex off its plane %.3g m, a vertex outside a plane %.3g m, of the cell outside %.3g m, "
			"volume off %.3g\n",
			c->hullMaxOffPlane, c->hullMaxOutside, c->hullMaxCut, c->hullMaxVolumeOff );
	printf( "          worst jobs (replay with --job k): tiling #%d, overlap #%d, siblings unmatched #%d, near #%d, containment "
			"#%d, first invalid #%d\n",
			bf->worstTiling, bf->worstOverlap, bf->worstSibling, bf->worstNear, bf->worstContain, bf->firstInvalid );
	printf( "          by pattern (jobs: max tiling error, max overlap m^3, near sibling faces and their max distance m, max "
			"containment excess m):\n" );
	for ( int k = 0; k < 5; ++k )
	{
		const lpFractureCheck* p = bf->byPattern + k;
		printf( "            %-8s %5d: %.3g, %.3g, %d %.3g, %.3g\n", lp_patternNames[k], p->jobs, p->tilingMaxError, p->overlapMax,
				p->siblingNear, p->siblingMaxDistance, p->maxContainExcess );
	}
}

// ---- counts as JSON ----

typedef struct lpText
{
	char* data;
	int size;
	int length;
} lpText;

static void lpAppend( lpText* t, const char* format, ... )
{
	va_list args;
	va_start( args, format );
	int room = t->size - t->length;
	int n = vsnprintf( t->data != NULL && room > 0 ? t->data + t->length : NULL, room > 0 ? (size_t)room : 0, format, args );
	va_end( args );
	t->length += n > 0 ? n : 0;
}

static void lpAppendInts( lpText* t, const char* name, const int* values, int count, int stride )
{
	lpAppend( t, "\"%s\": [", name );
	for ( int k = 0; k < count; ++k )
	{
		lpAppend( t, "%s%d", k > 0 ? ", " : "", values[k * stride] );
	}
	lpAppend( t, "], " );
}

static void lpAppendCensus( lpText* t, const char* name, const lpShapeCensus* c )
{
	lpAppend( t,
			  "\"%s\": {\"shapes\": %d, \"maxCoordinate\": %.9g, \"beyondRange\": %d, \"minEdge\": %.9g, \"minFaceArea\": %.9g, "
			  "\"closePairs\": %d, \"gridCollisions\": %d, \"maxFaces\": %d, \"maxVertices\": %d}",
			  name, c->shapes, c->maxCoordinate, c->beyondRange, lpOrZero( c->minEdge ), lpOrZero( c->minFaceArea ), c->closePairs,
			  c->gridCollisions, c->maxFaces, c->maxVertices );
}

int lpBenchFractures_Counts( const lpBenchFractures* bf, char* text, int size )
{
	lpText t = { text, size, 0 };
	const lpFractureStats* s = &bf->stats;
	lpAppend( &t, "\"jobs\": %d, ", bf->jobs );
	lpAppendInts( &t, "patterns", bf->patterns, 5, 1 );
	lpAppend( &t, "\"siteDraws\": %d, \"siteGiveUps\": %d, ", s->siteDraws, s->siteGiveUps );
	lpAppend( &t, "\"jobsUnderLoad\": %d, \"leftWhole\": %d, \"leftWholeCells\": %d, ", bf->underLoad, s->leftWhole,
			  s->leftWholeCells );
	lpAppend( &t, "\"sitesDrawn\": %d, \"sliversAbsorbed\": %d, \"cellsDropped\": %d, \"patternCells\": %d, \"outputCells\": %d, ",
			  s->sitesDrawn, s->sliversAbsorbed, s->cellsDropped, s->patternCells, s->outputCells );
	lpAppend( &t, "\"radialTrees\": %d, \"cutsRefused\": %d, ", s->radialTrees, s->cutsRefused );
	lpAppend( &t, "\"cellsRefractured\": %d, \"dustVolume\": %.9g, \"sliverVolume\": %.9g, \"noHullVolume\": %.9g, \"droppedVolume\": %.9g, ",
			  s->cellsRefractured, (double)s->dustVolume, (double)s->sliverVolume, (double)s->noHullVolume,
			  (double)s->droppedVolume );
	lpAppend( &t, "\"failureCount\": %d, ", s->failureCount );
	lpAppend( &t,
			  "\"mergeTried\": %d, \"mergeTooBig\": %d, \"mergeTooManyEdges\": %d, \"mergePrerejected\": %d, "
			  "\"mergeHulls\": %d, \"mergeAccepted\": %d, "
			  "\"mergeRetagged\": %d, \"mergeBridges\": %d, \"bondsByTag\": %d, \"bondFacetsJoined\": %d, \"bondsByContact\": %d, "
			  "\"hullsBuilt\": %d, "
			  "\"hullFailsOther\": %d, \"ghostsChipped\": %d, \"chipsMade\": %d, \"maxFaces\": %d, "
			  "\"maxVertices\": %d, ",
			  s->mergeTried, s->mergeTooBig, s->mergeTooManyEdges, s->mergePrerejected, s->mergeHulls, s->mergeAccepted,
			  s->mergeRetagged,
			  s->mergeBridges, s->bondsByTag, s->bondFacetsJoined, s->bondsByContact, s->hullsBuilt, s->hullFailsOther,
			  s->ghostsChipped, s->chipsMade, s->maxFaces, s->maxVertices );
	lpAppend( &t,
			  "\"hullFailsThin\": %d, \"thinVolume\": %.9g, \"hullFailVolume\": %.9g, \"exactClips\": %d, "
			  "\"clipOverflows\": %d, \"siteDuplicates\": %d, \"sitesOutside\": %d, \"planeRejects\": %d, "
			  "\"sitesUnbisected\": %d, \"partitionsDiscarded\": %d, ",
			  s->hullFailsThin, (double)s->thinVolume, (double)s->hullFailVolume, s->exactClips, s->clipOverflows,
			  s->siteDuplicates, s->sitesOutside, s->planeRejects, s->sitesUnbisected, s->partitionsDiscarded );
	lpAppend( &t, "\"hullsFaces\": %d, \"hullsWelded\": %d, \"hullsReduced\": %d, \"reducedVolume\": %.9g, ", s->hullsFaces,
			  s->hullsWelded, s->hullsReduced, (double)s->reducedVolume );
	lpAppendInts( &t, "faceBins", s->faceBins, LP_CELL_BINS, 1 );
	lpAppendInts( &t, "vertexBins", s->vertexBins, LP_CELL_BINS, 1 );
	if ( bf->haveParts )
	{
		lpAppend( &t, "\"parts\": %d, \"groundParts\": %d, ", bf->parts.parts, bf->parts.groundParts );
		lpAppendCensus( &t, "partsAll", &bf->parts.all );
		lpAppend( &t, ", " );
		lpAppendCensus( &t, "partsNoGround", &bf->parts.noGround );
		lpAppend( &t, ", " );
	}
	if ( bf->check )
	{
		const lpFractureCheck* c = &bf->total;
		lpAppend( &t, "\"violations\": %d, \"checkedJobs\": %d, \"checkedPatternCells\": %d, \"checkedOutputCells\": %d, ",
				  lpFractureCheck_Violations( c ), c->jobs, c->patternCells, c->outputCells );
		lpAppend( &t, "\"tilingViolations\": %d, \"tilingGaps\": %d, \"tilingMaxError\": %.9g, ", c->tilingViolations,
				  c->tilingGaps, c->tilingMaxError );
		lpAppend( &t,
				  "\"overlapPairs\": %d, \"overlapViolations\": %d, \"overlapMax\": %.9g, \"overlapMaxRelative\": %.9g, "
				  "\"overlapTotal\": %.9g, ",
				  c->overlapPairs, c->overlapViolations, c->overlapMax, c->overlapMaxRelative, c->overlapTotal );
		lpAppend( &t,
				  "\"siblingFaces\": %d, \"siblingExact\": %d, \"siblingCovered\": %d, \"siblingNear\": %d, \"siblingUnmatched\": %d, "
				  "\"siblingMaxDistance\": %.9g, \"siblingUnmatchedArea\": %.9g, \"siblingMaxUnmatchedArea\": %.9g, ",
				  c->siblingFaces, c->siblingExact, c->siblingCovered, c->siblingNear, c->siblingUnmatched, c->siblingMaxDistance,
				  c->siblingUnmatchedArea, c->siblingMaxUnmatchedArea );
		lpAppend( &t,
				  "\"invalidCells\": %d, \"maxConvexExcess\": %.9g, \"maxPlanarity\": %.9g, ", c->invalidCells,
				  c->maxConvexExcess, c->maxPlanarity );
		lpAppend( &t, "\"exactCells\": %d, \"floatDegenerateFaces\": %d, \"floatSameVertices\": %d, ", c->exactCells,
				  c->floatDegenerateFaces, c->floatSameVertices );
		lpAppend( &t, "\"keepersChecked\": %d, \"containViolations\": %d, \"maxContainExcess\": %.9g, ", c->keepersChecked,
				  c->containViolations, c->maxContainExcess );
		lpAppend( &t,
				  "\"chipSets\": %d, \"chipViolations\": %d, \"chipMaxTilingError\": %.9g, \"chipMaxOverlap\": %.9g, "
				  "\"chipMismatches\": %d, \"validatorOverflows\": %d, \"measuresHalved\": %d, ",
				  c->chipSets, c->chipViolations, c->chipMaxTilingError, c->chipMaxOverlap, c->chipMismatches,
				  c->validatorOverflows, c->measuresHalved );
		lpAppend( &t,
				  "\"hulls\": {\"cells\": %d, \"faces\": %d, \"welded\": %d, \"reduced\": %d, \"none\": %d, "
				  "\"invalid\": %d, \"maxEdges\": %d, \"reducedLoss\": %.9g, \"maxOffPlane\": %.9g, \"maxOutside\": %.9g, "
				  "\"maxCut\": %.9g, \"maxVolumeOff\": %.9g}, ",
				  c->hullCells, c->hullsFaces, c->hullsWelded, c->hullsReduced, c->hullsNone, c->hullsInvalid,
				  c->hullMaxEdges, c->hullReducedLoss, c->hullMaxOffPlane, c->hullMaxOutside, c->hullMaxCut, c->hullMaxVolumeOff );
		lpAppendCensus( &t, "census", &c->census );
		lpAppend( &t,
				  ", \"worstJobs\": {\"tiling\": %d, \"overlap\": %d, \"siblings\": %d, \"near\": %d, \"containment\": %d, "
				  "\"invalid\": %d}, ",
				  bf->worstTiling, bf->worstOverlap, bf->worstSibling, bf->worstNear, bf->worstContain, bf->firstInvalid );
		lpAppend( &t, "\"byPattern\": {" );
		for ( int k = 0; k < 5; ++k )
		{
			const lpFractureCheck* p = bf->byPattern + k;
			lpAppend( &t,
					  "%s\"%s\": {\"jobs\": %d, \"violations\": %d, \"tilingMaxError\": %.9g, \"overlapMax\": %.9g, \"siblingNear\": %d, "
					  "\"siblingUnmatched\": %d, \"siblingMaxDistance\": %.9g, \"maxContainExcess\": %.9g}",
					  k > 0 ? ", " : "", lp_patternNames[k], p->jobs, lpFractureCheck_Violations( p ), p->tilingMaxError, p->overlapMax,
					  p->siblingNear, p->siblingUnmatched, p->siblingMaxDistance, p->maxContainExcess );
		}
		lpAppend( &t, "}, " );
	}
	lpAppend( &t, "\"countsEnd\": true" );
	return t.length;
}

// ---- replay ----

typedef struct lpReplayJob
{
	int index;
	int tick;
	int pattern;
	int cells;
	float ms[5]; // best of n: pattern, merge, hulls, bonds, chips
	float total;
} lpReplayJob;

static int lpCompareSlowest( const void* a, const void* b )
{
	const lpReplayJob* x = a;
	const lpReplayJob* y = b;
	if ( x->total != y->total )
	{
		return x->total > y->total ? -1 : 1;
	}
	return ( x->index > y->index ) - ( x->index < y->index );
}

static uint32_t lpReadU32( const uint8_t* p )
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t lpReadU64( const uint8_t* p )
{
	return (uint64_t)lpReadU32( p ) | (uint64_t)lpReadU32( p + 4 ) << 32;
}

// A recording read whole, and its records one by one
typedef struct lpRecording
{
	uint8_t* data;
	int size;
	int at; // the next record
	int metaLength;
} lpRecording;

// Prints why and returns false when the file is not a recording of this version
static bool lpRecording_Open( const char* path, lpRecording* rec )
{
	memset( rec, 0, sizeof( *rec ) );
	FILE* f = fopen( path, "rb" );
	if ( f == NULL )
	{
		printf( "cannot read %s\n", path );
		return false;
	}
	fseek( f, 0, SEEK_END );
	long fileSize = ftell( f );
	fseek( f, 0, SEEK_SET );
	if ( fileSize < 12 || fileSize > 0x7FFFFFFF )
	{
		printf( "%s: not a recording (%ld bytes)\n", path, fileSize );
		fclose( f );
		return false;
	}
	int size = (int)fileSize;
	uint8_t* data = malloc( (size_t)size );
	size_t read = fread( data, 1, (size_t)size, f );
	fclose( f );
	uint32_t metaLength = read == (size_t)size ? lpReadU32( data + 8 ) : 0;
	if ( read != (size_t)size || memcmp( data, "LPFR", 4 ) != 0 || lpReadU32( data + 4 ) != LP_RECORDING_VERSION ||
		 metaLength > (uint32_t)size - 12u )
	{
		printf( "%s: not a recording of version %d\n", path, LP_RECORDING_VERSION );
		free( data );
		return false;
	}
	*rec = (lpRecording){ data, size, 12 + (int)metaLength, (int)metaLength };
	return true;
}

// Record `index`: false at the end, or (with *broken set, and why printed) when the rest is truncated or corrupt
static bool lpRecording_Next( lpRecording* rec, int index, const uint8_t** snapshot, int* snapshotSize, uint64_t* digest,
							  int* tick, bool* broken )
{
	if ( rec->at >= rec->size )
	{
		return false;
	}
	if ( rec->size - rec->at < 4 )
	{
		printf( "record %d: truncated\n", index );
		*broken = true;
		return false;
	}
	int bytes = (int)lpReadU32( rec->data + rec->at );
	if ( bytes <= 0 || bytes > LP_JOB_SNAPSHOT_MAX || rec->size - rec->at - 4 < bytes + 12 )
	{
		printf( "record %d: truncated or corrupt (a snapshot of %d bytes, %d left)\n", index, bytes, rec->size - rec->at - 4 );
		*broken = true;
		return false;
	}
	*snapshot = rec->data + rec->at + 4;
	*snapshotSize = bytes;
	*digest = lpReadU64( *snapshot + bytes );
	*tick = (int)lpReadU32( *snapshot + bytes + 8 );
	rec->at += 4 + bytes + 12;
	return true;
}

int lpBenchReplay( const char* path, int onlyJob, int repeat, bool check )
{
	lpRecording rec;
	if ( lpRecording_Open( path, &rec ) == false )
	{
		return 1;
	}
	uint8_t* data = rec.data;
	repeat = repeat < 1 ? 1 : repeat;
	printf( "replay %s (%.*s), best of %d\n", path, rec.metaLength, (const char*)data + 12, repeat );

	int count = 0, same = 0, differs = 0;
	bool broken = false;
	lpBenchFractures* bf = lpBenchFractures_Create( check );
	lpFractureJob* job = lpFractureJob_Create();
	int jobCapacity = 1024;
	lpReplayJob* jobs = malloc( sizeof( lpReplayJob ) * (size_t)jobCapacity );
	int jobCount = 0;
	double stageTotals[5] = { 0.0 };
	const uint8_t* snapshot;
	int snapshotSize, tick;
	uint64_t recorded;
	for ( int index = 0; lpRecording_Next( &rec, index, &snapshot, &snapshotSize, &recorded, &tick, &broken ); ++index )
	{
		if ( onlyJob >= 0 && index != onlyJob )
		{
			continue;
		}
		if ( lpFractureJob_Read( job, snapshot, snapshotSize ) == false )
		{
			printf( "record %d: a corrupt snapshot, or one not of version %d (record again)\n", index, LP_JOB_SNAPSHOT_VERSION );
			broken = true;
			break;
		}

		lpReplayJob r = { index, tick, lpJobPattern( job ), 0, { 0.0f }, 0.0f };
		for ( int k = 0; k < 5; ++k )
		{
			r.ms[k] = 1e30f;
		}
		for ( int n = 0; n < repeat; ++n )
		{
			lpFracture_FreeJob( job );
			lpFracture_RunJob( job );
			float stages[5] = { job->stats.voronoiMs, job->stats.mergeMs, job->stats.hullMs, job->stats.bondMs, job->stats.chipMs };
			for ( int k = 0; k < 5; ++k )
			{
				r.ms[k] = stages[k] < r.ms[k] ? stages[k] : r.ms[k];
			}
		}
		uint64_t digest = lpFractureJob_Digest( job );
		bool match = digest == recorded;
		same += match ? 1 : 0;
		differs += match ? 0 : 1;
		if ( match == false && differs <= 10 )
		{
			printf( "record %d (tick %d): DIFFERS, digest %016llx, recorded %016llx\n", index, tick, (unsigned long long)digest,
					(unsigned long long)recorded );
		}
		r.cells = job->cellCount;
		for ( int k = 0; k < 5; ++k )
		{
			r.total += r.ms[k];
			stageTotals[k] += r.ms[k];
		}
		if ( jobCount == jobCapacity )
		{
			jobCapacity *= 2;
			jobs = realloc( jobs, sizeof( lpReplayJob ) * (size_t)jobCapacity );
		}
		jobs[jobCount++] = r;
		lpBenchFractures_Take( bf, job, index );
		if ( onlyJob >= 0 )
		{
			printf( "record %d (tick %d, %s): %d cells, %d bonds, digest %016llx (%s)\n", index, tick, lp_patternNames[r.pattern],
					job->cellCount, job->bondCount, (unsigned long long)digest, match ? "same" : "DIFFERS" );
		}
		lpFracture_FreeJob( job );
		count += 1;
	}

	printf( "%d jobs replayed: %d same, %d differ%s\n", count, same, differs, broken ? "; the file is TRUNCATED or CORRUPT" : "" );
	double total = stageTotals[0] + stageTotals[1] + stageTotals[2] + stageTotals[3] + stageTotals[4];
	printf( "stage ms (each job's best of %d, summed): pattern %.1f, merge %.1f, hulls %.1f, bonds %.1f, chips %.1f; total %.1f\n",
			repeat, stageTotals[0], stageTotals[1], stageTotals[2], stageTotals[3], stageTotals[4], total );
	qsort( jobs, (size_t)jobCount, sizeof( lpReplayJob ), lpCompareSlowest );
	for ( int i = 0; i < jobCount && i < 8 && onlyJob < 0; ++i )
	{
		const lpReplayJob* r = jobs + i;
		printf( "  slowest #%d (tick %d, %s, %d cells): %.3f ms (pattern %.3f, merge %.3f, hulls %.3f, bonds %.3f, chips %.3f)\n",
				r->index, r->tick, lp_patternNames[r->pattern], r->cells, (double)r->total, (double)r->ms[0], (double)r->ms[1],
				(double)r->ms[2], (double)r->ms[3], (double)r->ms[4] );
	}
	lpBenchFractures_Print( bf );
	int violations = check ? lpFractureCheck_Violations( &bf->total ) : 0;

	free( jobs );
	lpFractureJob_Destroy( job );
	lpBenchFractures_Free( bf );
	free( data );
	if ( differs > 0 )
	{
		return 2;
	}
	if ( broken || ( onlyJob >= 0 && count == 0 ) )
	{
		return 1;
	}
	return violations > 0 ? 5 : 0;
}

// ---- the jobs that split nothing (milestone 11a, C2b) ----

// What the Voronoi pattern's site generator sees before it draws (fracture.c's lpFracture_VoronoiSitesWithin and
// lpGenerateImpactSites, kept in step with them): the parent in the frame the sites are drawn in (a grain's squashed),
// the focus, the margin, the targets, and the parent's signed distance at the focus
typedef struct lpSiteFacts
{
	bool grain;
	float radius, margin, spacing, sdFocus;
	int innerTarget, farTarget;
} lpSiteFacts;

static void lpSiteFactsOf( const lpFractureInput* input, lpPoly* parent, lpSiteFacts* f )
{
	*parent = *input->parent;
	lpVec3 impact = input->impact;
	bool grain = input->pattern == lp_breakGrain && input->stretch > 1.0f;
	lpVec3 axis = input->axis;
	float stretch = grain ? input->stretch : 1.0f;
	if ( grain )
	{
		lpVec3 a = axis;
		float s = 1.0f / input->stretch;
		float k = s - 1.0f;
		lpMatrix3 squash = {
			{ 1.0f + k * a.x * a.x, k * a.y * a.x, k * a.z * a.x },
			{ k * a.x * a.y, 1.0f + k * a.y * a.y, k * a.z * a.y },
			{ k * a.x * a.z, k * a.y * a.z, 1.0f + k * a.z * a.z },
		};
		lpPoly_ApplyLinear( parent, squash );
		impact = lpMulMV( squash, impact );
	}
	float radius = input->radius;
	float fragmentSize = input->fragmentSize;
	float plateSize = grain ? input->plateSize / input->stretch : input->plateSize;
	int maxSites = input->maxCells < LP_MAX_SITES ? input->maxCells : LP_MAX_SITES;
	lpAABB bounds = lpPoly_ComputeBounds( parent );
	lpVec3 focus = lpClamp( impact, bounds.lowerBound, bounds.upperBound );
	lpVec3 extent = lpSub( bounds.upperBound, bounds.lowerBound );
	float spacing = 0.7f * fragmentSize;
	float thinnest = 0.5f * lpMinFloat( extent.x, lpMinFloat( extent.y, extent.z ) );
	float margin = lpMinFloat( 0.5f * spacing, 0.45f * thinnest );
	lpVec3 reach = { radius, radius, radius };
	if ( grain )
	{
		lpVec3 a = axis;
		float c = 1.0f - 1.0f / ( stretch * stretch );
		reach = (lpVec3){ radius * sqrtf( 1.0f - c * a.x * a.x ), radius * sqrtf( 1.0f - c * a.y * a.y ),
						  radius * sqrtf( 1.0f - c * a.z * a.z ) };
	}
	float ox = lpMaxFloat( 0.0f, lpMinFloat( bounds.upperBound.x, focus.x + reach.x ) - lpMaxFloat( bounds.lowerBound.x, focus.x - reach.x ) );
	float oy = lpMaxFloat( 0.0f, lpMinFloat( bounds.upperBound.y, focus.y + reach.y ) - lpMaxFloat( bounds.lowerBound.y, focus.y - reach.y ) );
	float oz = lpMaxFloat( 0.0f, lpMinFloat( bounds.upperBound.z, focus.z + reach.z ) - lpMaxFloat( bounds.lowerBound.z, focus.z - reach.z ) );
	float damagedVolume = 0.5236f * ox * oy * oz;
	float cellVolume = fragmentSize * fragmentSize * fragmentSize;
	int innerTarget = lpFloatToInt( damagedVolume / cellVolume );
	innerTarget = innerTarget < 2 ? 2 : innerTarget;
	innerTarget = innerTarget > maxSites - 9 ? maxSites - 9 : innerTarget;
	innerTarget = innerTarget < 2 ? 2 : innerTarget;
	float totalVolume = extent.x * extent.y * extent.z;
	float plate = lpMaxFloat( lpMaxFloat( 3.0f * fragmentSize, 1.2f * radius ), plateSize );
	int farTarget = lpFloatToInt( ( totalVolume - damagedVolume ) / ( plate * plate * plate ) );
	farTarget = farTarget < 0 ? 0 : ( farTarget > 3 ? 3 : farTarget );
	*f = (lpSiteFacts){ grain, radius, margin, spacing, lpPoly_SignedDistance( parent, focus ), innerTarget, farTarget };
}

// Why the site generator's draws were refused: lpGenerateImpactSites again (a copy kept in step with it, checked against
// the pattern's own count), counting each refusal by its test. [kind][test]: kinds inner, ring, anchor, far; tests
// attempts, beyond the radius (inner) or in the axis's cone (ring) or too near the focus (far), the density (inner),
// not inside by the margin, too close to a site, taken
enum
{
	lp_siteAttempts,
	lp_siteRange,
	lp_siteDensity,
	lp_siteMargin,
	lp_siteClose,
	lp_siteTaken,
	lp_siteTests
};

typedef struct lpSiteRefusals
{
	int64_t counts[4][lp_siteTests];
	int64_t gaveUp[4]; // loops that gave up: LP_SITE_FIRST_DRAWS draws and no site
} lpSiteRefusals;

static bool lpTooCloseCopy( lpVec3 p, const lpVec3* sites, int count, float spacingSquared )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( lpDistanceSquared( p, sites[i] ) < spacingSquared )
		{
			return true;
		}
	}
	return false;
}

static lpVec3 lpUnitCopy( lpRandom* rng )
{
	for ( int i = 0; i < 64; ++i )
	{
		lpVec3 p;
		p.x = lpRandom_Range( rng, -1.0f, 1.0f );
		p.y = lpRandom_Range( rng, -1.0f, 1.0f );
		p.z = lpRandom_Range( rng, -1.0f, 1.0f );
		float l2 = lpLengthSquared( p );
		if ( l2 > 0.01f && l2 <= 1.0f )
		{
			return lpMulSV( 1.0f / sqrtf( l2 ), p );
		}
	}
	return (lpVec3){ 0.0f, 1.0f, 0.0f };
}

static lpVec3 lpInBoxCopy( lpRandom* rng, lpAABB box )
{
	lpVec3 p;
	p.x = lpRandom_Range( rng, box.lowerBound.x, box.upperBound.x );
	p.y = lpRandom_Range( rng, box.lowerBound.y, box.upperBound.y );
	p.z = lpRandom_Range( rng, box.lowerBound.z, box.upperBound.z );
	return p;
}

static float lpOverlapCopy( float lo, float hi, float a, float b )
{
	float l = lo > a ? lo : a;
	float h = hi < b ? hi : b;
	return h > l ? h - l : 0.0f;
}

// The first pass's sites of the Voronoi pattern, counted (parent: scratch)
static int lpCountSites( const lpFractureInput* input, lpPoly* parent, lpSiteRefusals* r )
{
	lpRandom rng;
	lpRandom_Seed( &rng, input->seed, 0x5EEDu );
	*parent = *input->parent;
	lpVec3 impact = input->impact;
	bool grain = input->pattern == lp_breakGrain && input->stretch > 1.0f;
	if ( grain )
	{
		lpVec3 a = input->axis;
		float s = 1.0f / input->stretch;
		float k = s - 1.0f;
		lpMatrix3 squash = {
			{ 1.0f + k * a.x * a.x, k * a.y * a.x, k * a.z * a.x },
			{ k * a.x * a.y, 1.0f + k * a.y * a.y, k * a.z * a.y },
			{ k * a.x * a.z, k * a.y * a.z, 1.0f + k * a.z * a.z },
		};
		lpPoly_ApplyLinear( parent, squash );
		impact = lpMulMV( squash, impact );
	}
	lpVec3 grainAxis = grain ? input->axis : lpVec3_zero;
	float stretch = grain ? input->stretch : 1.0f;
	float plateSize = grain ? input->plateSize / input->stretch : input->plateSize;
	int ringSites = grain ? 0 : 5;
	int maxSites = input->maxCells < LP_MAX_SITES ? input->maxCells : LP_MAX_SITES;
	float radius = input->radius;
	float fragmentSize = input->fragmentSize;
	lpAABB bounds = lpPoly_ComputeBounds( parent );
	lpVec3 focus = lpClamp( impact, bounds.lowerBound, bounds.upperBound );
	lpVec3 extent = lpSub( bounds.upperBound, bounds.lowerBound );
	float spacing = 0.7f * fragmentSize;
	float thinnest = 0.5f * lpMinFloat( extent.x, lpMinFloat( extent.y, extent.z ) );
	float margin = lpMinFloat( 0.5f * spacing, 0.45f * thinnest );
	float minRadius = lpMaxFloat( 0.15f * radius, spacing );
	lpVec3 reach = { radius, radius, radius };
	if ( stretch > 1.0f )
	{
		lpVec3 a = grainAxis;
		float f = 1.0f - 1.0f / ( stretch * stretch );
		reach = (lpVec3){ radius * sqrtf( 1.0f - f * a.x * a.x ), radius * sqrtf( 1.0f - f * a.y * a.y ),
						  radius * sqrtf( 1.0f - f * a.z * a.z ) };
	}
	float ox = lpOverlapCopy( bounds.lowerBound.x, bounds.upperBound.x, focus.x - reach.x, focus.x + reach.x );
	float oy = lpOverlapCopy( bounds.lowerBound.y, bounds.upperBound.y, focus.y - reach.y, focus.y + reach.y );
	float oz = lpOverlapCopy( bounds.lowerBound.z, bounds.upperBound.z, focus.z - reach.z, focus.z + reach.z );
	float damagedVolume = 0.5236f * ox * oy * oz;
	float cellVolume = fragmentSize * fragmentSize * fragmentSize;
	int innerTarget = lpFloatToInt( damagedVolume / cellVolume );
	innerTarget = innerTarget < 2 ? 2 : innerTarget;
	innerTarget = innerTarget > maxSites - 9 ? maxSites - 9 : innerTarget;
	innerTarget = innerTarget < 2 ? 2 : innerTarget;
	lpVec3 sites[LP_MAX_SITES];
	int count = 0;
	lpAABB innerBox = { lpMax( bounds.lowerBound, lpSub( focus, reach ) ), lpMin( bounds.upperBound, lpAdd( focus, reach ) ) };
	int attempts = 30 * innerTarget + 64;
	int refused = 0;
	bool placed = false; // this loop has a site: it runs its attempts out
	for ( int a = 0; a < attempts && count < innerTarget && ( placed || refused < LP_SITE_FIRST_DRAWS ); ++a )
	{
		refused += 1;
		r->counts[0][lp_siteAttempts] += 1;
		lpVec3 p = lpInBoxCopy( &rng, innerBox );
		lpVec3 v = lpSub( p, focus );
		if ( stretch > 1.0f )
		{
			v = lpMulAdd( v, ( stretch - 1.0f ) * lpDot( v, grainAxis ), grainAxis );
		}
		float d = lpLength( v );
		if ( d > radius )
		{
			r->counts[0][lp_siteRange] += 1;
			continue;
		}
		float u = lpRandom_Float( &rng );
		if ( d > minRadius && u * d > minRadius )
		{
			r->counts[0][lp_siteDensity] += 1;
			continue;
		}
		bool outside = lpPoly_SignedDistance( parent, p ) > -margin;
		if ( outside || lpTooCloseCopy( p, sites, count, spacing * spacing ) )
		{
			r->counts[0][outside ? lp_siteMargin : lp_siteClose] += 1;
			continue;
		}
		r->counts[0][lp_siteTaken] += 1;
		sites[count++] = p;
		placed = true;
	}
	r->gaveUp[0] += placed == false && refused >= LP_SITE_FIRST_DRAWS ? 1 : 0;
	float ringSpacing = lpMaxFloat( spacing, 0.6f * radius );
	int ringEnd = count + ringSites < maxSites ? count + ringSites : maxSites;
	bool avoidAxis = lpLengthSquared( grainAxis ) > 0.0f;
	refused = 0;
	placed = false;
	for ( int a = 0; a < 12 * ringSites && count < ringEnd && ( placed || refused < LP_SITE_FIRST_DRAWS ); ++a )
	{
		refused += 1;
		r->counts[1][lp_siteAttempts] += 1;
		lpVec3 dir = lpUnitCopy( &rng );
		if ( avoidAxis && lpAbsFloat( lpDot( dir, grainAxis ) ) > 0.906f )
		{
			r->counts[1][lp_siteRange] += 1;
			continue;
		}
		if ( stretch > 1.0f )
		{
			dir = lpMulSub( dir, ( 1.0f - 1.0f / stretch ) * lpDot( dir, grainAxis ), grainAxis );
		}
		float rr = radius * lpRandom_Range( &rng, 0.95f, 1.5f );
		lpVec3 p = lpMulAdd( focus, rr, dir );
		bool outside = lpPoly_SignedDistance( parent, p ) > -margin;
		if ( outside || lpTooCloseCopy( p, sites, count, ringSpacing * ringSpacing ) )
		{
			r->counts[1][outside ? lp_siteMargin : lp_siteClose] += 1;
			continue;
		}
		r->counts[1][lp_siteTaken] += 1;
		sites[count++] = p;
		placed = true;
	}
	r->gaveUp[1] += placed == false && refused >= LP_SITE_FIRST_DRAWS ? 1 : 0;
	if ( stretch > 1.0f )
	{
		lpVec3 a = grainAxis;
		lpVec3 center = lpLerp( bounds.lowerBound, bounds.upperBound, 0.5f );
		float along = lpDot( lpSub( focus, center ), a );
		for ( int side = -1; side <= 1 && count < maxSites; side += 2 )
		{
			r->counts[2][lp_siteAttempts] += 1;
			float t = along + (float)side * lpRandom_Range( &rng, 1.15f, 1.4f ) * radius / stretch;
			lpVec3 p = lpMulAdd( center, t, a );
			bool outside = lpPoly_SignedDistance( parent, p ) > -margin;
			if ( outside || lpTooCloseCopy( p, sites, count, spacing * spacing ) )
			{
				r->counts[2][outside ? lp_siteMargin : lp_siteClose] += 1;
				continue;
			}
			r->counts[2][lp_siteTaken] += 1;
			sites[count++] = p;
		}
	}
	float totalVolume = extent.x * extent.y * extent.z;
	float plate = lpMaxFloat( lpMaxFloat( 3.0f * fragmentSize, 1.2f * radius ), plateSize );
	int farTarget = lpFloatToInt( ( totalVolume - damagedVolume ) / ( plate * plate * plate ) );
	farTarget = farTarget < 0 ? 0 : ( farTarget > 3 ? 3 : farTarget );
	int farEnd = count + farTarget < maxSites ? count + farTarget : maxSites;
	float farSpacing = 0.8f * plate;
	refused = 0;
	placed = false;
	for ( int a = 0; a < 16 * farTarget && count < farEnd && ( placed || refused < LP_SITE_FIRST_DRAWS ); ++a )
	{
		refused += 1;
		r->counts[3][lp_siteAttempts] += 1;
		lpVec3 p = lpInBoxCopy( &rng, bounds );
		lpVec3 v = lpSub( p, focus );
		if ( stretch > 1.0f )
		{
			v = lpMulAdd( v, ( stretch - 1.0f ) * lpDot( v, grainAxis ), grainAxis );
		}
		if ( lpLength( v ) < 1.4f * radius )
		{
			r->counts[3][lp_siteRange] += 1;
			continue;
		}
		bool outside = lpPoly_SignedDistance( parent, p ) > -margin;
		if ( outside || lpTooCloseCopy( p, sites, count, farSpacing * farSpacing ) )
		{
			r->counts[3][outside ? lp_siteMargin : lp_siteClose] += 1;
			continue;
		}
		r->counts[3][lp_siteTaken] += 1;
		sites[count++] = p;
		placed = true;
	}
	r->gaveUp[3] += placed == false && refused >= LP_SITE_FIRST_DRAWS ? 1 : 0;
	return count;
}

enum
{
	lp_wholeSnap,	 // the snap's plane misses the piece
	lp_wholeRadial,	 // the radial pattern: the piece in one of its cells
	lp_wholeFar,	 // Voronoi: the focus further than 1.5 radii (less the margin) from the piece, at most one far site
	lp_wholeNear,	 // Voronoi: sites possible within reach, fewer than two drawn
	lp_wholeDropped, // Voronoi: two sites or more, cells dropped
	lp_wholeMerged,	 // two cells or more, merged back into one
	lp_wholeKinds
};

static const char* const lp_wholeNames[lp_wholeKinds] = {
	"pattern: snap's plane misses the piece",
	"pattern: radial, the piece in one cell",
	"pattern: voronoi, focus beyond reach",
	"pattern: voronoi, fewer than two sites drawn",
	"pattern: voronoi, cells dropped",
	"merge: every cell merged back into one",
};

static const char* const lp_siteKindNames[4] = { "inner", "ring", "anchor", "far" };

int lpBenchWholeJobs( const char* path, int onlyJob, int repeat )
{
	lpRecording rec;
	if ( lpRecording_Open( path, &rec ) == false )
	{
		return 1;
	}
	repeat = repeat < 1 ? 1 : repeat;
	printf( "the jobs that split nothing (milestone 11a, C2b) on %s (%.*s), best of %d\n", path, rec.metaLength,
			(const char*)rec.data + 12, repeat );

	lpFractureJob* job = lpFractureJob_Create();
	lpFractureWork* work = lpFractureWork_Create();
	lpPoly* parent = malloc( sizeof( lpPoly ) );
	lpShape* cells[LP_MAX_SITES];
	int cellSites[LP_MAX_SITES];
	int count = 0, splitJobs = 0, wholeJobs = 0, mismatches = 0;
	double splitMs[5] = { 0.0 }, wholeMs[5] = { 0.0 }; // stages: pattern, merge, hulls, bonds, chips
	int byPattern[5][3] = { { 0 } };					 // whole at the pattern, whole after the merge, split
	int kinds[lp_wholeKinds] = { 0 };
	double kindMs[lp_wholeKinds][5] = { { 0.0 } };
	int kindSites[lp_wholeKinds][3] = { { 0 } }; // sites drawn: 0, 1, 2 or more
	int kindGrain[lp_wholeKinds] = { 0 };
	int kindPatternCells[lp_wholeKinds] = { 0 };
	int kindEjecta[lp_wholeKinds] = { 0 };		 // jobs with a pattern cell that was not a keeper before the merge
	int kindImpactInside[lp_wholeKinds] = { 0 }; // the impact point inside the parent (by its face planes)
	int kindBeyond[lp_wholeKinds] = { 0 };		 // the parent beyond the break radius (no cell can be ejecta)
	int splitBeyond = 0;						 // the same, among the jobs that split
	int splitFar = 0;							 // split jobs the "focus beyond reach" test takes (must be none)
	int splitKeepers = 0, splitKeepers2 = 0;	 // split jobs whose pattern cells were all keepers (two of them)
	double splitKeepersMs = 0.0, splitBeyondMs = 0.0;
	int mergedBy[3] = { 0 };	   // merged whole by pattern cells: 2, 3, more
	double mergedByMs[3] = { 0.0 }; // their job ms
	lpSiteRefusals refusals;
	memset( &refusals, 0, sizeof( refusals ) );
	int farHistogram[8] = { 0 }; // pattern-whole Voronoi jobs by (signed distance at the focus + margin) / radius
	int innerTargets[3] = { 0 }; // pattern-whole Voronoi jobs by inner target: 2, 3 to 8, more
	int farTargets[4] = { 0 };	 // and by far target
	bool broken = false;
	const uint8_t* snapshot;
	int snapshotSize, tick;
	uint64_t recorded;
	for ( int index = 0; lpRecording_Next( &rec, index, &snapshot, &snapshotSize, &recorded, &tick, &broken ); ++index )
	{
		if ( onlyJob >= 0 && index != onlyJob )
		{
			continue;
		}
		if ( lpFractureJob_Read( job, snapshot, snapshotSize ) == false )
		{
			printf( "record %d: a corrupt snapshot, or one not of version %d (record again)\n", index, LP_JOB_SNAPSHOT_VERSION );
			broken = true;
			break;
		}
		count += 1;
		int pattern = lpJobPattern( job );

		// The pattern alone, for its cells, their classes before the merge, and its counts
		lpFractureStats stats;
		memset( &stats, 0, sizeof( stats ) );
		int made = lpFracture_RunPattern( job, work, cells, cellSites, &stats, NULL );
		int ejecta = 0;
		for ( int c = 0; c < made; ++c )
		{
			ejecta += made >= 2 && lpFracture_ClassifyCell( job, cells[c], cellSites[c] ) != lp_cellKeep ? 1 : 0;
			lpShape_Destroy( cells[c] );
		}

		// The whole job, each stage's best of n
		float ms[5] = { 1e30f, 1e30f, 1e30f, 1e30f, 1e30f };
		for ( int n = 0; n < repeat; ++n )
		{
			lpFracture_FreeJob( job );
			lpFracture_RunJob( job );
			float stages[5] = { job->stats.voronoiMs, job->stats.mergeMs, job->stats.hullMs, job->stats.bondMs, job->stats.chipMs };
			for ( int k = 0; k < 5; ++k )
			{
				ms[k] = stages[k] < ms[k] ? stages[k] : ms[k];
			}
		}
		int out = job->cellCount;
		lpFracture_FreeJob( job );

		// Where the parent lies against the impact (job frame): the largest face plane distance is a lower bound on the
		// distance to the parent, so beyond the break radius no cell's centroid can be inside it
		float sdImpact = lpPoly_SignedDistance( &job->poly, job->input.impact );
		bool beyond = sdImpact > job->input.radius;
		if ( out >= 2 )
		{
			splitJobs += 1;
			byPattern[pattern][2] += 1;
			splitBeyond += beyond ? 1 : 0;
			float total = 0.0f;
			for ( int k = 0; k < 5; ++k )
			{
				splitMs[k] += ms[k];
				total += ms[k];
			}
			splitBeyondMs += beyond ? total : 0.0;
			splitKeepers += ejecta == 0 ? 1 : 0;
			splitKeepers2 += ejecta == 0 && made == 2 ? 1 : 0;
			splitKeepersMs += ejecta == 0 ? total : 0.0;
			if ( pattern == 0 || pattern == 1 )
			{
				lpSiteFacts facts;
				lpSiteFactsOf( &job->input, parent, &facts );
				splitFar += facts.sdFocus > 1.5f * facts.radius - facts.margin && facts.farTarget <= 1 ? 1 : 0;
			}
			continue;
		}
		wholeJobs += 1;
		byPattern[pattern][made < 2 ? 0 : 1] += 1;
		for ( int k = 0; k < 5; ++k )
		{
			wholeMs[k] += ms[k];
		}
		int kind = lp_wholeMerged;
		if ( made < 2 )
		{
			if ( pattern == 4 )
			{
				kind = lp_wholeSnap;
			}
			else if ( pattern == 2 )
			{
				kind = lp_wholeRadial;
			}
			else if ( stats.sitesDrawn >= 2 )
			{
				kind = lp_wholeDropped;
			}
			else
			{
				lpSiteFacts facts;
				lpSiteFactsOf( &job->input, parent, &facts );
				kind = facts.sdFocus > 1.5f * facts.radius - facts.margin && facts.farTarget <= 1 ? lp_wholeFar : lp_wholeNear;
				float x = ( facts.sdFocus + facts.margin ) / facts.radius;
				int bin = x < 0.0f ? 0 : ( x < 0.5f ? 1 : ( x < 1.0f ? 2 : ( x < 1.5f ? 3 : ( x < 2.0f ? 4 : ( x < 3.0f ? 5 : ( x < 5.0f ? 6 : 7 ) ) ) ) ) );
				farHistogram[bin] += 1;
				innerTargets[facts.innerTarget <= 2 ? 0 : ( facts.innerTarget <= 8 ? 1 : 2 )] += 1;
				farTargets[facts.farTarget] += 1;
				int counted = lpCountSites( &job->input, parent, &refusals );
				mismatches += counted != stats.sitesDrawn ? 1 : 0;
			}
		}
		kinds[kind] += 1;
		for ( int k = 0; k < 5; ++k )
		{
			kindMs[kind][k] += ms[k];
		}
		if ( kind == lp_wholeMerged )
		{
			int bin = made <= 2 ? 0 : ( made == 3 ? 1 : 2 );
			mergedBy[bin] += 1;
			mergedByMs[bin] += ms[0] + ms[1] + ms[2] + ms[3] + ms[4];
		}
		kindSites[kind][stats.sitesDrawn < 2 ? stats.sitesDrawn : 2] += 1;
		kindGrain[kind] += pattern == 1 ? 1 : 0;
		kindPatternCells[kind] += made;
		kindEjecta[kind] += ejecta > 0 ? 1 : 0;
		kindImpactInside[kind] += sdImpact <= 0.0f ? 1 : 0;
		kindBeyond[kind] += beyond ? 1 : 0;
		if ( onlyJob >= 0 )
		{
			printf( "record %d (tick %d, %s): pattern %d cells (%d not keepers), %d out; %d sites drawn; impact %.4f m from the "
					"parent, break radius %.4f: %s\n",
					index, tick, lp_patternNames[pattern], made, ejecta, out, stats.sitesDrawn, (double)sdImpact,
					(double)job->input.radius, lp_wholeNames[kind] );
		}
	}
	double split = splitMs[0] + splitMs[1] + splitMs[2] + splitMs[3] + splitMs[4];
	double whole = wholeMs[0] + wholeMs[1] + wholeMs[2] + wholeMs[3] + wholeMs[4];
	printf( "%d jobs read%s: %d split, %d split nothing (job ms, each stage's best of n summed: split %.2f, whole %.2f = %.1f%%)\n",
			count, broken ? " (the file is TRUNCATED or CORRUPT)" : "", splitJobs, wholeJobs, split, whole,
			split + whole > 0.0 ? 100.0 * whole / ( split + whole ) : 0.0 );
	printf( "  stage ms (pattern, merge, hulls, bonds, chips): split %.2f, %.2f, %.2f, %.2f, %.2f; whole %.2f, %.2f, %.2f, %.2f, %.2f\n",
			splitMs[0], splitMs[1], splitMs[2], splitMs[3], splitMs[4], wholeMs[0], wholeMs[1], wholeMs[2], wholeMs[3], wholeMs[4] );
	for ( int k = 0; k < 5; ++k )
	{
		printf( "  %-8s whole at the pattern %d, merged whole %d, split %d\n", lp_patternNames[k], byPattern[k][0], byPattern[k][1],
				byPattern[k][2] );
	}
	printf( "  why: jobs; ms pattern, merge, hulls; sites drawn 0/1/2+; grain; pattern cells; with a non-keeper; impact inside; "
			"parent beyond the break radius\n" );
	for ( int k = 0; k < lp_wholeKinds; ++k )
	{
		printf( "    %-46s %5d; %7.2f %7.2f %6.2f; %d/%d/%d; %d; %d; %d; %d; %d\n", lp_wholeNames[k], kinds[k], kindMs[k][0], kindMs[k][1],
				kindMs[k][2], kindSites[k][0], kindSites[k][1], kindSites[k][2], kindGrain[k], kindPatternCells[k], kindEjecta[k],
				kindImpactInside[k], kindBeyond[k] );
	}
	printf( "  split jobs with the parent beyond the break radius: %d (%.2f ms); that the focus test would take: %d\n", splitBeyond,
			splitBeyondMs, splitFar );
	printf( "  split jobs whose pattern cells were all keepers: %d (%.2f ms), %d of them two cells; merged whole by pattern cells: "
			"2: %d (%.2f ms), 3: %d (%.2f ms), more: %d (%.2f ms)\n",
			splitKeepers, splitKeepersMs, splitKeepers2, mergedBy[0], mergedByMs[0], mergedBy[1], mergedByMs[1], mergedBy[2],
			mergedByMs[2] );
	printf( "  voronoi whole at the pattern: by (signed distance at the focus + margin) / radius <0 %d, <0.5 %d, <1 %d, <1.5 %d, <2 %d, "
			"<3 %d, <5 %d, more %d; inner target 2: %d, 3-8: %d, more: %d; far target 0/1/2/3: %d/%d/%d/%d; the copy's counts off: %d\n",
			farHistogram[0], farHistogram[1], farHistogram[2], farHistogram[3], farHistogram[4], farHistogram[5], farHistogram[6],
			farHistogram[7], innerTargets[0], innerTargets[1], innerTargets[2], farTargets[0], farTargets[1], farTargets[2],
			farTargets[3], mismatches );
	for ( int k = 0; k < 4; ++k )
	{
		const int64_t* c = refusals.counts[k];
		printf( "    %-6s sites: %lld attempts: %lld out of range or cone, %lld density, %lld not inside by the margin, %lld too close, "
				"%lld taken; loops that gave up %lld\n",
				lp_siteKindNames[k], (long long)c[lp_siteAttempts], (long long)c[lp_siteRange], (long long)c[lp_siteDensity],
				(long long)c[lp_siteMargin], (long long)c[lp_siteClose], (long long)c[lp_siteTaken], (long long)refusals.gaveUp[k] );
	}
	free( parent );
	lpFractureWork_Destroy( work );
	lpFractureJob_Destroy( job );
	free( rec.data );
	return broken ? 1 : 0;
}
