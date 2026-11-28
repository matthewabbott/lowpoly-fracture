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
static const char* const lp_callerNames[lp_clipCallerCount] = { "voronoi", "grain", "radial", "masonry", "snap", "chips" };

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
	lpWorld_SetFractureHook( world, lpBenchFractureHook, bf );
	return bf;
}

void lpBenchFractures_End( lpBenchFractures* bf, lpWorld* world )
{
	lpWorld_SetFractureHook( world, NULL, NULL );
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

static int lpClipTotal( const lpFractureStats* s, int field )
{
	int sum = 0;
	for ( int k = 0; k < lp_clipCallerCount; ++k )
	{
		const lpClipStats* c = s->clips + k;
		sum += field == 0 ? c->clips : ( field == 1 ? c->shifts : ( field == 2 ? c->toleranceOuts : c->failures ) );
	}
	return sum;
}

static float lpMaxShift( const lpFractureStats* s )
{
	float m = 0.0f;
	for ( int k = 0; k < lp_clipCallerCount; ++k )
	{
		m = s->clips[k].maxShift > m ? s->clips[k].maxShift : m;
	}
	return m;
}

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
			"0.1 mm %.4g (%d), degenerate cells %.4g; by no rule: a hull that failed %.4g (%d too large, %d other)\n",
			(double)s->dustVolume, (double)s->sliverVolume, (double)s->thinVolume, s->hullFailsThin, (double)s->droppedVolume,
			(double)s->hullFailVolume, s->hullFailsLarge, s->hullFailsOther );
	int clips = lpClipTotal( s, 0 );
	int shifts = lpClipTotal( s, 1 );
	printf( "        float clips %d (", clips );
	for ( int k = 0; k < lp_clipCallerCount; ++k )
	{
		printf( "%s%s %d/%d", k > 0 ? ", " : "", lp_callerNames[k], s->clips[k].clips, s->clips[k].shifts );
	}
	printf( " clips/shifts): plane shifts %d (%.2f%%), max shift %.3f mm, tolerance outs %d, failures %d (cells skipped a "
			"plane %d)\n",
			shifts, clips > 0 ? 100.0 * shifts / clips : 0.0, 1000.0 * (double)lpMaxShift( s ), lpClipTotal( s, 2 ),
			lpClipTotal( s, 3 ), s->failureCount );
	printf( "        exact clips %d (out of room %d); jobs in floats %d; sites rounded onto another %d, not inside the piece %d; "
			"planes a constructor refused %d\n",
			s->exactClips, s->clipOverflows, s->floatJobs, s->siteDuplicates, s->sitesOutside, s->planeRejects );
	printf( "        merge: %d tried, %d too big, %d past %d edges, %d pre-rejected, %d quickhulls, %d accepted (faces retagged "
			"%d, bridges %d) | bonds: %d by tag, %d by contact | chips: %d ghosts into %d\n",
			s->mergeTried, s->mergeTooBig, s->mergeTooManyEdges, LP_MERGE_MAX_EDGES, s->mergePrerejected, s->mergeHulls,
			s->mergeAccepted, s->mergeRetagged, s->mergeBridges, s->bondsByTag, s->bondsByContact, s->ghostsChipped,
			s->chipsMade );
	printf( "        hulls: %d built: %d from their cell's faces (%d welded), %d reduced (%.4g m^3 left out), %d by quickhull "
			"(float cells); none for %d thin cells, %d failed large, %d failed other\n",
			s->hullsBuilt, s->hullsFaces, s->hullsWelded, s->hullsReduced, (double)s->reducedVolume, s->hullsQuick,
			s->hullFailsThin, s->hullFailsLarge, s->hullFailsOther );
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
	printf( "        checks of %d jobs (%.0f ms): %d exactness violations%s\n", c->jobs, bf->validateMs,
			lpFractureCheck_Violations( c ), c->validatorOverflows > 0 ? " (VALIDATOR OVERFLOWS)" : "" );
	printf( "          a tiling: %d jobs off, %d by more than 1e-3 (max relative error %.3g)\n", c->tilingViolations, c->tilingGaps,
			c->tilingMaxError );
	printf( "          b overlap: %d of %d pairs (max %.3g m^3, %.3g of the smaller cell; total %.3g m^3)\n", c->overlapViolations,
			c->overlapPairs, c->overlapMax, c->overlapMaxRelative, c->overlapTotal );
	printf( "          c siblings: %d cut faces: %d exact, %d covered (T-junctions), %d near (max distance %.3g m), %d unmatched "
			"(%.3g m^2, max %.3g m^2)\n",
			c->siblingFaces, c->siblingExact, c->siblingCovered, c->siblingNear, c->siblingMaxDistance, c->siblingUnmatched,
			c->siblingUnmatchedArea, c->siblingMaxUnmatchedArea );
	printf( "          d cells: %d invalid (%d degenerate faces), %d not convex (max excess %.3g m, max planarity %.3g m)\n",
			c->invalidCells, c->degenerateFaces, c->convexViolations, c->maxConvexExcess, c->maxPlanarity );
	printf( "            %d exact cells, judged on their exact form; their floats (rounding, not violations): %d faces of no "
			"area, %d vertex pairs on one float point\n",
			c->exactCells, c->floatDegenerateFaces, c->floatSameVertices );
	printf( "          e merge: %d keepers, %d outside their cell (max excess %.3g m)\n", c->keepersChecked, c->containViolations,
			c->maxContainExcess );
	printf( "          f chips: %d sets, %d off (max tiling error %.3g, max overlap %.3g m^3), %d mismatches\n", c->chipSets,
			c->chipViolations, c->chipMaxTilingError, c->chipMaxOverlap, c->chipMismatches );
	printf( "          g census of %d cells: ", c->census.shapes );
	lpPrintCensus( &c->census );
	printf( "\n" );
	printf( "          h the jobs' hulls (C6), of %d cells that need one: %d from their faces (%d welded), %d reduced "
			"(%.3g m^3 left out), %d by quickhull (float cells), %d none, %d invalid; most edges %d\n",
			c->hullCells, c->hullsFaces, c->hullsWelded, c->hullsReduced, c->hullReducedLoss, c->hullsQuick, c->hullsNone,
			c->hullsInvalid, c->hullMaxEdges );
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
	lpAppend( &t, "\"cellsRefractured\": %d, \"dustVolume\": %.9g, \"sliverVolume\": %.9g, \"noHullVolume\": %.9g, \"droppedVolume\": %.9g, ",
			  s->cellsRefractured, (double)s->dustVolume, (double)s->sliverVolume, (double)s->noHullVolume,
			  (double)s->droppedVolume );
	int clips[lp_clipCallerCount], shifts[lp_clipCallerCount], outs[lp_clipCallerCount], failures[lp_clipCallerCount];
	for ( int k = 0; k < lp_clipCallerCount; ++k )
	{
		clips[k] = s->clips[k].clips;
		shifts[k] = s->clips[k].shifts;
		outs[k] = s->clips[k].toleranceOuts;
		failures[k] = s->clips[k].failures;
	}
	lpAppend( &t, "\"clipCallers\": [\"voronoi\", \"grain\", \"radial\", \"masonry\", \"snap\", \"chips\"], " );
	lpAppendInts( &t, "clips", clips, lp_clipCallerCount, 1 );
	lpAppendInts( &t, "planeShifts", shifts, lp_clipCallerCount, 1 );
	lpAppendInts( &t, "toleranceOuts", outs, lp_clipCallerCount, 1 );
	lpAppendInts( &t, "clipFailures", failures, lp_clipCallerCount, 1 );
	lpAppend( &t, "\"maxShift\": %.9g, \"failureCount\": %d, ", (double)lpMaxShift( s ), s->failureCount );
	lpAppend( &t,
			  "\"mergeTried\": %d, \"mergeTooBig\": %d, \"mergeTooManyEdges\": %d, \"mergePrerejected\": %d, "
			  "\"mergeHulls\": %d, \"mergeAccepted\": %d, "
			  "\"mergeRetagged\": %d, \"mergeBridges\": %d, \"bondsByTag\": %d, \"bondsByContact\": %d, \"hullsBuilt\": %d, "
			  "\"hullFailsLarge\": %d, \"hullFailsOther\": %d, \"ghostsChipped\": %d, \"chipsMade\": %d, \"maxFaces\": %d, "
			  "\"maxVertices\": %d, ",
			  s->mergeTried, s->mergeTooBig, s->mergeTooManyEdges, s->mergePrerejected, s->mergeHulls, s->mergeAccepted,
			  s->mergeRetagged,
			  s->mergeBridges, s->bondsByTag, s->bondsByContact, s->hullsBuilt, s->hullFailsLarge, s->hullFailsOther,
			  s->ghostsChipped, s->chipsMade, s->maxFaces, s->maxVertices );
	lpAppend( &t,
			  "\"hullFailsThin\": %d, \"thinVolume\": %.9g, \"hullFailVolume\": %.9g, \"floatJobs\": %d, \"exactClips\": %d, "
			  "\"clipOverflows\": %d, \"siteDuplicates\": %d, \"sitesOutside\": %d, \"planeRejects\": %d, ",
			  s->hullFailsThin, (double)s->thinVolume, (double)s->hullFailVolume, s->floatJobs, s->exactClips, s->clipOverflows,
			  s->siteDuplicates, s->sitesOutside, s->planeRejects );
	lpAppend( &t, "\"hullsFaces\": %d, \"hullsWelded\": %d, \"hullsReduced\": %d, \"hullsQuick\": %d, \"reducedVolume\": %.9g, ",
			  s->hullsFaces, s->hullsWelded, s->hullsReduced, s->hullsQuick, (double)s->reducedVolume );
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
				  "\"invalidCells\": %d, \"degenerateFaces\": %d, \"convexViolations\": %d, \"maxConvexExcess\": %.9g, "
				  "\"maxPlanarity\": %.9g, ",
				  c->invalidCells, c->degenerateFaces, c->convexViolations, c->maxConvexExcess, c->maxPlanarity );
		lpAppend( &t, "\"exactCells\": %d, \"floatDegenerateFaces\": %d, \"floatSameVertices\": %d, ", c->exactCells,
				  c->floatDegenerateFaces, c->floatSameVertices );
		lpAppend( &t, "\"keepersChecked\": %d, \"containViolations\": %d, \"maxContainExcess\": %.9g, ", c->keepersChecked,
				  c->containViolations, c->maxContainExcess );
		lpAppend( &t,
				  "\"chipSets\": %d, \"chipViolations\": %d, \"chipMaxTilingError\": %.9g, \"chipMaxOverlap\": %.9g, "
				  "\"chipMismatches\": %d, \"validatorOverflows\": %d, ",
				  c->chipSets, c->chipViolations, c->chipMaxTilingError, c->chipMaxOverlap, c->chipMismatches,
				  c->validatorOverflows );
		lpAppend( &t,
				  "\"hulls\": {\"cells\": %d, \"faces\": %d, \"welded\": %d, \"reduced\": %d, \"quick\": %d, \"none\": %d, "
				  "\"invalid\": %d, \"maxEdges\": %d, \"reducedLoss\": %.9g, \"maxOffPlane\": %.9g, \"maxOutside\": %.9g, "
				  "\"maxCut\": %.9g, \"maxVolumeOff\": %.9g}, ",
				  c->hullCells, c->hullsFaces, c->hullsWelded, c->hullsReduced, c->hullsQuick, c->hullsNone, c->hullsInvalid,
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
			printf( "record %d: corrupt snapshot\n", index );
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

// ---- the exact Voronoi stage against the float one (milestone 11a, C2's go/no-go) ----

typedef struct lpExactSide
{
	int jobs;
	int split[2];	  // jobs with two cells or more: float, exact
	int cells[2];	  // float pattern cells, exact cells
	double ms[2];	  // the float pattern stage and the exact stage, each job's best of n, summed
	double convertMs; // the parents made exact, best of n (C5's pieces are exact already: not in the stage)
	int convertFailures;
	int64_t parentFaces[2], parentVertices[2]; // the float parents' and the exact ones'
	uint64_t exactDigest, shapeDigest;		   // the exact cells and their float shapes, in job order
	int64_t faces[2], vertices[2]; // summed over the cells, for the means
	int maxFaces[2], maxVertices[2];
	int faceBins[2][LP_CELL_BINS], vertexBins[2][LP_CELL_BINS];
	lpXVoronoiStats stats;	 // the first run of each job: counts
	lpXVoronoiStats profile; // a run with timers per cell: the phases
	lpXVoronoiCheck check;
	// The operations' cost on the exact cells themselves: every vertex against every face plane of its cell, and every
	// vertex made again from its triple (with its doubles)
	double classifyMs, vertexMs;
	int64_t classifyCount, vertexCount;
} lpExactSide;

static void lpExactBins( lpExactSide* side, int k, int faces, int vertices )
{
	side->faces[k] += faces;
	side->vertices[k] += vertices;
	side->maxFaces[k] = faces > side->maxFaces[k] ? faces : side->maxFaces[k];
	side->maxVertices[k] = vertices > side->maxVertices[k] ? vertices : side->maxVertices[k];
	side->faceBins[k][lpCellBin( true, faces )] += 1;
	side->vertexBins[k][lpCellBin( false, vertices )] += 1;
}

static void lpExactAdd( lpExactSide* total, const lpExactSide* one )
{
	total->jobs += one->jobs;
	total->convertMs += one->convertMs;
	total->convertFailures += one->convertFailures;
	for ( int k = 0; k < 2; ++k )
	{
		total->parentFaces[k] += one->parentFaces[k];
		total->parentVertices[k] += one->parentVertices[k];
	}
	for ( int k = 0; k < 2; ++k )
	{
		total->split[k] += one->split[k];
		total->cells[k] += one->cells[k];
		total->ms[k] += one->ms[k];
		total->faces[k] += one->faces[k];
		total->vertices[k] += one->vertices[k];
		total->maxFaces[k] = one->maxFaces[k] > total->maxFaces[k] ? one->maxFaces[k] : total->maxFaces[k];
		total->maxVertices[k] = one->maxVertices[k] > total->maxVertices[k] ? one->maxVertices[k] : total->maxVertices[k];
		for ( int b = 0; b < LP_CELL_BINS; ++b )
		{
			total->faceBins[k][b] += one->faceBins[k][b];
			total->vertexBins[k][b] += one->vertexBins[k][b];
		}
	}
	const lpXVoronoiStats* s = &one->stats;
	lpXVoronoiStats* t = &total->stats;
	t->jobs += s->jobs;
	t->sitesDrawn += s->sitesDrawn;
	t->siteDuplicates += s->siteDuplicates;
	t->sitesOutside += s->sitesOutside;
	t->planeRejects += s->planeRejects;
	t->sliversAbsorbed += s->sliversAbsorbed;
	t->cellsEmpty += s->cellsEmpty;
	t->cellsDropped += s->cellsDropped;
	t->cells += s->cells;
	t->clip.clips += s->clip.clips;
	t->clip.unchanged += s->clip.unchanged;
	t->clip.cut += s->clip.cut;
	t->clip.empty += s->clip.empty;
	t->clip.overflows += s->clip.overflows;
	t->clip.touching += s->clip.touching;
	t->clip.classifications += s->clip.classifications;
	t->clip.vertices += s->clip.vertices;
	t->clip.repicked += s->clip.repicked;
	t->poolMoves += s->poolMoves;
	total->profile.sitesMs += one->profile.sitesMs;
	total->profile.clipMs += one->profile.clipMs;
	total->profile.roundMs += one->profile.roundMs;
	total->profile.shapeMs += one->profile.shapeMs;
	lpXVoronoiCheck* c = &total->check;
	c->jobs += one->check.jobs;
	c->cells += one->check.cells;
	c->invalid += one->check.invalid;
	c->firstInvalid = c->firstInvalid != NULL ? c->firstInvalid : one->check.firstInvalid;
	c->tilingViolations += one->check.tilingViolations;
	c->tilingMaxError = one->check.tilingMaxError > c->tilingMaxError ? one->check.tilingMaxError : c->tilingMaxError;
	c->cutFaces += one->check.cutFaces;
	c->twins += one->check.twins;
	c->unmatched += one->check.unmatched;
	c->floatMismatches += one->check.floatMismatches;
	total->exactDigest = lpMix64( total->exactDigest ^ lpMix64( one->exactDigest + 1u ) );
	total->shapeDigest = lpMix64( total->shapeDigest ^ lpMix64( one->shapeDigest + 1u ) );
	total->classifyMs += one->classifyMs;
	total->vertexMs += one->vertexMs;
	total->classifyCount += one->classifyCount;
	total->vertexCount += one->vertexCount;
}

static void lpPrintExactBins( const int* bins )
{
	printf( "[" );
	for ( int k = 0; k < LP_CELL_BINS; ++k )
	{
		printf( "%s%d", k > 0 ? ", " : "", bins[k] );
	}
	printf( "]" );
}

static void lpPrintExactSide( const char* name, const lpExactSide* side )
{
	const lpXVoronoiStats* s = &side->stats;
	const lpXClipStats* x = &s->clip;
	printf( "  %s: %d jobs (split: float %d, exact %d), cells float %d, exact %d\n", name, side->jobs, side->split[0],
			side->split[1], side->cells[0], side->cells[1] );
	printf( "    stage ms (each job's best, summed): float %.2f, exact %.2f, ratio %.2f; parents made exact %.2f ms (%d "
			"failed)\n",
			side->ms[0], side->ms[1], side->ms[0] > 0.0 ? side->ms[1] / side->ms[0] : 0.0, side->convertMs,
			side->convertFailures );
	printf( "    parents: float %lld faces, %lld vertices; exact %lld faces, %lld vertices\n", (long long)side->parentFaces[0],
			(long long)side->parentVertices[0], (long long)side->parentFaces[1], (long long)side->parentVertices[1] );
	for ( int k = 0; k < 2; ++k )
	{
		int cells = side->cells[k] > 0 ? side->cells[k] : 1;
		printf( "    %s cells: faces mean %.1f max %d ", k == 0 ? "float" : "exact", (double)side->faces[k] / cells,
				side->maxFaces[k] );
		lpPrintExactBins( side->faceBins[k] );
		printf( "; vertices mean %.1f max %d ", (double)side->vertices[k] / cells, side->maxVertices[k] );
		lpPrintExactBins( side->vertexBins[k] );
		printf( "\n" );
	}
	printf( "    exact clips %lld (unchanged %lld, cut %lld, empty %lld, overflows %lld; %lld cuts touching a vertex, %lld "
			"triples re-picked), %lld vertices classified (%.1f a clip), %lld made (%.2f a clip)\n",
			(long long)x->clips, (long long)x->unchanged, (long long)x->cut, (long long)x->empty, (long long)x->overflows,
			(long long)x->touching, (long long)x->repicked, (long long)x->classifications,
			x->clips > 0 ? (double)x->classifications / (double)x->clips : 0.0, (long long)x->vertices,
			x->clips > 0 ? (double)x->vertices / (double)x->clips : 0.0 );
	printf( "    sites: %d drawn, %d duplicates, %d outside; %d plane rejects, %d slivers absorbed, %d cells empty, %d "
			"dropped; %d pool moves\n",
			s->sitesDrawn, s->siteDuplicates, s->sitesOutside, s->planeRejects, s->sliversAbsorbed, s->cellsEmpty,
			s->cellsDropped, s->poolMoves );
	const lpXVoronoiStats* p = &side->profile;
	double nsClassify = side->classifyCount > 0 ? 1e6 * side->classifyMs / (double)side->classifyCount : 0.0;
	double nsVertex = side->vertexCount > 0 ? 1e6 * side->vertexMs / (double)side->vertexCount : 0.0;
	double classifyMs = 1e-6 * nsClassify * (double)x->classifications;
	double vertexMs = 1e-6 * nsVertex * (double)x->vertices;
	double phases = p->sitesMs + p->clipMs + p->roundMs + p->shapeMs;
	printf( "    phases (a run with timers, %.2f ms): sites %.2f, clips %.2f (classification about %.2f at %.1f ns, new "
			"vertices about %.2f at %.1f ns, the rest %.2f), rounding %.2f, mass and shapes %.2f\n",
			phases, p->sitesMs, p->clipMs, classifyMs, nsClassify, vertexMs, nsVertex, p->clipMs - classifyMs - vertexMs,
			p->roundMs, p->shapeMs );
	const lpXVoronoiCheck* c = &side->check;
	printf( "    checks: %d cells, %d invalid%s%s; tiling max error %.3g (%d jobs past %.0e); %d cut faces: %d twins, %d "
			"unmatched, %d float mismatches\n",
			c->cells, c->invalid, c->firstInvalid != NULL ? ", first: " : "", c->firstInvalid != NULL ? c->firstInvalid : "",
			c->tilingMaxError, c->tilingViolations, LP_CHECK_TILING, c->cutFaces, c->twins, c->unmatched, c->floatMismatches );
	printf( "    digests: exact cells %016llx, their float shapes %016llx\n", (unsigned long long)side->exactDigest,
			(unsigned long long)side->shapeDigest );
}

int lpBenchExactVoronoi( const char* path, int onlyJob, int repeat )
{
	lpRecording rec;
	if ( lpRecording_Open( path, &rec ) == false )
	{
		return 1;
	}
	repeat = repeat < 1 ? 1 : repeat;
	printf( "exact voronoi against float (milestone 11a, C2) on %s (%.*s), best of %d, int128 path %s\n", path,
			rec.metaLength, (const char*)rec.data + 12, repeat, lpI128_Path() );

	lpFractureJob* job = lpFractureJob_Create();
	lpXVoronoiWork* work = malloc( sizeof( lpXVoronoiWork ) );
	lpXPoly* parents = malloc( 2 * sizeof( lpXPoly ) );
	lpExactSide* sides = calloc( 2, sizeof( lpExactSide ) ); // impact, grain
	lpShape* cells[LP_MAX_SITES];
	int cellSites[LP_MAX_SITES];
	int others = 0, count = 0;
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
			printf( "record %d: corrupt snapshot\n", index );
			broken = true;
			break;
		}
		count += 1;
		int pattern = lpJobPattern( job );
		if ( pattern != 0 && pattern != 1 )
		{
			others += 1;
			continue;
		}
		lpExactSide* side = sides + pattern;
		side->jobs += 1;

		// The float pattern stage (what voronoiMs measures in a job)
		float best = 1e30f;
		int floatCells = 0;
		for ( int n = 0; n < repeat; ++n )
		{
			uint64_t ticks = lpGetTicks();
			int made = lpFracture( &job->input, cells, cellSites, LP_MAX_SITES, NULL );
			float ms = lpGetMilliseconds( ticks );
			best = ms < best ? ms : best;
			if ( n == 0 )
			{
				floatCells = made;
				side->cells[0] += made;
				side->split[0] += made >= 2 ? 1 : 0;
				for ( int c = 0; c < made; ++c )
				{
					lpExactBins( side, 0, cells[c]->faceCount, cells[c]->vertexCount );
				}
			}
			for ( int c = 0; c < made; ++c )
			{
				lpShape_Destroy( cells[c] );
			}
		}
		side->ms[0] += best;

		// The parent made exact, in the object frame
		best = 1e30f;
		lpXBuild built = lp_xBuilt;
		for ( int n = 0; n < repeat; ++n )
		{
			uint64_t ticks = lpGetTicks();
			built = lpXPoly_FromPoly( &job->poly, job->center, parents, &work->clip );
			float ms = lpGetMilliseconds( ticks );
			best = ms < best ? ms : best;
		}
		side->convertMs += best;
		side->parentFaces[0] += job->poly.faceCount;
		side->parentVertices[0] += job->poly.vertexCount;
		side->parentFaces[1] += built == lp_xBuilt ? parents->faceCount : 0;
		side->parentVertices[1] += built == lp_xBuilt ? parents->vertexCount : 0;
		if ( built != lp_xBuilt )
		{
			printf( "record %d: the parent made exact failed (%d)\n", index, (int)built );
			side->convertFailures += 1;
			continue;
		}

		// The exact stage
		best = 1e30f;
		int made = 0;
		for ( int n = 0; n < repeat; ++n )
		{
			lpXVoronoiStats ignored = { 0 };
			uint64_t ticks = lpGetTicks();
			made = lpXVoronoi_Run( parents, &job->input, job->center, job->exact ? job->grain : NULL, work, cells, cellSites, LP_MAX_SITES,
								   n == 0 ? &side->stats : &ignored );
			float ms = lpGetMilliseconds( ticks );
			best = ms < best ? ms : best;
			for ( int c = 0; c < made; ++c )
			{
				lpShape_Destroy( cells[c] );
			}
		}
		side->ms[1] += best;
		side->cells[1] += made;
		side->split[1] += made >= 2 ? 1 : 0;
		for ( int c = 0; c < made; ++c )
		{
			lpExactBins( side, 1, work->cells[c].faceCount, work->cells[c].vertexCount );
		}

		// What the cells are worth, and what their operations cost
		lpXVoronoi_Check( parents, work, made, cellSites, &side->check );
		for ( int c = 0; c < made; ++c )
		{
			uint64_t d = lpXPoly_Digest( work->cells + c );
			side->exactDigest = lpHashWords( side->exactDigest, &d, sizeof( d ) );
		}
		int sum = 0;
		uint64_t ticks = lpGetTicks();
		for ( int c = 0; c < made; ++c )
		{
			const lpXPoly* cell = work->cells + c;
			for ( int v = 0; v < cell->vertexCount; ++v )
			{
				for ( int f = 0; f < cell->faceCount; ++f )
				{
					sum += lpIVertex_Classify( cell->vertices + v, &cell->faces[f].plane );
				}
			}
			side->classifyCount += (int64_t)cell->vertexCount * cell->faceCount;
		}
		side->classifyMs += lpGetMilliseconds( ticks );
		ticks = lpGetTicks();
		double approx = 0.0;
		for ( int c = 0; c < made; ++c )
		{
			const lpXPoly* cell = work->cells + c;
			for ( int v = 0; v < cell->vertexCount; ++v )
			{
				const uint8_t* t = cell->triples[v];
				lpIVertex again;
				if ( lpIVertex_FromPlanes( &cell->faces[t[0]].plane, &cell->faces[t[1]].plane, &cell->faces[t[2]].plane,
										   &again ) )
				{
					double w = lpI128_ToDouble( again.w );
					approx += lpI128_ToDouble( again.x ) / w + lpI128_ToDouble( again.y ) / w + lpI128_ToDouble( again.z ) / w;
				}
			}
			side->vertexCount += cell->vertexCount;
		}
		side->vertexMs += lpGetMilliseconds( ticks );
		if ( sum == 1 && approx == 0.5 )
		{
			printf( "(never)\n" ); // keeps the measured work alive
		}

		// A run with timers per cell, for the phases
		side->profile.profile = true;
		int again = lpXVoronoi_Run( parents, &job->input, job->center, job->exact ? job->grain : NULL, work, cells, cellSites, LP_MAX_SITES, &side->profile );
		for ( int c = 0; c < again; ++c )
		{
			side->shapeDigest = lpHashWords( side->shapeDigest, &cells[c]->digest, sizeof( cells[c]->digest ) );
			lpShape_Destroy( cells[c] );
		}
		if ( onlyJob >= 0 )
		{
			printf( "record %d (tick %d, %s): float %d cells, exact %d; exact parent %d faces, %d vertices (float %d, %d)\n",
					index, tick, lp_patternNames[pattern], floatCells, made, parents->faceCount, parents->vertexCount,
					job->poly.faceCount, job->poly.vertexCount );
		}
	}

	printf( "%d jobs read (%d of other patterns)%s\n", count, others, broken ? "; the file is TRUNCATED or CORRUPT" : "" );
	lpPrintExactSide( "impact", sides );
	lpPrintExactSide( "grain (plain bisectors on the exact side: not the float's cells)", sides + 1 );
	lpExactSide* total = calloc( 1, sizeof( lpExactSide ) );
	lpExactAdd( total, sides );
	lpExactAdd( total, sides + 1 );
	lpPrintExactSide( "impact and grain", total );
	int violations = total->check.invalid + total->check.tilingViolations + total->check.unmatched +
					 total->check.floatMismatches + (int)total->stats.clip.overflows;

	free( total );
	free( sides );
	free( parents );
	free( work );
	lpFractureJob_Destroy( job );
	free( rec.data );
	if ( broken )
	{
		return 1;
	}
	return violations > 0 ? 5 : 0;
}

// ---- the jobs that split nothing (milestone 11a, C2b) ----

// What the Voronoi pattern's site generator sees before it draws (fracture.c's lpFractureVoronoi and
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
			printf( "record %d: corrupt snapshot\n", index );
			broken = true;
			break;
		}
		count += 1;
		int pattern = lpJobPattern( job );

		// The pattern alone, for its cells, their classes before the merge, and its counts
		lpFractureStats stats;
		memset( &stats, 0, sizeof( stats ) );
		job->input.parent = &job->poly;
		int made = lpFracture( &job->input, cells, cellSites, LP_MAX_SITES, &stats );
		int ejecta = 0;
		for ( int c = 0; c < made; ++c )
		{
			lpShape_Translate( cells[c], job->center );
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
	lpFractureJob_Destroy( job );
	free( rec.data );
	return broken ? 1 : 0;
}

// ---- the keeper merge on exact cells against the float merge (milestone 11a, C3) ----

static lpShape* lpCopyShape( const lpShape* shape, lpPoly* poly )
{
	lpShape_ToPoly( shape, poly );
	return lpShape_Create( poly );
}

int lpBenchExactMerge( const char* path, int onlyJob, int repeat )
{
	lpRecording rec;
	if ( lpRecording_Open( path, &rec ) == false )
	{
		return 1;
	}
	repeat = repeat < 1 ? 1 : repeat;
	printf( "exact merge against float (milestone 11a, C3) on %s (%.*s), best of %d, int128 path %s\n", path, rec.metaLength,
			(const char*)rec.data + 12, repeat, lpI128_Path() );

	lpFractureJob* job = lpFractureJob_Create();
	lpXVoronoiWork* vwork = malloc( sizeof( lpXVoronoiWork ) );
	lpXMergeWork* mwork = malloc( sizeof( lpXMergeWork ) );
	lpXPoly* parents = malloc( 2 * sizeof( lpXPoly ) );
	lpXPoly* merged = malloc( LP_MAX_SITES * sizeof( lpXPoly ) );
	lpPoly* poly = malloc( sizeof( lpPoly ) );
	lpShape* shapes[LP_MAX_SITES];
	lpShape* copies[LP_MAX_SITES];
	int sites[LP_MAX_SITES], siteCopies[LP_MAX_SITES], groupOf[LP_MAX_SITES];
	uint8_t classes[LP_MAX_SITES], classCopies[LP_MAX_SITES];

	int count = 0, jobs = 0, cellsIn = 0, keepers = 0, outFloat = 0, outExact = 0;
	int64_t floatFaces = 0, floatVertices = 0, exactFaces = 0, exactVertices = 0; // over every cell out
	int floatMaxFaces = 0, floatMaxVertices = 0, exactMaxFaces = 0, exactMaxVertices = 0;
	double floatMs = 0.0, exactMs = 0.0;
	lpFractureStats fstats;
	memset( &fstats, 0, sizeof( fstats ) );
	lpXMergeStats xstats, profile;
	memset( &xstats, 0, sizeof( xstats ) );
	memset( &profile, 0, sizeof( profile ) );
	profile.profile = true;
	profile.measure = true;
	int pieces = 0, invalid = 0, uncontained = 0, cellsChecked = 0, firstOverflow = -1;
	const char* firstInvalid = NULL;
	uint64_t digest = LP_HASH_INIT;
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
			printf( "record %d: corrupt snapshot\n", index );
			broken = true;
			break;
		}
		count += 1;
		int pattern = lpJobPattern( job );
		if ( ( pattern != 0 && pattern != 1 ) || lpXPoly_FromPoly( &job->poly, job->center, parents, &vwork->clip ) != lp_xBuilt )
		{
			continue;
		}
		lpXVoronoiStats ignored = { 0 };
		int made = lpXVoronoi_Run( parents, &job->input, job->center, job->exact ? job->grain : NULL, vwork, shapes, sites, LP_MAX_SITES, &ignored );
		if ( made < 2 )
		{
			for ( int c = 0; c < made; ++c )
			{
				lpShape_Destroy( shapes[c] );
			}
			continue;
		}
		jobs += 1;
		cellsIn += made;
		for ( int c = 0; c < made; ++c )
		{
			classes[c] = lpFracture_ClassifyCell( job, shapes[c], sites[c] );
			keepers += classes[c] == lp_cellKeep ? 1 : 0;
		}

		// The float merge (lpMergeCells: quickhulls of the float vertices) on the exact cells' float shapes
		float best = 1e30f;
		for ( int n = 0; n < repeat; ++n )
		{
			for ( int c = 0; c < made; ++c )
			{
				copies[c] = lpCopyShape( shapes[c], poly );
				siteCopies[c] = sites[c];
				classCopies[c] = classes[c];
			}
			lpFractureStats one;
			memset( &one, 0, sizeof( one ) );
			uint64_t ticks = lpGetTicks();
			int out = lpMergeCells( copies, siteCopies, classCopies, made, lp_cellKeep, job->mergeSlack, job->input.interiorMaterial,
									job->localImpact, &one );
			float ms = lpGetMilliseconds( ticks );
			best = ms < best ? ms : best;
			if ( n == 0 )
			{
				outFloat += out;
				fstats.mergeTried += one.mergeTried;
				fstats.mergeTooBig += one.mergeTooBig;
				fstats.mergePrerejected += one.mergePrerejected;
				fstats.mergeHulls += one.mergeHulls;
				fstats.mergeAccepted += one.mergeAccepted;
				fstats.mergeRetagged += one.mergeRetagged;
				fstats.mergeBridges += one.mergeBridges;
			}
			for ( int c = 0; c < out; ++c )
			{
				if ( n == 0 )
				{
					floatFaces += copies[c]->faceCount;
					floatVertices += copies[c]->vertexCount;
					floatMaxFaces = copies[c]->faceCount > floatMaxFaces ? copies[c]->faceCount : floatMaxFaces;
					floatMaxVertices = copies[c]->vertexCount > floatMaxVertices ? copies[c]->vertexCount : floatMaxVertices;
				}
				lpShape_Destroy( copies[c] );
			}
		}
		floatMs += best;

		// The exact merge on the exact cells
		best = 1e30f;
		for ( int n = 0; n < repeat + 1; ++n )
		{
			for ( int c = 0; c < made; ++c )
			{
				lpXPoly_Copy( merged + c, vwork->cells + c );
				copies[c] = lpCopyShape( shapes[c], poly );
				siteCopies[c] = sites[c];
				classCopies[c] = classes[c];
			}
			lpXMergeStats one;
			memset( &one, 0, sizeof( one ) );
			lpXMergeStats* into = n < repeat ? &one : &profile; // a last run with timers and measures
			uint64_t ticks = lpGetTicks();
			int out = lpXMerge_Cells( merged, copies, siteCopies, classCopies, made, lp_cellKeep, job->mergeSlack,
									  job->input.interiorMaterial, job->localImpact, mwork, groupOf, into );
			float ms = lpGetMilliseconds( ticks );
			if ( n < repeat )
			{
				best = ms < best ? ms : best;
			}
			if ( n == 0 )
			{
				outExact += out;
				xstats.jobs += one.jobs;
				xstats.tried += one.tried;
				xstats.tooBig += one.tooBig;
				xstats.prerejected += one.prerejected;
				xstats.repeated += one.repeated;
				xstats.hulls += one.hulls;
				xstats.flat += one.flat;
				xstats.tooFull += one.tooFull;
				xstats.keptOut += one.keptOut;
				firstOverflow = firstOverflow < 0 && one.overflows > 0 ? index : firstOverflow;
				xstats.overflows += one.overflows;
				xstats.tooManyEdges += one.tooManyEdges;
				xstats.unbounded += one.unbounded;
				xstats.accepted += one.accepted;
				xstats.planesKept += one.planesKept;
				xstats.bridges += one.bridges;
				xstats.bridgesMade += one.bridgesMade;
				xstats.faces += one.faces;
				xstats.vertices += one.vertices;
				xstats.maxFaces = one.maxFaces > xstats.maxFaces ? one.maxFaces : xstats.maxFaces;
				xstats.maxVertices = one.maxVertices > xstats.maxVertices ? one.maxVertices : xstats.maxVertices;

				// Every piece valid, and holding every cell that went into it, exactly
				for ( int c = 0; c < out; ++c )
				{
					exactFaces += merged[c].faceCount;
					exactVertices += merged[c].vertexCount;
					exactMaxFaces = merged[c].faceCount > exactMaxFaces ? merged[c].faceCount : exactMaxFaces;
					exactMaxVertices = merged[c].vertexCount > exactMaxVertices ? merged[c].vertexCount : exactMaxVertices;
					const char* why = lpXPoly_Validate( merged + c );
					pieces += 1;
					invalid += why != NULL ? 1 : 0;
					firstInvalid = firstInvalid != NULL ? firstInvalid : why;
					uint64_t d = lpXPoly_Digest( merged + c );
					digest = lpHashWords( digest, &d, sizeof( d ) );
				}
				for ( int c = 0; c < made; ++c )
				{
					cellsChecked += 1;
					uncontained += lpXPoly_Contains( merged + groupOf[c], vwork->cells + c ) ? 0 : 1;
				}
			}
			for ( int c = 0; c < out; ++c )
			{
				lpShape_Destroy( copies[c] );
			}
		}
		exactMs += best;
		for ( int c = 0; c < made; ++c )
		{
			lpShape_Destroy( shapes[c] );
		}
		if ( onlyJob >= 0 )
		{
			printf( "record %d (tick %d, %s): %d cells\n", index, tick, lp_patternNames[pattern], made );
		}
	}

	printf( "%d jobs read; %d impact and grain jobs of two cells or more (exact Voronoi cells): %d cells, %d keepers\n", count,
			jobs, cellsIn, keepers );
	printf( "  float merge: tried %d, too big %d, pre-rejected %d, quickhulls %d, accepted %d (faces retagged %d, bridges %d); "
			"cells out %d: faces %lld (max %d), vertices %lld (max %d); %.2f ms (each job's best, summed)\n",
			fstats.mergeTried, fstats.mergeTooBig, fstats.mergePrerejected, fstats.mergeHulls, fstats.mergeAccepted,
			fstats.mergeRetagged, fstats.mergeBridges, outFloat, (long long)floatFaces, floatMaxFaces, (long long)floatVertices,
			floatMaxVertices, floatMs );
	printf( "  exact merge: tried %d, too big %d, refused before %d, pre-rejected %d, exact hulls %d (flat %d), too full %d, "
			"kept out %d, "
			"overflows %d, past %d edges %d, unbounded %d, accepted %d (faces kept %d, bridges %d of %d made; accepted pieces up "
			"to %d faces, %d "
			"vertices); cells out %d: faces %lld (max %d), vertices %lld (max %d); %.2f ms (each job's best, summed): ratio "
			"%.2f\n",
			xstats.tried, xstats.tooBig, xstats.repeated, xstats.prerejected, xstats.hulls, xstats.flat, xstats.tooFull,
			xstats.keptOut,
			xstats.overflows, LP_MERGE_MAX_EDGES, xstats.tooManyEdges, xstats.unbounded, xstats.accepted, xstats.planesKept,
			xstats.bridges, xstats.bridgesMade,
			xstats.maxFaces, xstats.maxVertices, outExact, (long long)exactFaces, exactMaxFaces, (long long)exactVertices,
			exactMaxVertices, exactMs, floatMs > 0.0 ? exactMs / floatMs : 0.0 );
	printf( "  exact merge's time (a run with timers): hulls and decisions %.2f ms, building accepted pieces %.2f ms; the "
			"largest piece over its hull's volume by %.3g\n",
			profile.hullMs, profile.buildMs, profile.maxExcess );
	printf( "  checks: %d pieces, %d invalid%s%s; %d cells, %d not inside their piece exactly; digest %016llx\n", pieces, invalid,
			firstInvalid != NULL ? ": " : "", firstInvalid != NULL ? firstInvalid : "", cellsChecked, uncontained,
			(unsigned long long)lpMix64( digest ) );
	if ( firstOverflow >= 0 )
	{
		printf( "  the first overflow: record %d\n", firstOverflow );
	}
	int violations = invalid + uncontained + xstats.overflows + xstats.unbounded;

	free( poly );
	free( merged );
	free( parents );
	free( mwork );
	free( vwork );
	lpFractureJob_Destroy( job );
	free( rec.data );
	if ( broken )
	{
		return 1;
	}
	return violations > 0 ? 5 : 0;
}
