// SPDX-License-Identifier: MIT
// lpf_bench --check-fractures, --record-fractures and --replay-fractures (fractures.h). The bench reaches into the
// core's internals here, as the tests do: the fracture job and its hook are not in lpf.h.

#include "fractures.h"

#include "wcensus.h"
#include "world.h"
#include "xmerge.h"

#include <float.h>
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

// ---- the counts, by fcheck.h's tables of fields ----

// One struct's fields as JSON members, their keys the table's (a dotted key is one inside an object), the times left
// out (they differ from run to run)
static void lpAppendFields( lpCheckText* text, const lpCountField* fields, int count, const void* counts )
{
	const char* object = NULL; // the open object's key, its length below
	int objectLength = 0;
	const char* separator = "";
	for ( int k = 0; k < count; ++k )
	{
		const lpCountField* field = fields + k;
		const char* dot = strchr( field->name, '.' );
		int length = dot != NULL ? (int)( dot - field->name ) : 0;
		if ( object != NULL && ( length != objectLength || strncmp( field->name, object, (size_t)length ) != 0 ) )
		{
			lpCheckText_Append( text, "}" );
			object = NULL;
		}
		if ( field->kind == lp_countMs )
		{
			continue;
		}
		if ( dot != NULL && object == NULL )
		{
			lpCheckText_Append( text, "%s\"%.*s\": {", separator, length, field->name );
			object = field->name;
			objectLength = length;
			separator = "";
		}
		const char* place = (const char*)counts + field->offset;
		lpCheckText_Append( text, "%s\"%s\": ", separator, dot != NULL ? dot + 1 : field->name );
		separator = ", ";
		switch ( field->kind )
		{
			case lp_countInt:
			case lp_countIntMax:
				lpCheckText_Append( text, "%d", *(const int*)place );
				break;
			case lp_countBins:
				for ( int b = 0; b < LP_CELL_BINS; ++b )
				{
					lpCheckText_Append( text, "%s%d", b == 0 ? "[" : ", ", ( (const int*)place )[b] );
				}
				lpCheckText_Append( text, "]" );
				break;
			case lp_countFloat:
				lpCheckText_Append( text, "%.9g", (double)*(const float*)place );
				break;
			case lp_countDoubleMin: // DBL_MAX: none
				lpCheckText_Append( text, "%.9g", *(const double*)place == DBL_MAX ? 0.0 : *(const double*)place );
				break;
			default:
				lpCheckText_Append( text, "%.9g", *(const double*)place );
				break;
		}
	}
	lpCheckText_Append( text, "%s", object != NULL ? "}" : "" );
}

static void lpAppendCensus( lpCheckText* t, const char* name, const lpShapeCensus* c )
{
	lpCheckText_Append( t, "\"%s\": {", name );
	lpAppendFields( t, lp_shapeCensusFields, lp_shapeCensusFieldCount, c );
	lpCheckText_Append( t, "}, " );
}

int lpBenchFractures_Counts( const lpBenchFractures* bf, char* text, int size )
{
	lpCheckText t = { text, size, 0 };
	lpCheckText_Append( &t, "\"jobs\": %d, \"jobsUnderLoad\": %d, \"patterns\": [", bf->jobs, bf->underLoad );
	for ( int k = 0; k < 5; ++k )
	{
		lpCheckText_Append( &t, "%s%d", k > 0 ? ", " : "", bf->patterns[k] );
	}
	lpCheckText_Append( &t, "], " );
	lpAppendFields( &t, lp_fractureStatsFields, lp_fractureStatsFieldCount, &bf->stats );
	lpCheckText_Append( &t, ", " );
	if ( bf->haveParts )
	{
		lpCheckText_Append( &t, "\"parts\": %d, \"groundParts\": %d, ", bf->parts.parts, bf->parts.groundParts );
		lpAppendCensus( &t, "partsAll", &bf->parts.all );
		lpAppendCensus( &t, "partsNoGround", &bf->parts.noGround );
	}
	if ( bf->check )
	{
		const lpFractureCheck* c = &bf->total;
		lpCheckText_Append( &t, "\"violations\": %d, ", lpFractureCheck_Violations( c ) );
		lpAppendFields( &t, lp_fractureCheckFields, lp_fractureCheckFieldCount, c );
		lpCheckText_Append( &t, ", " );
		lpAppendCensus( &t, "census", &c->census );
		lpCheckText_Append( &t,
							"\"worstJobs\": {\"tiling\": %d, \"overlap\": %d, \"siblings\": %d, \"near\": %d, \"containment\": %d, "
							"\"invalid\": %d}, \"byPattern\": {",
							bf->worstTiling, bf->worstOverlap, bf->worstSibling, bf->worstNear, bf->worstContain, bf->firstInvalid );
		for ( int k = 0; k < 5; ++k )
		{
			const lpFractureCheck* p = bf->byPattern + k;
			lpCheckText_Append( &t,
								"%s\"%s\": {\"jobs\": %d, \"violations\": %d, \"tilingMaxError\": %.9g, \"overlapMax\": %.9g, "
								"\"siblingNear\": %d, \"siblingUnmatched\": %d, \"siblingMaxDistance\": %.9g, \"maxContainExcess\": %.9g}",
								k > 0 ? ", " : "", lp_patternNames[k], p->jobs, lpFractureCheck_Violations( p ), p->tilingMaxError,
								p->overlapMax, p->siblingNear, p->siblingUnmatched, p->siblingMaxDistance, p->maxContainExcess );
		}
		lpCheckText_Append( &t, "}, " );
	}
	lpCheckText_Append( &t, "\"countsEnd\": true" );
	return t.length;
}

void lpBenchFractures_Print( const lpBenchFractures* bf )
{
	static char text[16384];
	printf( "        fracture jobs (patterns: impact, grain, radial, masonry, snap; bins of faces and vertices up to" );
	for ( int k = 0; k < LP_CELL_BINS - 1; ++k )
	{
		printf( " %d/%d", lpCellBinLimit( true, k ), lpCellBinLimit( false, k ) );
	}
	printf( ", more; merges refused past %d edges; beyondRange: past %.0f m;\n        volumes m^3, lengths m; "
			"thinVolume, hullFailsThin: cells thinner than 0.1 mm; tilingGaps: jobs whose tiling is off by more "
			"than 1e-3 relative; overlapMaxRelative: of the smaller cell; float*, maxConvexExcess, maxPlanarity: the "
			"cells' floats, rounding, not violations; worstJobs: job indices, for --replay-fractures path --job k; "
			"checks: the validators' ms)\n",
			LP_MERGE_MAX_EDGES, LP_CHECK_RANGE );
	lpBenchFractures_Counts( bf, text, (int)sizeof( text ) );
	lpCheckText_Print( text );
	const lpFractureStats* s = &bf->stats;
	printf( "        job cpu ms: pattern %.0f, merge %.0f, hulls %.0f, bonds %.0f, chips %.0f; checks %.0f\n", (double)s->voronoiMs,
			(double)s->mergeMs, (double)s->hullMs, (double)s->bondMs, (double)s->chipMs, bf->validateMs );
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
