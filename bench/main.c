// SPDX-License-Identifier: MIT
// Headless benchmark: build a scene, bombard it on a fixed schedule, time every step.
//
//   lpf_bench --scene town --workers 1,4,8 --ticks 600 --period 12 --json bench.json
//   lpf_bench --scene keep --script scripts/keep_demo.txt --period 0 --ticks 420 --hash-log build/keep
//   lpf_bench --scene town --period 3 --ticks 600 --twin warm:200 --repair motion,warm,sleep   (twin.c)
//   lpf_bench --scene town --ticks 300 --host 7777   and   lpf_bench --scene town --ticks 300 --join 127.0.0.1:7777   (pair.c)
//   lpf_bench --scene town --period 3 --workers 1,8 --check-fractures --record-fractures build/fractures/barrage.lpfr
//   lpf_bench --replay-fractures build/fractures/barrage.lpfr --repeat 3 [--job 42] [--check-fractures]   (fractures.c)
//   lpf_bench --growth stone:6,3,3 --lineages 200 --generations 10   (a block broken generation after generation: growth.c)
//   lpf_bench --scene keep --period 4 --workers 1 --check-welds   (every weld by its true distance: check/wcensus.h)
//   lpf_bench --battery   (the integer core's helper battery: check/battery.h)
//   lpf_bench --iscene    (the integer core's scenes at 1 worker, their hashes: the determinism legs' iscene row)
//
// Also checks determinism: the final state hash must be the same for every worker count. Exit codes: 2 when worker
// counts (or a replayed job) differ, 4 when --check-hash fails, 6 when the fracture checks or the weld census differ
// between worker counts, 5 when they find an exactness violation (a fracture's, or a pair within the weld margin that
// the exact weld test refused), 1 on bad input.

#include "battery.h"
#include "icrows.h"
#include "ictwin.h"
#include "debris.h"
#include "dump.h"
#include "fractures.h"
#include "fragcensus.h"
#include "growth.h"
#include "pair.h"
#include "scenes.h"
#include "script.h"
#include "twin.h"
#include "unattended.h"
#include "wcensus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// An integer-core scene at 1 worker, its hash: 0 stack10 (ten 0.5 m cubes, 120 ticks: asleep by 41), 1 pile200 (as
// test_iccd.c's CcdPile, seed 1: 200 boxes dropped into a pit, 300 ticks), 2 S15's seam (two static slabs end to end,
// their ghost patches built in doubles and hashed too, five crates slid across: flat, pitched 3 and yawed 20 degrees,
// both; 3 and 8 m/s; 240 ticks)
static uint64_t IScene( int scene )
{
	lpIwDef d = lpIw_DefaultDef();
	lpIcTwin* t = lpIcTwin_Create( false, &d );
	const double q[5][4] = { { 0, 0, 0, 1 }, { 0.02617694831, 0, 0, 0.99965732498 }, { 0, 0.1736481777, 0, 0.984807753 },
							 { 0, 0, 0, 1 }, { 0.02577926164, 0.17358867277, -0.00454557937, 0.98447028399 } };
	for ( int k = 0; scene == 2 && k < 7; ++k )
	{
		int j = k < 2 ? 0 : k - 2;
		lpIwBodyDef b = k < 2 ? lpIcBox( 30, 0.5, 30, 0, -0.5, 60.0 * k - 30.0, 0 )
							  : lpIcBox( 0.4, 0.3, 0.6, 3.0 * j - 6.0, q[j][0] != 0.0 ? 0.318 : 0.302, -0.4 * j - 0.9, 600 );
		memcpy( b.q, q[j], sizeof( q[j] ) );
		b.v[2] = k < 2 ? 0.0 : ( j < 2 ? 3.0 : 8.0 );
		lpIcTwin_Add( t, &b );
	}
	static lpIcHull rocks[200];
	if ( scene == 1 || scene == 3 ) // pile200, of boxes or of rocks
	{
		lpIcPile200( t, 1, NULL, scene == 3 ? rocks : NULL );
	}
	else if ( scene == 0 )
	{
		lpIcStack10( t );
	}
	for ( int k = 0; k < ( scene & 1 ? 300 : ( scene == 2 ? 240 : 120 ) ); ++k )
	{
		lpIcTwin_Step( t );
	}
	uint64_t hash = lpIw_Hash( lpIcTwin_World( t ) );
	hash = scene == 2 ? lpMix64( hash ^ lpIw_HashGhosts( lpIcTwin_World( t ) ) ) : hash;
	lpIcTwin_Destroy( t );
	return hash;
}

static int CompareFloat( const void* a, const void* b )
{
	float x = *(const float*)a, y = *(const float*)b;
	return ( x > y ) - ( x < y );
}

typedef struct Summary
{
	float avg, p95, max;
} Summary;

static Summary Summarize( float* values, int count )
{
	Summary s = { 0 };
	double sum = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		sum += values[i];
	}
	s.avg = (float)( sum / (double)count );
	qsort( values, (size_t)count, sizeof( float ), CompareFloat );
	s.p95 = values[(int)( 0.95f * (float)( count - 1 ) )];
	s.max = values[count - 1];
	return s;
}

typedef struct Result
{
	int workers;
	Summary total, fracture, physics, update;
	int maxPieces, maxBodies, maxAwakeDebris, maxRubble, impacts, fractures, cells;
	// Fracture under load (lpWorldDef.fullFractureJobsPerStep): steps with a piece past the full jobs, those pieces,
	// the ones left whole (and of them without a job), and at the end the pieces by how often they were (1, 2, 3, more)
	int loadSteps, jobsUnderLoad, piecesLeftWhole, piecesOutOfReach, weakened[4];
	uint64_t hash, solverHash;
	float loadMs, settleMs; // building the scene, and settling its structures within that
	int settleIterations, pieces, bonds; // at load
	lpStats worst; // stats of the step with the largest fracture time
	double sumCell, sumHull, sumShape, sumBond, sumSplit;
	double sumVoronoiCpu, sumMergeCpu, sumHullCpu, sumBondCpu, sumChipCpu;
	int clipFailures; // fracture's cuts not made, over the run
	double sumStress, maxStress;
	int stressIterations, stressBreaks, stressSolves, stressJudged, stressWaiting, stressReduced, stressAudits;
	int maxContacts, maxAwakeContacts, maxShapes;
	double sumAwakeContacts;
	int over16, over33; // ticks over a 60 Hz and a 30 Hz frame: the spikes a lockstep peer must absorb
	double sumHash, maxHash; // the state hash each tick, kept incrementally (what a lockstep peer computes)
	bool hashBroken;		  // --check-hash found the incremental hash off a full recompute
	lpBenchFractures* bf; // --check-fractures, --record-fractures
	lpWeldCensus* welds;  // --check-welds (check/wcensus.h)
} Result;

// Stress budgets from --stress-work (0: the world's defaults)
static int s_stressWork, s_stressStructureWork;
// --full-jobs N: lpWorldDef.fullFractureJobsPerStep (0: every step under load; 48 or more: never); -1: the default
static int s_fullJobs = -1;

// --hash-log path: every tick's hashes go to path.w<workers>.txt (cross-platform checks diff them for the first
// differing tick)
static const char* s_hashLog;

// --check-hash: every tick, the incremental state hash against a full recompute (slow); exit 4 if they differ
static bool s_checkHash;

// --session path: the session's description once the scene is built (lpSceneDescribeSession), from the first run
static const char* s_sessionPath;

// --tick-log path: every tick's step, fracture, physics and stress times go to path.w<workers>.txt (spikes over time)
static const char* s_tickLog;

// --script path: a replay script's commands, submitted before the scene's each tick (scenes/script.h)
static lpScript s_script;

// --dump tick:path (repeatable): the state after that tick's step as JSON (scenes/dump.h), from the first worker count's
// run (the others are the same state)
#define MAX_DUMPS 16
static int64_t s_dumpTicks[MAX_DUMPS];
static const char* s_dumpPaths[MAX_DUMPS];
static int s_dumpCount;
static bool s_dumped;

// --check-fractures: validate every fracture job of each run (fractures.c); --record-fractures path: write every job of
// the first worker count's run
static bool s_checkFractures;
static const char* s_recordFractures;

// --check-welds: the weld census of each run (check/wcensus.h)
// Debris at scale (debris.h): --debris-log path, --predict path (with --hexapod x,z: the hexapod standing there, rig 0,
// the actor), --rain N[,span] (N rocks thrown over a ground instead of the scene's objects and drivers)
static const char* s_debrisLog;
static const char* s_predictLog;
static bool s_addHexapod;
static lpVec3 s_hexapod;
static int s_rain;
static float s_rainSpan = 16.0f;
// Floor caps (debris.h): --rain-balls, --rest N[,scrap] (laid over the scene), --caps full,light,ghosts,rubble,scrap
// (the debris budgets; -1 keeps a default)
static bool s_rainBalls;
static int s_rest;
static bool s_restScrap;
static int s_restScrapAfter; // --rest N,M: M standing scrap after N rubble
static bool s_rainOver;		 // --rain-over x,z: the rain over the scene, about (x, z)
static float s_rainX, s_rainZ;
static int s_caps[5] = { -1, -1, -1, -1, -1 };
static bool s_checkWelds;
// --frag-census path: every fracture job's cells (fragcensus.h), from the first worker count's run
static const char* s_fragCensus;
// --finer s: lpWorldDef.finerFragments (-1: the default, 1; 0 off)
static float s_finer = -1.0f;
// --split-cap n: lpWorldDef.finerSplitsPerStep (-1: the default)
static int s_splitCap = -1;

static Result RunOnce( int scene, int workers, int ticks, int period, float fragmentScale, int maxDebris )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.fragmentScale = fragmentScale;
	ld.finerFragments = s_finer >= 0.0f ? s_finer : ld.finerFragments;
	ld.finerSplitsPerStep = s_splitCap >= 0 ? s_splitCap : ld.finerSplitsPerStep;
	ld.maxFullDebris = maxDebris;
	ld.workerCount = workers;
	ld.fullFractureJobsPerStep = s_fullJobs >= 0 ? s_fullJobs : ld.fullFractureJobsPerStep;
	ld.maxStressWork = s_stressWork > 0 ? s_stressWork : ld.maxStressWork;
	ld.maxStressStructureWork = s_stressStructureWork > 0 ? s_stressStructureWork : ld.maxStressStructureWork;
	int* caps[5] = { &ld.maxFullDebris, &ld.maxLightDebris, &ld.maxGhosts, &ld.maxRubblePieces, &ld.maxScrapPieces };
	for ( int k = 0; k < 5; ++k )
	{
		*caps[k] = s_caps[k] >= 0 ? s_caps[k] : *caps[k];
	}
	lpWorld* world = lpCreateWorld( &ld );
	Result r = { 0 };
	r.workers = workers;
	if ( s_checkWelds )
	{
		r.welds = lpWeldCensus_Create( world ); // before the scene, for its own welds
	}
	uint64_t loadTicks = lpGetTicks();
	if ( s_rain > 0 && s_rainOver == false )
	{
		lpAddGround( world, 60.0f );
		lpAddDebrisRain( world, s_rain, s_rainSpan, 7u );
	}
	else
	{
		lpBuildScene( world, scene );
	}
	if ( s_rest > 0 )
	{
		int laid = lpAddRestingRocks( world, s_rest, s_restScrap, s_restScrapAfter, (lpVec3){ 5.0f, 0.0f, 0.0f }, 11u );
		printf( "rest: %d rocks laid as %s (asked %d%s)\n", laid, s_restScrap ? "scrap" : s_restScrapAfter > 0 ? "rubble, then scrap" : "rubble",
				s_rest + s_restScrapAfter, s_restScrapAfter > 0 ? " in all" : "" );
	}
	if ( s_rain > 0 && s_rainOver )
	{
		lpAddDebrisRainAt( world, s_rain, s_rainSpan, s_rainX, s_rainZ, 7u ); // after the rest, so it lies clear of them
	}
	if ( s_addHexapod )
	{
		lpAddHexapod( world, s_hexapod, 0.0f, 0 );
	}
	lpDebrisLog* debrisLog = s_debrisLog != NULL ? lpDebrisLog_Begin( s_debrisLog, workers ) : NULL;
	lpPredictLog* predictLog = s_predictLog != NULL ? lpPredictLog_Begin( s_predictLog, workers ) : NULL;
	r.loadMs = lpGetMilliseconds( loadTicks );
	if ( s_sessionPath != NULL )
	{
		int length = lpSceneDescribeSession( world, scene, period, 1.0f / 60.0f, 4, NULL, 0 );
		char* text = malloc( (size_t)length + 1 );
		FILE* f = fopen( s_sessionPath, "w" );
		if ( text != NULL && f != NULL )
		{
			lpSceneDescribeSession( world, scene, period, 1.0f / 60.0f, 4, text, length + 1 );
			fputs( text, f );
		}
		if ( f != NULL )
		{
			fclose( f );
		}
		free( text );
		s_sessionPath = NULL;
	}
	lpStats loaded = lpWorld_GetStats( world );
	r.settleMs = loaded.settleMs;
	r.settleIterations = loaded.settleIterations;
	r.bonds = loaded.bondCount;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( world ); ++i )
	{
		r.pieces += lpWorld_GetPieceInfo( world, i ).body >= 0 ? 1 : 0;
	}
	lpFragCensus* fragCensus = s_fragCensus != NULL && s_dumped == false ? lpFragCensus_Begin( s_fragCensus, world ) : NULL;
	const char* recordPath = s_dumped ? NULL : s_recordFractures; // the first worker count's run, as --dump
	if ( s_checkFractures || recordPath != NULL )
	{
		char meta[256];
		snprintf( meta, sizeof( meta ), "scene %s, period %d, ticks %d, workers %d, fragment scale %.3f, debris cap %d",
				  lpSceneName( scene ), period, ticks, workers, (double)fragmentScale, maxDebris );
		r.bf = lpBenchFractures_Begin( world, s_checkFractures, recordPath, meta );
	}

	FILE* hashLog = NULL;
	if ( s_hashLog != NULL )
	{
		char path[512];
		snprintf( path, sizeof( path ), "%s.w%d.txt", s_hashLog, workers );
		hashLog = fopen( path, "w" );
		if ( hashLog != NULL )
		{
			fprintf( hashLog, "load %016llx %016llx\n", (unsigned long long)lpWorld_Hash( world ),
					 (unsigned long long)lpWorld_HashStress( world ) );
		}
	}

	FILE* tickLog = NULL;
	if ( s_tickLog != NULL )
	{
		char path[512];
		snprintf( path, sizeof( path ), "%s.w%d.txt", s_tickLog, workers );
		tickLog = fopen( path, "w" );
		if ( tickLog != NULL )
		{
			fprintf( tickLog, "tick stepMs fractureMs physicsMs stressMs pieces awakeDebris\n" );
		}
	}

	int samples = ticks > 0 ? ticks : 1;
	float* total = calloc( (size_t)samples, sizeof( float ) );
	float* fracture = calloc( (size_t)samples, sizeof( float ) );
	float* phys = calloc( (size_t)samples, sizeof( float ) );
	float* update = calloc( (size_t)samples, sizeof( float ) );

	int next = 0;
	for ( int tick = 0; tick < ticks; ++tick )
	{
		// Commands for this tick: the script's, then the scene's (the bombardment, and the drivers of what no script drives)
		next = lpScriptPlay( world, &s_script, next );
		if ( s_rain == 0 || s_rainOver )
		{
			lpSceneBombard( world, scene, tick, period );
			lpSceneDrive( world, scene, tick );
		}
		if ( r.bf != NULL )
		{
			r.bf->tick = tick;
		}
		uint64_t t0 = lpGetTicks();
		lpWorld_Step( world, 1.0f / 60.0f, 4 );
		total[tick] = lpGetMilliseconds( t0 );
		if ( tick == 0 && s_rainBalls )
		{
			lpRainToBalls( world ); // the rain's rocks are debris once the first step split them loose
		}
		lpDebrisLog_Tick( debrisLog, world, tick, (float)total[tick] );
		lpPredictLog_Tick( predictLog, world, tick );
		lpStats st = lpWorld_GetStats( world );
		fracture[tick] = st.fractureMs;
		if ( st.fractureMs > r.worst.fractureMs )
		{
			r.worst = st;
		}
		r.sumCell += st.cellMs;
		r.sumHull += st.hullMs;
		r.sumShape += st.shapeMs;
		r.sumBond += st.bondMs;
		r.sumSplit += st.splitMs;
		r.sumVoronoiCpu += st.voronoiCpuMs;
		r.sumStress += st.stressMs;
		r.maxStress = st.stressMs > r.maxStress ? st.stressMs : r.maxStress;
		uint64_t hashTicks = lpGetTicks();
		lpWorld_Hash( world );
		double hashMs = lpGetMilliseconds( hashTicks );
		r.sumHash += hashMs;
		r.maxHash = hashMs > r.maxHash ? hashMs : r.maxHash;
		if ( s_checkHash && r.hashBroken == false )
		{
			char message[256];
			r.hashBroken = lpWorld_CheckHash( world, message, (int)sizeof( message ) ) == false;
			if ( r.hashBroken )
			{
				fprintf( stderr, "hash check: %s\n", message );
			}
		}
		r.stressIterations += st.stressIterations;
		r.stressBreaks += st.stressBreaks;
		r.stressSolves += st.stressSolves;
		r.stressJudged += st.stressJudged;
		r.stressReduced += st.stressReduced;
		r.stressAudits += st.stressAudits;
		r.stressWaiting += st.stressWaiting;
		r.sumMergeCpu += st.mergeCpuMs;
		r.sumHullCpu += st.hullCpuMs;
		r.sumBondCpu += st.cellBondCpuMs;
		r.sumChipCpu += st.chipCpuMs;
		r.clipFailures = st.clipFailures;
		phys[tick] = st.physicsMs;
		update[tick] = st.updateMs;
		int bodies = st.structureBodies + st.debrisBodies + st.rubbleBodies;
		r.maxPieces = st.pieceCount > r.maxPieces ? st.pieceCount : r.maxPieces;
		r.maxBodies = bodies > r.maxBodies ? bodies : r.maxBodies;
		r.maxAwakeDebris = st.awakeDebris > r.maxAwakeDebris ? st.awakeDebris : r.maxAwakeDebris;
		r.maxRubble = st.rubbleBodies > r.maxRubble ? st.rubbleBodies : r.maxRubble;
		r.impacts += st.impactsThisStep;
		r.fractures += st.fracturesThisStep;
		r.loadSteps += st.jobsUnderLoad > 0 ? 1 : 0;
		r.jobsUnderLoad += st.jobsUnderLoad;
		r.piecesLeftWhole += st.piecesLeftWhole;
		r.piecesOutOfReach += st.piecesOutOfReach;
		r.cells += st.cellsThisStep;
		r.maxContacts = st.contacts > r.maxContacts ? st.contacts : r.maxContacts;
		r.maxAwakeContacts = st.awakeContacts > r.maxAwakeContacts ? st.awakeContacts : r.maxAwakeContacts;
		r.maxShapes = st.shapes > r.maxShapes ? st.shapes : r.maxShapes;
		r.sumAwakeContacts += st.awakeContacts;
		r.over16 += total[tick] > 1000.0f / 60.0f ? 1 : 0;
		r.over33 += total[tick] > 1000.0f / 30.0f ? 1 : 0;
		if ( hashLog != NULL )
		{
			fprintf( hashLog, "%d %016llx %016llx\n", tick, (unsigned long long)lpWorld_Hash( world ),
					 (unsigned long long)lpWorld_HashStress( world ) );
		}
		if ( tickLog != NULL )
		{
			fprintf( tickLog, "%d %.3f %.3f %.3f %.3f %d %d\n", tick, (double)total[tick], (double)st.fractureMs,
					 (double)st.physicsMs, (double)st.stressMs, st.pieceCount, st.awakeDebris );
		}
		for ( int d = 0; d < s_dumpCount && s_dumped == false; ++d )
		{
			FILE* f = s_dumpTicks[d] == tick ? fopen( s_dumpPaths[d], "w" ) : NULL;
			if ( f != NULL )
			{
				lpDumpWorld( f, world );
				fclose( f );
			}
		}
	}
	s_dumped = true;
	lpDebrisLog_End( debrisLog );
	lpFragCensus_End( fragCensus, world );
	lpPredictLog_End( predictLog );
	for ( int i = 0; i < lpWorld_GetPieceCapacity( world ); ++i )
	{
		lpPieceInfo p = lpWorld_GetPieceInfo( world, i );
		if ( p.body >= 0 && p.weakened > 0 )
		{
			r.weakened[p.weakened < 4 ? p.weakened - 1 : 3] += 1;
		}
	}
	if ( r.bf != NULL )
	{
		lpBenchFractures_End( r.bf, world );
	}
	if ( hashLog != NULL )
	{
		fclose( hashLog );
	}
	if ( tickLog != NULL )
	{
		fclose( tickLog );
	}
	r.sumAwakeContacts /= (double)samples;
	r.hash = lpWorld_Hash( world );
	r.solverHash = lpWorld_HashStress( world );
	r.total = Summarize( total, samples );
	r.fracture = Summarize( fracture, samples );
	r.physics = Summarize( phys, samples );
	r.update = Summarize( update, samples );

	free( total );
	free( fracture );
	free( phys );
	free( update );
	lpDestroyWorld( world );
	return r;
}


int main( int argc, char** argv )
{
	lpUnattended(); // a crash on an unattended test machine exits, never waits at a dialog
	int scene = lp_sceneTown;
	int workers[8] = { 1, 4, 8 };
	int workerCount = 3;
	int ticks = 600;
	int period = 12;
	float fragmentScale = 1.0f;
	int maxDebris = 400;
	const char* jsonPath = NULL;
	lpPairDef pair = { 0 }; // --host / --join: a lockstep session (pair.c)
	pair.hostPort = -1;
	pair.peers = 1;
	pair.delay = 4;
	pair.injectTick = -1;
	pair.stallTick = -1;
	pair.leaveTick = -1;
	const char* twin = NULL; // --twin: two worlds and an injected desync (twin.c)
	const char* repair = NULL;
	const char* conePath = NULL;
	const char* replayPath = NULL; // --replay-fractures path [--job k] [--repeat n]
	int replayJob = -1;
	int replayRepeat = 1;
	const char* growth = NULL; // --growth material:x,y,z [--hit radius,energy] [--lineages n] [--generations n]
	float growthRadius = 0.6f, growthEnergy = 14000.0f;
	int growthLineages = 200, growthGenerations = 10;

	// --battery: the integer core's helper battery (check/battery.h), for the determinism legs that run no tests
	if ( argc == 2 && strcmp( argv[1], "--battery" ) == 0 )
	{
		lpBattery b;
		lpBattery_Run( &b );
		for ( int h = 0; h < LP_BATTERY_HELPERS; ++h )
		{
			printf( "battery %-14s %6d %016llx %u\n", b.name[h], b.vectors[h], (unsigned long long)b.hash[h],
					b.saturations[h] );
		}
		printf( "battery all %016llx inexact %d\n", (unsigned long long)b.all, b.inexact );
		uint64_t rowsHash = 0;
		uint32_t rowsSaturations = 0;
		for ( int wild = 0; wild < 2; ++wild ) // the contact push on check/icrows.h's rows, as lpf_test icore runs them
		{
			lpIcRows rows;
			lpIcRows_Make( &rows, 1, 512, 8, wild == 1 );
			rowsSaturations += lpIcRows_Push( &rows, 4, 1 );
			rowsHash = lpMix64( rowsHash ^ lpIcRows_Hash( &rows ) );
			lpIcRows_Free( &rows );
		}
		printf( "battery rows %016llx saturations %u\n", (unsigned long long)rowsHash, rowsSaturations );
		return b.inexact == 0 ? 0 : 5;
	}
	if ( argc == 2 && strcmp( argv[1], "--iscene" ) == 0 )
	{
		uint64_t stack = IScene( 0 ), pile = IScene( 1 );
		uint64_t seam = IScene( 2 );
		printf( "iscene %016llx %016llx %016llx %016llx\n", (unsigned long long)stack, (unsigned long long)pile,
				(unsigned long long)seam, (unsigned long long)IScene( 3 ) );
		return 0;
	}

	for ( int i = 1; i < argc; ++i )
	{
		const char* a = argv[i];
		const char* v = i + 1 < argc ? argv[i + 1] : "";
		if ( strcmp( a, "--scene" ) == 0 )
		{
			scene = lpSceneFromName( v );
			++i;
		}
		else if ( strcmp( a, "--workers" ) == 0 )
		{
			workerCount = 0;
			char buffer[64];
			strncpy( buffer, v, sizeof( buffer ) - 1 );
			buffer[sizeof( buffer ) - 1] = 0;
			for ( char* tok = strtok( buffer, "," ); tok != NULL && workerCount < 8; tok = strtok( NULL, "," ) )
			{
				workers[workerCount++] = atoi( tok );
			}
			++i;
		}
		else if ( strcmp( a, "--ticks" ) == 0 )
		{
			ticks = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--period" ) == 0 )
		{
			period = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--fragment-scale" ) == 0 )
		{
			fragmentScale = (float)atof( v );
			++i;
		}
		else if ( strcmp( a, "--max-debris" ) == 0 )
		{
			maxDebris = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--full-jobs" ) == 0 )
		{
			s_fullJobs = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--stress-work" ) == 0 )
		{
			s_stressWork = atoi( v );
			const char* comma = strchr( v, ',' );
			s_stressStructureWork = comma != NULL ? atoi( comma + 1 ) : 0;
			++i;
		}
		else if ( strcmp( a, "--json" ) == 0 )
		{
			jsonPath = v;
			++i;
		}
		else if ( strcmp( a, "--check-hash" ) == 0 )
		{
			s_checkHash = true;
			continue;
		}
		else if ( strcmp( a, "--check-fractures" ) == 0 )
		{
			s_checkFractures = true;
			continue;
		}
		else if ( strcmp( a, "--check-welds" ) == 0 )
		{
			s_checkWelds = true;
			continue;
		}
		else if ( strcmp( a, "--record-fractures" ) == 0 )
		{
			s_recordFractures = v;
			++i;
		}
		else if ( strcmp( a, "--replay-fractures" ) == 0 )
		{
			replayPath = v;
			++i;
		}
		else if ( strcmp( a, "--growth" ) == 0 )
		{
			growth = v;
			++i;
		}
		else if ( strcmp( a, "--hit" ) == 0 )
		{
			const char* comma = strchr( v, ',' );
			growthRadius = (float)atof( v );
			growthEnergy = comma != NULL ? (float)atof( comma + 1 ) : growthEnergy;
			++i;
		}
		else if ( strcmp( a, "--lineages" ) == 0 )
		{
			growthLineages = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--generations" ) == 0 )
		{
			growthGenerations = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--job" ) == 0 )
		{
			replayJob = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--repeat" ) == 0 )
		{
			replayRepeat = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--session" ) == 0 )
		{
			s_sessionPath = v;
			++i;
		}
		else if ( strcmp( a, "--twin" ) == 0 )
		{
			twin = v;
			++i;
		}
		else if ( strcmp( a, "--host" ) == 0 )
		{
			const char* colon = strrchr( v, ':' ); // 127.0.0.1:port (or localhost:port) listens on loopback only
			pair.hostPort = atoi( colon != NULL ? colon + 1 : v );
			pair.loopback = strncmp( v, "127.0.0.1:", 10 ) == 0 || strncmp( v, "localhost:", 10 ) == 0;
			++i;
		}
		else if ( strcmp( a, "--net-delay" ) == 0 )
		{
			const char* comma = strchr( v, ',' );
			pair.netDelay = atoi( v );
			pair.netJitter = comma != NULL ? atoi( comma + 1 ) : 0;
			++i;
		}
		else if ( strcmp( a, "--net-stall" ) == 0 )
		{
			const char* comma = strchr( v, ',' );
			pair.stallTick = atoll( v );
			pair.stallMs = comma != NULL ? atoi( comma + 1 ) : 1000;
			++i;
		}
		else if ( strcmp( a, "--leave-at" ) == 0 )
		{
			pair.leaveTick = atoll( v );
			++i;
		}
		else if ( strcmp( a, "--join" ) == 0 )
		{
			static char host[256];
			snprintf( host, sizeof( host ), "%s", v );
			char* colon = strrchr( host, ':' );
			pair.joinPort = colon != NULL ? atoi( colon + 1 ) : 7777;
			if ( colon != NULL )
			{
				*colon = 0;
			}
			pair.joinHost = host;
			++i;
		}
		else if ( strcmp( a, "--peers" ) == 0 )
		{
			pair.peers = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--input-delay" ) == 0 )
		{
			pair.delay = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--inject-desync" ) == 0 )
		{
			pair.injectTick = atoll( v );
			++i;
		}
		else if ( strcmp( a, "--repair" ) == 0 )
		{
			repair = v;
			++i;
		}
		else if ( strcmp( a, "--cone" ) == 0 )
		{
			conePath = v;
			++i;
		}
		else if ( strcmp( a, "--hash-log" ) == 0 )
		{
			s_hashLog = v;
			++i;
		}
		else if ( strcmp( a, "--debris-log" ) == 0 || strcmp( a, "--predict" ) == 0 )
		{
			*( a[2] == 'd' ? &s_debrisLog : &s_predictLog ) = v;
			++i;
		}
		else if ( strcmp( a, "--finer" ) == 0 )
		{
			s_finer = (float)atof( v );
			++i;
		}
		else if ( strcmp( a, "--split-cap" ) == 0 )
		{
			s_splitCap = atoi( v );
			++i;
		}
		else if ( strcmp( a, "--frag-census" ) == 0 )
		{
			s_fragCensus = v;
			++i;
		}
		else if ( strcmp( a, "--hexapod" ) == 0 )
		{
			s_addHexapod = sscanf( v, "%f,%f", &s_hexapod.x, &s_hexapod.z ) == 2;
			++i;
		}
		else if ( strcmp( a, "--rain" ) == 0 )
		{
			s_rain = atoi( v );
			s_rainSpan = strchr( v, ',' ) != NULL ? (float)atof( strchr( v, ',' ) + 1 ) : s_rainSpan;
			++i;
		}
		else if ( strcmp( a, "--rain-over" ) == 0 )
		{
			s_rainOver = true;
			s_rainX = (float)atof( v );
			s_rainZ = strchr( v, ',' ) != NULL ? (float)atof( strchr( v, ',' ) + 1 ) : 0.0f;
			++i;
		}
		else if ( strcmp( a, "--rain-balls" ) == 0 )
		{
			s_rainBalls = true;
		}
		else if ( strcmp( a, "--rest" ) == 0 )
		{
			s_rest = atoi( v );
			s_restScrap = strstr( v, "scrap" ) != NULL;
			s_restScrapAfter = s_restScrap == false && strchr( v, ',' ) != NULL ? atoi( strchr( v, ',' ) + 1 ) : 0;
			++i;
		}
		else if ( strcmp( a, "--caps" ) == 0 )
		{
			sscanf( v, "%d,%d,%d,%d,%d", s_caps, s_caps + 1, s_caps + 2, s_caps + 3, s_caps + 4 );
			++i;
		}
		else if ( strcmp( a, "--tick-log" ) == 0 )
		{
			s_tickLog = v;
			++i;
		}
		else if ( strcmp( a, "--script" ) == 0 )
		{
			if ( lpScriptLoad( &s_script, v ) == false )
			{
				return 1;
			}
			++i;
		}
		else if ( strcmp( a, "--dump" ) == 0 && s_dumpCount < MAX_DUMPS )
		{
			if ( lpParseDumpArg( v, s_dumpTicks + s_dumpCount, s_dumpPaths + s_dumpCount ) == false )
			{
				printf( "--dump wants tick:path\n" );
				return 1;
			}
			s_dumpCount += 1;
			++i;
		}
		else
		{
			printf( "usage: lpf_bench [--scene walls|house|town|tower|pile|lumber|ruins|yard|keep|track|mech] [--workers 1,4,8] [--ticks N]\n"
					"                 [--period N] [--fragment-scale F] [--max-debris N] [--full-jobs N] [--stress-work total,perStructure]\n"
					"                 [--json path]\n"
					"                 [--hash-log path] [--tick-log path] [--script path] [--dump tick:path.json] [--check-hash]\n"
					"                 [--session path] [--twin velocity|warm:tick[:ulps] [--repair motion,warm,sleep[@delay]] [--cone path]]\n"
					"                 [--host [127.0.0.1:]port [--peers N] | --join host:port] [--input-delay N] [--inject-desync tick]\n"
					"                 [--net-delay ms[,jitter]] [--net-stall tick,ms] [--leave-at tick]\n"
					"                 [--check-fractures] [--record-fractures path.lpfr] [--check-welds]\n"
					"                 [--debris-log path] [--predict path [--hexapod x,z]] [--rain N[,span] [--rain-balls]]\n"
					"                 [--rain-over x,z] [--rest N[,scrap|,M]] [--caps full,light,ghosts,rubble,scrap]\n"
					"       lpf_bench --replay-fractures path.lpfr [--job k] [--repeat n] [--check-fractures]\n"
					"       lpf_bench --growth material:x,y,z [--hit radius,energy] [--lineages n] [--generations n] [--workers 1,8] "
					"[--check-fractures]\n" );
			return 1;
		}
	}
	if ( workerCount < 1 ) // --workers with no counts: nothing to run, and no results to report
	{
		printf( "--workers wants counts, e.g. 1,4,8\n" );
		return 1;
	}

	if ( growth != NULL )
	{
		// At each worker count; the jobs must be the same ones (exit 6 if not)
		int code = 0;
		uint64_t first = 0;
		for ( int k = 0; k < workerCount; ++k )
		{
			uint64_t digest = 0;
			int one = lpBenchGrowth( growth, growthRadius, growthEnergy, growthLineages, growthGenerations, workers[k], s_checkFractures,
									 &digest );
			code = one != 0 && code == 0 ? one : code;
			first = k == 0 ? digest : first;
			if ( one != 1 && digest != first )
			{
				printf( "NONDETERMINISTIC: the jobs differ between %d and %d workers\n", workers[0], workers[k] );
				code = 6;
			}
		}
		return code;
	}
	if ( replayPath != NULL )
	{
		return lpBenchReplay( replayPath, replayJob, replayRepeat, s_checkFractures );
	}
	if ( twin != NULL )
	{
		return lpBenchTwin( scene, period, ticks, workers[0], &s_script, twin, repair, conePath );
	}
	if ( pair.hostPort >= 0 || pair.joinHost != NULL )
	{
		pair.scene = scene;
		pair.period = period;
		pair.ticks = ticks;
		pair.workers = workers[0];
		pair.script = s_script.count > 0 ? &s_script : NULL;
		return lpBenchLockstep( &pair );
	}

	printf( "scene %s, %d ticks at 60 Hz, a blast every %d ticks, fragment scale %.2f, debris cap %d\n",
			lpSceneName( scene ), ticks, period, (double)fragmentScale, maxDebris );
	printf( "workers | step avg   p95    max  | fracture avg  max | physics avg  p95 | update avg | max pieces bodies awake rubble | hash\n" );

	Result results[8];
	bool deterministic = true;
	for ( int w = 0; w < workerCount; ++w )
	{
		Result r = RunOnce( scene, workers[w], ticks, period, fragmentScale, maxDebris );
		results[w] = r;
		printf( "%7d | %6.2f %6.2f %6.2f | %8.2f %6.2f | %7.2f %6.2f | %6.2f     | %10d %6d %5d %6d | %016llx\n", r.workers,
				(double)r.total.avg, (double)r.total.p95, (double)r.total.max, (double)r.fracture.avg, (double)r.fracture.max,
				(double)r.physics.avg, (double)r.physics.p95, (double)r.update.avg, r.maxPieces, r.maxBodies, r.maxAwakeDebris,
				r.maxRubble, (unsigned long long)r.hash );
		deterministic = deterministic && r.hash == results[0].hash && r.solverHash == results[0].solverHash;
		printf( "        fracture total ms: cells %.0f hulls %.0f shapes %.0f bonds %.0f split %.0f | worst step %.1f ms: cells %.1f hulls %.1f "
				"shapes %.1f bonds %.1f split %.1f (%d fractures, %d cells)\n",
				r.sumCell, r.sumHull, r.sumShape, r.sumBond, r.sumSplit, (double)r.worst.fractureMs, (double)r.worst.cellMs,
				(double)r.worst.hullMs, (double)r.worst.shapeMs, (double)r.worst.bondMs, (double)r.worst.splitMs,
				r.worst.fracturesThisStep, r.worst.cellsThisStep );
		printf( "        box3d: shapes max %d, contacts max %d, awake contacts avg %.0f max %d\n", r.maxShapes, r.maxContacts,
				r.sumAwakeContacts, r.maxAwakeContacts );
		double jobCpu = r.sumVoronoiCpu + r.sumMergeCpu + r.sumHullCpu + r.sumBondCpu + r.sumChipCpu;
		printf( "        fracture job cpu ms: voronoi %.0f merge %.0f hulls %.0f bonds %.0f chips %.0f (hulls %.0f%% of job time); "
				"cuts not made: %d\n",
				r.sumVoronoiCpu, r.sumMergeCpu, r.sumHullCpu, r.sumBondCpu, r.sumChipCpu,
				jobCpu > 0.0 ? 100.0 * r.sumHullCpu / jobCpu : 0.0, r.clipFailures );
		printf( "        stress: avg %.3f ms, max %.2f ms, %d iterations, %d joints broke, %d solves (%d judged, %.1f steps each; "
				"%d on reduced systems, %d audits), %d waits for budget; solver %016llx\n",
				r.sumStress / (double)( ticks > 0 ? ticks : 1 ), r.maxStress, r.stressIterations, r.stressBreaks, r.stressSolves,
				r.stressJudged, r.stressJudged > 0 ? (double)r.stressSolves / (double)r.stressJudged : 0.0, r.stressReduced,
				r.stressAudits, r.stressWaiting,
				(unsigned long long)r.solverHash );
		printf( "        hash: avg %.3f ms, max %.3f ms (kept incrementally)%s\n", r.sumHash / (double)( ticks > 0 ? ticks : 1 ),
				r.maxHash, r.hashBroken ? "; CHECK FAILED" : "" );
		printf( "        load: %.1f ms for %d pieces and %d bonds, settling %.1f ms of it (%d iterations)\n", (double)r.loadMs,
				r.pieces, r.bonds, (double)r.settleMs, r.settleIterations );
		if ( r.bf != NULL && s_checkFractures )
		{
			lpBenchFractures_Print( r.bf );
		}
		else if ( r.bf != NULL )
		{
			printf( "        recorded %d fracture jobs to %s\n", r.bf->jobs, s_recordFractures );
		}
		if ( r.welds != NULL )
		{
			lpWeldCensus_Print( r.welds );
		}
	}
	printf( "impacts %d, fractures %d, cells %d\n", results[0].impacts, results[0].fractures, results[0].cells );
	printf( "under load: %d of %d steps, %d pieces past the full jobs, %d left whole (%d of them out of reach, no job); "
			"weakened pieces at the end, once %d, twice %d, three times %d, more %d\n",
			results[0].loadSteps, ticks, results[0].jobsUnderLoad, results[0].piecesLeftWhole, results[0].piecesOutOfReach,
			results[0].weakened[0], results[0].weakened[1], results[0].weakened[2], results[0].weakened[3] );
	printf( "deterministic across worker counts: %s\n", deterministic ? "yes" : "NO" );
	printf( "memory: peak working set %.0f MB\n", lpPeakMemoryMb() );

	// The fracture checks count the same jobs whatever the worker count: the counts (not the timings) must agree
	bool fracturesAgree = true;
	int violations = 0;
	if ( s_checkFractures )
	{
		static char first[16384], other[16384];
		lpBenchFractures_Counts( results[0].bf, first, (int)sizeof( first ) );
		for ( int w = 1; w < workerCount; ++w )
		{
			lpBenchFractures_Counts( results[w].bf, other, (int)sizeof( other ) );
			fracturesAgree = fracturesAgree && strcmp( first, other ) == 0;
		}
		violations = lpFractureCheck_Violations( &results[0].bf->total );
		printf( "fracture checks agree across worker counts: %s; exactness violations %d\n", fracturesAgree ? "yes" : "NO",
				violations );
	}
	if ( s_checkWelds )
	{
		static char first[8192], other[8192];
		lpWeldCensus_Json( results[0].welds, false, first, (int)sizeof( first ) );
		bool agree = true;
		for ( int w = 1; w < workerCount; ++w )
		{
			lpWeldCensus_Json( results[w].welds, false, other, (int)sizeof( other ) );
			agree = agree && strcmp( first, other ) == 0;
		}
		int missed = lpWeldCensus_Violations( results[0].welds );
		printf( "weld census agrees across worker counts: %s; pairs within the margin that the exact test refused %d\n",
				agree ? "yes" : "NO", missed );
		fracturesAgree = fracturesAgree && agree;
		violations += missed;
	}

	if ( jsonPath != NULL )
	{
		FILE* f = fopen( jsonPath, "w" );
		if ( f != NULL )
		{
			fprintf( f, "{\n  \"scene\": \"%s\", \"ticks\": %d, \"period\": %d, \"fragmentScale\": %.3f, \"deterministic\": %s,\n  \"runs\": [\n",
					 lpSceneName( scene ), ticks, period, (double)fragmentScale, deterministic ? "true" : "false" );
			for ( int w = 0; w < workerCount; ++w )
			{
				Result r = results[w];
				fprintf( f,
						 "    {\"workers\": %d, \"stepAvgMs\": %.3f, \"stepP95Ms\": %.3f, \"stepMaxMs\": %.3f, \"fractureAvgMs\": %.3f, "
						 "\"fractureMaxMs\": %.3f, \"physicsAvgMs\": %.3f, \"physicsP95Ms\": %.3f, \"maxPieces\": %d, \"maxBodies\": %d, "
						 "\"maxAwakeDebris\": %d, \"maxRubble\": %d, \"impacts\": %d, \"fractures\": %d, \"cells\": %d, "
						 "\"loadSteps\": %d, \"jobsUnderLoad\": %d, \"piecesLeftWhole\": %d, \"piecesOutOfReach\": %d, "
						 "\"weakened\": [%d, %d, %d, %d], "
						 "\"awakeContactsAvg\": %.0f, \"maxContacts\": %d, \"voronoiCpuMs\": %.1f, \"mergeCpuMs\": %.1f, "
						 "\"hullCpuMs\": %.1f, \"cellBondCpuMs\": %.1f, \"chipCpuMs\": %.1f, \"clipFailures\": %d, "
						 "\"stressAvgMs\": %.3f, \"stressMaxMs\": %.2f, \"stressSolves\": %d, \"stressJudged\": %d, "
						 "\"stressReduced\": %d, \"stressAudits\": %d, "
						 "\"stressWaits\": %d, \"loadMs\": %.1f, \"settleMs\": %.1f, \"settleIterations\": %d, \"pieces\": %d, "
						 "\"bonds\": %d, \"over16ms\": %d, \"over33ms\": %d, \"hashAvgMs\": %.4f, \"hashMaxMs\": %.4f, \"hash\": \"%016llx\", "
						 "\"solverHash\": \"%016llx\"",
						 r.workers, (double)r.total.avg, (double)r.total.p95, (double)r.total.max, (double)r.fracture.avg,
						 (double)r.fracture.max, (double)r.physics.avg, (double)r.physics.p95, r.maxPieces, r.maxBodies,
						 r.maxAwakeDebris, r.maxRubble, r.impacts, r.fractures, r.cells, r.loadSteps, r.jobsUnderLoad,
						 r.piecesLeftWhole, r.piecesOutOfReach, r.weakened[0], r.weakened[1], r.weakened[2], r.weakened[3],
						 r.sumAwakeContacts, r.maxContacts,
						 r.sumVoronoiCpu, r.sumMergeCpu, r.sumHullCpu, r.sumBondCpu, r.sumChipCpu, r.clipFailures,
						 r.sumStress / (double)( ticks > 0 ? ticks : 1 ), r.maxStress,
						 r.stressSolves, r.stressJudged, r.stressReduced, r.stressAudits, r.stressWaiting, (double)r.loadMs,
						 (double)r.settleMs, r.settleIterations, r.pieces, r.bonds, r.over16, r.over33,
						 r.sumHash / (double)( ticks > 0 ? ticks : 1 ), r.maxHash,
						 (unsigned long long)r.hash, (unsigned long long)r.solverHash );
				if ( r.bf != NULL && s_checkFractures )
				{
					static char counts[16384];
					lpBenchFractures_Counts( r.bf, counts, (int)sizeof( counts ) );
					const lpFractureStats* st = &r.bf->stats;
					fprintf( f,
							 ", \"fractures\": {%s, \"jobCpuMs\": {\"pattern\": %.3f, \"merge\": %.3f, \"hulls\": %.3f, "
							 "\"bonds\": %.3f, \"chips\": %.3f}, \"validateMs\": %.1f}",
							 counts, (double)st->voronoiMs, (double)st->mergeMs, (double)st->hullMs, (double)st->bondMs,
							 (double)st->chipMs, r.bf->validateMs );
				}
				if ( r.welds != NULL )
				{
					static char counts[8192], times[1024];
					lpWeldCensus_Json( r.welds, false, counts, (int)sizeof( counts ) );
					lpWeldCensus_Json( r.welds, true, times, (int)sizeof( times ) );
					fprintf( f, ", \"welds\": {%s, %s}", counts, times );
				}
				fprintf( f, "}%s\n", w + 1 < workerCount ? "," : "" );
			}
			fprintf( f, "  ]\n}\n" );
			fclose( f );
		}
	}
	lpScriptFree( &s_script );
	bool hashBroken = false;
	for ( int w = 0; w < workerCount; ++w )
	{
		hashBroken = hashBroken || results[w].hashBroken;
		lpBenchFractures_Free( results[w].bf );
		lpWeldCensus_Destroy( results[w].welds );
	}
	if ( deterministic == false )
	{
		return 2;
	}
	if ( hashBroken )
	{
		return 4;
	}
	return fracturesAgree == false ? 6 : ( violations > 0 ? 5 : 0 );
}
