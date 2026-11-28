// SPDX-License-Identifier: MIT

#include "growth.h"

#include "fcheck.h"
#include "fracture.h"
#include "phys.h"
#include "world.h"
#include "xmerge.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LP_GROWTH_GENERATIONS 16
#define LP_GROWTH_USER 77u

typedef struct lpGrowthRow
{
	int jobs;			   // lineages that broke their piece at this generation
	long hitV, hitF;	   // the piece hit
	long cells, cellV, cellF; // every cell its job made
	int cellVMax, cellFMax, cellEMax;
	long keptV, keptF; // the largest piece left, which the next generation hits
	int keptVMax, keptEMax;
	double ms, msMax; // the job's CPU time
	int over;		  // cells of more edges than the merge's bound, in their exact form
	// Every job made while this generation was (the neighbours' too): the most edges of a cell's exact form, and the
	// cells past the merge's bound
	int anyEMax, anyOver;
} lpGrowthRow;

typedef struct lpGrowth
{
	lpGrowthRow rows[LP_GROWTH_GENERATIONS + 1];
	int generation; // being made
	int target;		// the piece being hit
	bool split;
	// Every job of the runs, the neighbours' too. `over`: cells of more than LP_MERGE_MAX_EDGES edges in their exact
	// form, counted and no fault (the bound is on what the merge makes: a plain cut of a piece at the bound adds the
	// cut's faces to it). What a physics hull holds is asked of the hulls: their most edges, and those past the limit.
	int jobs, cells, over;
	int hullEdgesMax, hullsOver;
	int mergeRefusals, hullFails;
	int hullsReduced; // hulls made of fewer of their cell's vertices (whull.h's second step): expected none
	double hullFailVolume, reducedVolume;
	int radialJobs, radialTrees, cutsRefused, cellsDropped;
	uint64_t digest;	   // the sum of the jobs' digests: the same whatever the worker count
	bool check;			   // --check-fractures: every job validated
	lpFractureCheck total; // what the validators found
} lpGrowth;

static void lpGrowthHook( void* context, const lpFractureJob* job )
{
	lpGrowth* g = context;
	g->jobs += 1;
	g->mergeRefusals += job->stats.mergeTooManyEdges;
	g->radialJobs += job->input.pattern == lp_breakRadial && job->input.snap == false ? 1 : 0;
	g->radialTrees += job->stats.radialTrees;
	g->cutsRefused += job->stats.cutsRefused;
	g->cellsDropped += job->stats.cellsDropped;
	g->hullFails += job->stats.hullFailsOther;
	g->hullFailVolume += (double)job->stats.hullFailVolume;
	g->hullsReduced += job->stats.hullsReduced;
	g->reducedVolume += (double)job->stats.reducedVolume;
	g->digest += lpFractureJob_Digest( job );
	if ( g->check )
	{
		lpFractureCheck one;
		lpFractureCheck_Init( &one );
		lpFractureJob_Validate( job, &one );
		lpFractureCheck_Add( &g->total, &one );
	}
	bool ours = job->piece == g->target && job->cellCount >= 2;
	lpGrowthRow* row = g->rows + g->generation;
	for ( int i = 0; i < job->cellCount && job->cellCount >= 2; ++i )
	{
		const lpShape* cell = job->cells[i];
		int edges = cell->vertexCount + cell->faceCount - 2;
		g->cells += 1;
		g->over += edges > LP_MERGE_MAX_EDGES ? 1 : 0;
		row->anyEMax = edges > row->anyEMax ? edges : row->anyEMax;
		row->anyOver += edges > LP_MERGE_MAX_EDGES ? 1 : 0;
		if ( job->hulls[i] != NULL )
		{
			int hullEdges = lpPhys_GetHullVertexCount( job->hulls[i] ) + lpPhys_GetHullFaceCount( job->hulls[i] ) - 2;
			g->hullEdgesMax = hullEdges > g->hullEdgesMax ? hullEdges : g->hullEdgesMax;
			g->hullsOver += hullEdges > LP_PHYS_MAX_HULL_EDGES ? 1 : 0;
		}
		if ( ours )
		{
			row->cells += 1;
			row->cellV += cell->vertexCount;
			row->cellF += cell->faceCount;
			row->cellVMax = cell->vertexCount > row->cellVMax ? cell->vertexCount : row->cellVMax;
			row->cellFMax = cell->faceCount > row->cellFMax ? cell->faceCount : row->cellFMax;
			row->cellEMax = edges > row->cellEMax ? edges : row->cellEMax;
			row->over += edges > LP_MERGE_MAX_EDGES ? 1 : 0;
		}
	}
	if ( ours )
	{
		double ms = (double)job->stats.voronoiMs + (double)job->stats.mergeMs + (double)job->stats.hullMs +
					(double)job->stats.bondMs + (double)job->stats.chipMs;
		row->jobs += 1;
		row->ms += ms;
		row->msMax = ms > row->msMax ? ms : row->msMax;
		g->split = true;
	}
}

// The largest piece of the block at this depth that still has its body, or -1
static int lpGrowthLargest( const lpWorld* w, int depth )
{
	int best = -1;
	for ( int i = 0; i < w->pieces.count; ++i )
	{
		const lpPiece* p = w->pieces.data + i;
		if ( p->shape == NULL || p->body < 0 || p->userId != LP_GROWTH_USER || p->depth != depth || LP_PHYS_NULL( p->shapeId ) )
		{
			continue;
		}
		if ( best < 0 || p->shape->volume > w->pieces.data[best].shape->volume )
		{
			best = i;
		}
	}
	return best;
}

int lpBenchGrowth( const char* spec, float radius, float energy, int lineages, int generations, int workers, bool check,
				   uint64_t* digest )
{
	const lpMaterialDef* materials = lpDefaultMaterials();
	const char* colon = strchr( spec, ':' );
	int material = -1;
	float size[3] = { 0.0f, 0.0f, 0.0f };
	for ( int i = 0; i < lp_materialCount && colon != NULL; ++i )
	{
		size_t length = strlen( materials[i].name );
		material = length == (size_t)( colon - spec ) && strncmp( spec, materials[i].name, length ) == 0 ? i : material;
	}
	if ( material < 0 || sscanf( colon + 1, "%f,%f,%f", size, size + 1, size + 2 ) != 3 || size[0] <= 0.0f || size[1] <= 0.0f ||
		 size[2] <= 0.0f || radius <= 0.0f || energy <= 0.0f || lineages < 1 )
	{
		printf( "--growth wants material:x,y,z (m), the material one of" );
		for ( int i = 0; i < lp_materialCount; ++i )
		{
			printf( " %s", materials[i].name );
		}
		printf( "; --hit radius,energy; --lineages n; --generations n (at most %d)\n", LP_GROWTH_GENERATIONS );
		return 1;
	}
	generations = generations < 1 ? 1 : generations > LP_GROWTH_GENERATIONS ? LP_GROWTH_GENERATIONS : generations;

	lpGrowth* g = calloc( 1, sizeof( lpGrowth ) );
	g->check = check;
	lpFractureCheck_Init( &g->total );
	int stopped[LP_GROWTH_GENERATIONS + 1] = { 0 };
	for ( int lineage = 0; lineage < lineages; ++lineage )
	{
		lpWorldDef wd = lpDefaultWorldDef();
		wd.workerCount = workers;
		wd.maxDepth = 64;
		wd.fullFractureJobsPerStep = wd.maxFractureJobsPerStep; // every job in full
		lpWorld* w = lpCreateWorld( &wd );
		lpWorld_SetFractureHook( w, lpGrowthHook, g );
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = (lpVec3){ 0.5f * size[0], 0.5f * size[1], 0.5f * size[2] };
		part.material = (uint8_t)material;
		part.anchored = true;
		lpObjectDef od = lpDefaultObjectDef();
		od.isStatic = true;
		od.parts = &part;
		od.partCount = 1;
		od.userId = LP_GROWTH_USER;
		// Off the grid's lines, and elsewhere for each lineage
		od.transform.p = (lpVec3){ 1.3f + 0.01f * (float)lineage, 0.5f * size[1] + 0.137f, -2.1f };
		lpCreateObject( w, &od );
		lpRandom rng;
		lpRandom_Seed( &rng, 0x6E0ull + (uint64_t)lineage, 3 );

		int reached = 0;
		for ( int generation = 1; generation <= generations; ++generation )
		{
			g->generation = generation;
			g->split = false;
			int hitV = 0, hitF = 0;
			for ( int attempt = 0; attempt < 12 && g->split == false; ++attempt )
			{
				g->target = lpGrowthLargest( w, generation - 1 );
				if ( g->target < 0 )
				{
					break;
				}
				// A face chosen by area, hit at its centroid from outside
				const lpPiece* piece = w->pieces.data + g->target;
				const lpShape* shape = piece->shape;
				float total = 0.0f;
				for ( int f = 0; f < shape->faceCount; ++f )
				{
					total += lpShape_FaceArea( shape, f, NULL );
				}
				float pick = lpRandom_Range( &rng, 0.0f, total );
				int face = 0;
				lpVec3 at = lpVec3_zero;
				for ( int f = 0; f < shape->faceCount; ++f )
				{
					float area = lpShape_FaceArea( shape, f, &at );
					face = f;
					if ( pick < area )
					{
						break;
					}
					pick -= area;
				}
				lpWorldTransform xf = lpPhys_GetTransform( w->phys, w->bodies.data[piece->body].id );
				lpImpactDef impact = { 0 };
				impact.point = lpTransformWorldPoint( xf, at );
				impact.direction = lpRotateVector( xf.q, lpNeg( shape->faces[face].plane.normal ) );
				impact.radius = radius;
				impact.energy = energy;
				impact.impulse = 6.0f;
				hitV = shape->vertexCount;
				hitF = shape->faceCount;
				lpWorld_AddImpact( w, &impact );
				for ( int step = 0; step < 3; ++step )
				{
					lpWorld_Step( w, 1.0f / 60.0f, 4 );
				}
			}
			if ( g->split == false )
			{
				break;
			}
			reached = generation;
			lpGrowthRow* row = g->rows + generation;
			row->hitV += hitV;
			row->hitF += hitF;
			int kept = lpGrowthLargest( w, generation );
			if ( kept >= 0 )
			{
				const lpShape* shape = w->pieces.data[kept].shape;
				int edges = shape->vertexCount + shape->faceCount - 2;
				row->keptV += shape->vertexCount;
				row->keptF += shape->faceCount;
				row->keptVMax = shape->vertexCount > row->keptVMax ? shape->vertexCount : row->keptVMax;
				row->keptEMax = edges > row->keptEMax ? edges : row->keptEMax;
			}
		}
		stopped[reached] += 1;
		lpDestroyWorld( w );
	}

	printf( "growth: %s %g x %g x %g m, hits of %g m and %g J on the largest piece left, %d lineages, a merged piece of at "
			"most %d edges, %d worker%s\n",
			materials[material].name, (double)size[0], (double)size[1], (double)size[2], (double)radius, (double)energy, lineages,
			LP_MERGE_MAX_EDGES, workers, workers == 1 ? "" : "s" );
	printf( "  gen  jobs | piece hit V   F  | cells | cell V mean  max, F mean  max, E max, over | kept V mean  max, E max | job ms "
			"mean    max\n" );
	for ( int generation = 1; generation <= generations; ++generation )
	{
		const lpGrowthRow* row = g->rows + generation;
		if ( row->jobs == 0 )
		{
			continue;
		}
		double n = (double)row->jobs, c = (double)( row->cells > 0 ? row->cells : 1 );
		printf( "  %3d %5d |     %5.1f %5.1f | %5.1f |       %5.1f %4d    %5.1f %4d   %4d %5d |       %5.1f %4d   %4d |      %6.3f "
				"%6.3f\n",
				generation, row->jobs, (double)row->hitV / n, (double)row->hitF / n, c / n, (double)row->cellV / c, row->cellVMax,
				(double)row->cellF / c, row->cellFMax, row->cellEMax, row->over, (double)row->keptV / n, row->keptVMax,
				row->keptEMax, row->ms / n, row->msMax );
	}
	printf( "  lineages by the last generation they reached:" );
	for ( int generation = 0; generation <= generations; ++generation )
	{
		printf( " %d", stopped[generation] );
	}
	printf( "\n  every job's cells by generation (the neighbours' too), the most edges of an exact form:" );
	for ( int generation = 1; generation <= generations; ++generation )
	{
		printf( " %d", g->rows[generation].anyEMax );
	}
	printf( "; cells of more than %d:", LP_MERGE_MAX_EDGES );
	for ( int generation = 1; generation <= generations; ++generation )
	{
		printf( " %d", g->rows[generation].anyOver );
	}
	printf( "\n  every job of the runs (the neighbours' too): %d jobs, %d cells, %d of more than %d edges in their exact form "
			"(cut from a piece at the merge's bound); %d merges refused for their edges; the largest physics hull %d edges, %d "
			"past the %d a hull holds; %d cells without a hull, %.4f m^3 lost by no rule; %d reduced hulls, leaving out %.3g "
			"m^3\n",
			g->jobs, g->cells, g->over, LP_MERGE_MAX_EDGES, g->mergeRefusals, g->hullEdgesMax, g->hullsOver, LP_PHYS_MAX_HULL_EDGES,
			g->hullFails, g->hullFailVolume, g->hullsReduced, g->reducedVolume );
	printf( "  %d radial jobs, %d cut as a tree of splits (%d cuts refused for a part that is no cell); %d pattern cells dropped\n",
			g->radialJobs, g->radialTrees, g->cutsRefused, g->cellsDropped );
	int code = g->hullsOver > 0 || g->hullFails > 0 || g->hullsReduced > 0 ? 5 : 0;
	if ( check )
	{
		const lpFractureCheck* c = &g->total;
		int violations = lpFractureCheck_Violations( c );
		printf( "  checked: %d jobs of two cells or more, %d cells, all %d exact: %d violations (tiling within %.2g); %d cells need "
				"a hull: %d from their faces (%d welded), %d reduced, %d none, %d invalid; %d measures made in halves\n",
				c->jobs, c->outputCells, c->exactCells, violations, c->tilingMaxError, c->hullCells, c->hullsFaces, c->hullsWelded,
				c->hullsReduced, c->hullsNone, c->hullsInvalid, c->measuresHalved );
		code = violations > 0 || c->exactCells != c->outputCells || c->hullsFaces != c->hullCells ? 5 : code;
	}
	printf( "  digest of every job: %016llx\n", (unsigned long long)g->digest );
	if ( digest != NULL )
	{
		*digest = g->digest;
	}
	free( g );
	return code;
}
