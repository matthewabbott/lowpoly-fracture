// SPDX-License-Identifier: MIT

#include "growth.h"

#include "grower.h"
#include "world.h"
#include "xmerge.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
	lpGrowthDef def = { material, { size[0], size[1], size[2] }, radius, energy, lineages, generations, workers, check };
	lpGrowth* g = malloc( sizeof( lpGrowth ) );
	lpGrowth_Run( g, &def );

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
				row->keptEMax, row->jobMs / n, row->jobMsMax );
	}
	printf( "  lineages by the last generation they reached:" );
	for ( int generation = 0; generation <= generations; ++generation )
	{
		printf( " %d", g->stopped[generation] );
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
	if ( check )
	{
		const lpFractureCheck* c = &g->total;
		int violations = lpFractureCheck_Violations( c );
		printf( "  checked: %d jobs of two cells or more, %d cells, all %d exact: %d violations (tiling within %.2g); %d cells need "
				"a hull: %d from their faces (%d welded), %d reduced, %d none, %d invalid; %d measures made in halves\n",
				c->jobs, c->outputCells, c->exactCells, violations, c->tilingMaxError, c->hullCells, c->hullsFaces, c->hullsWelded,
				c->hullsReduced, c->hullsNone, c->hullsInvalid, c->measuresHalved );
	}
	printf( "  digest of every job: %016llx\n", (unsigned long long)g->digest );
	if ( digest != NULL )
	{
		*digest = g->digest;
	}
	int code = lpGrowth_Fault( g ) ? 5 : 0;
	free( g );
	return code;
}
