// SPDX-License-Identifier: MIT

#include "grower.h"

#include "fracture.h"
#include "phys.h"
#include "world.h"
#include "xmerge.h"

#include <string.h>

#define LP_GROWTH_USER 77u

static void lpGrowthHook( void* context, const lpFractureJob* job )
{
	lpGrowth* growth = context;
	growth->jobs += 1;
	growth->mergeRefusals += job->stats.mergeTooManyEdges;
	growth->radialJobs += job->input.pattern == lp_breakRadial && job->input.snap == false ? 1 : 0;
	growth->radialTrees += job->stats.radialTrees;
	growth->cutsRefused += job->stats.cutsRefused;
	growth->cellsDropped += job->stats.cellsDropped;
	growth->hullFails += job->stats.hullFailsOther;
	growth->hullFailVolume += (double)job->stats.hullFailVolume;
	growth->hullsReduced += job->stats.hullsReduced;
	growth->reducedVolume += (double)job->stats.reducedVolume;
	growth->digest += lpFractureJob_Digest( job );
	if ( growth->check )
	{
		lpFractureCheck one;
		lpFractureCheck_Init( &one );
		lpFractureJob_Validate( job, &one );
		lpFractureCheck_Add( &growth->total, &one );
	}
	bool ours = job->piece == growth->target && job->cellCount >= 2;
	lpGrowthRow* row = growth->rows + growth->generation;
	for ( int i = 0; i < job->cellCount && job->cellCount >= 2; ++i )
	{
		const lpShape* cell = job->cells[i];
		int edges = cell->vertexCount + cell->faceCount - 2;
		growth->cells += 1;
		growth->over += edges > LP_MERGE_MAX_EDGES ? 1 : 0;
		row->anyEMax = edges > row->anyEMax ? edges : row->anyEMax;
		row->anyOver += edges > LP_MERGE_MAX_EDGES ? 1 : 0;
		if ( job->hulls[i] != NULL )
		{
			int hullEdges = lpPhys_GetHullVertexCount( job->hulls[i] ) + lpPhys_GetHullFaceCount( job->hulls[i] ) - 2;
			growth->hullEdgesMax = hullEdges > growth->hullEdgesMax ? hullEdges : growth->hullEdgesMax;
			growth->hullsOver += hullEdges > LP_PHYS_MAX_HULL_EDGES ? 1 : 0;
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
		double jobMs = (double)job->stats.voronoiMs + (double)job->stats.mergeMs + (double)job->stats.hullMs +
					(double)job->stats.bondMs + (double)job->stats.chipMs;
		row->jobs += 1;
		row->jobMs += jobMs;
		row->jobMsMax = jobMs > row->jobMsMax ? jobMs : row->jobMsMax;
		growth->split = true;
	}
}

// The largest piece of the block at this depth that still has its body, or -1
static int lpGrowthLargest( const lpWorld* world, int depth )
{
	int best = -1;
	for ( int i = 0; i < world->pieces.count; ++i )
	{
		const lpPiece* piece = world->pieces.data + i;
		if ( piece->shape == NULL || piece->body < 0 || piece->userId != LP_GROWTH_USER || piece->depth != depth ||
			 LP_PHYS_NULL( piece->shapeId ) )
		{
			continue;
		}
		if ( best < 0 || piece->shape->volume > world->pieces.data[best].shape->volume )
		{
			best = i;
		}
	}
	return best;
}

// Hits the largest piece of the last generation until it breaks (12 tries); the vertices and faces of the piece hit
static bool lpGrowthHit( lpGrowth* growth, lpWorld* world, lpRandom* rng, const lpGrowthDef* def, int hit[2] )
{
	growth->split = false;
	for ( int attempt = 0; attempt < 12 && growth->split == false; ++attempt )
	{
		growth->target = lpGrowthLargest( world, growth->generation - 1 );
		if ( growth->target < 0 )
		{
			break;
		}
		// A face chosen by area, hit at its centroid from outside
		const lpPiece* piece = world->pieces.data + growth->target;
		const lpShape* shape = piece->shape;
		float total = 0.0f;
		for ( int index = 0; index < shape->faceCount; ++index )
		{
			total += lpShape_FaceArea( shape, index, NULL );
		}
		float pick = lpRandom_Range( rng, 0.0f, total );
		int face = 0;
		lpVec3 centroid = lpVec3_zero;
		for ( int index = 0; index < shape->faceCount; ++index )
		{
			float area = lpShape_FaceArea( shape, index, &centroid );
			face = index;
			if ( pick < area )
			{
				break;
			}
			pick -= area;
		}
		lpWorldTransform transform = lpPhys_GetTransform( world->phys, world->bodies.data[piece->body].id );
		lpImpactDef impact = { 0 };
		impact.point = lpTransformWorldPoint( transform, centroid );
		impact.direction = lpRotateVector( transform.q, lpNeg( shape->faces[face].plane.normal ) );
		impact.radius = def->radius;
		impact.energy = def->energy;
		impact.impulse = 6.0f;
		hit[0] = shape->vertexCount;
		hit[1] = shape->faceCount;
		lpWorld_AddImpact( world, &impact );
		for ( int step = 0; step < 3; ++step )
		{
			lpWorld_Step( world, 1.0f / 60.0f, 4 );
		}
	}
	return growth->split;
}

void lpGrowth_Run( lpGrowth* growth, const lpGrowthDef* def )
{
	memset( growth, 0, sizeof( *growth ) );
	growth->check = def->check;
	lpFractureCheck_Init( &growth->total );
	int generations = def->generations < 1 ? 1 : def->generations > LP_GROWTH_GENERATIONS ? LP_GROWTH_GENERATIONS
																							  : def->generations;
	for ( int lineage = 0; lineage < def->lineages; ++lineage )
	{
		lpWorldDef worldDef = lpDefaultWorldDef();
		worldDef.workerCount = def->workers;
		worldDef.maxDepth = 64;
		worldDef.fullFractureJobsPerStep = worldDef.maxFractureJobsPerStep; // every job in full
		lpWorld* world = lpCreateWorld( &worldDef );
		lpWorld_SetFractureHook( world, lpGrowthHook, growth );
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = lpMulSV( 0.5f, def->size );
		part.material = (uint8_t)def->material;
		part.anchored = true;
		lpObjectDef objectDef = lpDefaultObjectDef();
		objectDef.isStatic = true;
		objectDef.parts = &part;
		objectDef.partCount = 1;
		objectDef.userId = LP_GROWTH_USER;
		// Off the grid's lines, and elsewhere for each lineage
		objectDef.transform.p = (lpVec3){ 1.3f + 0.01f * (float)lineage, 0.5f * def->size.y + 0.137f, -2.1f };
		lpCreateObject( world, &objectDef );
		lpRandom rng;
		lpRandom_Seed( &rng, 0x6E0ull + (uint64_t)lineage, 3 );

		int reached = 0;
		for ( int generation = 1; generation <= generations; ++generation )
		{
			growth->generation = generation;
			int hit[2] = { 0, 0 };
			if ( lpGrowthHit( growth, world, &rng, def, hit ) == false )
			{
				break;
			}
			reached = generation;
			lpGrowthRow* row = growth->rows + generation;
			row->hitV += hit[0];
			row->hitF += hit[1];
			int kept = lpGrowthLargest( world, generation );
			if ( kept >= 0 )
			{
				const lpShape* shape = world->pieces.data[kept].shape;
				int edges = shape->vertexCount + shape->faceCount - 2;
				row->keptV += shape->vertexCount;
				row->keptF += shape->faceCount;
				row->keptVMax = shape->vertexCount > row->keptVMax ? shape->vertexCount : row->keptVMax;
				row->keptEMax = edges > row->keptEMax ? edges : row->keptEMax;
			}
		}
		growth->stopped[reached] += 1;
		lpDestroyWorld( world );
	}
}

bool lpGrowth_Fault( const lpGrowth* growth )
{
	const lpFractureCheck* check = &growth->total;
	bool checked = growth->check && ( lpFractureCheck_Violations( check ) > 0 ||
									  check->exactCells != check->outputCells || check->hullsFaces != check->hullCells );
	return growth->hullsOver > 0 || growth->hullFails > 0 || growth->hullsReduced > 0 || checked;
}
