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
		if ( p->shape == NULL || p->body < 0 || p->userId != LP_GROWTH_USER || p->depth != depth ||
			 LP_PHYS_NULL( p->shapeId ) )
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

// Hits the largest piece of the last generation until it breaks (12 tries); the vertices and faces of the piece hit
static bool lpGrowthHit( lpGrowth* g, lpWorld* w, lpRandom* rng, const lpGrowthDef* def, int hit[2] )
{
	g->split = false;
	for ( int attempt = 0; attempt < 12 && g->split == false; ++attempt )
	{
		g->target = lpGrowthLargest( w, g->generation - 1 );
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
		float pick = lpRandom_Range( rng, 0.0f, total );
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
		impact.radius = def->radius;
		impact.energy = def->energy;
		impact.impulse = 6.0f;
		hit[0] = shape->vertexCount;
		hit[1] = shape->faceCount;
		lpWorld_AddImpact( w, &impact );
		for ( int step = 0; step < 3; ++step )
		{
			lpWorld_Step( w, 1.0f / 60.0f, 4 );
		}
	}
	return g->split;
}

void lpGrowth_Run( lpGrowth* g, const lpGrowthDef* def )
{
	memset( g, 0, sizeof( *g ) );
	g->check = def->check;
	lpFractureCheck_Init( &g->total );
	int generations = def->generations < 1 ? 1 : def->generations > LP_GROWTH_GENERATIONS ? LP_GROWTH_GENERATIONS
																							  : def->generations;
	for ( int lineage = 0; lineage < def->lineages; ++lineage )
	{
		lpWorldDef wd = lpDefaultWorldDef();
		wd.workerCount = def->workers;
		wd.maxDepth = 64;
		wd.fullFractureJobsPerStep = wd.maxFractureJobsPerStep; // every job in full
		lpWorld* w = lpCreateWorld( &wd );
		lpWorld_SetFractureHook( w, lpGrowthHook, g );
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = lpMulSV( 0.5f, def->size );
		part.material = (uint8_t)def->material;
		part.anchored = true;
		lpObjectDef od = lpDefaultObjectDef();
		od.isStatic = true;
		od.parts = &part;
		od.partCount = 1;
		od.userId = LP_GROWTH_USER;
		// Off the grid's lines, and elsewhere for each lineage
		od.transform.p = (lpVec3){ 1.3f + 0.01f * (float)lineage, 0.5f * def->size.y + 0.137f, -2.1f };
		lpCreateObject( w, &od );
		lpRandom rng;
		lpRandom_Seed( &rng, 0x6E0ull + (uint64_t)lineage, 3 );

		int reached = 0;
		for ( int generation = 1; generation <= generations; ++generation )
		{
			g->generation = generation;
			int hit[2] = { 0, 0 };
			if ( lpGrowthHit( g, w, &rng, def, hit ) == false )
			{
				break;
			}
			reached = generation;
			lpGrowthRow* row = g->rows + generation;
			row->hitV += hit[0];
			row->hitF += hit[1];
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
		g->stopped[reached] += 1;
		lpDestroyWorld( w );
	}
}

bool lpGrowth_Fault( const lpGrowth* g )
{
	const lpFractureCheck* c = &g->total;
	bool checked = g->check && ( lpFractureCheck_Violations( c ) > 0 || c->exactCells != c->outputCells ||
								 c->hullsFaces != c->hullCells );
	return g->hullsOver > 0 || g->hullFails > 0 || g->hullsReduced > 0 || checked;
}
