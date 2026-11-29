// SPDX-License-Identifier: MIT
// The grower: one block broken generation after generation, its largest piece hit again (a face chosen by area, hit at
// its centroid from outside), over lineages that each start in a world of their own. It sees every job through the
// fracture hook, the neighbours' too. lpf_bench --growth prints it; TestMergedPiecesBounded asks it.
//
// The merge's bound on edges (LP_MERGE_MAX_EDGES) is on the pieces the merge makes: a cell cut plainly from a piece at
// the bound can pass it by the cut's faces, which is counted and is no fault. What a physics hull holds is asked of the
// hulls themselves, after their welds.
#pragma once

#include "fcheck.h"

#define LP_GROWTH_GENERATIONS 16

typedef struct lpGrowthDef
{
	int material;
	lpVec3 size;		  // m
	float radius, energy; // of each hit
	int lineages, generations, workers;
	bool check; // every job validated (check/fcheck.h)
} lpGrowthDef;

typedef struct lpGrowthRow
{
	int jobs;				  // lineages that broke their piece at this generation
	long hitV, hitF;		  // the piece hit
	long cells, cellV, cellF; // every cell its job made
	int cellVMax, cellFMax, cellEMax;
	long keptV, keptF; // the largest piece left, which the next generation hits
	int keptVMax, keptEMax;
	double jobMs, jobMsMax; // the job's CPU time
	int over;		  // cells of more edges than the merge's bound, in their exact form
	// Every job made while this generation was (the neighbours' too): the most edges of a cell's exact form, and the
	// cells past the merge's bound
	int anyEMax, anyOver;
} lpGrowthRow;

typedef struct lpGrowth
{
	lpGrowthRow rows[LP_GROWTH_GENERATIONS + 1];
	int stopped[LP_GROWTH_GENERATIONS + 1]; // lineages by the last generation they reached
	// Every job of the runs: cells past the merge's bound (no fault), the hulls' most edges and those past the limit
	int jobs, cells, over;
	int hullEdgesMax, hullsOver;
	int mergeRefusals, hullFails;
	int hullsReduced; // hulls made of fewer of their cell's vertices (whull.h's second step): expected none
	double hullFailVolume, reducedVolume;
	int radialJobs, radialTrees, cutsRefused, cellsDropped;
	uint64_t digest;	   // the sum of the jobs' digests: the same whatever the worker count
	lpFractureCheck total; // what the validators found (def.check)
	// While it runs
	bool check;
	int generation, target;
	bool split;
} lpGrowth;

// Runs def's lineages into growth (which it clears first)
void lpGrowth_Run( lpGrowth* growth, const lpGrowthDef* def );

// A fault: a cell left without a hull for want of room in one (volume lost by no rule), a hull of more edges than a
// hull holds, or a reduced hull; with def.check, a violation or a hull not from its cell's faces
bool lpGrowth_Fault( const lpGrowth* growth );
