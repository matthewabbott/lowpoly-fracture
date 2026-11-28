// SPDX-License-Identifier: MIT
// lpf_bench --check-welds: the weld census of a run (milestone 11a, C7; src/world.h does the counting). Every pair
// lpTryBond tries, when an object is made and in the step, by the float weld test and by the exact one: welds the
// same, new and lost, by the pair's true distance; what decided the exact test (its check on vertices, or a clip) and
// what each test cost; and the step's welds across a gap by how the fractured parent was bonded to that neighbour.
// It counts and never decides: the run's hash is the run's without it. The exact test is the engine's for two exact
// pieces (C7b), so new and lost are what the float test would have changed.
#pragma once

#include "world.h"

// A zeroed census set on the world (before its scene is built, to see the scene's own welds)
lpWeldCensus* lpBenchWelds_Begin( lpWorld* world );
void lpBenchWelds_Print( lpWeldCensus* census );
// The counts as JSON fields (no braces), the same whatever the worker count; returns the length
int lpBenchWelds_Counts( const lpWeldCensus* census, char* out, int capacity );
// The times as JSON fields
int lpBenchWelds_Times( lpWeldCensus* census, char* out, int capacity );
// Pairs within the margin that the exact test refused: none, by its proof
int lpBenchWelds_Violations( const lpWeldCensus* census );
