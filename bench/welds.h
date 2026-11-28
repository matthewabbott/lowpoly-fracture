// SPDX-License-Identifier: MIT
// lpf_bench --check-welds: the weld census of a run (milestone 11a, C7; check/wcensus.h does the counting). Every pair
// lpTryBond tries, when an object is made and in the step: bonded by a shared face, or asked the weld test (the exact
// one: grown planes both ways); the shared faces by the exact planes of their two faces (lpFaceKind: the face test is
// in floats, the one tolerance left in bonding, and takes faces that are not on one plane; C8d); the welds by the
// pair's true distance (Box3D's GJK, which only this tool asks: the backend's extras); what decided the test (its
// check on vertices, or a clip) and what it cost; and the step's welds across a gap by how the fractured parent was
// bonded to that neighbour. It counts and never decides: the run's hash is the run's without it. (Until milestone
// 11a's C8 it also counted the float weld test beside the exact one.)
#pragma once

#include "wcensus.h"

// A census on the world (before its scene is built, to see the scene's own welds)
lpWeldCensus* lpBenchWelds_Begin( lpWorld* world );
void lpBenchWelds_Print( lpWeldCensus* census );
// The counts as JSON fields (no braces), the same whatever the worker count; returns the length
int lpBenchWelds_Counts( const lpWeldCensus* census, char* out, int capacity );
// The times as JSON fields
int lpBenchWelds_Times( lpWeldCensus* census, char* out, int capacity );
// Pairs within the margin that the weld test refused (none, by its proof), and pairs the census's own run of the test
// decided otherwise than the engine's (none: the test is pure)
int lpBenchWelds_Violations( const lpWeldCensus* census );
