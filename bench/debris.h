// SPDX-License-Identifier: MIT
// lpf_bench's debris measurements, for milestones 12 and 15 to rerun (docs/research/debris-at-scale.md): where a
// step's time goes, inside Box3D too, with its bodies and touching contacts by tier (--debris-log); the bubble under
// demolition (--predict); bodies in flight at any count (--rain). They read the world between steps, never change it.
#pragma once

#include "lpf/lpf.h"

#include <stdio.h>

// --debris-log path: path.w<workers>.txt, one line a tick (a header first)
typedef struct lpDebrisLog lpDebrisLog;
lpDebrisLog* lpDebrisLog_Begin( const char* path, int workers ); // NULL if it cannot be opened
void lpDebrisLog_Tick( lpDebrisLog* log, lpWorld* world, int tick, float stepMs ); // stepMs: lpWorld_Step's wall time
void lpDebrisLog_End( lpDebrisLog* log );

// --predict path: the bubble under demolition, from one world's history. Each tick t and delay d (4, 8, 12 ticks), the
// bubble is every unit holding a seed: the actor (rig 0's torso and what links join to it: --hexapod x,z) or a moving
// body whose bounds, swept over d ticks by its speed and gravity, overlap the actor's. A crossing: a body moving at t
// outside the bubble that touches one of its bodies, both moving, within (t, t + d]. path.w<workers>.predict.txt holds
// a line a tick; the run's percentiles, crossings and re-step cost are printed.
typedef struct lpPredictLog lpPredictLog;
lpPredictLog* lpPredictLog_Begin( const char* path, int workers );
void lpPredictLog_Tick( lpPredictLog* log, lpWorld* world, int tick );
void lpPredictLog_End( lpPredictLog* log );

// --rain N[,span]: instead of the scene, N stone rocks of 12-point hulls (0.2 to 0.45 m across, fracture cells' size)
// in a cloud 4 to 16 m up over a span x span square, thrown outward and spinning, over the caller's ground. Public API
// only, in index order (deterministic).
void lpAddDebrisRain( lpWorld* world, int count, float span, uint64_t seed );
// The same cloud over (x, z) (--rain-over x,z: over the scene, which keeps its own ground, blasts and drivers)
void lpAddDebrisRainAt( lpWorld* world, int count, float span, float x, float z, uint64_t seed );

// Floor caps (build/review/floor-caps.md), one tier at any count: --rain-balls makes every rain rock a ball (one sphere,
// lpMakeBall) after the first step, which splits them loose; --rest N[,scrap|,M] lays N rain rocks at rest on a 0.5 m
// grid about centre, on the scene's ground and clear of its pieces, frozen as rubble (or as standing scrap), then M more
// as standing scrap on the same grid. Returns how many it laid.
void lpRainToBalls( lpWorld* world );
int lpAddRestingRocks( lpWorld* world, int count, bool scrap, int scrapAfter, lpVec3 centre, uint64_t seed );
double lpPeakMemoryMb( void ); // the process's peak working set (resident set)
