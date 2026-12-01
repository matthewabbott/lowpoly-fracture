// SPDX-License-Identifier: MIT
// lpf_bench's debris measurements, for milestones 12 and 15 to rerun (docs/research/debris-at-scale.md): where a
// step's time goes, inside Box3D too, with its bodies and touching contacts by tier (--debris-log); the bubble under
// demolition (--predict); bodies in flight at any count (--rain). They read the world between steps, never change it.
#pragma once

#include "lpf/lpf.h"

#include <stdio.h>

// --debris-log path: path.w<workers>.txt, one line a tick (a header first); the run's means and peaks printed at the
// end
typedef struct lpDebrisLog lpDebrisLog;
lpDebrisLog* lpDebrisLog_Begin( const char* path, int workers ); // NULL if it cannot be opened
void lpDebrisLog_Tick( lpDebrisLog* log, lpWorld* world, int tick, float stepMs ); // stepMs: lpWorld_Step's wall time
void lpDebrisLog_End( lpDebrisLog* log );

// --predict path: the bubble under demolition, from one world's history. Each tick t and delay d (4, 8, 12 ticks), the
// seeds are the actor (rig 0's torso and what links join to it: --hexapod x,z) and every moving body whose bounds,
// swept over d ticks by its speed and gravity, overlap the actor's. Four bubbles: the units holding a seed, the seeds
// alone, and the light cone (the seeds and what lies within k * d contact or link hops of them, k = 1 and 4). A
// crossing: a body moving at t outside the bubble that touches one of its bodies, both moving, within (t, t + d].
// path.w<workers>.predict.txt holds a line a tick; percentiles by phase (before tick 30, to 300, after) are printed.
typedef struct lpPredictLog lpPredictLog;
lpPredictLog* lpPredictLog_Begin( const char* path, int workers );
void lpPredictLog_Tick( lpPredictLog* log, lpWorld* world, int tick );
void lpPredictLog_End( lpPredictLog* log );

// --rain N[,span]: instead of the scene, N stone rocks of 12-point hulls (0.2 to 0.45 m across, fracture cells' size)
// in a cloud 4 to 16 m up over a span x span square, thrown outward and spinning, over the caller's ground. Public API
// only, in index order (deterministic).
void lpAddDebrisRain( lpWorld* world, int count, float span, uint64_t seed );
