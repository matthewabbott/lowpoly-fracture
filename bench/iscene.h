// SPDX-License-Identifier: MIT
// iscene.h: the integer core's scenes (`lpf_bench --iscene`, the determinism legs' iscene row), and for the GPU lab
// (lab/gpu/icore/families.c) the jointed one
#pragma once

#include "core.h"
#include "tasks.h"

// Scene 0-5 (stack10, pile200, the seam, the rock pile, the joints, the car) on the integer core, its hash (pool
// NULL: 1 worker)
uint64_t lpIScene_Run( int scene, lpTaskPool* pool );
