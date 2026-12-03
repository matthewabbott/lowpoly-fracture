// SPDX-License-Identifier: MIT
// iscene.h: the integer core's scenes (`lpf_bench --iscene`, the determinism legs' iscene row)
#pragma once

#include "core.h"

// Scene 0-3 (stack10, pile200, the seam, the rock pile) on the integer core at 1 worker, its hash
uint64_t lpIScene_Run( int scene );
