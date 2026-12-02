// SPDX-License-Identifier: MIT
// lpk.c: the twin's per-thread saturation count (lpk.h's LPK_SATURATED)
#include "lpk.h"

LPK_THREAD_LOCAL uint32_t lpk_saturations;
