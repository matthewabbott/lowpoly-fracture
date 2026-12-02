// SPDX-License-Identifier: MIT
// The integer core's helper battery (docs/research/m12-integer-core.md §8, step 1's gate): every helper of
// src/icore/lpnum.h on fixed-seed integer inputs (the edge cases first: zeros, +-1, +-(2^31 - 1), powers of two and
// their neighbours), its outputs hashed per helper. The battery must be the same on every leg of the determinism CI
// (lpf_test icore pins the hashes; lpf_bench --battery prints them for the emulated legs), and the exact helpers must
// be exact: lpkDivQ31 and lpkDivClamp against C's division, lpkIsqrt64 against its definition.
#pragma once

#include <stdint.h>

enum
{
	LP_BATTERY_HELPERS = 26
};

typedef struct lpBattery
{
	const char* name[LP_BATTERY_HELPERS];
	int vectors[LP_BATTERY_HELPERS];
	uint32_t saturations[LP_BATTERY_HELPERS]; // counted by the helpers (LPK_SATURATED)
	uint64_t hash[LP_BATTERY_HELPERS];		  // FNV-1a over the outputs
	uint64_t all;							  // over the helpers' hashes
	int inexact;							  // exact helpers that missed their definition
} lpBattery;

void lpBattery_Run( lpBattery* b );
