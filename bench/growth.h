// SPDX-License-Identifier: MIT
// lpf_bench --growth: one block broken generation after generation (its largest piece is hit again), over many
// lineages: how the pieces' vertices, faces and edges grow, what a job costs at each generation, and whether a piece
// was ever left without a physics hull (milestone 11a, for C6).
//   lpf_bench --growth stone:6,3,3 [--hit 0.6,14000] [--lineages 200] [--generations 10] [--workers 1,8]
//     [--check-fractures]
// With --check-fractures every job is validated (src/fcheck.h: "fractures exactly", and each cell's hull from its own
// faces); with several worker counts the jobs' digests must agree.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// spec: material:sizeX,sizeY,sizeZ (m), the material by its name. Returns 0, 5 when a cell had no hull for want of
// room in one (volume lost by no rule), had more edges than a hull holds or a reduced hull, or (check) a validator
// found a violation or a hull not from its cell's faces; 1 on bad input. digest (may be NULL): the sum of the jobs'.
int lpBenchGrowth( const char* spec, float radius, float energy, int lineages, int generations, int workers, bool check,
				   uint64_t* digest );
