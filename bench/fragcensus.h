// SPDX-License-Identifier: MIT
// --frag-census path: every fracture job's cells, a line each (fragcensus.c). Reads jobs through the fracture hook.
#pragma once

#include "lpf/lpf.h"

#include <stdio.h>

typedef struct lpFragCensus lpFragCensus;
lpFragCensus* lpFragCensus_Begin( const char* path, lpWorld* world ); // NULL if it cannot be opened
void lpFragCensus_End( lpFragCensus* census, lpWorld* world );
