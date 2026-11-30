// SPDX-License-Identifier: MIT
// Random inputs for the exact-geometry tests (test_geom.c, test_xpoly.c, test_xhull.c, test_poly.c): integers,
// directions, boxes on the grid. One draw per statement (determinism rule 13: an initializer's order is unspecified).
#pragma once

#include "core.h"
#include "xpoly.h"

static inline uint64_t FuzzNext64( lpRandom* rng )
{
	uint64_t high = lpRandom_Next( rng );
	uint64_t low = lpRandom_Next( rng );
	return high << 32 | low;
}

// An integer in [-limit, limit] (0 when limit <= 0). The divisor is read through a volatile so it is never a constant:
// MSVC 19.52's optimised ARM64 code gets a 64-bit remainder by 2^24 + 1 narrowed to 32 bits wrong
// (docs/determinism-rules.md, "How it is checked")
static inline int32_t FuzzIn( lpRandom* rng, int32_t limit )
{
	if ( limit <= 0 )
	{
		return 0;
	}
	volatile uint64_t span = (uint64_t)( 2 * (int64_t)limit + 1 );
	uint64_t draw = FuzzNext64( rng );
	return (int32_t)( draw % span ) - limit;
}

// A vector in [-1, 1]^3
static inline lpVec3 FuzzBox( lpRandom* rng )
{
	lpVec3 vector;
	vector.x = lpRandom_Range( rng, -1.0f, 1.0f );
	vector.y = lpRandom_Range( rng, -1.0f, 1.0f );
	vector.z = lpRandom_Range( rng, -1.0f, 1.0f );
	return vector;
}

// A unit vector, uniform over directions
static inline lpVec3 FuzzDirection( lpRandom* rng )
{
	for ( ;; )
	{
		lpVec3 vector = FuzzBox( rng );
		float lengthSquared = lpLengthSquared( vector );
		if ( lengthSquared > 0.01f && lengthSquared <= 1.0f )
		{
			return lpMulSV( 1.0f / sqrtf( lengthSquared ), vector );
		}
	}
}

// An axis-aligned box of integer bounds
static inline bool FuzzIntBox( const int64_t low[3], const int64_t high[3], lpXPoly* out, lpXWork* work )
{
	lpIPlane planes[6];
	for ( int i = 0; i < 3; ++i )
	{
		lpIPlane above = { { 0, 0, 0 }, high[i] };
		lpIPlane below = { { 0, 0, 0 }, -low[i] };
		above.n[i] = 1;
		below.n[i] = -1;
		planes[2 * i] = above;
		planes[2 * i + 1] = below;
	}
	return lpXPoly_FromPlanes( planes, NULL, NULL, 6, out, work ) == lp_xBuilt;
}
