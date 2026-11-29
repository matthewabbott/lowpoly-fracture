// SPDX-License-Identifier: MIT
// Random inputs for the exact-geometry tests (test_geom.c, test_xpoly.c, test_xhull.c, test_poly.c): integers,
// directions, boxes on the grid. One draw per statement (determinism rule 13: an initializer's order is unspecified).
#pragma once

#include "core.h"
#include "xpoly.h"

static inline uint64_t FuzzNext64( lpRandom* rng )
{
	uint64_t hi = lpRandom_Next( rng );
	uint64_t lo = lpRandom_Next( rng );
	return hi << 32 | lo;
}

// An integer in [-m, m] (0 when m <= 0)
static inline int32_t FuzzIn( lpRandom* rng, int32_t m )
{
	return m <= 0 ? 0 : (int32_t)( FuzzNext64( rng ) % (uint64_t)( 2 * (int64_t)m + 1 ) ) - m;
}

// A vector in [-1, 1]^3
static inline lpVec3 FuzzBox( lpRandom* rng )
{
	lpVec3 v;
	v.x = lpRandom_Range( rng, -1.0f, 1.0f );
	v.y = lpRandom_Range( rng, -1.0f, 1.0f );
	v.z = lpRandom_Range( rng, -1.0f, 1.0f );
	return v;
}

// A unit vector, uniform over directions
static inline lpVec3 FuzzDirection( lpRandom* rng )
{
	for ( ;; )
	{
		lpVec3 v = FuzzBox( rng );
		float l2 = lpLengthSquared( v );
		if ( l2 > 0.01f && l2 <= 1.0f )
		{
			return lpMulSV( 1.0f / sqrtf( l2 ), v );
		}
	}
}

// An axis-aligned box of integer bounds
static inline bool FuzzIntBox( const int64_t lo[3], const int64_t hi[3], lpXPoly* out, lpXWork* work )
{
	lpIPlane planes[6];
	for ( int i = 0; i < 3; ++i )
	{
		lpIPlane up = { { 0, 0, 0 }, hi[i] };
		lpIPlane down = { { 0, 0, 0 }, -lo[i] };
		up.n[i] = 1;
		down.n[i] = -1;
		planes[2 * i] = up;
		planes[2 * i + 1] = down;
	}
	return lpXPoly_FromPlanes( planes, NULL, NULL, 6, out, work ) == lp_xBuilt;
}
