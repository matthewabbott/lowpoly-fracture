// SPDX-License-Identifier: MIT
// query.h: the queries' shape tests (docs/research/m12-integer-core.md §13 [f]) in the kernel subset, for the CPU only
// (no kernel: iworld.c calls them). A test runs in the shape's frame at a scale e_p (P units, Q8.24 x 2^e_p) that puts
// the query below 2^28 units; a fraction is Q1.30 of the translation
#ifndef LPK_QUERY_H
#define LPK_QUERY_H

#include "narrow.h"

LPK_STRUCT( lpkQueryHit )
{
	int32_t fraction; // -1: no hit
	lpkV3 normal;	  // the shape's frame, Q1.30; zero for a start inside
	lpkV3 point;	  // a cast's (on the shape; a start within, halfway), the shape's frame at e_p; a ray's zero
};

#if !defined( __SLANG__ )
lpkQueryHit lpkRayHull( const lpkCollideArgs* args, lpkShape s, lpkV3 o, lpkV3 d, int32_t ep );
lpkQueryHit lpkRaySphere( lpkShape s, lpkV3 o, lpkV3 d, int32_t ep ); // about the frame's origin
lpkQueryHit lpkCast( const lpkCollideArgs* args, lpkShape s, lpkV3 c, lpkV3 rh, lpkV3 rv, lpkV3 d, int32_t r,
					 int32_t ep );
#endif

#endif
