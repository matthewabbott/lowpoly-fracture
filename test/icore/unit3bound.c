// SPDX-License-Identifier: MIT
// lpkUnit3's norm, shown for every input (docs/research/m12-integer-core.md §8), run by `python3 tools/kernels.py
// --prove --slow`; never compiled into the engine or the tests. Unit3 shifts a's largest component into [2^28, 2^29]
// (b), rounds D = b.b / 2^30 to the nearest (|b.b / 2^30 - D| <= 1/2, D in [2^26, 3 2^28]), takes y = lpkRsqrt( D,
// 30, 28 ) and rounds each b_i y / 2^28 (an error below 1/2 each). So |u| <= sqrt( y^2 (D + 1/2) / 2^26 ) + sqrt(3)/2,
// and y depends on D alone: every D is tried. If y^2 (2 D + 1) <= (2^30 + 30)^2 2^27 for all of them, |u| < 2^30 + 31
// and |u|^2 < 2^60 + 2^36, the precondition ProveRotateOut takes.
#include "icore/contact.h"

#include <stdio.h>

LPK_THREAD_LOCAL uint32_t lpk_saturations;

int main( void )
{
	unsigned __int128 worst = 0u, limit = (unsigned __int128)( ( 1ull << 30 ) + 30u ) * ( ( 1ull << 30 ) + 30u ) << 27;
	int32_t at = 0;
	for ( int32_t d = 1 << 26; d <= 3 << 28; ++d )
	{
		uint64_t y = (uint64_t)lpkRsqrt( d, 30, 28 );
		unsigned __int128 v = (unsigned __int128)( y * y ) * (uint64_t)( 2 * (int64_t)d + 1 );
		at = v > worst ? d : at;
		worst = v > worst ? v : worst;
	}
	bool ok = worst <= limit && lpk_saturations == 0u;
	printf( "unit3bound: every D in [2^26, 3 2^28]: the largest y^2 (2 D + 1) at D %d is %s (2^30 + 30)^2 2^27, so "
			"|lpkUnit3( a )|^2 < 2^60 + 2^36 %s\n",
			at, worst <= limit ? "within" : "PAST", ok ? "proved" : "FAILED" );
	return ok ? 0 : 1;
}
