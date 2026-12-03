// SPDX-License-Identifier: MIT
// iscene.c: the integer core's scenes, their hashes (iscene.h)
#include "iscene.h"
#include "ictwin.h"

#include <string.h>

// An integer-core scene at 1 worker, its hash: 0 stack10 (ten 0.5 m cubes, 120 ticks: asleep by 41), 1 pile200 (as
// test_iccd.c's CcdPile, seed 1: 200 boxes dropped into a pit, 300 ticks), 2 S15's seam (two static slabs end to end,
// their ghost patches built in doubles and hashed too, five crates slid across: flat, pitched 3 and yawed 20 degrees,
// both; 3 and 8 m/s; 240 ticks)
uint64_t lpIScene_Run( int scene )
{
	lpIwDef d = lpIw_DefaultDef();
	lpIcTwin* t = lpIcTwin_Create( false, &d );
	const double q[5][4] = { { 0, 0, 0, 1 }, { 0.02617694831, 0, 0, 0.99965732498 }, { 0, 0.1736481777, 0, 0.984807753 },
							 { 0, 0, 0, 1 }, { 0.02577926164, 0.17358867277, -0.00454557937, 0.98447028399 } };
	for ( int k = 0; scene == 2 && k < 7; ++k )
	{
		int j = k < 2 ? 0 : k - 2;
		lpIwBodyDef b = k < 2 ? lpIcBox( 30, 0.5, 30, 0, -0.5, 60.0 * k - 30.0, 0 )
							  : lpIcBox( 0.4, 0.3, 0.6, 3.0 * j - 6.0, q[j][0] != 0.0 ? 0.318 : 0.302, -0.4 * j - 0.9, 600 );
		memcpy( b.q, q[j], sizeof( q[j] ) );
		b.v[2] = k < 2 ? 0.0 : ( j < 2 ? 3.0 : 8.0 );
		lpIcTwin_Add( t, &b );
	}
	static lpIcHull rocks[200];
	if ( scene == 1 || scene == 3 ) // pile200, of boxes or of rocks
	{
		lpIcPile200( t, 1, NULL, scene == 3 ? rocks : NULL );
	}
	else if ( scene == 0 )
	{
		lpIcStack10( t );
	}
	for ( int k = 0; k < ( scene & 1 ? 300 : ( scene == 2 ? 240 : 120 ) ); ++k )
	{
		lpIcTwin_Step( t );
	}
	uint64_t hash = lpIw_Hash( lpIcTwin_World( t ) );
	hash = scene == 2 ? lpMix64( hash ^ lpIw_HashGhosts( lpIcTwin_World( t ) ) ) : hash;
	lpIcTwin_Destroy( t );
	return hash;
}
