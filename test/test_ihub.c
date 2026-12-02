// SPDX-License-Identifier: MIT
// The hub tests (docs/research/m12-integer-core.md §5; serial in 2a, coloured with deferral from 2b): the overpass's
// hubs reproduced in boxes and balls, one scene function for both backends. The bars were written here from Box3D's
// runs before the integer core ran them, and no tolerance is set from the core's own result.
#include "test_macros.h"

#include "ictwin.h"
#include "tasks.h"

#include <stdlib.h>
#include <time.h>

#define HUB_G 10.0
#define HUB_HZ 60.0

// A box of the given mass (0: static)
#define HubBox( hx, hy, hz, x, y, z, m ) lpIcBox( hx, hy, hz, x, y, z, ( m ) / ( 8.0 * ( hx ) * ( hy ) * ( hz ) ) )

static uint32_t HubDraw( uint32_t* s )
{
	*s = *s * 1664525u + 1013904223u;
	return *s >> 8;
}

static double HubUniform( uint32_t* s, double lo, double hi )
{
	return lo + ( hi - lo ) * (double)HubDraw( s ) / 16777216.0;
}

// The overpass's rubble under the fallen deck (tick 62, the 759 bodies touching it, concrete at 2,400 kg/m^3): of
// every 759, 184 weigh 37-75 kg, 365 75-150, 175 150-300, 32 300-600, 2 600-1,200 and 1 2,400-4,800
static double HubRubbleMass( uint32_t* s )
{
	static const int counts[6] = { 184, 365, 175, 32, 2, 1 };
	static const double low[6] = { 37.5, 75.0, 150.0, 300.0, 600.0, 2400.0 };
	int k = (int)( HubDraw( s ) % 759u );
	int bin = 0;
	while ( k >= counts[bin] )
	{
		k -= counts[bin++];
	}
	return HubUniform( s, low[bin], 2.0 * low[bin] ); // uniform in the bin: no C-library transcendental in a test's input
}

typedef struct HubResult
{
	double sag, tilt, impulse; // m, degrees, the net vertical contact impulse over the integrated weight less 1
	double speed;			   // the wreck's largest vertical speed after tick 300, m/s
	double seconds;
	uint32_t saturations;
	uint64_t hash; // the core's at tick 120
} HubResult;

// The deck's sag and tilt over the run, and its net vertical contact impulse from tick 60 on: gravity is its only
// other force, so that impulse is m (v_end - v_60) + m g T. The twin is destroyed
static HubResult HubRun( lpIcTwin* t, int top, int ticks, int watch )
{
	lpIcBodyRead r0 = lpIcTwin_Read( t, top );
	double v60 = 0.0, m = lpIcTwin_Mass( t, top );
	HubResult res = { 0 }, *r = &res;
	double start = (double)clock();
	for ( int k = 0; k < ticks; ++k )
	{
		lpIcTwin_Step( t );
		r->saturations += lpIcTwin_World( t ) ? lpIw_GetStats( lpIcTwin_World( t ) ).saturations : 0u;
		v60 = k + 1 == 60 ? lpIcTwin_Read( t, top ).v[1] : v60;
		r->speed = k >= 300 && watch >= 0 ? fmax( r->speed, fabs( lpIcTwin_Read( t, watch ).v[1] ) ) : r->speed;
		r->hash = k + 1 == 120 && lpIcTwin_World( t ) ? lpIw_Hash( lpIcTwin_World( t ) ) : r->hash;
	}
	r->seconds = ( (double)clock() - start ) / CLOCKS_PER_SEC;
	lpIcBodyRead r1 = lpIcTwin_Read( t, top );
	r->sag = r0.p[1] - r1.p[1];
	// the top's local y axis from its rotation: its y component is 1 - 2 (x^2 + z^2)
	double up = 1.0 - 2.0 * ( r1.q[0] * r1.q[0] + r1.q[2] * r1.q[2] );
	r->tilt = acos( fmin( 1.0, up ) ) * 180.0 / 3.14159265358979;
	double weight = m * HUB_G * ( ticks - 60 ) / HUB_HZ;
	r->impulse = ( m * ( r1.v[1] - v60 ) + weight ) / weight - 1.0;
	lpIcTwin_Destroy( t );
	return res;
}

// The deck: a 1,008 t box with the overpass deck's footprint (8.4 by 52 m) on 2,800 boxes and balls 0.3 m high with
// the rubble's masses, a 1.7 t box resting on it 10 m off centre, 600 ticks
static HubResult HubDeck( bool box3d, lpTaskPool* pool, int ticks )
{
	lpIcTwin* t = lpIcTwin_GroundOn( box3d, 40, HUB_G, pool );
	uint32_t s = 12345u;
	for ( int i = 0; i < 20; ++i )
	{
		for ( int j = 0; j < 140; ++j )
		{
			double x = -4.2 + 0.42 * ( i + 0.5 ), z = -26.0 + 52.0 / 140.0 * ( j + 0.5 ), m = HubRubbleMass( &s );
			double hx = HubUniform( &s, 0.12, 0.2 ), hz = HubUniform( &s, 0.12, 0.18 ); // one draw a declarator
			double ball = m / ( 4.0 / 3.0 * 3.14159265358979 * 0.15 * 0.15 * 0.15 ); // its density
			lpIwBodyDef b = ( i + j ) % 4 == 0 ? lpIcBall( 0.15, x, 0.15, z, ball ) : HubBox( hx, 0.15, hz, x, 0.15, z, m );
			lpIcTwin_Add( t, &b );
		}
	}
	lpIwBodyDef deck = HubBox( 4.2, 0.45, 26.0, 0, 0.75, 0, 1008e3 );
	lpIwBodyDef load = HubBox( 0.9, 0.7, 2.2, 0, 1.9, 10.0, 1700.0 );
	int top = lpIcTwin_Add( t, &deck );
	lpIcTwin_Add( t, &load );
	return HubRun( t, top, ticks, -1 );
}

// The slab: a 1,000 t box (16 by 20 m) on 2,000 stones, boxes 0.3 m high of 0.2 to 0.38 m sides, 600 ticks
static HubResult HubSlab( bool box3d, lpTaskPool* pool, int ticks )
{
	lpIcTwin* t = lpIcTwin_GroundOn( box3d, 40, HUB_G, pool );
	uint32_t s = 777u;
	for ( int i = 0; i < 40; ++i )
	{
		for ( int j = 0; j < 50; ++j )
		{
			double hx = HubUniform( &s, 0.1, 0.19 ), hz = HubUniform( &s, 0.1, 0.19 );
			lpIwBodyDef b = HubBox( hx, 0.15, hz, -8.0 + 0.4 * ( i + 0.5 ), 0.15, -10.0 + 0.4 * ( j + 0.5 ),
									2400.0 * 8.0 * hx * 0.15 * hz );
			lpIcTwin_Add( t, &b );
		}
	}
	lpIwBodyDef slab = HubBox( 8.0, 0.65, 10.0, 0, 0.95, 0, 1000e3 );
	return HubRun( t, lpIcTwin_Add( t, &slab ), ticks, -1 );
}

// The wreck: a 1.2 t box (a car, 4.2 by 1.4 by 1.8 m) across the road under the middle of the deck box, which lies on
// it and on 24 blocks of the piers' rubble as high as the car, 900 ticks
static HubResult HubWreck( bool box3d, lpTaskPool* pool, int ticks )
{
	lpIcTwin* t = lpIcTwin_GroundOn( box3d, 40, HUB_G, pool );
	for ( int k = 0; k < 24; ++k )
	{
		lpIwBodyDef b = HubBox( 0.5, 0.7, 0.5, k & 1 ? 3.0 : -3.0, 0.7, 4.0 * ( ( k >> 1 ) - 6 + ( k >> 1 >= 6 ) ), 1680 );
		lpIcTwin_Add( t, &b );
	}
	lpIwBodyDef car = HubBox( 2.1, 0.7, 0.9, 0, 0.7, 0, 1200.0 );
	int wreck = lpIcTwin_Add( t, &car );
	lpIwBodyDef deck = HubBox( 4.2, 0.45, 26.0, 0, 1.85, 0, 1008e3 );
	return HubRun( t, lpIcTwin_Add( t, &deck ), ticks, wreck );
}

// Box3D's runs, recorded before the core ran these scenes (the deck re-recorded with its draws in order, one a
// declarator: the first had two in one call's arguments): the deck's sag 0.9573 mm and tilt 0.000667 degrees, the
// slab's 2.8999 mm and 0.000033 degrees, the wreck's largest vertical speed after tick 300 1.55e-5 m/s
static const HubResult hubBox3dDeck = { 0.9573e-3, 0.000667, 0.0, 0.0, 0.0, 0u };
static const HubResult hubBox3dSlab = { 2.8999e-3, 0.000033, 0.0, 0.0, 0.0, 0u };
static const HubResult hubBox3dWreck = { 0.0, 0.0, 0.0, 1.55e-5, 0.0, 0u }; // its sag is not a bar

// §5's bars: sag and tilt at most 1.5 times Box3D's, floored at 2 mm and 0.05 degrees; the net vertical contact
// impulse from tick 60 on within 1% of the weight's; the wreck no faster than Box3D's, floored at 1 mm/s (the toy's
// floor for a resting stack's speed: Box3D's 1.55e-5 m/s is below what a bar can ask)
static int HubCheck( HubResult r, HubResult box3d )
{
	ENSURE( fabs( r.sag ) <= fmax( 1.5 * box3d.sag, 2e-3 ) );
	ENSURE( r.tilt <= fmax( 1.5 * box3d.tilt, 0.05 ) );
	ENSURE( fabs( r.impulse ) <= 0.01 );
	return 0;
}

static int HubCheckWreck( HubResult r )
{
	ENSURE( r.speed <= fmax( hubBox3dWreck.speed, 1e-3 ) );
	return 0;
}

static void HubPrint( const char* name, const char* backend, HubResult r )
{
	printf( "  %-6s %-6s sag %.4f mm, tilt %.6f deg, impulse %+.6f%%, wreck %.3g m/s, %u saturations, %.1f s\n", name,
			backend, r.sag * 1e3, r.tilt, r.impulse * 100.0, r.speed, r.saturations, r.seconds );
}

// Box3D still gives what was recorded (within 1%), so the bars stand on these scenes
static bool HubSame( double a, double b )
{
	return fabs( a - b ) <= 0.01 * fabs( b ) + 1e-9;
}

static int TestHubBox3D( void )
{
	HubResult deck = HubDeck( true, NULL, 600 ), slab = HubSlab( true, NULL, 600 ), wreck = HubWreck( true, NULL, 900 );
	HubPrint( "deck", "Box3D", deck );
	HubPrint( "slab", "Box3D", slab );
	HubPrint( "wreck", "Box3D", wreck );
	ENSURE( HubSame( deck.sag, hubBox3dDeck.sag ) && HubSame( deck.tilt, hubBox3dDeck.tilt ) );
	ENSURE( HubSame( slab.sag, hubBox3dSlab.sag ) && HubSame( slab.tilt, hubBox3dSlab.tilt ) );
	ENSURE( HubSame( wreck.speed, hubBox3dWreck.speed ) );
	ENSURE( HubCheck( deck, hubBox3dDeck ) == 0 && HubCheck( slab, hubBox3dSlab ) == 0 );
	ENSURE( HubCheckWreck( wreck ) == 0 );
	return 0;
}

// The integer core, coloured with deferral (2b): no saturation, §5's bars, the tick-120 hash the same at 8 workers
static int TestHubCore( void )
{
	HubResult deck = HubDeck( false, NULL, 600 ), slab = HubSlab( false, NULL, 600 );
	HubResult wreck = HubWreck( false, NULL, 900 );
	lpTaskPool* pool = lpTaskPool_Create( 8 );
	HubResult d8 = HubDeck( false, pool, 120 ), s8 = HubSlab( false, pool, 120 ), w8 = HubWreck( false, pool, 120 );
	lpTaskPool_Destroy( pool );
	bool same = d8.hash == deck.hash && s8.hash == slab.hash && w8.hash == wreck.hash;
	printf( "  hubs at 8 workers, tick 120: %s\n", same ? "the hashes the same" : "a hash differs" );
	ENSURE( same );
	HubPrint( "deck", "core", deck );
	HubPrint( "slab", "core", slab );
	HubPrint( "wreck", "core", wreck );
	ENSURE( deck.saturations == 0u && slab.saturations == 0u && wreck.saturations == 0u );
	ENSURE( HubCheck( deck, hubBox3dDeck ) == 0 && HubCheck( slab, hubBox3dSlab ) == 0 );
	ENSURE( HubCheckWreck( wreck ) == 0 );
	return 0;
}

int HubTest( void )
{
	RUN_TEST( TestHubBox3D, MECHANISM );
	RUN_TEST( TestHubCore, MECHANISM );
	return 0;
}
