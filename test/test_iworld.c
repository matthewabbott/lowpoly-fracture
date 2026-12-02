// SPDX-License-Identifier: MIT
// The integer core's world (src/iworld.h) on the push experiment's box reproductions (docs/research/m12-integer-core.md
// §4): the recorded squeezes launch nothing faster than the partners' approach plus 1 m/s and add no kinetic energy
// beyond gravity's work; a block born under a falling slab adds no more than Box3D does in the same scene.
#include "test_macros.h"

#include "ictwin.h"

#include <stdlib.h>

static lpIwBodyDef Box( double hx, double hy, double hz, double x, double y, double z, double density )
{
	lpIwBodyDef b = lpIw_DefaultBodyDef();
	b.half[0] = hx;
	b.half[1] = hy;
	b.half[2] = hz;
	b.p[0] = x;
	b.p[1] = y;
	b.p[2] = z;
	b.density = density;
	b.dynamic = density > 0.0;
	return b;
}

// A launch: horizontal and upward speed, and downward speed beyond a free fall from y0
static double Launch( const lpIcTwin* t, int body, double y0 )
{
	lpIcBodyRead r = lpIcTwin_Read( t, body );
	double fall = sqrt( 2.0 * 10.0 * fmax( 0.0, y0 - r.p[1] ) ) + 10.0 / 60.0;
	double vy = r.v[1] > 0.0 ? r.v[1] : fmax( 0.0, -r.v[1] - fall );
	return sqrt( r.v[0] * r.v[0] + r.v[2] * r.v[2] + vy * vy );
}

// The largest rise of kinetic energy in a tick beyond what gravity alone adds to the watched bodies, J
typedef struct Watch
{
	double ke, rise;
	int n, body[8];
	double mass[8], vy[8];
} Watch;

static void Track( const lpIcTwin* t, Watch* w, int body )
{
	w->body[w->n] = body;
	w->mass[w->n] = lpIcTwin_Mass( t, body );
	w->vy[w->n++] = lpIcTwin_Read( t, body ).v[1];
	w->ke = lpIcTwin_Energy( t );
}

static void Tick( lpIcTwin* t, Watch* w )
{
	lpIcTwin_Step( t );
	double gain = 0.0, g = 10.0 / 60.0;
	for ( int k = 0; k < w->n; ++k )
	{
		gain += 0.5 * w->mass[k] * ( ( w->vy[k] - g ) * ( w->vy[k] - g ) - w->vy[k] * w->vy[k] );
		w->vy[k] = lpIcTwin_Read( t, w->body[k] ).v[1];
	}
	double ke = lpIcTwin_Energy( t );
	w->rise = fmax( w->rise, ke - w->ke - gain );
	w->ke = ke;
}

static lpIcTwin* Make( bool box3d )
{
	lpIwDef d = lpIw_DefaultDef();
	d.sleep = false;
	lpIcTwin* t = lpIcTwin_Create( box3d, &d );
	lpIwBodyDef ground = Box( 20, 0.5, 20, 0, -0.5, 0, 0 );
	lpIcTwin_Add( t, &ground );
	return t;
}

// C6b: a 69 kg block under a 29 t section on two pillars lies on a 360 kg piece that splits, the halves grown 10 cm up
// into the block (the keeper merge's overlap)
static void SplitUnderSection( double out[3] )
{
	lpIcTwin* t = Make( false );
	for ( int s = -1; s <= 1; s += 2 )
	{
		lpIwBodyDef pillar = Box( 0.2, 0.25, 0.5, 1.0 * s, 0.25, 0, 0 );
		lpIcTwin_Add( t, &pillar );
	}
	lpIwBodyDef p = Box( 0.4, 0.1, 0.3, 0, 0.1, 0, 2500 ), b = Box( 0.15, 0.15, 0.15, 0, 0.35, 0, 69.0 / 0.027 );
	lpIwBodyDef h = Box( 1.2, 1.0, 1.2, 0, 1.5, 0, 29000.0 / 11.52 );
	int piece = lpIcTwin_Add( t, &p ), block = lpIcTwin_Add( t, &b ), heavy = lpIcTwin_Add( t, &h );
	for ( int k = 0; k < 60; ++k )
	{
		lpIcTwin_Step( t );
	}
	lpIcBodyRead pr = lpIcTwin_Read( t, piece );
	lpIcTwin_Remove( t, piece );
	Watch w = { 0 };
	Track( t, &w, heavy );
	Track( t, &w, block );
	for ( int s = -1; s <= 1; s += 2 )
	{
		lpIwBodyDef half = Box( 0.21, 0.15, 0.3, pr.p[0] + 0.2 * s, pr.p[1] + 0.05, pr.p[2], 2500 );
		Track( t, &w, lpIcTwin_Add( t, &half ) );
	}
	double y0 = lpIcTwin_Read( t, block ).p[1], approach = fabs( lpIcTwin_Read( t, heavy ).v[1] );
	out[0] = 0.0;
	for ( int k = 0; k < 180; ++k )
	{
		Tick( t, &w );
		out[0] = fmax( out[0], Launch( t, block, y0 ) );
	}
	out[1] = approach + 1.0;
	out[2] = w.rise;
	lpIcTwin_Destroy( t );
}

// A 0.78 kg ball under a 941 kg box sliding at 4.4 m/s on frictionless rails, pinched by 2 cm
static void PinchedBall( double out[3] )
{
	lpIcTwin* t = Make( false );
	for ( int s = -1; s <= 1; s += 2 )
	{
		lpIwBodyDef rail = Box( 6, 0.09, 0.1, 0, 0.09, 0.6 * s, 0 );
		rail.friction = 0.0;
		lpIcTwin_Add( t, &rail );
	}
	lpIwBodyDef box = Box( 1.0, 0.25, 0.8, -3.0, 0.43, 0, 941.0 / 1.6 );
	box.v[0] = 4.4;
	box.friction = 0.0;
	lpIwBodyDef ball = lpIw_DefaultBodyDef();
	ball.shape = LPK_SHAPE_SPHERE;
	ball.radius = 0.1;
	ball.dynamic = true;
	ball.p[1] = 0.1;
	ball.density = 0.78 / ( 4.0 / 3.0 * 3.14159265358979 * 0.001 );
	int heavy = lpIcTwin_Add( t, &box ), b = lpIcTwin_Add( t, &ball );
	Watch w = { 0 };
	Track( t, &w, heavy );
	Track( t, &w, b );
	out[0] = 0.0;
	for ( int k = 0; k < 120; ++k )
	{
		Tick( t, &w );
		out[0] = fmax( out[0], Launch( t, b, 0.1 ) );
	}
	out[1] = 5.4; // the recorded case's bar (§5)
	out[2] = w.rise;
	lpIcTwin_Destroy( t );
}

// Four 125 kg chips born 5, 7, 9 and 11 cm into a resting 2.5 t block
static void WedgedChips( double out[3] )
{
	lpIcTwin* t = Make( false );
	lpIwBodyDef blk = Box( 0.5, 0.5, 0.5, 0, 0.5, 0, 2500 );
	int block = lpIcTwin_Add( t, &blk );
	for ( int k = 0; k < 30; ++k )
	{
		lpIcTwin_Step( t );
	}
	Watch w = { 0 };
	Track( t, &w, block );
	int chips[4];
	for ( int c = 0; c < 4; ++c )
	{
		double off = 0.685 - ( 0.05 + 0.02 * c ), sx = c < 2 ? 1 - 2 * c : 0, sz = c < 2 ? 0 : 5 - 2 * c;
		lpIwBodyDef chip = Box( 0.185, 0.185, 0.185, sx * off, 0.185, sz * off, 2500 );
		chips[c] = lpIcTwin_Add( t, &chip );
		Track( t, &w, chips[c] );
	}
	out[0] = 0.0;
	for ( int k = 0; k < 180; ++k )
	{
		Tick( t, &w );
		for ( int c = 0; c < 4; ++c )
		{
			out[0] = fmax( out[0], Launch( t, chips[c], 0.185 ) );
		}
	}
	out[1] = 1.0;
	out[2] = w.rise;
	lpIcTwin_Destroy( t );
}

static int TestIworldSqueezes( void )
{
	const char* names[3] = { "split under a section", "pinched ball", "wedged chips" };
	void ( *scenes[3] )( double* ) = { SplitUnderSection, PinchedBall, WedgedChips };
	for ( int i = 0; i < 3; ++i )
	{
		double r[3];
		scenes[i]( r );
		printf( "  %-22s launch %.3f m/s (bar %.2f), energy rise %.3g J\n", names[i], r[0], r[1], r[2] );
		ENSURE( r[0] <= r[1] );
		ENSURE( r[2] <= 1e-3 ); // gravity's work, to the reads' rounding
	}
	return 0;
}

// C7b: a 250 kg block born on the ground 5 cm into an 11 t slab falling at 2, 3 and 5 m/s; out: launch, its bar, rise
static void BornUnderSlab( bool box3d, double speed, double out[3] )
{
	lpIcTwin* t = Make( box3d );
	lpIwBodyDef s = Box( 1.5, 0.25, 1.5, 0, 0.75, 0, 11000.0 / 4.5 );
	s.v[1] = -speed;
	int slab = lpIcTwin_Add( t, &s );
	for ( int k = 0; lpIcTwin_Read( t, slab ).p[1] - 0.25 > 0.41 && k < 60; ++k )
	{
		lpIcTwin_Step( t );
	}
	lpIwBodyDef b = Box( 0.23, 0.23, 0.23, 0.3, 0.23, 0.2, 2500 );
	out[1] = -lpIcTwin_Read( t, slab ).v[1] + 1.0;
	int block = lpIcTwin_Add( t, &b );
	Watch w = { 0 };
	Track( t, &w, slab );
	Track( t, &w, block );
	out[0] = 0.0;
	for ( int k = 0; k < 180; ++k )
	{
		Tick( t, &w );
		out[0] = fmax( out[0], Launch( t, block, 0.23 ) );
	}
	out[2] = w.rise;
	lpIcTwin_Destroy( t );
}

// The zero-energy bar fails here for every configuration that stands a stack, Box3D's included (carried impulses
// after the slab stops, §14): the regression bar is Box3D's own rise in the same scene
static int TestIworldBornUnderSlab( void )
{
	const double speeds[3] = { 2.0, 3.0, 5.0 };
	for ( int i = 0; i < 3; ++i )
	{
		double core[3], box3d[3];
		BornUnderSlab( false, speeds[i], core );
		BornUnderSlab( true, speeds[i], box3d );
		printf( "  slab at %.2f m/s: launch %.3f m/s (Box3D %.3f), energy rise %.0f J (Box3D %.0f)\n", core[1] - 1.0,
				core[0], box3d[0], core[2], box3d[2] );
		ENSURE( core[0] <= core[1] );
		ENSURE( core[2] <= box3d[2] );
	}
	return 0;
}

int IworldTest( void )
{
	RUN_TEST( TestIworldSqueezes, MECHANISM );
	RUN_TEST( TestIworldBornUnderSlab, MECHANISM );
	return 0;
}
