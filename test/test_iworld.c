// SPDX-License-Identifier: MIT
// The integer core's world (src/iworld.h) on the push experiment's box reproductions (docs/research/m12-integer-core.md
// §4): the recorded squeezes launch nothing faster than the partners' approach plus 1 m/s and add no kinetic energy
// beyond gravity's work; a block born under a falling slab adds no more than Box3D does in the same scene.
#include "test_macros.h"

#include "ictwin.h"
#include "lpf/lpmath.h"
#include "tasks.h"

#include <stdlib.h>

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

// A watched run of n ticks, then the twin destroyed: out[0] the largest launch of the given bodies from y0, out[2]
// the energy rise
static void Watched( lpIcTwin* t, Watch* w, int ticks, const int* bodies, int count, double y0, double out[3] )
{
	out[0] = 0.0;
	for ( int k = 0; k < ticks; ++k )
	{
		Tick( t, w );
		for ( int c = 0; c < count; ++c )
		{
			out[0] = fmax( out[0], Launch( t, bodies[c], y0 ) );
		}
	}
	out[2] = w->rise;
	lpIcTwin_Destroy( t );
}

// C6b: a 69 kg block under a 29 t section on two pillars lies on a 360 kg piece that splits, the halves grown 10 cm up
// into the block (the keeper merge's overlap)
static void SplitUnderSection( double out[3] )
{
	lpIcTwin* t = lpIcTwin_Ground( false, 20, 10.0 );
	for ( int s = -1; s <= 1; s += 2 )
	{
		lpIwBodyDef pillar = lpIcBox( 0.2, 0.25, 0.5, 1.0 * s, 0.25, 0, 0 );
		lpIcTwin_Add( t, &pillar );
	}
	lpIwBodyDef p = lpIcBox( 0.4, 0.1, 0.3, 0, 0.1, 0, 2500 ), b = lpIcBox( 0.15, 0.15, 0.15, 0, 0.35, 0, 69.0 / 0.027 );
	lpIwBodyDef h = lpIcBox( 1.2, 1.0, 1.2, 0, 1.5, 0, 29000.0 / 11.52 );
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
		lpIwBodyDef half = lpIcBox( 0.21, 0.15, 0.3, pr.p[0] + 0.2 * s, pr.p[1] + 0.05, pr.p[2], 2500 );
		Track( t, &w, lpIcTwin_Add( t, &half ) );
	}
	out[1] = fabs( lpIcTwin_Read( t, heavy ).v[1] ) + 1.0;
	Watched( t, &w, 180, &block, 1, lpIcTwin_Read( t, block ).p[1], out );
}

// A 0.78 kg ball under a 941 kg box sliding at 4.4 m/s on frictionless rails, pinched by 2 cm
static void PinchedBall( double out[3] )
{
	lpIcTwin* t = lpIcTwin_Ground( false, 20, 10.0 );
	for ( int s = -1; s <= 1; s += 2 )
	{
		lpIwBodyDef rail = lpIcBox( 6, 0.09, 0.1, 0, 0.09, 0.6 * s, 0 );
		rail.friction = 0.0;
		lpIcTwin_Add( t, &rail );
	}
	lpIwBodyDef box = lpIcBox( 1.0, 0.25, 0.8, -3.0, 0.43, 0, 941.0 / 1.6 );
	box.v[0] = 4.4;
	box.friction = 0.0;
	lpIwBodyDef ball = lpIcBall( 0.1, 0, 0.1, 0, 0.78 / ( 4.0 / 3.0 * 3.14159265358979 * 0.001 ) );
	int heavy = lpIcTwin_Add( t, &box ), b = lpIcTwin_Add( t, &ball );
	Watch w = { 0 };
	Track( t, &w, heavy );
	Track( t, &w, b );
	out[1] = 5.4; // the recorded case's bar (§5)
	Watched( t, &w, 120, &b, 1, 0.1, out );
}

// Four 125 kg chips born 5, 7, 9 and 11 cm into a resting 2.5 t block
static void WedgedChips( double out[3] )
{
	lpIcTwin* t = lpIcTwin_Ground( false, 20, 10.0 );
	lpIwBodyDef blk = lpIcBox( 0.5, 0.5, 0.5, 0, 0.5, 0, 2500 );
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
		lpIwBodyDef chip = lpIcBox( 0.185, 0.185, 0.185, sx * off, 0.185, sz * off, 2500 );
		chips[c] = lpIcTwin_Add( t, &chip );
		Track( t, &w, chips[c] );
	}
	out[1] = 1.0;
	Watched( t, &w, 180, chips, 4, 0.185, out );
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
	lpIcTwin* t = lpIcTwin_Ground( box3d, 20, 10.0 );
	lpIwBodyDef s = lpIcBox( 1.5, 0.25, 1.5, 0, 0.75, 0, 11000.0 / 4.5 );
	s.v[1] = -speed;
	int slab = lpIcTwin_Add( t, &s );
	for ( int k = 0; lpIcTwin_Read( t, slab ).p[1] - 0.25 > 0.41 && k < 60; ++k )
	{
		lpIcTwin_Step( t );
	}
	lpIwBodyDef b = lpIcBox( 0.23, 0.23, 0.23, 0.3, 0.23, 0.2, 2500 );
	out[1] = -lpIcTwin_Read( t, slab ).v[1] + 1.0;
	int block = lpIcTwin_Add( t, &b );
	Watch w = { 0 };
	Track( t, &w, slab );
	Track( t, &w, block );
	Watched( t, &w, 180, &block, 1, 0.23, out );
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

// §2's ranges: a 512 m plate (points 256 m out on two axes and 362 m in norm: e_r = 4, the largest) on four pillars,
// with a box and a ball resting on each far corner: no saturation in 600 ticks, and everything where Box3D has it
static void Plate( bool box3d, double out[5], uint32_t* saturations )
{
	lpIcTwin* t = lpIcTwin_Ground( box3d, 20, 10.0 );
	for ( int k = 0; k < 4; ++k )
	{
		lpIwBodyDef pillar = lpIcBox( 2, 1, 2, k & 1 ? 240 : -240, 1, k & 2 ? 240 : -240, 0 );
		lpIcTwin_Add( t, &pillar );
	}
	lpIwBodyDef plate = lpIcBox( 256, 0.5, 256, 0, 2.5, 0, 10 );
	int bodies[5] = { lpIcTwin_Add( t, &plate ) };
	for ( int k = 0; k < 4; ++k )
	{
		lpIwBodyDef b = lpIcBox( 0.1, 0.1, 0.1, k & 1 ? 255.5 : -255.5, 3.1, k & 2 ? 255.5 : -255.5, 1000 );
		b.shape = k < 2 ? LPK_SHAPE_BOX : LPK_SHAPE_SPHERE;
		b.radius = 0.1;
		bodies[k + 1] = lpIcTwin_Add( t, &b );
	}
	*saturations = 0;
	for ( int k = 0; k < 600; ++k )
	{
		lpIcTwin_Step( t );
		*saturations += box3d ? 0u : lpIw_GetStats( lpIcTwin_World( t ) ).saturations;
	}
	for ( int k = 0; k < 5; ++k )
	{
		out[k] = lpIcTwin_Read( t, bodies[k] ).p[1];
	}
	lpIcTwin_Destroy( t );
}

static int TestIworldRangeAnchors( void )
{
	double core[5], box3d[5];
	uint32_t saturations = 0, none = 0;
	Plate( false, core, &saturations );
	Plate( true, box3d, &none );
	printf( "  plate at e_r 4: %u saturations; heights against Box3D's:", saturations );
	for ( int k = 0; k < 5; ++k )
	{
		printf( " %+.2f mm", ( core[k] - box3d[k] ) * 1e3 );
		ENSURE_NEAR( core[k], box3d[k], 1e-3 );
	}
	printf( "\n" );
	ENSURE( saturations == 0 );
	return 0;
}

// §2's angular range: a 2 cm ball skidding into the ground at 300 m/s with friction 1 wants tens of thousands of
// rad/s; the change saturates at 2,048 rad/s a component and is counted, and the ball goes on, never through the ground
static int TestIworldRangeSpin( void )
{
	lpIcTwin* t = lpIcTwin_Ground( false, 20, 10.0 );
	lpIwBodyDef ball = lpIcBall( 0.02, -15.0, 0.5, 0, 1000 ); // on the ground for the 6 ticks watched
	ball.friction = 1.0;
	ball.v[0] = 300.0;
	ball.v[1] = -100.0;
	int b = lpIcTwin_Add( t, &ball );
	uint32_t saturations = 0;
	for ( int k = 0; k < 6; ++k )
	{
		lpIcTwin_Step( t );
		lpIcBodyRead r = lpIcTwin_Read( t, b );
		saturations += lpIw_GetStats( lpIcTwin_World( t ) ).saturations;
		ENSURE( fabs( r.w[0] ) <= 2048.0 && fabs( r.w[1] ) <= 2048.0 && fabs( r.w[2] ) <= 2048.0 );
		ENSURE( r.p[1] > 0.0 && fabs( r.v[0] ) <= 400.0 );
	}
	printf( "  the skidding ball's 6 ticks: %u saturations\n", saturations );
	ENSURE( saturations > 0 );
	lpIcTwin_Destroy( t );
	return 0;
}

// The toy's scenes on one runner (lab/gpu/toy/scene.c and accept.py's bars, §13): stack10 (ten 0.5 m cubes), ramp
// (25 degrees, boxes of friction 0.6 and 0.2), chip (10 x 2 x 10 cm at 10 m/s, spinning at 40 rad/s) and a drop (a
// given box on the ground, §5's range gauge). Each scene's measures in m[], the fastest rise of a dynamic body (its
// launch), the first tick every dynamic body is asleep and the tick from which they stay so (-1: awake at the end), and
// the core's hash
enum
{
	SC_STACK,
	SC_RAMP,
	SC_CHIP,
	SC_DROP
};

typedef struct SceneRun
{
	double m[4], rise;
	int first, asleep, caught; // caught: a drop's catch tick
	uint64_t hash;
	double w[240];		 // a drop's |w| a tick
	int ref[240];		 // its contact's reference a tick (lpIcTwin_Reference)
	bool tie[240];		 // the core's an exact tie
} SceneRun;

static const double scDown[3] = { -0.9063077870366499, -0.42261826174069944, 0.0 }; // down the ramp (literals: no libm)

static void SceneBuild( lpIcTwin* t, int scene, const lpIwBodyDef* drop )
{
	if ( scene == SC_STACK )
	{
		lpIcStack10( t );
		return;
	}
	lpIwBodyDef b = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
	lpIcTwin_Add( t, &b );
	for ( int i = 0; i < ( scene == SC_RAMP ? 3 : 1 ); ++i )
	{
		b = scene == SC_DROP ? *drop : lpIcBox( 0.25, 0.25, 0.25, 0, 0.25 + 0.5 * i, 0, 1000 );
		if ( scene == SC_RAMP ) // the ramp (body 1), then boxes 0.501 m above its face, 2.5 m up it, at z -0.8 and 0.8
		{
			double off = i == 0 ? 0.0 : 0.501, up = i == 0 ? 0.0 : 2.5, z = i == 0 ? 0.0 : i == 1 ? -0.8 : 0.8;
			b = lpIcBox( i == 0 ? 4.0 : 0.25, 0.25, i == 0 ? 2.0 : 0.25, -scDown[0] * up + scDown[1] * off,
						 2.0 - scDown[1] * up - scDown[0] * off, z, i == 0 ? 0.0 : 1000.0 );
			b.q[2] = 0.21643961393810288; // sin and cos of 12.5 degrees: 25 degrees about z
			b.q[3] = 0.9762960071199334;
			b.friction = i == 2 ? 0.2 : 0.6;
		}
		else if ( scene == SC_CHIP )
		{
			b = lpIcBox( 0.05, 0.01, 0.05, -3.0, 0.3, 0, 0.05 / ( 0.1 * 0.02 * 0.1 ) );
			b.v[0] = 6.0;
			b.v[1] = -8.0;
			b.w[2] = 40.0;
		}
		lpIcTwin_Add( t, &b );
	}
}

static double SceneAlong( lpIcBodyRead r, lpIcBodyRead r0 )
{
	return ( r.p[0] - r0.p[0] ) * scDown[0] + ( r.p[1] - r0.p[1] ) * scDown[1];
}

static SceneRun SceneRunOne( bool box3d, int scene, int ticks, lpIwDef d, const lpIwBodyDef* drop )
{
	lpIcTwin* t = lpIcTwin_Create( box3d, &d );
	SceneBuild( t, scene, drop );
	int top = scene == SC_STACK ? 10 : scene == SC_RAMP ? 2 : 1, bodies = top + ( scene == SC_RAMP );
	lpIcBodyRead r0 = lpIcTwin_Read( t, top ), r1 = lpIcTwin_Read( t, bodies ), r60 = r0, r600 = r0, r = r0;
	SceneRun o = { { scene == SC_CHIP ? 1e9 : 0.0, scene == SC_DROP ? -1.0 : 0.0, 0.0, 0.0 }, 0.0, -1, -1, 0, 0u };
	double low = 1e9, inner = drop ? fmin( drop->half[0], fmin( drop->half[1], drop->half[2] ) ) : 0.0;
	for ( int k = 1; k <= ticks; ++k )
	{
		lpIcTwin_Step( t );
		bool asleep = true;
		for ( int i = 1 + ( scene == SC_RAMP ); i <= bodies; ++i )
		{
			lpIcBodyRead b = lpIcTwin_Read( t, i );
			asleep = asleep && !b.awake;
			o.rise = fmax( o.rise, b.v[1] );
		}
		o.first = asleep && o.first < 0 ? k : o.first;
		o.asleep = asleep ? ( o.asleep < 0 ? k : o.asleep ) : -1;
		double vy = r.v[1];
		r = lpIcTwin_Read( t, top );
		r60 = k == 60 ? r : r60;
		r600 = k == 600 ? r : r600;
		double speed = sqrt( r.v[0] * r.v[0] + r.v[1] * r.v[1] + r.v[2] * r.v[2] );
		o.m[3] += scene == SC_STACK && k > ticks - 600 ? speed / 600.0 : 0.0; // stack10: the top's mean speed, last 10 s
		if ( scene == SC_DROP ) // the first apex (highest centre while first rising); |w| at the catch (the first tick
		{						// the fall slows) and every tick; swept: Box3D's isFast before the catch
			low = r.v[1] > 0.0 && low > 1.0 ? 1.0 : ( r.v[1] <= 0.0 && low == 1.0 ? 0.0 : low );
			o.m[0] = low == 1.0 ? fmax( o.m[0], r.p[1] ) : o.m[0];
			double wn = sqrt( r.w[0] * r.w[0] + r.w[1] * r.w[1] + r.w[2] * r.w[2] );
			o.caught = o.m[1] < 0.0 && k > 1 && r.v[1] > vy + 1e-3 ? k : o.caught;
			o.m[1] = o.caught == k ? wn : o.m[1];
			o.w[k - 1] = wn;
			o.ref[k - 1] = lpIcTwin_Reference( t, &o.tie[k - 1] );
			o.m[3] = o.m[1] < 0.0 && fabs( r.v[1] ) / d.hz > 0.5 * inner ? 1.0 : o.m[3];
		}
		o.m[2] = scene == SC_RAMP && k == 180 ? SceneAlong( lpIcTwin_Read( t, 3 ), r1 ) : o.m[2]; // the slider at 180
		o.m[0] = scene == SC_CHIP ? fmin( o.m[0], r.p[1] ) : o.m[0];							   // the chip's lowest
	}
	if ( scene == SC_STACK ) // the top's drift from tick 60 and from 600, and its yaw
	{
		o.m[0] = hypot( r.p[0] - r60.p[0], r.p[2] - r60.p[2] );
		o.m[1] = hypot( r.p[0] - r600.p[0], r.p[2] - r600.p[2] );
		o.m[2] = 2.0 * atan2( r.q[1], r.q[3] ) * 57.29577951308232; // output only
	}
	o.m[0] = scene == SC_RAMP ? SceneAlong( r, r0 ) : o.m[0]; // the holding box's travel, and its creep after tick 60
	o.m[1] = scene == SC_RAMP ? SceneAlong( r, r60 ) : o.m[1];
	o.m[1] = scene == SC_CHIP ? r.p[1] : o.m[1]; // the chip's last centre
	o.hash = box3d ? 0u : lpIw_Hash( lpIcTwin_World( t ) );
	lpIcTwin_Destroy( t );
	return o;
}

// accept.py's bars on the core against Box3D's run of the same scene: stack10 without sleep (the top's drift from
// tick 60 and from 600 at most max(2 x Box3D's, 2 mm), yaw at most 0.5 degrees, mean speed at most max(3 x Box3D's,
// 1 mm/s)) and with it (asleep by 1.5 x Box3D's tick and staying), the same hash at 1 and 8 workers; the ramp's 0.6
// box holds (travel 10 mm, creep 1 mm), its 0.2 box within 2% of Box3D's slide; the chip above the ground, asleep and
// staying. Settling without carry, printed: stack10's sleep tick and drifts
static int TestIworldScenes( void )
{
	static const char* names[4] = { "stack10, sleep off", "stack10", "ramp", "chip" };
	static const int scenes[4] = { SC_STACK, SC_STACK, SC_RAMP, SC_CHIP }, ticks[4] = { 3600, 3600, 600, 600 };
	SceneRun o[2][4];
	for ( int k = 0; k < 8; ++k )
	{
		lpIwDef d = lpIw_DefaultDef();
		d.sleep = k % 4 != 0;
		SceneRun* r = &o[k / 4][k % 4];
		*r = SceneRunOne( k < 4, scenes[k % 4], ticks[k % 4], d, NULL );
		printf( "  %-5s %-18s %.6g %.6g %.6g %.6g, rise %.4f m/s, asleep from %d (first %d)\n", k < 4 ? "Box3D" : "core",
				names[k % 4], r->m[0], r->m[1], r->m[2], r->m[3], r->rise, r->asleep, r->first );
	}
	SceneRun *x = o[0], *c = o[1];
	ENSURE( c[0].m[0] <= fmax( 2.0 * x[0].m[0], 2e-3 ) && c[0].m[1] <= fmax( 2.0 * x[0].m[1], 2e-3 ) );
	ENSURE( fabs( c[0].m[2] ) <= 0.5 && c[0].m[3] <= fmax( 3.0 * x[0].m[3], 1e-3 ) );
	ENSURE( c[1].asleep > 0 && c[1].asleep == c[1].first && c[1].asleep <= 1.5 * x[1].asleep );
	ENSURE( fabs( c[2].m[0] ) <= 0.01 && fabs( c[2].m[1] ) <= 1e-3 && fabs( c[2].m[2] - x[2].m[2] ) <= 0.02 * x[2].m[2] );
	ENSURE( c[3].m[0] > 0.0 && c[3].m[1] > 0.005 && c[3].asleep > 0 && c[3].asleep == c[3].first );
	lpIwDef d = lpIw_DefaultDef();
	d.pool = lpTaskPool_Create( 8 );
	SceneRun w8 = SceneRunOne( false, SC_STACK, 3600, d, NULL );
	lpTaskPool_Destroy( d.pool );
	d.pool = NULL;
	d.carry = false;
	SceneRun on = SceneRunOne( false, SC_STACK, 3600, d, NULL );
	d.sleep = false;
	SceneRun off = SceneRunOne( false, SC_STACK, 3600, d, NULL );
	printf( "  core  stack10 at 8 workers: hash %s; without carry: asleep from %d, drift %.6g / %.6g\n",
			w8.hash == c[1].hash ? "the same" : "DIFFERS", on.asleep, off.m[0], off.m[1] );
	ENSURE( w8.hash == c[1].hash );
	return 0;
}

// A quaternion turn of a vector, and a turn of h / 2 radians about axis e as a quaternion (x, y, z, s); h within
// 1e-5, its sine h to 1e-16 (no libm)
static void DropTurn( const double q[4], const double v[3], double out[3] )
{
	double t[3] = { 2 * ( q[1] * v[2] - q[2] * v[1] ), 2 * ( q[2] * v[0] - q[0] * v[2] ),
					2 * ( q[0] * v[1] - q[1] * v[0] ) };
	out[0] = v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1];
	out[1] = v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2];
	out[2] = v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0];
}

// The corpus's 18 jitters (§4) on the dropped body's start: j < 6 moves it 1e-5 m along an axis either way, 6-11 turns
// it 1e-5 rad about an axis of its centre, 12-17 about the ground's centre the other way (the ground turned)
static lpIwBodyDef DropJitter( lpIwBodyDef b, int j )
{
	if ( j < 6 )
	{
		b.p[j / 2] += j & 1 ? -1e-5 : 1e-5;
		return b;
	}
	double h = ( ( j & 1 ) != ( j >= 12 ) ? -5e-6 : 5e-6 ), t[4] = { 0.0, 0.0, 0.0, sqrt( 1.0 - h * h ) }, q[4], d[3];
	t[( j / 2 ) % 3] = h;
	q[0] = t[3] * b.q[0] + t[0] * b.q[3] + t[1] * b.q[2] - t[2] * b.q[1];
	q[1] = t[3] * b.q[1] - t[0] * b.q[2] + t[1] * b.q[3] + t[2] * b.q[0];
	q[2] = t[3] * b.q[2] + t[0] * b.q[1] - t[1] * b.q[0] + t[2] * b.q[3];
	q[3] = t[3] * b.q[3] - t[0] * b.q[0] - t[1] * b.q[1] - t[2] * b.q[2];
	memcpy( b.q, q, sizeof( q ) );
	if ( j >= 12 )
	{
		double r[3] = { b.p[0], b.p[1] + 0.5, b.p[2] };
		DropTurn( t, r, d );
		b.p[0] = d[0];
		b.p[1] = d[1] - 0.5;
		b.p[2] = d[2];
	}
	return b;
}

// The largest |w| of a run from release to the later catch's next tick
static double DropLargest( const SceneRun* r, int caught )
{
	double most = 0.0;
	for ( int t = 0; t <= caught && t < 240; ++t )
	{
		most = fmax( most, r->w[t] );
	}
	return most;
}

// §5's range gauge, its gated part: a cube, slab and column (half extents 0.25, 0.5 x 0.1 x 0.5, 0.1 x 0.5 x 0.1)
// dropped flat from 3 to 30 cm by 1 cm and from 0.4, 0.8 and 1.75 m at restitution 0, 0.1 and 0.5, like with like:
// recycling off in both engines (pairs are born on other ticks than Box3D's enlarged boxes make them, which shifts
// recycling's phase: §14) and the core's push at Box3D's contact speed, 3 m/s (its 1 m/s cap is its own departure,
// measured in §4). On every row Box3D does not sweep (2c's): |w| at the catch within 0.02 rad/s (a fifth of the spin
// bars' 0.1 floor), and the largest |w| from release to the later catch's next tick, the same ticks in both, no more
// than Box3D's + 0.02 (after a near-zero hop the box lands again, on the tick's phase); the first apex within 1e-3 m
// at restitution 0.5 (below it the "apex" ends on vy's sign at 1e-6 m/s: printed, not gated). A tie row (§5): on some
// tick of that window the contact's reference (face A, face B or the edge) differs from Box3D's and the core's
// choice was an exact tie, where Box3D's is one sample of its float rounding: its bars are taken over Box3D's base run
// and its 18 jitters (§4's), the largest |w| no more than the largest of the 19 + 0.02, the catch and the apex within
// the 19's range widened alike. A reference that differs without an exact tie fails; the swept rows' trajectories part
// before, so they are not checked
static int TestIworldDrops( void )
{
	static const double half[3][3] = { { 0.25, 0.25, 0.25 }, { 0.5, 0.1, 0.5 }, { 0.1, 0.5, 0.1 } };
	lpIwDef d = lpIw_DefaultDef();
	d.recycle = false;
	d.pushSpeed = 3.0;
	int rows = 0, apart[4] = { 0, 0, 0, 0 }, marked = 0, untied = 0, rescued = 0, others = 0, skipped = 0;
	double bias = 0.0;
	for ( int k = 0; k < 279; ++k )
	{
		int s = k / 93, h = k % 31, e = k / 31 % 3;
		lpIwBodyDef b = lpIcBox( half[s][0], half[s][1], half[s][2], 0, half[s][1], 0, 1000 );
		b.p[1] += h < 28 ? ( h + 3 ) / 100.0 : h == 28 ? 0.4 : h == 29 ? 0.8 : 1.75;
		b.restitution = e == 2 ? 0.5 : e == 1 ? 0.1 : 0.0;
		static SceneRun x, c, xj;
		x = SceneRunOne( true, SC_DROP, 240, d, &b );
		c = SceneRunOne( false, SC_DROP, 240, d, &b );
		int window = x.caught > c.caught ? x.caught : c.caught;
		bool tie = false, gated = x.m[3] == 0.0;
		for ( int t = 0; gated && t <= window && t < 240; ++t )
		{
			bool differs = x.ref[t] != 0 && c.ref[t] != 0 && x.ref[t] != c.ref[t];
			tie = tie || ( differs && c.tie[t] );
			untied += differs && !c.tie[t] ? 1 : 0;
		}
		double wc = DropLargest( &c, window ), wx = DropLargest( &x, window );
		double lo[2] = { x.m[0], x.m[1] }, hi[2] = { x.m[0], x.m[1] }, most = wx;
		for ( int j = 0; tie && j < 18; ++j )
		{
			lpIwBodyDef bj = DropJitter( b, j );
			xj = SceneRunOne( true, SC_DROP, 240, d, &bj );
			int wj = xj.caught > c.caught ? xj.caught : c.caught;
			most = fmax( most, DropLargest( &xj, wj ) );
			for ( int i = 0; i < 2; ++i )
			{
				lo[i] = fmin( lo[i], xj.m[i] );
				hi[i] = fmax( hi[i], xj.m[i] );
			}
			printf( "%s%.4f%s", j == 0 ? "  a tie row's 19 Box3D runs, largest |w|: " : "", DropLargest( &xj, wj ),
					j == 17 ? "\n" : ", " );
		}
		marked += tie ? 1 : 0;
		others += tie && s != 1 ? 1 : 0;
		skipped += gated ? 0 : 1;
		rescued += gated && wc > wx + 0.02 && wc <= most + 0.02 ? 1 : 0;
		if ( tie )
		{
			printf( "  tie row %d (%s, %d cm, e %.1f): largest |w| core %.4f, Box3D %.4f (the 19's largest %.4f)\n", k,
					s == 0 ? "cube" : s == 1 ? "slab" : "column", h + 3, b.restitution, wc, wx, most );
		}
		rows += gated ? 1 : 0;
		bias += gated ? c.m[1] - x.m[1] : 0.0;
		apart[e == 2 ? 0 : 3] += gated && ( c.m[0] < lo[0] - 1e-3 || c.m[0] > hi[0] + 1e-3 ) ? 1 : 0;
		apart[1] += gated && ( c.m[1] < lo[1] - 0.02 || c.m[1] > hi[1] + 0.02 ) ? 1 : 0;
		apart[2] += gated && wc > most + 0.02 ? 1 : 0;
	}
	printf( "  drops, recycling off, push 3 m/s: %d rows (%d swept: 2c's, not checked for ties), %d tie rows (%d not the "
			"slab's), %d rescued by the tie bar, %d ticks a reference differs untied; off by more: apex at e 0.5 %d "
			"(below it %d, not gated), catch %d, largest |w| to the catch %d; catch's mean difference %+.5f rad/s\n",
			rows, skipped, marked, others, rescued, untied, apart[0], apart[3], apart[1], apart[2], bias / rows );
	ENSURE( rows == 267 && untied == 0 && apart[0] == 0 && apart[1] == 0 && apart[2] == 0 );
	ENSURE( rescued <= 1 && others == 0 ); // the lead's tripwires (§5): a second rescued row or another shape's tie
	return 0;
}

// The tie flag (§5) lives as long as its cache entry: a slab laid flat on the ground ties face A with face B (the
// core takes B). Lifted at 0.6 m/s and turned at 0.3 rad/s, its kept cache (within the slop of the cache's
// separation) stays a tie; once its edge is past the slop, the fresh choice, face A and no tie, clears the flag
static int TestIworldTieFlag( void )
{
	lpIwDef d = lpIw_DefaultDef();
	d.recycle = false;
	lpIcTwin* t = lpIcTwin_Create( false, &d );
	lpIwBodyDef g = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 ), b = lpIcBox( 0.5, 0.1, 0.5, 0, 0.101, 0, 1000 );
	lpIcTwin_Add( t, &g );
	lpIcTwin_Add( t, &b );
	int ref[4];
	bool tie[4];
	for ( int k = 0; k < 4; ++k )
	{
		lpIcTwin_Step( t );
		ref[k] = lpIcTwin_Reference( t, &tie[k] );
		if ( k == 0 )
		{
			lpIcTwin_SetVelocity( t, 1, ( double[3] ){ 0, 0.6, 0 }, ( double[3] ){ 0.3, 0, 0 } );
		}
	}
	printf( "  tie flag: reference (tie) a tick: %d (%d), %d (%d), %d (%d), %d (%d)\n", ref[0], tie[0], ref[1], tie[1],
			ref[2], tie[2], ref[3], tie[3] );
	lpIcTwin_Destroy( t );
	ENSURE( ref[0] == 3 && tie[0] && ref[1] == 3 && tie[1] && ref[3] == 2 && !tie[3] );
	return 0;
}

// Ghost edges (§4): a 0.8 x 0.6 x 1.2 m crate pushed along z over ground of two static slabs (60 m square, end to end,
// the seam at z = 0) goes as over one slab: S15's slides (3 and 8 m/s, flat, pitched 3 degrees, yawed 20; 24 starts
// from 0.7 m short of the seam). Again with the scene turned 30 degrees about y. Without the patches the seam catches
// crates (the control). A step (the far slab 10 cm higher) covers only part of its face: the crate stops at its wall
static lpIwShapeDef Part( double hx, double hy, double hz, double x, double y, double z, double density, double f )
{
	lpIwShapeDef s = { { hx, hy, hz }, { x, y, z }, { 0, 0, 0, 1 }, density, f, 0.0 };
	return s;
}

typedef struct GhostSlide
{
	double along, aside, hop, y;
	int patches;
} GhostSlide;

static void Turn( bool turned, double sign, const double* v, double* out ) // 30 degrees about y (sign -1: back)
{
	double c = turned ? 0.86602540378444 : 1.0, s = turned ? 0.5 * sign : 0.0, x = v[0], z = v[2];
	out[0] = c * x + s * z, out[1] = v[1], out[2] = c * z - s * x;
}

static bool ghostHull; // the crate a hull of its corners (2e: a seam's manifolds merged)
static GhostSlide GhostSlideRun( int layout, bool ghosts, bool turned, double speed, const double* q, double lead )
{
	lpIwDef d = lpIw_DefaultDef();
	d.ghosts = ghosts;
	lpIWorld* w = lpIw_Create( &d );
	const double qt[4] = { 0.0, turned ? 0.25881904510252 : 0.0, 0.0, turned ? 0.96592582628907 : 1.0 };
	lpIwShapeDef slabs[2] = { Part( 30, 0.5, 30, 0, 0, -30, 0, 0.6 ), Part( 30, 0.5, 30, 0, 0, 30, 0, 0.6 ) };
	for ( int k = 0; k < ( layout == 1 || layout == 3 ? 1 : 2 ); ++k ) // 0: the seam, 1: one slab, 2: the step, 3:
	{																	// the seam in one compound
		lpIwBodyDef g = lpIw_DefaultBodyDef();
		double half[3] = { 30.0, 0.5, layout == 1 ? 60.0 : 30.0 };
		double p[3] = { 0.0, layout == 2 && k == 0 ? -0.6 : -0.5, layout % 2 ? 0.0 : ( k == 0 ? -30.0 : 30.0 ) };
		memcpy( g.half, half, sizeof( half ) );
		Turn( turned, 1.0, p, g.p );
		memcpy( g.q, qt, sizeof( qt ) );
		g.shapes = layout == 3 ? slabs : NULL, g.shapeCount = layout == 3 ? 2 : 0;
		lpIw_AddBody( w, &g );
	}
	lpIwBodyDef c = lpIw_DefaultBodyDef();
	c.dynamic = true;
	c.half[0] = 0.4, c.half[1] = 0.3, c.half[2] = 0.6;
	c.density = 600.0;
	double p[3] = { -6.0, ( layout == 2 ? 0.2 : 0.3 ) + ( q[0] != 0.0 ? 0.018 : 0.002 ), -lead }, v[3] = { 0, 0, speed };
	Turn( turned, 1.0, p, c.p );
	Turn( turned, 1.0, v, c.v );
	c.q[0] = qt[3] * q[0] + qt[1] * q[2], c.q[1] = qt[3] * q[1] + qt[1] * q[3];
	c.q[2] = qt[3] * q[2] - qt[1] * q[0], c.q[3] = qt[3] * q[3] - qt[1] * q[1];
	lpIcHull hull;
	c = ghostHull ? lpIcRock( c, &hull, -1 ) : c;
	int b = lpIw_AddBody( w, &c );
	GhostSlide r = { 0 };
	for ( int tick = 0; tick < 300; ++tick )
	{
		lpIw_Step( w );
		double u[3], o[3];
		lpIw_GetVelocity( w, b, u, o );
		r.hop = tick > 3 ? fmax( r.hop, u[1] ) : r.hop;
	}
	double x[3], back[3];
	lpIw_GetPosition( w, b, x );
	Turn( turned, -1.0, x, back );
	r.along = back[2] + lead, r.aside = back[0] + 6.0, r.y = back[1];
	r.patches = lpIw_GetStats( w ).ghostPatches;
	lpIw_Destroy( w );
	return r;
}

static int TestIworldGhostEdges( void )
{
	// speed, sin and cos of half the pitch and the yaw (pitch 3 or -3 degrees about x, yaw 20 about y)
	const double kinds[8][5] = { { 3, 0, 1, 0, 1 },
								 { 3, 0.02617694830787, 0.99965732497556, 0, 1 },
								 { 3, 0, 1, 0.17364817766693, 0.98480775301221 },
								 { 8, 0, 1, 0, 1 },
								 { 8, 0.02617694830787, 0.99965732497556, 0, 1 },
								 { 8, -0.02617694830787, 0.99965732497556, 0, 1 },
								 { 8, 0, 1, 0.17364817766693, 0.98480775301221 },
								 { 8, 0.02617694830787, 0.99965732497556, 0.17364817766693, 0.98480775301221 } };
	double along = 0.0, aside = 0.0, hop = 0.0, turnedAlong = 0.0, turnedAside = 0.0, turnedHop = 0.0;
	int caught = 0, patches = 0, turnedPatches = 0, compoundPatches = 0;
	double compound[3] = { 0.0, 0.0, 0.0 }, hull[3] = { 0.0, 0.0, 0.0 };
	for ( int i = 0; i < 8; ++i )
	{
		const double* k = kinds[i];
		double q[4] = { k[4] * k[1], k[3] * k[2], -k[3] * k[1], k[4] * k[2] }; // the yaw after the pitch
		for ( int r = 0; r < 24; ++r )
		{
			double lead = 0.7 + ( k[0] < 5.0 ? 0.55 : 4.0 ) * ( r + 0.37 ) / 24.0;
			bool turned = r % 4 == 0; // a quarter of the starts turned too
			GhostSlide one = GhostSlideRun( 1, true, false, k[0], q, lead );
			GhostSlide two = GhostSlideRun( 0, true, false, k[0], q, lead );
			GhostSlide off = GhostSlideRun( 0, false, false, k[0], q, lead );
			ghostHull = true; // the hull crate (HullOf's numbering), a quarter turned
			GhostSlide hOne = GhostSlideRun( 1, true, turned, k[0], q, lead );
			GhostSlide hTwo = GhostSlideRun( 0, true, turned, k[0], q, lead );
			ghostHull = false;
			hull[0] = fmax( hull[0], fabs( hTwo.along - hOne.along ) ), hull[2] = fmax( hull[2], fabs( hTwo.hop - hOne.hop ) );
			hull[1] = fmax( hull[1], fabs( hTwo.aside - hOne.aside ) );
			GhostSlide one3 = GhostSlideRun( 3, true, r % 4 == 1, k[0], q, lead ); // the compound, a quarter turned
			GhostSlide ref3 = r % 4 == 1 ? GhostSlideRun( 1, true, true, k[0], q, lead ) : one;
			compound[0] = fmax( compound[0], fabs( one3.along - ref3.along ) ), compoundPatches = one3.patches;
			compound[1] = fmax( compound[1], fabs( one3.aside - ref3.aside ) );
			compound[2] = fmax( compound[2], fabs( one3.hop - ref3.hop ) );
			along = fmax( along, fabs( two.along - one.along ) ), aside = fmax( aside, fabs( two.aside - one.aside ) );
			hop = fmax( hop, fabs( two.hop - one.hop ) ), patches = two.patches;
			caught += fabs( off.along - one.along ) > 0.25 || off.hop - one.hop > 0.25;
			if ( turned )
			{
				GhostSlide tOne = GhostSlideRun( 1, true, true, k[0], q, lead );
				GhostSlide tTwo = GhostSlideRun( 0, true, true, k[0], q, lead );
				turnedAlong = fmax( turnedAlong, fabs( tTwo.along - tOne.along ) );
				turnedAside = fmax( turnedAside, fabs( tTwo.aside - tOne.aside ) );
				turnedHop = fmax( turnedHop, fabs( tTwo.hop - tOne.hop ) ), turnedPatches = tTwo.patches;
			}
		}
	}
	const double flat[4] = { 0, 0, 0, 1 };
	GhostSlide step = GhostSlideRun( 2, true, false, 3.0, flat, 0.7 );
	printf( "  seam against one slab, 192 slides: along %.4f m, aside %.4f m, hop %.4f m/s (%d patches); without the "
			"patches %d caught\n",
			along, aside, hop, patches, caught );
	printf( "  turned 30 degrees, 48 slides: along %.4f m, aside %.4f m, hop %.4f m/s (%d patches)\n", turnedAlong,
			turnedAside, turnedHop, turnedPatches );
	printf( "  the seam in one compound (its two children), 192 slides: along %.4f m, aside %.4f m, hop %.4f m/s (%d "
			"patches)\n",
			compound[0], compound[1], compound[2], compoundPatches );
	printf( "  the hull crate, 192 slides (48 turned): along %.4f m, aside %.4f m, hop %.4f m/s\n", hull[0], hull[1],
			hull[2] );
	printf( "  the step: the crate's front at z %+.4f m, its centre at y %.4f (%d patches)\n", step.along - 0.7 + 0.6,
			step.y, step.patches );
	ENSURE( patches == 2 && turnedPatches == 2 && step.patches == 2 && caught > 0 && compoundPatches == 2 );
	ENSURE( compound[0] < 0.02 && compound[1] < 0.05 && compound[2] < 0.2 );
	ENSURE( hull[0] < 0.02 && hull[1] < 0.05 && hull[2] < 0.2 );
	ENSURE( along < 0.02 && aside < 0.05 && hop < 0.2 && turnedAlong < 0.02 && turnedAside < 0.05 && turnedHop < 0.2 );
	ENSURE( step.along - 0.7 + 0.6 < 0.005 && step.along - 0.7 + 0.6 > -0.05 && fabs( step.y - 0.2 ) < 0.01 );
	return 0;
}

// Compounds (2c): a T of three boxes (one turned, one denser) dropped from seven tilts onto the ground comes to rest
// on the face Box3D's does, at its height (no spin: the core has no gyroscopic term yet, §14). A body of two halves of
// friction 0.1 and 1 slides to a stop between the bodies of either alone, near Box3D's; and §2's ranges, within 1 mm
// of Box3D's with no saturation: the centre near one end (a 60 m beam with a heavy block at one end, 28 m off its
// middle) and the lopsided compound (blocks of 10 t and 10 kg 250 m apart, its lever masses 1,000 inverse masses)
static void CompoundRun( bool box3d, const lpIwBodyDef* b, double half, int ticks, double* out )
{
	lpIcTwin* t = lpIcTwin_Ground( box3d, half, 10.0 );
	int i = lpIcTwin_Add( t, b );
	uint32_t saturations = 0;
	for ( int k = 0; k < ticks; ++k )
	{
		lpIcTwin_Step( t );
		saturations += box3d ? 0u : lpIw_GetStats( lpIcTwin_World( t ) ).saturations;
	}
	lpIcBodyRead r = lpIcTwin_Read( t, i );
	const double* q = r.q;
	double up = 1.0 - 2.0 * ( q[0] * q[0] + q[2] * q[2] ); // the body's y axis, its world y
	double out5[5] = { r.p[1], up, r.p[2], lpIcTwin_Mass( t, i ), (double)saturations };
	memcpy( out, out5, sizeof( out5 ) );
	lpIcTwin_Destroy( t );
}

static int TestIworldCompounds( void )
{
	lpIwShapeDef T[3] = { Part( 0.5, 0.1, 0.1, 0.4, 0, 0, 1000, 0.6 ), Part( 0.1, 0.4, 0.1, 0, 0.5, 0, 1000, 0.6 ),
						  Part( 0.1, 0.1, 0.3, 0, 0, 0.4, 2000, 0.6 ) };
	const double tilts[7][2] = { { 0.14943813, 0.98877108 }, { 0.38941834, 0.92106099 }, { 0.56464247, 0.82533561 },
								 { 0.84147098, 0.54030231 }, { -0.24740396, 0.96891242 }, { -0.47942554, 0.87758256 },
								 { 0.96355819, 0.26749883 } }; // sin and cos of half of 0.3, 0.8, 1.2, 2, -0.5, -1, 2.6
	double height = 0.0, up = 0.0, core[5], box3d[5];
	for ( int k = 0; k < 7; ++k )
	{
		lpIwBodyDef b = lpIcBox( 0, 0, 0, 0, 1.5, 0, 1000 );
		b.shapes = T, b.shapeCount = 3, b.q[2] = tilts[k][0], b.q[3] = tilts[k][1];
		CompoundRun( false, &b, 10, 360, core );
		CompoundRun( true, &b, 10, 360, box3d );
		height = fmax( height, fabs( core[0] - box3d[0] ) ), up = fmax( up, fabs( core[1] - box3d[1] ) );
		ENSURE( fabs( core[3] - box3d[3] ) < 1e-9 * box3d[3] && core[4] == 0.0 );
	}
	printf( "  the T from 7 tilts against Box3D: height %.2f mm, up %.4f\n", height * 1e3, up );
	ENSURE( height < 1e-3 && up < 0.02 );
	const double f[4][2] = { { 0.1, 1.0 }, { 1.0, 0.1 }, { 0.1, 0.1 }, { 1.0, 1.0 } };
	double stop[4][2];
	for ( int k = 0; k < 4; ++k )
	{
		lpIwShapeDef M[2] = { Part( 0.3, 0.2, 0.5, -0.3, 0, 0, 1000, f[k][0] ),
							  Part( 0.3, 0.2, 0.5, 0.3, 0, 0, 1000, f[k][1] ) };
		lpIwBodyDef b = lpIcBox( 0, 0, 0, 0, 0.2005, -5, 1000 );
		b.shapes = M, b.shapeCount = 2, b.v[2] = 6.0;
		CompoundRun( false, &b, 20, 150, core );
		CompoundRun( true, &b, 20, 150, box3d );
		stop[k][0] = core[2] + 5.0, stop[k][1] = box3d[2] + 5.0;
	}
	printf( "  two materials slide %.3f and %.3f m (Box3D %.3f and %.3f), 0.1 alone %.3f, 1 alone %.3f\n", stop[0][0],
			stop[1][0], stop[0][1], stop[1][1], stop[2][0], stop[3][0] );
	for ( int k = 0; k < 2; ++k )
	{
		ENSURE( fabs( stop[k][0] - stop[k][1] ) < 0.05 * stop[k][1] );
		ENSURE( stop[k][0] < 0.8 * stop[2][0] && stop[k][0] > 1.2 * stop[3][0] );
	}
	lpIwShapeDef E[2][2] = { { Part( 30, 0.2, 0.2, 0, 0, 0, 100, 0.6 ), Part( 0.5, 0.5, 0.5, -29.5, 0.3, 0, 2e4, 0.6 ) },
							 { Part( 0.5, 0.5, 0.5, -125, 0, 0, 1e4, 0.6 ), Part( 0.5, 0.5, 0.5, 125, 0, 0, 10, 0.6 ) } };
	for ( int k = 0; k < 2; ++k )
	{
		lpIwBodyDef b = lpIcBox( 0, 0, 0, 0, 1.0, 0, 1000 );
		b.shapes = E[k], b.shapeCount = 2, b.q[2] = k ? 0.002 : 0.01, b.q[3] = k ? 0.999998 : 0.99995;
		CompoundRun( false, &b, k ? 300 : 100, 600, core );
		CompoundRun( true, &b, k ? 300 : 100, 600, box3d );
		printf( "  %s: %+.3f mm against Box3D (%+.3f along z), %.0f saturations\n",
				k ? "the lopsided compound" : "the centre near one end", ( core[0] - box3d[0] ) * 1e3,
				( core[2] - box3d[2] ) * 1e3, core[4] );
		ENSURE( fabs( core[0] - box3d[0] ) < 1e-3 && fabs( core[2] - box3d[2] ) < 1e-3 && core[4] == 0.0 );
		ENSURE( fabs( core[1] - box3d[1] ) < 1e-3 );
	}
	return 0;
}

// The gyroscopic term (3a), the core alone against Box3D's 19-run ranges (the step-3 harness: graveyard 2ffa23a,
// research/2026-12-03-m12-step3-harness): a free L spun (3, 1, 5) rad/s ends its 2 s within them +-0.02 rad/s; a slab
// spun near its middle axis flips at 109 +-3 and in [319, 367] in 6 s (Box3D's and its doubles port's flips +-3: the
// bar rewritten after 3a's stop); an L dropped spinning rests on Box3D's face at the five tilts where its 19 agree; a
// needle at fracture's worst inertia ratio (0.00096) spun about a skew axis: 0 saturations, KE at most 1.01 KE0
static int TestIworldGyro( void )
{
	static lpIwShapeDef L[2], slab[1];
	L[0] = Part( 0.5, 0.1, 0.1, 0.4, 0, 0, 1000, 0.6 ), L[1] = Part( 0.1, 0.4, 0.1, 0, 0.5, 0, 1000, 0.6 );
	slab[0] = Part( 0.5, 0.05, 0.25, 0, 0, 0, 1000, 0.6 );
	const double lo[3] = { 2.25489998, 2.65549588, 4.71894598 }, hi[3] = { 2.25504994, 2.65564919, 4.71907997 };
	const double tilt[5][2] = { { 0.1494381324735992, 0.9887710779360422 }, { 0.6627611100760318, 0.7488308961112556 },
								{ 0.7931719810673948, 0.6089977080824067 }, { 0.8945842339892308, 0.446899371556843 },
								{ 0.9632902048540989, 0.2684622529000085 } }; // 0.300, 1.449, 1.832, 2.215, 2.598 about x
	const double needle[4] = { 0.0916432938695913, 0.1832865877391826, 0.2749298816087739, 0.9393727128473789 };
	for ( int run = 0; run < 8; ++run ) // 0 the L, 1 the slab, 2-6 the drops (-z +z +z +z -z up), 7 the needle
	{
		bool drop = run >= 2 && run <= 6;
		lpIcTwin* t = lpIcTwin_Ground( false, 10, drop ? 10 : 0 );
		lpIwBodyDef b = lpIcBox( 0.15, 0.15 * 0.021914, 0.15 * 0.021914, 0, drop ? 2 : 20, 0, 1000 );
		b.shapes = run == 1 ? slab : L, b.shapeCount = run == 7 ? 0 : run == 1 ? 1 : 2, b.v[0] = drop ? 1 : 0;
		b.w[0] = drop ? 2 : run == 1 ? 0.01 : 3, b.w[1] = drop ? 0.5 : run == 1 ? 0.01 : 1, b.w[2] = drop ? 4 : 5;
		b.q[0] = drop ? tilt[run - 2][0] : 0, b.q[3] = drop ? tilt[run - 2][1] : 1;
		run == 7 ? (void)memcpy( b.q, needle, sizeof( b.q ) ) : (void)0; // 0.7 rad about (1, 2, 3)
		int i = lpIcTwin_Add( t, &b ), flips[4] = { 0 }, n = 0, ticks = drop ? 300 : run == 1 ? 360 : 120;
		double ke0 = lpIcTwin_Energy( t ), keMax = ke0, last = 1.0, z[3] = { 0, 0, 1 }, u[3];
		lpIcBodyRead r;
		for ( int k = 0; k < ticks; ++k, keMax = fmax( keMax, lpIcTwin_Energy( t ) ) )
		{
			lpIcTwin_Step( t );
			r = lpIcTwin_Read( t, i );
			DropTurn( r.q, z, u ); // the body's z, and w along it
			double wz = r.w[0] * u[0] + r.w[1] * u[1] + r.w[2] * u[2];
			n < 4 && wz * last < 0.0 ? flips[n++] = k + 1 : 0;
			last = wz != 0.0 ? wz : last;
		}
		uint64_t saturations = lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal;
		printf( "  run %d: flips %d %d, z up %+.3f, KE x%.6f\n", run, flips[0], flips[1], u[1], keMax / ke0 );
		bool in = r.w[0] >= lo[0] - 0.02 && r.w[0] <= hi[0] + 0.02 && r.w[1] >= lo[1] - 0.02 && r.w[1] <= hi[1] + 0.02;
		ENSURE( run != 0 || ( in && r.w[2] >= lo[2] - 0.02 && r.w[2] <= hi[2] + 0.02 ) );
		ENSURE( run != 1 || ( n == 2 && abs( flips[0] - 109 ) <= 3 && flips[1] >= 319 && flips[1] <= 367 ) );
		ENSURE( !drop || u[1] * ( run == 2 || run == 6 ? -1 : 1 ) > 0.99 );
		ENSURE( run != 7 || ( keMax <= 1.01 * ke0 && saturations == 0 ) );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// w held to the rotations' contract before the gyroscopic step turns it (lpkGuardW): a box turned 0.7 rad about
// (1, 2, 3), weightless, spun at the format's edge (2,048 rad/s on each axis: past |w| <= 2^30 in Q11.20, where the
// turn overflowed int32) is clamped and counted, then capped as Box3D caps it; spun at 500 rad/s it is not touched
static int TestIworldGuardW( void )
{
	const double needle[4] = { 0.0916432938695913, 0.1832865877391826, 0.2749298816087739, 0.9393727128473789 };
	for ( int edge = 0; edge < 2; ++edge )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 0 );
		lpIwBodyDef b = lpIcBox( 0.2, 0.2, 0.2, 0, 5, 0, 1000 );
		memcpy( b.q, needle, sizeof( b.q ) );
		int i = lpIcTwin_Add( t, &b );
		const double v[3] = { 0, 0, 0 }, w[3] = { edge ? 2048 : 500, edge ? -2048 : -500, edge ? 2048 : 500 };
		lpIcTwin_SetVelocity( t, i, v, w );
		lpIcTwin_Step( t );
		uint32_t saturations = lpIw_GetStats( lpIcTwin_World( t ) ).saturations;
		lpIcBodyRead r = lpIcTwin_Read( t, i );
		double speed = sqrt( r.w[0] * r.w[0] + r.w[1] * r.w[1] + r.w[2] * r.w[2] );
		printf( "  spun at %s rad/s: %u saturations, %.1f rad/s after the step\n", edge ? "2,048" : "500", saturations,
				speed );
		ENSURE( edge ? saturations == 1 : saturations == 0 );
		ENSURE( speed < 47.2 ); // Box3D's cap: 0.25 pi a step (47.1 rad/s)
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// The joints' host (3b's first commit, no joint solved yet): two overlapping boxes joined never collide, a joint is a
// row of the tick, joined bodies share an island (a sleeper wakes with its partner), a body with 20 welds overflows the
// colours into the remainder (its gathers run)
static int TestIworldJointHost( void )
{
	int rows[2] = { 0 };
	for ( int joined = 0; joined < 2; ++joined )
	{
		lpIwDef d = lpIw_DefaultDef();
		lpIWorld* w = lpIw_Create( &d );
		lpIwBodyDef g = lpIcBox( 5, 0.5, 5, 0, -0.5, 0, 0 ), a = lpIcBox( 0.5, 0.5, 0.5, 0, 0.5, 0, 1000 );
		lpIwBodyDef b = lpIcBox( 0.5, 0.5, 0.5, 0.9, 0.5, 0, 1000 );
		lpIw_AddBody( w, &g );
		lpIwJointDef jd = lpIw_DefaultJointDef();
		jd.bodyA = lpIw_AddBody( w, &a ), jd.bodyB = lpIw_AddBody( w, &b );
		int k = joined ? lpIw_AddJoint( w, &jd ) : -1;
		lpIw_Step( w );
		rows[joined] = lpIw_GetStats( w ).rows;
		ENSURE( lpIw_GetStats( w ).joints == joined );
		for ( int tick = 0; joined && tick < 300 && lpIw_IsAwake( w, 1 ); ++tick )
		{
			lpIw_Step( w );
		}
		ENSURE( !joined || ( !lpIw_IsAwake( w, 1 ) && !lpIw_IsAwake( w, 2 ) ) );
		const double up[3] = { 0, 0.01, 0 }, none[3] = { 0, 0, 0 };
		joined ? lpIw_SetVelocity( w, 1, up, none ) : (void)0;
		lpIw_Step( w );
		ENSURE( !joined || lpIw_IsAwake( w, 2 ) );
		joined ? lpIw_RemoveJoint( w, k ) : (void)0;
		lpIw_Step( w );
		ENSURE( lpIw_GetStats( w ).joints == 0 && lpIw_GetStats( w ).rows == 3 );
		lpIw_Destroy( w );
	}
	ENSURE( rows[0] == 3 && rows[1] == 2 );
	lpIwDef d = lpIw_DefaultDef();
	d.gravity = 0.0;
	lpIWorld* w = lpIw_Create( &d );
	lpIwBodyDef hub = lpIcBox( 0.5, 0.5, 0.5, 0, 0, 0, 1000 );
	lpIwJointDef jd = lpIw_DefaultJointDef();
	jd.bodyA = lpIw_AddBody( w, &hub );
	for ( int k = 0; k < 20; ++k )
	{
		lpIwBodyDef b = lpIcBox( 0.1, 0.1, 0.1, 2.0 + 0.3 * k, 0, 0, 1000 );
		jd.bodyB = lpIw_AddBody( w, &b );
		lpIw_AddJoint( w, &jd );
	}
	lpIw_Step( w );
	ENSURE( lpIw_GetStats( w ).joints == 20 && lpIw_GetStats( w ).remainder > 0 );
	lpIw_Destroy( w );
	return 0;
}

// W1 (§4, Box3D's wake): a box asleep on the ground, a smaller one dropped on it. The rows kept while it slept: its
// ground row's impulses as the tick it fell asleep stored them; on the tick the drop touches it, the row is solved warm
// (its prepare reads those impulses bit for bit, the box moved by it) and not collided again. A removed sleeper's kept
// rows go at the next step (b3DestroyBody); a cold remake (b3Body_SetType) leaves none; a joint from an awake body
// wakes a sleeper's island at once (b3LinkJoint)
typedef struct WakeRun // the head of iworld.c's lpIwRun, the dispatch the lab hook is given
{
	uint32_t ( *solve )( const lpkSolveArgs*, uint32_t, uint32_t );
	const lpkSolveArgs* args;
	const lpkCollideArgs* collide;
	uint32_t count;
} WakeRun;

static lpkManifold wakeKept, wakeSeen;
static int wakeFound;

static void WakeHook( const lpIWorld* w, const void* run, const lpkCollideArgs* sweep, bool after )
{
	const WakeRun* r = (const WakeRun*)run;
	bool store = r && r->solve == lpkStoreImpulses && after, prepare = r && r->solve == lpkPrepareContacts && !after;
	for ( uint32_t k = 0; ( store || prepare ) && k < r->count; ++k )
	{
		const lpkManifold* m = r->args->manifolds + r->args->list[k];
		if ( m->bodyA == 0u && m->bodyB == 1u )
		{
			*( store ? &wakeKept : &wakeSeen ) = *m;
			wakeFound += prepare ? 1 : 0;
		}
	}
	(void)w, (void)sweep;
}

static int TestIworldWake( void )
{
	lpIwDef d = lpIw_DefaultDef();
	lpIWorld* w = lpIw_Create( &d );
	lpIwBodyDef g = lpIcBox( 5, 0.5, 5, 0, -0.5, 0, 0 ), a = lpIcBox( 0.5, 0.5, 0.5, 0, 0.5, 0, 1000 );
	lpIwBodyDef c = lpIcBox( 0.25, 0.25, 0.25, 0.3, 7.0, 0, 1000 ), e = lpIcBox( 0.5, 0.5, 0.5, 3, 0.5, 0, 1000 );
	lpIw_AddBody( w, &g ), lpIw_AddBody( w, &a ), lpIw_AddBody( w, &c ), lpIw_AddBody( w, &e );
	lpIw_labHook = WakeHook;
	int tick = 0;
	for ( ; tick < 200 && lpIw_IsAwake( w, 1 ); ++tick )
	{
		lpIw_Step( w );
	}
	lpkManifold kept = wakeKept;
	lpIw_Step( w ), tick += 1;
	ENSURE( !lpIw_IsAwake( w, 1 ) && lpIw_IsAwake( w, 2 ) && lpIw_GetStats( w ).kept == 2 );
	ENSURE( kept.pointCount == 4u && kept.points[0].normalImpulse > 0 );
	double p0[3], p1[3];
	lpIw_GetPosition( w, 1, p0 );
	for ( wakeFound = 0; tick < 200 && !lpIw_IsAwake( w, 1 ); ++tick )
	{
		lpIw_Step( w );
	}
	lpIw_GetPosition( w, 1, p1 );
	printf( "  asleep, then struck at tick %d: the ground row restored %d time(s), moved %.3g mm\n", tick, wakeFound,
			1000.0 * fabs( p1[1] - p0[1] ) );
	ENSURE( lpIw_IsAwake( w, 1 ) && wakeFound == 1 && ( wakeSeen.flags & LPK_SOLVE_B ) && wakeSeen.eP == kept.eP );
	for ( int k = 0; k < 4; ++k )
	{
		ENSURE( wakeSeen.points[k].id == kept.points[k].id &&
				wakeSeen.points[k].normalImpulse == kept.points[k].normalImpulse );
	}
	ENSURE( memcmp( &wakeSeen.frictionImpulse, &kept.frictionImpulse, sizeof( lpkV3 ) ) == 0 );
	ENSURE( wakeSeen.twistImpulse == kept.twistImpulse && p1[1] != p0[1] );
	lpIw_labHook = NULL;
	for ( ; tick < 400 && lpIw_IsAwake( w, 3 ); ++tick )
	{
		lpIw_Step( w );
	}
	int before = lpIw_GetStats( w ).kept;
	lpIw_RemoveBody( w, 3 );
	lpIw_Step( w );
	ENSURE( !lpIw_IsAwake( w, 3 ) && before >= 1 && lpIw_GetStats( w ).kept == before - 1 );
	for ( ; tick < 600 && lpIw_IsAwake( w, 1 ); ++tick )
	{
		lpIw_Step( w );
	}
	ENSURE( !lpIw_IsAwake( w, 1 ) );
	lpIw_labHook = WakeHook;
	lpIw_Remake( w, 1, &a, true );
	wakeFound = 0;
	lpIw_Step( w );
	lpIw_labHook = NULL;
	ENSURE( wakeFound == 1 && wakeSeen.points[0].normalImpulse == 0 && wakeSeen.eP == 0 );
	lpIw_Destroy( w );
	w = lpIw_Create( &d );
	lpIw_AddBody( w, &g ), lpIw_AddBody( w, &a ), lpIw_AddBody( w, &e );
	for ( tick = 0; tick < 200 && lpIw_IsAwake( w, 1 ); ++tick )
	{
		lpIw_Step( w );
	}
	lpIwBodyDef f = lpIcBox( 0.25, 0.25, 0.25, 0, 3, 0, 1000 );
	lpIwJointDef jd = lpIw_DefaultJointDef();
	jd.bodyA = lpIw_AddBody( w, &f ), jd.bodyB = 1, jd.type = (int)LPK_JOINT_ROPE, jd.length = 3.0;
	ENSURE( !lpIw_IsAwake( w, 1 ) && !lpIw_IsAwake( w, 2 ) );
	lpIw_AddJoint( w, &jd );
	ENSURE( lpIw_IsAwake( w, 1 ) && !lpIw_IsAwake( w, 2 ) );
	lpIw_Destroy( w );
	return 0;
}

// The core's hits of a step, as phys.h reports them (lpPhys_GetHits, Box3D's solver.c:2000-2045): each row whose point
// approached faster than the threshold and pushed, at its fastest such point, sorted by pair then speed (fastest
// first); and each row's least separation, for the ties
static uint64_t hitPairs[64];
static float hitSpeeds[64], hitLeast[64];
static int hitCount;

static void HitHook( const lpIWorld* w, const void* run, const lpkCollideArgs* sweep, bool after )
{
	const WakeRun* r = (const WakeRun*)run;
	for ( uint32_t k = 0; r && r->solve == lpkStoreImpulses && after && k < r->count; ++k )
	{
		const lpkManifold* m = r->args->manifolds + r->args->list[k];
		double speed = 1.0, least = 1e9;
		int best = -1;
		for ( uint32_t j = 0; j < m->pointCount; ++j )
		{
			double v = -ldexp( m->points[j].relativeVelocity, -LPK_S_V );
			best = v > speed && m->points[j].totalNormalImpulse > 0 ? (int)j : best, speed = best == (int)j ? v : speed;
			least = fmin( least, ldexp( m->points[j].separation, -LPK_S_S ) );
		}
		uint64_t lo = ( m->bodyA < m->bodyB ? m->bodyA : m->bodyB ) + 1ull, hi = ( m->bodyA ^ m->bodyB ^ ( lo - 1 ) ) + 1ull;
		if ( best >= 0 && hitCount < 64 )
		{
			int at = hitCount++;
			while ( at > 0 && ( hitPairs[at - 1] > ( lo << 32 | hi ) ||
								( hitPairs[at - 1] == ( lo << 32 | hi ) && hitSpeeds[at - 1] < (float)speed ) ) )
			{
				hitPairs[at] = hitPairs[at - 1], hitSpeeds[at] = hitSpeeds[at - 1], hitLeast[at] = hitLeast[at - 1];
				at -= 1;
			}
			hitPairs[at] = lo << 32 | hi, hitSpeeds[at] = (float)speed, hitLeast[at] = (float)least;
		}
	}
	(void)w, (void)sweep;
}

// Hits at restitution 0 (Box3D's contact_solver.c:146-148: a point's approach speed is sampled for restitution or for
// hit events): 24 boxes of three shapes dropped from 0.3 to 1.45 m on a ground, restitution 0 on both, sleep off,
// hits from 1 m/s: the core's hits each tick as Box3D's, in order and count, outside the ties of step 5's row 2 (a
// speed within 1 mm/s of the threshold, a pair reported twice, a pair's least separation within 0.1 mm + e_d of the
// speculative distance)
static int TestIworldHits( void )
{
	static const double half[3][3] = { { 0.25, 0.25, 0.25 }, { 0.5, 0.1, 0.5 }, { 0.1, 0.5, 0.1 } };
	lpIwDef d = lpIw_DefaultDef();
	d.sleep = false;
	lpIcTwin* t[2] = { lpIcTwin_Create( false, &d ), lpIcTwin_CreateHits( &d, 1.0f ) };
	for ( int k = 0; k < 25; ++k )
	{
		const double* h = half[( k + 2 ) % 3];
		lpCosSin cs = lpComputeCosSin( k > 0 && k % 4 == 0 ? 0.15f : 0.0f ); // a quarter turned 0.3 about z: an edge first
		lpIwBodyDef b = k == 0 ? lpIcBox( 20, 0.5, 20, 0, -0.5, 0, 0 )
							   : lpIcBox( h[0], h[1], h[2], -15.0 + 2.5 * ( ( k - 1 ) % 12 ), h[1] + 0.3 + 0.1 * ( ( k - 1 ) / 2 ),
										  k <= 12 ? -3.0 : 3.0, 1000 );
		b.q[2] = cs.sine, b.q[3] = cs.cosine;
		lpIcTwin_Add( t[0], &b ), lpIcTwin_Add( t[1], &b );
	}
	uint64_t pairs[64];
	float speeds[64];
	int hits = 0, matched = 0, ties = 0, untied = 0;
	lpIw_labHook = HitHook;
	for ( int tick = 0; tick < 120; ++tick )
	{
		hitCount = 0;
		lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
		int n = lpIcTwin_Hits( t[1], pairs, speeds, 64 );
		hits += n;
		bool same = n == hitCount;
		for ( int k = 0; k < n && same; ++k )
		{
			same = pairs[k] == hitPairs[k];
		}
		matched += same ? n : 0;
		for ( int k = 0; !same && k < hitCount; ++k ) // each of the core's, then each of Box3D's the core lacks
		{
			bool twice = ( k > 0 && hitPairs[k - 1] == hitPairs[k] ) || ( k + 1 < hitCount && hitPairs[k + 1] == hitPairs[k] );
			bool tie = twice || fabsf( hitSpeeds[k] - 1.0f ) <= 0.001f || hitLeast[k] >= 0.02f - 1e-4f - 3.6e-5f;
			ties += tie ? 1 : 0, untied += tie ? 0 : 1;
		}
		for ( int k = 0; !same && k < n; ++k )
		{
			bool found = false;
			for ( int j = 0; j < hitCount && !found; ++j )
			{
				found = hitPairs[j] == pairs[k];
			}
			bool tie = fabsf( speeds[k] - 1.0f ) <= 0.001f;
			ties += !found && tie ? 1 : 0, untied += !found && !tie ? 1 : 0;
		}
	}
	lpIw_labHook = NULL;
	printf( "  hits at restitution 0: %d on Box3D over 2 s, %d matched in order, %d ties, %d untied\n", hits, matched,
			ties, untied );
	ENSURE( hits > 0 && matched + ties >= hits && untied == 0 && ties * 20 <= hits );
	lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	return 0;
}

// The welds (3b, gates 1 and 2), the core alone against Box3D's 19-run ranges (the step-3 harness, graveyard 53f09b9):
// a 1 x 0.1 x 0.1 m beam welded by its end to a static cube, rigid and level: its free end's sag and its tilt at 2 s
// within +-1 mm and +-0.02 rad; at hertz 2, damping 0.1, released 0.2 rad down: its angle each 0.5 s within +-0.02
// rad and the ticks its swing turns (w about z changes sign) within +-3; 0 saturations
static int TestIworldWeld( void )
{
	const double angles[4][2] = {
		{ -0.515070195, -0.515062466 }, { -0.34015883, -0.34015789 }, { -0.235831376, -0.235823623 },
		{ -0.517195335, -0.517186287 } };
	const int turns[4] = { 9, 42, 79, 119 };
	for ( int soft = 0; soft < 2; ++soft )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		double c = soft ? 0.9800665778412416 : 1.0, s = soft ? -0.19866933079506122 : 0.0, last = 1.0, angle = 0.0;
		lpIwBodyDef a = lpIcBox( 0.1, 0.1, 0.1, 0, 2, 0, 0 );
		lpIwBodyDef b = lpIcBox( 0.5, 0.05, 0.05, 0.1 + 0.5 * c, 2 + 0.5 * s, 0, 1000 ); // cos and sin of -0.2
		b.q[2] = soft ? -0.09983341664682815 : 0.0, b.q[3] = soft ? 0.9950041652780258 : 1.0; // 0.2 rad about -z
		lpIwJointDef d = lpIw_DefaultJointDef();
		d.bodyA = lpIcTwin_Add( t, &a ), d.bodyB = lpIcTwin_Add( t, &b );
		d.pA[0] = 0.1, d.pB[0] = -0.5, d.hertz = soft ? 2 : 0, d.dampingRatio = 0.1;
		lpIcTwin_AddJoint( t, &d );
		int n = 0, bad = 0;
		lpIcBodyRead r;
		for ( int k = 1; k <= 120; ++k )
		{
			lpIcTwin_Step( t );
			r = lpIcTwin_Read( t, d.bodyB );
			angle = atan2( 2 * ( r.q[0] * r.q[1] + r.q[3] * r.q[2] ), 1 - 2 * ( r.q[1] * r.q[1] + r.q[2] * r.q[2] ) );
			bool off = k % 30 == 0 && ( angle < angles[k / 30 - 1][0] - 0.02 || angle > angles[k / 30 - 1][1] + 0.02 );
			bad += soft && off ? 1 : 0;
			bool turn = r.w[2] * last < 0 && n < 4;
			bad += soft && turn && abs( k - turns[n++] ) > 3 ? 1 : 0;
			last = r.w[2] != 0 ? r.w[2] : last;
		}
		double sag = r.p[1] + 0.5 * sin( angle ) - 2;
		printf( "  %s: end %+.7f m, angle %+.7f, turns %d\n", soft ? "soft" : "rigid", sag, angle, n );
		ENSURE( soft || ( fabs( sag + 0.000697256415 ) <= 0.001 && fabs( angle + 0.000417950342 ) <= 0.02 ) );
		ENSURE( !soft || ( bad == 0 && n == 4 ) );
		ENSURE( lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// Rows 3 and 4's arm (3b): 0.5 m of 2 kg (0.1 x 0.5 x 0.1 m at 400 kg/m^3) hanging at angle 0 from a hinge about z at
// (0, 2, 0), at the angle whose half has the sine hs and cosine hc, turning at w; limited to +-lim (0: free); the arm
static int HingeArm( lpIcTwin* t, double hs, double hc, double w, double lim, bool motor )
{
	double s = 2 * hs * hc, c = hc * hc - hs * hs;
	lpIwBodyDef a = lpIcBox( 0.1, 0.1, 0.1, 0, 2, 0, 0 );
	lpIwBodyDef b = lpIcBox( 0.05, 0.25, 0.05, 0.25 * s, 2 - 0.25 * c, 0, 400 );
	b.q[2] = hs, b.q[3] = hc, b.w[2] = w, b.v[0] = 0.25 * w * c, b.v[1] = 0.25 * w * s;
	lpIwJointDef d = lpIw_DefaultJointDef();
	d.type = LPK_JOINT_HINGE, d.bodyA = lpIcTwin_Add( t, &a ), d.bodyB = lpIcTwin_Add( t, &b ), d.pB[1] = 0.25;
	d.lower = -lim, d.upper = lim, d.motor = motor;
	lpIcTwin_AddJoint( t, &d );
	return d.bodyB;
}

// The arm's angle, and the largest gap so far between its anchor and the pivot
static double ArmAngle( lpIcTwin* t, int arm, double* gap )
{
	lpIcBodyRead r = lpIcTwin_Read( t, arm );
	double x = r.p[0] + 0.5 * ( r.q[0] * r.q[1] - r.q[3] * r.q[2] );
	double z = r.p[2] + 0.5 * ( r.q[1] * r.q[2] + r.q[3] * r.q[0] );
	double y = r.p[1] + 0.25 * ( 1 - 2 * ( r.q[0] * r.q[0] + r.q[2] * r.q[2] ) ) - 2;
	*gap = fmax( *gap, sqrt( x * x + y * y + z * z ) );
	return 2 * atan2( r.q[2], r.q[3] );
}

// Row 3: the arm free, released at 1 rad: its angle at 2 s within Box3D's 19-run range +-0.02 rad (the angle each
// 0.25 s is the off-repo harness's row). Limited to +-0.5, from 0.45 rad at -3 rad/s: past a limit at most 0.01 rad
// from its first touch. The anchors within 1 mm every tick; 0 saturations
static int TestIworldHinge( void )
{
	for ( int limited = 0; limited < 2; ++limited )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		double hs = limited ? 0.22310636213174545 : 0.479425538604203; // the sine and cosine of 0.225 or 0.5
		double hc = limited ? 0.9747941070689433 : 0.8775825618903728;
		int arm = HingeArm( t, hs, hc, limited ? -3 : 0, limited ? 0.5 : 0, false );
		double over = 0, gap = 0, angle = 0;
		bool touched = false;
		for ( int k = 1; k <= 120; ++k )
		{
			lpIcTwin_Step( t );
			angle = ArmAngle( t, arm, &gap );
			touched = touched || fabs( angle ) >= 0.5;
			over = touched ? fmax( over, fabs( angle ) - 0.5 ) : over;
		}
		printf( "  %s: at 2 s %+.6f rad, past %.5f rad, gap %.2e m\n", limited ? "limited" : "free", angle, over, gap );
		ENSURE( limited || ( angle >= -0.701075884 - 0.02 && angle <= -0.700990882 + 0.02 ) );
		ENSURE( gap <= 0.001 && ( !limited || ( touched && over <= 0.01 ) ) );
		ENSURE( lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// Row 4, the servo (the lead's bars; the 19-run ranges, each 0.25 s, the stall's turning points and its torque before
// the first peak per tick, are the off-repo harness's): the arm limited to +-1.4 rad, the hexapod's servo (gain 4 /s,
// top 4 rad/s, 150 N m), targets 0.4, -0.3, 0 for 3 s each: the error at most 1 mrad over each target's last 1 s, the
// gap 1 mm. The stall: a 50 kg cube welded at the arm's end (52 kg hung), target 1.2, 3 s: the torque at most the cap
// + 1% from tick 1, within 1% of it from the first peak above the balance on; each swing's centre (from that peak)
// within 0.02 rad of the balance asin( cap / the load's torque level ), from the masses; no peak above the first +
// 0.005; the gap at most Box3D's worst (4.7714 mm) + 0.25 mm. Limit overshoot 0.01, 0 saturations
static int TestIworldServo( void )
{
	for ( int stall = 0; stall < 2; ++stall )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		int arm = HingeArm( t, 0, 1, 0, 1.4, true ), load = -1, bad = 0, turns = 0;
		if ( stall )
		{
			lpIwBodyDef c = lpIcBox( 0.05, 0.05, 0.05, 0, 1.5, 0, 50000 );
			lpIwJointDef e = lpIw_DefaultJointDef();
			e.bodyA = arm, e.bodyB = load = lpIcTwin_Add( t, &c ), e.pA[1] = -0.25;
			lpIcTwin_AddJoint( t, &e );
		}
		double gap = 0, last = 1, ext = 0, peak = -1, angle = 0, balance = 0;
		balance = stall ? asin( 150 / ( 10 * ( 0.25 * lpIcTwin_Mass( t, arm ) + 0.5 * lpIcTwin_Mass( t, load ) ) ) ) : 0;
		const double targets[3] = { 0.4, -0.3, 0 };
		for ( int k = 1; k <= ( stall ? 180 : 540 ); ++k )
		{
			double target = stall ? 1.2 : targets[( k - 1 ) / 180];
			lpIcTwin_SetServo( t, 0, target, 4, 0, 4, 150 );
			lpIcTwin_Step( t );
			angle = ArmAngle( t, arm, &gap );
			double tq = fabs( lpIcTwin_MotorTorque( t, 0 ) ), w = lpIcTwin_Read( t, arm ).w[2];
			bad += ( !stall && ( k - 1 ) % 180 >= 120 && fabs( angle - target ) > 0.001 ) || fabs( angle ) > 1.41;
			bad += tq > 151.5 || ( peak > 0 && tq < 148.5 );
			if ( stall && w * last < 0 )
			{
				bad += peak > 0 && fabs( ( ext + angle ) / 2 - balance ) > 0.02; // a swing's centre
				printf( "  turn at %d: %.5f (balance %.5f)\n", k, angle, balance );
				peak = peak < 0 && last > 0 && angle > balance ? angle : peak;
				bad += peak > 0 && last > 0 && angle > peak + 0.005;
				turns += peak > 0 ? 1 : 0;
				ext = angle;
			}
			last = w != 0 ? w : last;
		}
		printf( "  %s: end %+.6f, gap %.2e m, %d turns from the first peak, %d off\n", stall ? "stall" : "servo", angle,
				gap, turns, bad );
		ENSURE( bad == 0 && gap <= ( stall ? 0.0047714 + 0.00025 : 0.001 ) && ( !stall || turns == 3 ) );
		ENSURE( lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// Row 5 (3b, the lead's bars): five 0.4 m links of 1 kg joined end to end by balls (cone 0.5 rad, the frames' z along
// the chain) from a static, released level, 4 s: the last link's centre at 0.5 s within Box3D's 19 +-1 mm (made in
// the core's joint priority order, the harness's), every anchor gap at most the 19's worst + 0.25 mm (the lower of the
// matched and index orders' 19; the cone's overshoot is the harness's); 0 saturations
static int TestIworldBall( void )
{
	const double f[4] = { 0, 0.7071067811865476, 0, 0.7071067811865476 }; // z to x
	lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
	lpIwBodyDef a = lpIcBox( 0.05, 0.05, 0.05, 0, 3, 0, 0 );
	lpIwJointDef d[5];
	int prev = lpIcTwin_Add( t, &a ), bad = 0;
	for ( int i = 0; i < 5; ++i )
	{
		lpIwBodyDef b = lpIcBox( 0.2, 0.025, 0.025, 0.2 + 0.4 * i, 3, 0, 1000 );
		d[i] = lpIw_DefaultJointDef();
		d[i].type = LPK_JOINT_BALL, d[i].bodyA = prev, d[i].bodyB = prev = lpIcTwin_Add( t, &b ), d[i].cone = 0.5;
		d[i].pA[0] = i ? 0.2 : 0, d[i].pB[0] = -0.2;
		memcpy( d[i].qA, f, sizeof f ), memcpy( d[i].qB, f, sizeof f );
		lpIcTwin_AddJoint( t, d + i );
	}
	double gap = 0;
	for ( int k = 1; k <= 240; ++k )
	{
		lpIcTwin_Step( t );
		for ( int i = 0; i < 5; ++i ) // the anchors' distance: r.p + rotate( r.q, l ), l along x
		{
			lpIcBodyRead r[2] = { lpIcTwin_Read( t, d[i].bodyA ), lpIcTwin_Read( t, d[i].bodyB ) };
			double g = 0, l[2] = { -d[i].pA[0], d[i].pB[0] };
			for ( int x = 0; x < 3; ++x )
			{
				const double *u = r[1].q, *v = r[0].q;
				double cu[3] = { 1 - 2 * ( u[1] * u[1] + u[2] * u[2] ), 2 * ( u[0] * u[1] + u[3] * u[2] ),
								 2 * ( u[0] * u[2] - u[3] * u[1] ) };
				double cv[3] = { 1 - 2 * ( v[1] * v[1] + v[2] * v[2] ), 2 * ( v[0] * v[1] + v[3] * v[2] ),
								 2 * ( v[0] * v[2] - v[3] * v[1] ) };
				double e = r[1].p[x] + l[1] * cu[x] - r[0].p[x] + l[0] * cv[x];
				g += e * e;
			}
			gap = fmax( gap, sqrt( g ) );
		}
		lpIcBodyRead e = lpIcTwin_Read( t, prev );
		bad += k == 30 && ( fabs( e.p[0] - 1.11402268 ) > 0.001 + 2.1e-6 || fabs( e.p[1] - 1.67216784 ) > 0.001 + 4.5e-6 );
		bad += k == 30 && fabs( e.p[2] ) > 0.001 + 1.7e-6;
	}
	printf( "  gap %.2e m, %d off\n", gap, bad );
	ENSURE( bad == 0 && gap <= 0.0097300 + 0.00025 );
	ENSURE( lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
	lpIcTwin_Destroy( t );
	return 0;
}

// Row 6 (3b): a 1 kg cube 1 m beside a static anchor on a 2 m rope, dropped: the first tick of a force (Box3D's 35)
// +-3, the stretch past 2 m at most Box3D's 0.3107 mm + 1 mm, the force before exactly 0; two cubes on a slack 2 m
// rope sliding together on the ground: the rope's force exactly 0 every tick
static int TestIworldRope( void )
{
	for ( int pushed = 0; pushed < 2; ++pushed )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		lpIwBodyDef a = lpIcBox( 0.05, 0.05, 0.05, pushed ? -0.5 : 0, pushed ? 0.05 : 5, 0, pushed ? 1000 : 0 );
		lpIwBodyDef b = lpIcBox( 0.05, 0.05, 0.05, pushed ? 0.5 : 1, pushed ? 0.05 : 5, 0, 1000 );
		a.v[0] = pushed ? 1 : 0, b.v[0] = pushed ? -1 : 0;
		lpIwJointDef d = lpIw_DefaultJointDef();
		d.type = LPK_JOINT_ROPE, d.bodyA = lpIcTwin_Add( t, &a ), d.bodyB = lpIcTwin_Add( t, &b ), d.length = 2;
		lpIcTwin_AddJoint( t, &d );
		int caught = 0, pushes = 0;
		double stretch = 0, force[3], torque[3];
		for ( int k = 1; k <= 180; ++k )
		{
			lpIcTwin_Step( t );
			lpIcBodyRead r = lpIcTwin_Read( t, d.bodyB );
			lpIcTwin_JointLoad( t, 0, force, torque );
			bool any = force[0] != 0 || force[1] != 0 || force[2] != 0;
			caught = caught == 0 && any ? k : caught, pushes += pushed && any;
			double dy = r.p[1] - 5;
			stretch = pushed ? 0 : fmax( stretch, sqrt( r.p[0] * r.p[0] + dy * dy + r.p[2] * r.p[2] ) - 2 );
		}
		printf( "  %s: caught at %d, stretch %.6f m, %d ticks pushing\n", pushed ? "pushed" : "dropped", caught, stretch,
				pushes );
		ENSURE( pushed ? caught == 0 : abs( caught - 35 ) <= 3 && stretch <= 0.0003107 + 0.001 );
		ENSURE( lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// Box3D's gravity scale (step 5a1), on both backends: a ball and a box in free fall 0.5 s at scale 0.5 and 0 (1 mm
// apart), and a ball thrown down at 60 m/s onto the ground, margins not grown so it is swept to its time of impact:
// its speed after that tick, which loses gravity over the tick's rest times the scale (Box3D's time loss; 1 cm/s)
static int TestIworldGravityScale( void )
{
	// scale 1 set is the bits a body is added with, gravityDelta's (phys_int sets every body's): a world of three
	// bodies falling 30 ticks, its hash the same with the scale set and not
	uint64_t hashes[2];
	for ( int set = 0; set < 2; ++set )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		lpIwBodyDef a = lpIcBall( 0.1, -2, 5, 0, 1000 ), b = lpIcBox( 0.1, 0.1, 0.1, 2, 5, 0, 700 );
		lpIwBodyDef c = lpIcBox( 0.3, 0.2, 0.1, 0, 4, 1, 300 );
		int ia = lpIcTwin_Add( t, &a ), ib = lpIcTwin_Add( t, &b ), ic = lpIcTwin_Add( t, &c );
		for ( int k = 0; k < 3 * set; ++k )
		{
			lpIw_SetGravityScale( lpIcTwin_World( t ), k == 0 ? ia : ( k == 1 ? ib : ic ), 1.0 );
		}
		for ( int n = 0; n < 30; ++n )
		{
			lpIcTwin_Step( t );
		}
		hashes[set] = lpIw_Hash( lpIcTwin_World( t ) );
		lpIcTwin_Destroy( t );
	}
	ENSURE( hashes[0] == hashes[1] );
	for ( int k = 0; k < 2; ++k )
	{
		double scale = k == 0 ? 0.5 : 0.0, y[2][2], speed[2] = { 0 };
		for ( int box3d = 0; box3d < 2; ++box3d )
		{
			lpIwDef d = lpIw_DefaultDef();
			d.sleep = false, d.grown = false;
			lpIcTwin* t = lpIcTwin_Create( box3d, &d );
			lpIwBodyDef g = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
			lpIcTwin_Add( t, &g );
			lpIwBodyDef a = lpIcBall( 0.1, -2, 5, 0, 1000 ), b = lpIcBox( 0.1, 0.1, 0.1, 2, 5, 0, 1000 );
			lpIwBodyDef c = lpIcBall( 0.05, 0, 0.2, 3, 1000 ); // the ground at 0.15 of the tick
			c.v[1] = -60;
			int ia = lpIcTwin_Add( t, &a ), ib = lpIcTwin_Add( t, &b ), ic = lpIcTwin_Add( t, &c );
			lpIcTwin_SetGravityScale( t, ia, scale ), lpIcTwin_SetGravityScale( t, ib, scale );
			lpIcTwin_SetGravityScale( t, ic, scale );
			for ( int n = 1; n <= 30; ++n )
			{
				lpIcTwin_Step( t );
				lpIcBodyRead rc = lpIcTwin_Read( t, ic ); // a local: MSVC's C4223 on a returned struct's array
				speed[box3d] = n == 1 ? rc.v[1] : speed[box3d];
			}
			lpIcBodyRead ra = lpIcTwin_Read( t, ia ), rb = lpIcTwin_Read( t, ib );
			y[box3d][0] = ra.p[1], y[box3d][1] = rb.p[1];
			lpIcTwin_Destroy( t );
		}
		double most = fmax( fabs( y[0][0] - y[1][0] ), fabs( y[0][1] - y[1][1] ) );
		printf( "  scale %.1f: fallen %.6f m, %.6f m from Box3D's; after the swept tick %.4f m/s (Box3D %.4f)\n", scale,
				5 - y[1][0], most, speed[0], speed[1] );
		ENSURE( most < 0.001 && fabs( speed[0] - speed[1] ) < 0.01 );
	}
	return 0;
}

// Box3D's forces, applied every substep (step 5a1), on both backends, bars set before the run: a box held up by half
// its weight for 1 s (where it is, 1 mm), one pushed off its centre for 0.5 s (its spin, 0.5% of Box3D's) and one held
// by all its weight, as a pull holds (its speed at the end, under 1 mm/s on both)
static int TestIworldForces( void )
{
	double y[2], w[2], v[2];
	for ( int box3d = 0; box3d < 2; ++box3d )
	{
		lpIcTwin* t = lpIcTwin_Ground( box3d, 10, 10 );
		lpIwBodyDef a = lpIcBox( 0.1, 0.1, 0.1, 0, 10, 0, 1000 ), b = lpIcBox( 0.2, 0.05, 0.1, 3, 10, 0, 1000 );
		lpIwBodyDef c = lpIcBox( 0.1, 0.1, 0.1, -3, 10, 0, 1000 );
		int ia = lpIcTwin_Add( t, &a ), ib = lpIcTwin_Add( t, &b ), ic = lpIcTwin_Add( t, &c );
		for ( int n = 0; n < 60; ++n )
		{
			lpIcBodyRead ra = lpIcTwin_Read( t, ia ), rb = lpIcTwin_Read( t, ib ), rc = lpIcTwin_Read( t, ic );
			double fa[3] = { 0, 5 * lpIcTwin_Mass( t, ia ), 0 }, fb[3] = { 0, 0, 20 }, fc[3] = { 0, 0, 0 };
			double pb[3] = { rb.p[0] + 0.2, rb.p[1], rb.p[2] };
			fc[1] = 10 * lpIcTwin_Mass( t, ic );
			lpIcTwin_ApplyForce( t, ia, fa, ra.p );
			lpIcTwin_ApplyForce( t, ib, fb, n < 30 ? pb : rb.p );
			lpIcTwin_ApplyForce( t, ic, fc, rc.p );
			lpIcTwin_Step( t );
		}
		lpIcBodyRead ra = lpIcTwin_Read( t, ia ), rb = lpIcTwin_Read( t, ib ), rc = lpIcTwin_Read( t, ic );
		y[box3d] = ra.p[1], w[box3d] = rb.w[1];
		v[box3d] = sqrt( rc.v[0] * rc.v[0] + rc.v[1] * rc.v[1] + rc.v[2] * rc.v[2] );
		lpIcTwin_Destroy( t );
	}
	printf( "  half held: fell %.6f m, %.6f m from Box3D's; pushed off centre: spin %.5f rad/s (Box3D %.5f); held: "
			"%.2e m/s (Box3D %.2e)\n", 10 - y[1], fabs( y[0] - y[1] ), w[0], w[1], v[0], v[1] );
	ENSURE( fabs( y[0] - y[1] ) < 0.001 && fabs( w[0] - w[1] ) < 0.005 * fabs( w[1] ) && v[0] < 0.001 && v[1] < 0.001 );
	return 0;
}

// 3c: an 857 kg box on four wheels (k 10 kN/m) dropped 1.5 m onto the plane y = 0, the host's cast each tick: no load
// in the air, the stop reached (the hub at the cast's slop) and held, at rest the mean compression m g / 4 k +-0.5 mm
// The queries (step 4, §13 [f]) on poses as made: rays into a box's face, edge and from inside, into a sphere; the
// skips, the filter, the tie to the lower key; the overlap's set; a world queried each tick hashing as one not queried.
// A point's cast onto a face, an edge and a vertex (stopping at radius - slop, or slop below 2 slop) and a sphere, a
// start within (at 0, no normal, the point halfway; skipped unless startInside)
static lpIWorld* QueryWorld( void )
{
	lpIwDef def = lpIw_DefaultDef();
	lpIWorld* w = lpIw_Create( &def );
	lpIwBodyDef g = lpIcBox( 5, 0.5, 5, 0, -0.5, 0, 0 ), b = lpIcBox( 0.5, 0.5, 0.5, 0, 2, 0, 100 ), s = b;
	lpIwBodyDef t1 = lpIcBox( 0.5, 0.5, 0.5, -2, 2, 0, 100 ), t2 = lpIcBox( 0.5, 0.5, 0.5, -1, 2, 0, 100 );
	s.shape = LPK_SHAPE_SPHERE, s.radius = 0.5, s.p[0] = 3;
	g.key = 1, b.key = 2, s.key = 3, t1.key = 7, t2.key = 5, b.category = 2;
	lpIw_AddBody( w, &g ), lpIw_AddBody( w, &b ), lpIw_AddBody( w, &s ), lpIw_AddBody( w, &t1 ), lpIw_AddBody( w, &t2 );
	return w;
}

static int TestIworldQueries( void )
{
	lpIWorld* w = QueryWorld();
	lpIwFilter all = { ~0ull, ~0ull };
	lpIwSkip none = { NULL, 0, -1, false, true }, outside = none, statics = none, only = none;
	outside.startInside = false, statics.staticOnly = true, only.only = 2;
	int box = 1;
	lpIwHit h = lpIw_CastRay( w, ( double[3] ){ 0, 5, 0 }, ( double[3] ){ 0, -5, 0 }, all, &none ); // the top face
	ENSURE( h.hit && h.shape.body == 1 && h.shape.key == 2 && h.normal[1] == 1.0 );
	ENSURE_NEAR( h.fraction, 0.5, 2e-9 );
	ENSURE_NEAR( h.point[1], 2.5, 1e-8 );
	h = lpIw_CastRay( w, ( double[3] ){ 2, 4, 0 }, ( double[3] ){ -3, -3, 0 }, all, &none ); // the edge at (0.5, 2.5)
	ENSURE( h.hit && h.shape.body == 1 && ( h.normal[0] == 1.0 || h.normal[1] == 1.0 ) );
	ENSURE_NEAR( h.fraction, 0.5, 2e-9 );
	h = lpIw_CastRay( w, ( double[3] ){ 0, 2, 0 }, ( double[3] ){ 3, 0, 0 }, all, &none ); // inside the box
	ENSURE( h.hit && h.fraction == 0.0 && h.shape.body == 1 && h.normal[0] == 0 && h.normal[1] == 0 );
	h = lpIw_CastRay( w, ( double[3] ){ 0, 2, 0 }, ( double[3] ){ 3, 0, 0 }, all, &outside ); // through it: the sphere
	ENSURE( h.hit && h.shape.body == 2 && h.shape.key == 3 );
	ENSURE_NEAR( h.fraction, 2.5 / 3, 4e-9 );
	ENSURE_NEAR( h.normal[0], -1.0, 1e-8 );
	h = lpIw_CastRay( w, ( double[3] ){ 5, 2, 0 }, ( double[3] ){ -4, 0, 0 }, all, &none ); // the sphere's near side
	ENSURE( h.hit && h.shape.body == 2 );
	ENSURE_NEAR( h.fraction, 0.375, 4e-9 );
	ENSURE_NEAR( h.point[0], 3.5, 1e-7 );
	h = lpIw_CastRay( w, ( double[3] ){ 0, 5, 0 }, ( double[3] ){ 0, -5, 0 }, all, &statics ); // the ground at 1
	ENSURE( h.hit && h.shape.body == 0 && h.fraction == 1.0 );
	h = lpIw_CastRay( w, ( double[3] ){ 0, 5, 0 }, ( double[3] ){ 0, -5, 0 }, all, &only ); // only the sphere: none
	ENSURE( !h.hit && h.shape.body == -1 );
	only.only = -1, only.bodies = &box, only.bodyCount = 1;
	h = lpIw_CastRay( w, ( double[3] ){ 0, 5, 0 }, ( double[3] ){ 0, -5, 0 }, all, &only );
	ENSURE( h.hit && h.shape.body == 0 );
	h = lpIw_CastRay( w, ( double[3] ){ 0, 5, 0 }, ( double[3] ){ 0, -5, 0 }, ( lpIwFilter ){ 1, ~2ull }, &none );
	ENSURE( h.hit && h.shape.body == 0 ); // the box's category 2 is not in the mask
	h = lpIw_CastRay( w, ( double[3] ){ -1.5, 5, 0 }, ( double[3] ){ 0, -5, 0 }, all, &none ); // two tops at one fraction
	ENSURE( h.hit && h.shape.key == 5 && h.fraction == 0.5 );
	h = lpIw_CastShape( w, ( double[3] ){ 0, 5, 0 }, 0.1, ( double[3] ){ 0, -5, 0 }, all, &none ); // the face
	ENSURE( h.hit && h.shape.body == 1 && h.normal[1] == 1.0 && h.point[1] == 2.5 );
	ENSURE_NEAR( h.fraction, 2.405 / 5, 1e-7 );
	h = lpIw_CastShape( w, ( double[3] ){ 0, 5, 0 }, 0.002, ( double[3] ){ 0, -5, 0 }, all, &none ); // the slop
	ENSURE_NEAR( h.fraction, 2.495 / 5, 1e-7 );
	h = lpIw_CastShape( w, ( double[3] ){ 2, 4, 0 }, 0.1, ( double[3] ){ -3, -3, 0 }, all, &none ); // the edge
	ENSURE( h.hit && h.shape.body == 1 && fabs( h.normal[0] - sqrt( 0.5 ) ) < 1e-8 && h.normal[2] == 0.0 );
	ENSURE_NEAR( h.fraction, ( 1.5 - 0.095 / sqrt( 2.0 ) ) / 3, 1e-7 );
	h = lpIw_CastShape( w, ( double[3] ){ 2, 4, 2 }, 0.1, ( double[3] ){ -3, -3, -3 }, all, &none ); // the vertex
	ENSURE( h.hit && h.shape.body == 1 && fabs( h.normal[2] - sqrt( 1 / 3.0 ) ) < 1e-8 );
	ENSURE_NEAR( h.fraction, ( 1.5 - 0.095 / sqrt( 3.0 ) ) / 3, 1e-7 );
	ENSURE_NEAR( h.point[0] + h.point[1] + h.point[2], 3.5, 1e-7 );
	h = lpIw_CastShape( w, ( double[3] ){ 5, 2, 0 }, 0.1, ( double[3] ){ -4, 0, 0 }, all, &none ); // the sphere
	ENSURE( h.hit && h.shape.body == 2 && fabs( h.normal[0] - 1.0 ) < 1e-8 );
	ENSURE_NEAR( h.fraction, 1.405 / 4, 1e-7 );
	ENSURE_NEAR( h.point[0], 3.5, 1e-7 );
	h = lpIw_CastShape( w, ( double[3] ){ 0, 2.55, 0 }, 0.1, ( double[3] ){ 0, -5, 0 }, all, &none ); // within
	ENSURE( h.hit && h.shape.body == 1 && h.fraction == 0.0 && h.normal[1] == 0.0 );
	ENSURE_NEAR( h.point[1], 2.475, 1e-7 );
	h = lpIw_CastShape( w, ( double[3] ){ 0, 2.55, 0 }, 0.1, ( double[3] ){ 0, -5, 0 }, all, &outside ); // the ground
	ENSURE( h.hit && h.shape.body == 0 );
	ENSURE_NEAR( h.fraction, 2.455 / 5, 1e-7 );
	lpIwSkip ball = { NULL, 0, 2, false, true }; // passing beside the sphere, the step saturated past it (alpha > 0)
	h = lpIw_CastShape( w, ( double[3] ){ 3.3293, 1.1281, 1.6465 }, 0.0, ( double[3] ){ -3.1129, 1.0225, -3.8149 }, all,
						&ball ); // sweepcast's named case, scaled: a miss, alpha + step in 64 bits
	ENSURE( !h.hit );
	const lpIwShapeRef* found;
	int n = lpIw_OverlapBox( w, ( double[3] ){ -0.4, 1.9, -0.4 }, ( double[3] ){ 0.4, 2.1, 0.4 }, all, &found );
	ENSURE( n == 1 && found[0].body == 1 && found[0].key == 2 && found[0].child == 0 );
	n = lpIw_OverlapBox( w, ( double[3] ){ -9, -9, -9 }, ( double[3] ){ 9, 9, 9 }, all, &found );
	ENSURE( n == 5 && found[0].key == 1 && found[1].key == 2 && found[2].key == 3 && found[3].key == 5 &&
			found[4].key == 7 );
	ENSURE( lpIw_GetStats( w ).queryCounted == 0 );
	lpIWorld* v = QueryWorld();
	for ( int k = 0; k < 60; ++k )
	{
		lpIw_CastRay( w, ( double[3] ){ 0.1, 5, 0 }, ( double[3] ){ 0, -6, 0 }, all, &none );
		lpIw_OverlapBox( w, ( double[3] ){ -9, -9, -9 }, ( double[3] ){ 9, 9, 9 }, all, &found );
		lpIw_Step( w ), lpIw_Step( v );
	}
	ENSURE( lpIw_Hash( w ) == lpIw_Hash( v ) && lpIw_GetStats( w ).queryCounted == 0 );
	lpIw_Destroy( w ), lpIw_Destroy( v );
	// The tyre's disc (its chassis hit by nothing): over a box's edge, its lowest rim point stopping 0.115 m from it
	// within a quarter slop; a thin disc through a rod's edges, and one whose rim side runs through a bar (no vertex in
	// either): a hit at 0, no normal
	lpIwDef ud = lpIw_DefaultDef();
	w = lpIw_Create( &ud );
	lpIwBodyDef cube = lpIcBox( 1, 1, 1, 0, 0, 0, 0 ), rod = lpIcBox( 2, 0.05, 0.05, 0, 10, 0, 0 );
	lpIwBodyDef bar = lpIcBox( 0.05, 0.05, 2, 0, 9.57, 20, 0 ), ch = lpIcBox( 0.1, 0.1, 0.1, 1.05, 3, 0, 0 );
	lpIw_AddBody( w, &cube ), lpIw_AddBody( w, &rod ), lpIw_AddBody( w, &bar );
	lpIwWheelDef wd = { .radius = 0.36, .width = 0.24, .maxLength = 3 };
	ch.category = ch.mask = 0;
	for ( int k = 0; k < 3; ++k )
	{
		ch.p[0] = k ? 0 : 1.05, ch.p[1] = k ? 10 : 3, ch.p[2] = k == 2 ? 20 : 0;
		wd.chassis = lpIw_AddBody( w, &ch ), wd.radius = k ? 0.5 : 0.36, wd.width = k ? 0.02 : 0.24;
		lpIwWheelTick t = { .frame = { 0, 0, 0, 1 } };
		lpIw_CastWheel( w, lpIw_AddWheel( w, &wd ), all, &t );
		ENSURE( t.ground == k && ( k ? t.length == 0 && t.normal[1] == 0 : t.normal[0] > 0.4 && t.normal[1] > 0.8 ) );
		ENSURE( k || ( t.length > 1.65505 && t.length < 1.656439 && fabs( t.point[0] - 1 ) < 6e-6 ) );
		ENSURE( k || fabs( t.point[1] - 1 ) < 6e-6 ); // the point within the segments' band, [f]: 90 units here
	}
	lpIw_Destroy( w );
	// Row 4's disc 1555 in the box's frame: an end pair K under beats the face by less than K; the face's normal ([f])
	double z[] = { 1.25706863, 0.607520548, 0.604681708, -1.10248943, 1.01455107, -0.488929836, -0.0541660813,
				   -0.895040231, -0.165395344, -0.410625622, 0.327029831, 0.189604741, 0.408127879 };
	lpIwBodyDef bx = lpIcBox( z[0], z[1], z[2], 0, 0, 0, 0 ), c4 = lpIcBox( 0.05, 0.05, 0.05, z[3], z[4], z[5], 0 );
	memcpy( c4.q, z + 6, sizeof( c4.q ) ), c4.category = c4.mask = 0, w = lpIw_Create( &ud ), lpIw_AddBody( w, &bx );
	wd.chassis = lpIw_AddBody( w, &c4 ), wd.radius = z[10], wd.width = z[11], wd.maxLength = z[12];
	lpIwWheelTick t4 = { .frame = { 0, 0, 0, 1 } };
	lpIw_CastWheel( w, lpIw_AddWheel( w, &wd ), all, &t4 );
	ENSURE( t4.ground == 0 && t4.normal[1] > 0.9999995 ); // within 1e-3 rad of (0, 1, 0); the pass's own: 8.4e-3
	lpIw_Destroy( w );
	return 0;
}

static int TestIworldWheels( void )
{
	lpIwDef def = lpIw_DefaultDef();
	def.sleep = false;
	lpIWorld* w = lpIw_Create( &def );
	lpIwBodyDef g = lpIcBox( 50, 0.5, 50, 0, -0.5, 0, 0 ), c = lpIcBox( 0.85, 0.3, 2.1, 0, 2.5, 0, 200 );
	g.q[0] = 1, g.q[3] = 0; // the ground turned over: the normal (0, -1, 0) in its frame (the cast's other half-turn)
	lpIw_AddBody( w, &g );
	int car = lpIw_AddBody( w, &c );
	lpIwWheelDef e = { .chassis = car, .mount = { 0, -0.3, 0 }, .radius = 0.36, .width = 0.24, .restLength = 0.5,
					   .maxLength = 0.5, .stiffness = 10000, .damping = 1000, .grip = 1 }, d[4];
	double low = 1, len = 0, p[3];
	lpIwFilter all = { ~0ull, ~0ull };
	for ( int i = 0; i < 4; ++i )
	{
		d[i] = e, d[i].mount[0] = i & 1 ? 0.78 : -0.78, d[i].mount[2] = i & 2 ? 1.35 : -1.35;
		lpIw_AddWheel( w, d + i );
	}
	for ( int k = 0; k < 240; ++k )
	{
		lpIw_GetPosition( w, car, p );
		low = fmin( low, p[1] - 0.66 ); // the hub's lowest point less its rounding: -0.005 at the stop
		for ( int i = 0; i < 4; ++i )
		{
			lpIwWheelTick t = { .frame = { 0, 0, 0, 1 }, .supply = 1 };
			lpIw_CastWheel( w, i, all, &t );
			lpIw_SetWheel( w, i, &t );
			len = ( i == 0 ? 0 : len ) + t.length / 4;
		}
		ENSURE( k > 0 || ( !lpIw_GetWheel( w, 0 ).grounded && lpIw_GetWheel( w, 0 ).load == 0 ) );
		lpIw_Step( w );
	}
	printf( "  lowest hub %.6f m, rest compression %.6f m (m g / 4 k %.6f)\n", low, 0.5 - len, 856.8 * 10 / 4e4 );
	ENSURE( fabs( low + 0.005 ) <= 0.002 && fabs( 0.5 - len - 0.2142 ) <= 5e-4 && !lpIw_GetStats( w ).saturationsTotal );
	lpIw_Destroy( w );
	return 0;
}

// Step 4's row 8: the car (a box of 1777 kg, the kit's wheels) settles asleep with its front right tyre on a 10 kg board,
// then drives off it and its rear right tyre over it. The board takes its reaction a substep at a time, from the launch's
// tick (its wake in that tick), and its peak speed stays within the bar: 1.5 x Box3D's 19 runs on this scene (0.0199 m/s
// at most, the registered harness's jitter; graveyard 2026-12-03-m12-row8-board, b3test.c)
static int TestIworldBoard( void )
{
	lpIwDef def = lpIw_DefaultDef();
	def.hz = 60, def.gravity = 10;
	lpIWorld* w = lpIw_Create( &def );
	lpIwBodyDef g = lpIcBox( 100, 0.5, 100, 0, -0.5, 0, 0 ), b = lpIcBox( 0.25, 0.012, 0.7, 0.78, 0.012, 1.35, 599.64 );
	lpIwBodyDef c = lpIcBox( 0.85, 0.3, 2.1, 0, 1.05, 0, 415 );
	g.friction = 0.8, b.friction = 0.6, b.restitution = 0.05; // ground's and wood's
	lpIw_AddBody( w, &g );
	int board = lpIw_AddBody( w, &b ), car = lpIw_AddBody( w, &c ), launch = 180;
	lpIwWheelDef e = { .chassis = car, .mount = { 0, -0.3, 0 }, .radius = 0.36, .width = 0.24, .restLength = 0.5,
					   .maxLength = 0.5, .stiffness = 34371, .damping = 3907.4, .grip = 1.2, .slidingGrip = 0.8,
					   .handbrakeGrip = 0.5, .rollFactor = 0.3, .rollingResistance = 0.015, .brakeForce = 3750,
					   .maxSpeed = 30 }, d[4];
	for ( int i = 0; i < 4; ++i )
	{
		d[i] = e, d[i].mount[0] = i & 1 ? 0.78 : -0.78, d[i].mount[2] = i & 2 ? 1.35 : -1.35;
		d[i].driveForce = i & 2 ? 0 : 5000;
		lpIw_AddWheel( w, d + i );
	}
	double peak = 0, first = 0, none[3] = { 0, 0, 0 }, v[3], o[3];
	bool slept = false;
	for ( int k = 0; k < launch + 60; ++k ) // row 8's window (the rear tyre leaving the board kicks it: Box3D 1.54 m/s)
	{
		slept = slept || ( k < launch && !lpIw_IsAwake( w, board ) );
		if ( k == launch ) // wheel.c wakes the chassis on a changed control
		{
			lpIw_ApplyForce( w, car, none, none, true );
		}
		for ( int i = 0; i < 4; ++i )
		{
			lpIwWheelTick t = { .frame = { 0, 0, 0, 1 }, .supply = 1, .throttle = k >= launch };
			lpIw_CastWheel( w, i, ( lpIwFilter ){ ~0ull, ~0ull }, &t );
			lpIw_SetWheel( w, i, &t );
		}
		lpIw_Step( w );
		lpIwWheelState s = lpIw_GetWheel( w, 3 );
		first = k == launch ? sqrt( s.reaction[0] * s.reaction[0] + s.reaction[1] * s.reaction[1] ) + fabs( s.reaction[2] ) : first;
		lpIw_GetVelocity( w, board, v, o );
		peak = k >= launch ? fmax( peak, sqrt( v[0] * v[0] + v[1] * v[1] + v[2] * v[2] ) ) : peak;
	}
	printf( "  board peak %.6f m/s (bar 0.029854), the launch tick's reaction %.3f N s\n", peak, first );
	ENSURE( slept && first > 1 && peak <= 0.029853819 && !lpIw_GetStats( w ).saturationsTotal );
	lpIw_Destroy( w );
	return 0;
}

// A light ground (m12 row 8's R2): the car's front right tyre on a 0.216 kg board, driven off it. The tyre's masses are
// the chassis's alone (wheel.c:456) and the ground's velocity is read once a tick (wheel.c:441): with the board's mass
// in the tyre's rows, G K and the exponents went past their formats (saturations from 16 at 0.5 kg)
static int TestIworldLightBoard( void )
{
	lpIwDef def = lpIw_DefaultDef();
	def.hz = 60, def.gravity = 10;
	lpIWorld* w = lpIw_Create( &def );
	lpIwBodyDef g = lpIcBox( 100, 0.5, 100, 0, -0.5, 0, 0 ), b = lpIcBox( 0.25, 0.012, 0.7, 0.78, 0.012, 1.35, 12.857 );
	lpIwBodyDef c = lpIcBox( 0.85, 0.3, 2.1, 0, 1.05, 0, 415 );
	g.friction = 0.8, b.friction = 0.6;
	lpIw_AddBody( w, &g );
	int board = lpIw_AddBody( w, &b ), car = lpIw_AddBody( w, &c );
	double on = 0;
	for ( int k = 0; k < 4 + 4 * 90; ++k ) // the wheels (0, 1 the rear, driven), then each tick's
	{
		lpIwWheelDef d = { .chassis = car, .mount = { k & 1 ? 0.78 : -0.78, -0.3, k & 2 ? 1.35 : -1.35 }, .radius = 0.36,
						   .width = 0.24, .restLength = 0.5, .maxLength = 0.5, .stiffness = 34371, .damping = 3907.4,
						   .grip = 1.2, .slidingGrip = 0.8, .driveForce = k & 2 ? 0 : 5000, .maxSpeed = 30 };
		lpIwWheelTick t = { .frame = { 0, 0, 0, 1 }, .supply = 1, .throttle = 1 };
		k < 4 ? (void)lpIw_AddWheel( w, &d ) : lpIw_CastWheel( w, k % 4, ( lpIwFilter ){ ~0ull, ~0ull }, &t );
		on += k >= 4 && t.ground == board;
		k < 4 ? (void)0 : ( lpIw_SetWheel( w, k % 4, &t ), k % 4 == 3 ? lpIw_Step( w ) : (void)0 );
	}
	printf( "  %.0f wheel-ticks on the board, saturations %llu\n", on,
			(unsigned long long)lpIw_GetStats( w ).saturationsTotal );
	ENSURE( on >= 30 && lpIw_GetStats( w ).saturationsTotal == 0 );
	lpIw_Destroy( w );
	return 0;
}

// Row 7 (3b): a 5 kg box (0.2 m) hanging still for 1 s below a static on each type, from its top's centre (the rope
// 0.3 m): the joint's force on it within 1% of its weight and of Box3D's 19 (49.99999-50 N, the graveyard harness)
static int TestIworldLoads( void )
{
	for ( int type = 0; type < 4; ++type )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		lpIwBodyDef a = lpIcBox( 0.05, 0.05, 0.05, 0, 2, 0, 0 );
		lpIwBodyDef b = lpIcBox( 0.1, 0.1, 0.1, 0, type == LPK_JOINT_ROPE ? 1.6 : 1.9, 0, 625 );
		lpIwJointDef d = lpIw_DefaultJointDef();
		d.type = type, d.bodyA = lpIcTwin_Add( t, &a ), d.bodyB = lpIcTwin_Add( t, &b ), d.pB[1] = 0.1, d.length = 0.3;
		lpIcTwin_AddJoint( t, &d );
		double f[3], m[3];
		for ( int k = 0; k < 60; ++k )
		{
			lpIcTwin_Step( t );
		}
		lpIcTwin_JointLoad( t, 0, f, m );
		double load = sqrt( f[0] * f[0] + f[1] * f[1] + f[2] * f[2] );
		printf( "  type %d: %.5f N\n", type, load );
		ENSURE( fabs( load - 50 ) <= 0.5 && lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// Row 9 (3b): the hexapod's legs as lpAddHexapod makes them (scenes.c:1281, padded; the gaps are the harness's r9.c),
// built in the leg's frame (x out, y up): the hip block, the femur's halves, the tibia and its sole on hinges
static const double legLimit[3] = { 0.6, 0.9, 1.2 }, legCap[3] = { 10000, 30000, 30000 };

static void Qm( const double a[4], const double b[4], double r[4] )
{
	r[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
	r[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
	r[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
	r[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

static void Leg( lpIcTwin* t, lpIwJointDef* jd, int a, const double ao[3], double hx, double hz, double dx, double dz )
{
	const double c[3][2] = { { 0.225, 0 }, { 0.9696, 0.3 }, { 1.6642, -0.175 } }, anchor[3][2] = { { 0, 0 }, { 0.45, 0 },
								{ 1.4892, 0.6 } }, rx[4] = { -0.70710678, 0, 0, 0.70710678 }, one[4] = { 0, 0, 0, 1 };
	double l = sqrt( ( 1 + dx ) * ( 1 + dx ) + dz * dz ), q[4] = { 0, l > 0 ? -dz / l : 1, 0, l > 0 ? ( 1 + dx ) / l : 0 };
	double sl = sqrt( 0.35 * 0.35 + 1.55 * 1.55 ), tl = sqrt( 2 + 0.7 / sl ), w = 0.25881964, z = 0.96592567;
	lpIwShapeDef p[4] = { Part( 0.3, 0.09, 0.09, -0.259807, -0.15, 0, 1200, 0.5 ), Part( 0.3, 0.09, 0.09, 0.259807, 0.15,
						  0, 1200, 0.5 ), Part( 0.5 * sl, 0.08, 0.085, 0, 0, 0, 1200, 0.5 ), Part( 0.1, 0.08, 0.1, 0.175,
						  -0.835, 0, 900, 1 ) }; // the femur's halves turned 0.5236 rad, the tibia to the foot, its sole
	p[0].q[2] = p[1].q[2] = w, p[0].q[3] = p[1].q[3] = z, p[2].q[2] = -1.55 / sl / tl, p[2].q[3] = ( 1 + 0.35 / sl ) / tl;
	for ( int k = 0, prev = a; k < 3; ++k )
	{
		lpIwBodyDef b = lpIcBox( 0.22, 0.15, 0.15, hx + c[k][0] * dx, ao[1] + c[k][1], hz + c[k][0] * dz, 1200 );
		memcpy( b.q, q, sizeof q ), b.friction = 0.5, b.restitution = 0.1, b.inertiaRadius = 0.5;
		b.shapes = k ? p + 2 * k - 2 : NULL, b.shapeCount = k ? 2 : 0;
		jd[k] = lpIw_DefaultJointDef(), jd[k].type = LPK_JOINT_HINGE, jd[k].bodyA = prev;
		jd[k].bodyB = prev = lpIcTwin_Add( t, &b ), jd[k].lower = -legLimit[k], jd[k].upper = legLimit[k];
		jd[k].pA[0] = k ? anchor[k][0] - c[k - 1][0] : hx - ao[0], jd[k].pA[1] = k ? anchor[k][1] - c[k - 1][1] : 0;
		jd[k].pA[2] = k ? 0 : hz - ao[2], jd[k].pB[0] = anchor[k][0] - c[k][0], jd[k].pB[1] = anchor[k][1] - c[k][1];
		k ? (void)memcpy( jd[k].qA, one, 32 ) : Qm( q, rx, jd[k].qA ), memcpy( jd[k].qB, k ? one : rx, 32 );
		jd[k].motor = true, lpIcTwin_AddJoint( t, jd + k );
	}
}

// Hanging at 3 m, each hinge in turn to its upper limit less 0.05, its lower less 0.05 and 0, 3 s a target: within
// 1 mrad over the last 1 s, but the knee's lower, the tibia on its hip block as in Box3D's 19 (-1.138845 +-1 mrad).
// Stance: lpAddHexapod's torso (three legs' mass in it) on legs 0, 2 and 4 holding 0 for 2 s. 0 saturations in both
static int TestIworldLimbs( void )
{
	for ( int stance = 0; stance < 2; ++stance )
	{
		lpIcTwin* t = lpIcTwin_Ground( false, 10, 10 );
		double m = 1200 + 3 * 151.79771 / 1.6268; // armor's 1200 kg/m^3, three legs' 455.4 kg over its 1.6268 m^3
		lpIwShapeDef torso[5] = { Part( 0.95, 0.08, 1.35, 0, 0, 0, m, 0.5 ), Part( 0.35, 0.25, 0.35, 0, 0.33, -0.75, m, 0.5 ),
								  Part( 0.3, 0.2, 0.25, 0.45, 0.28, 0.35, m, 0.5 ),
								  Part( 0.2, 0.15, 0.2, -0.45, 0.23, 0.45, m, 0.5 ), Part( 0.9, 0.03, 1.2, 0, 0.61, 0, m, 0.5 ) };
		lpIwBodyDef a = lpIcBox( 0.1, 0.1, 0.1, stance ? 0 : 0.95, stance ? 1.09 : 3, 0, stance ? 1200 : 0 );
		a.shapes = stance ? torso : NULL, a.shapeCount = stance ? 5 : 0;
		int ai = lpIcTwin_Add( t, &a ), bad = 0;
		lpIwJointDef jd[9];
		const double legs[3][4] = { { 0.95, 1.1, 0.81964802, 0.57286746 }, { 0.95, -1.1, 0.81964802, -0.57286746 },
									{ -0.95, 0, -1, 0 } }; // legs 0, 2 and 4: the hip's x and z, outward's x and z
		for ( int l = 0; l < ( stance ? 3 : 1 ); ++l )
		{
			Leg( t, jd + 3 * l, ai, a.p, stance ? legs[l][0] : 0.95, legs[l][1] * stance, stance ? legs[l][2] : 1,
				 legs[l][3] * stance );
		}
		double worst = 0;
		for ( int k = 0; k < ( stance ? 120 : 1620 ); ++k )
		{
			int step = k / 180 % 3, n = stance ? 9 : 3;
			for ( int j = 0; j < 2 * n; ++j ) // the servos set, a step, then their angles
			{
				double goal = stance || j % n != k / 540 ? 0 : ( step == 2 ? 0 : step ? -1 : 1 ) * ( legLimit[j % n] - 0.05 );
				j < n ? lpIcTwin_SetServo( t, j, goal, 4, 0, 4, legCap[j % 3] ) : (void)0;
				j == n - 1 ? lpIcTwin_Step( t ) : (void)0;
				lpIcBodyRead r[2] = { lpIcTwin_Read( t, jd[j % n].bodyA ), lpIcTwin_Read( t, jd[j % n].bodyB ) };
				double f[2][4], rel[4], c[4];
				Qm( r[0].q, jd[j % n].qA, f[0] ), Qm( r[1].q, jd[j % n].qB, f[1] );
				c[0] = -f[0][0], c[1] = -f[0][1], c[2] = -f[0][2], c[3] = f[0][3], Qm( c, f[1], rel );
				double off = 2 * atan2( rel[2], rel[3] ) - goal;
				bool blocked = k / 180 == 7 && j == 5, last = j >= n && ( stance ? k == 119 : k % 180 >= 120 );
				worst = last && !blocked ? fmax( worst, fabs( off ) ) : worst;
				bad += last && blocked && fabs( off - 1.15 + 1.138845 ) > 0.001;
			}
		}
		printf( "  %s: rest off at most %.6f rad, %d off\n", stance ? "stance" : "swing", worst, bad );
		ENSURE( ( stance || ( bad == 0 && worst <= 0.001 ) ) && lpIw_GetStats( lpIcTwin_World( t ) ).saturationsTotal == 0 );
		lpIcTwin_Destroy( t );
	}
	return 0;
}

// A body wedged in a static's ghost patch (lpkUnghost: refused only while it reaches through the seam's outer surface
// no deeper than the band): on a ground 0.2 m thick, a wall of two static blocks (1 x 0.5 x 0.6 m, one on the other)
// and a stone ball (0.02 m) or box born in it: at the wall's foot 1 cm and 5 cm in (centre 1 cm up), and in the seam
// between the blocks 5 cm in; the control, a box dropped in the open. 600 ticks, sleep on, the wall added after the
// ground and before it. Bars (ruled): against the core with no patches (lpIwDef.ghosts false: no refusal, and none of
// 2e's seam handling either: Seams' merge, FindPairs' pairs not recycled), both orders: the lowest y, the
// settled y and z within 0.5 mm, asleep within 2 ticks, but for the ground last the 1 cm ball and the box at the foot,
// printed (2e's seam handling: patches kept with nothing refused give the rule's own numbers; §14); against Box3D in
// the first order: the settled y within 5 mm, asleep by Box3D's tick + 30, inside the wall's footprint; the control as
// the core with no patches. The first ticks' excursion is the order the two wedge rows are solved in (hash priority,
// the reverse of Box3D's: §14)
typedef struct Wedge
{
	double low, y, z;
	int rest;
	bool out; // its centre past the wall's footprint
} Wedge;

static Wedge WedgeRun( int which, int engine, bool groundLast ) // engine 0: Box3D, 1: the core, 2: no patches
{
	lpIwDef d = lpIw_DefaultDef();
	d.ghosts = engine != 2;
	lpIcTwin* t = lpIcTwin_Create( engine == 0, &d );
	lpIwBodyDef g = lpIcBox( 5, 0.1, 5, 0, -0.1, 0, 0 ), w0 = lpIcBox( 0.5, 0.25, 0.3, 0, 0.25, 0, 0 );
	lpIwBodyDef w1 = lpIcBox( 0.5, 0.25, 0.3, 0, 0.75, 0, 0 );
	const double at[6][2] = { { 0.2, 1.0 }, { 0.01, 0.29 }, { 0.01, 0.25 }, { 0.5, 0.25 }, { 0.5, 0.25 }, { 0.01, 0.25 } };
	lpIwBodyDef b = which == 0 ? lpIcBox( 0.03, 0.03, 0.03, 0, at[0][0], at[0][1], 2400 )
							   : lpIcBall( 0.02, 0, at[which][0], at[which][1], 2400 );
	b = which >= 4 ? lpIcBox( 0.02, 0.02, 0.02, 0, at[which][0], at[which][1], 2400 ) : b;
	if ( !groundLast )
	{
		lpIcTwin_Add( t, &g );
	}
	lpIcTwin_Add( t, &w0 );
	lpIcTwin_Add( t, &w1 );
	if ( groundLast )
	{
		lpIcTwin_Add( t, &g );
	}
	int i = lpIcTwin_Add( t, &b );
	Wedge r = { 9.0, 0.0, 0.0, -1, false };
	for ( int k = 0; k < 600; ++k )
	{
		lpIcTwin_Step( t );
		lpIcBodyRead x = lpIcTwin_Read( t, i );
		r.low = x.p[1] < r.low ? x.p[1] : r.low;
		r.rest = !x.awake && r.rest < 0 ? k + 1 : r.rest;
		r.y = x.p[1], r.z = x.p[2];
		r.out = r.out || fabs( x.p[0] ) > 0.5 || fabs( x.p[2] ) > ( which == 0 ? 1.1 : 0.3 );
	}
	lpIcTwin_Destroy( t );
	return r;
}

static int TestIworldGhostWedge( void )
{
	static const char* names[6] = { "the control, a box in the open", "a ball at the foot, 1 cm in",
									"a ball at the foot, 5 cm in", "a ball in the seam, 5 cm in",
									"a box in the seam, 5 cm in", "a box at the foot, 5 cm in" };
	for ( int which = 0; which < 6; ++which )
	{
		for ( int last = 0; last < 2; ++last )
		{
			Wedge on = WedgeRun( which, 1, last );
			Wedge off = WedgeRun( which, 2, last );
			printf( "  %s%s: lowest y %.4f, settled (y %.4f, z %.4f), asleep at %d%s; no patches %.4f (%.4f, %.4f), %d\n",
					names[which], last ? " (the ground last)" : "", on.low, on.y, on.z, on.rest, on.out ? ", out" : "",
					off.low, off.y, off.z, off.rest );
			bool seams = last && ( which == 1 || which == 5 ); // 2e's seam handling decides these (printed)
			ENSURE( seams || ( fabs( on.low - off.low ) <= 5e-4 && fabs( on.y - off.y ) <= 5e-4 &&
							   fabs( on.z - off.z ) <= 5e-4 ) );
			ENSURE( seams || ( on.rest >= 0 && off.rest >= 0 && abs( on.rest - off.rest ) <= 2 ) );
			if ( !last )
			{
				Wedge box3d = WedgeRun( which, 0, false );
				printf( "    Box3D: lowest y %.4f, settled (y %.4f, z %.4f), asleep at %d\n", box3d.low, box3d.y, box3d.z,
						box3d.rest );
				ENSURE( fabs( on.y - box3d.y ) <= 5e-3 && box3d.rest >= 0 && on.rest <= box3d.rest + 30 );
				ENSURE( which != 0 || ( on.low == off.low && on.y == off.y && on.z == off.z && on.rest == off.rest ) );
				ENSURE( !on.out );
			}
		}
	}
	return 0;
}

// The rule's threshold at the kernel (lpkCollide on a seam of two static slabs side by side, their tops one plane):
// a box (0.1 m) or a ball (0.02 m) pressed 1 cm into the left slab's covered side, reaching through the tops' plane
// 1.5 band (kept) or 0.5 band (refused): the band is the pair's at rest (LP_IW_SPECULATIVE, 2 cm), the flat side's
// offset out by the slop (5 mm). Gravity off, one step; the points of the row with the left slab, as prepare sees it
static int ghostSeen = -1;

static void GhostHook( const lpIWorld* w, const void* run, const lpkCollideArgs* sweep, bool after )
{
	const WakeRun* r = (const WakeRun*)run;
	for ( uint32_t k = 0; r && r->solve == lpkPrepareContacts && !after && k < r->count; ++k )
	{
		const lpkManifold* m = r->args->manifolds + r->args->list[k];
		ghostSeen = m->bodyA == 0u || m->bodyB == 0u ? (int)m->pointCount : ghostSeen;
	}
	(void)w, (void)sweep;
}

static int TestIworldGhostReach( void )
{
	for ( int ball = 0; ball < 2; ++ball )
	{
		for ( int deep = 0; deep < 2; ++deep )
		{
			lpIwDef d = lpIw_DefaultDef();
			d.gravity = 0.0, d.sleep = false;
			lpIcTwin* t = lpIcTwin_Create( false, &d );
			lpIwBodyDef s = lpIcBox( 1, 0.5, 1, -1, -0.5, 0, 0 ), n = lpIcBox( 1, 0.5, 1, 1, -0.5, 0, 0 );
			lpIcTwin_Add( t, &s );
			lpIcTwin_Add( t, &n );
			double reach = deep ? 0.03 : 0.01, below = reach - 0.005; // its lowest point under the tops
			double r = ball ? 0.02 : 0.1, in = deep ? 0.01 : 0.002;	  // into the left slab's side
			lpIwBodyDef b = ball ? lpIcBall( r, r - in, r - below, 0, 2400 ) : lpIcBox( r, r, r, r - in, r - below, 0, 2400 );
			lpIcTwin_Add( t, &b );
			ghostSeen = -1;
			lpIw_labHook = GhostHook;
			lpIcTwin_Step( t );
			lpIw_labHook = NULL;
			int points = ghostSeen < 0 ? 0 : ghostSeen;
			printf( "  a %s reaching %.1f band through the seam's flat side: %d points with the left slab\n",
					ball ? "ball" : "box", deep ? 1.5 : 0.5, points );
			ENSURE( deep ? points > 0 : points == 0 );
			lpIcTwin_Destroy( t );
		}
	}
	return 0;
}

int IworldTest( void )
{
	RUN_TEST( TestIworldRangeAnchors, MECHANISM );
	RUN_TEST( TestIworldTieFlag, MECHANISM );
	RUN_TEST( TestIworldRangeSpin, MECHANISM );
	RUN_TEST( TestIworldSqueezes, MECHANISM );
	RUN_TEST( TestIworldBornUnderSlab, MECHANISM );
	RUN_TEST( TestIworldScenes, MECHANISM );
	RUN_TEST( TestIworldDrops, MECHANISM );
	RUN_TEST( TestIworldGhostEdges, MECHANISM );
	RUN_TEST( TestIworldGhostWedge, MECHANISM );
	RUN_TEST( TestIworldGhostReach, MECHANISM );
	RUN_TEST( TestIworldCompounds, MECHANISM );
	RUN_TEST( TestIworldGyro, MECHANISM );
	RUN_TEST( TestIworldGuardW, MECHANISM );
	RUN_TEST( TestIworldJointHost, MECHANISM );
	RUN_TEST( TestIworldWake, MECHANISM );
	RUN_TEST( TestIworldHits, MECHANISM );
	RUN_TEST( TestIworldWeld, MECHANISM );
	RUN_TEST( TestIworldHinge, MECHANISM );
	RUN_TEST( TestIworldServo, MECHANISM );
	RUN_TEST( TestIworldBall, MECHANISM );
	RUN_TEST( TestIworldRope, MECHANISM );
	RUN_TEST( TestIworldLoads, MECHANISM );
	RUN_TEST( TestIworldWheels, MECHANISM );
	RUN_TEST( TestIworldBoard, MECHANISM );
	RUN_TEST( TestIworldLightBoard, MECHANISM );
	RUN_TEST( TestIworldQueries, MECHANISM );
	RUN_TEST( TestIworldLimbs, MECHANISM );
	RUN_TEST( TestIworldGravityScale, MECHANISM );
	RUN_TEST( TestIworldForces, MECHANISM );
	return 0;
}
