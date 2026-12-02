// SPDX-License-Identifier: MIT
// Continuous collision (docs/research/m12-integer-core.md §4): a 5 cm ball and a 5 cm chip (a box, turned) at 10, 30
// and 68 m/s into a 5 cm piece, a 20 cm wall and its top edge, and the ground head on and grazing, over 16 launch
// phases of the tick: nothing tunnels and every hit lands. Sinking: pile200's deepest points over the drop (the 12 m/s
// impacts) and settled, against the statics and box on box apart. Box3D's results were pinned here before the integer
// core ran.
#include "test_macros.h"

#include "core.h"
#include "ictwin.h"
#include "tasks.h"

#include <stdlib.h>
#include <string.h>

enum
{
	CCD_PIECE,
	CCD_WALL,
	CCD_EDGE,
	CCD_GROUND,
	CCD_GRAZE,
	CCD_TARGETS
};

static const char* ccdTargets[CCD_TARGETS] = { "piece", "wall", "edge", "ground", "graze" };

// One shot: tunnelled (the projectile got past its target untouched) and hit (the target stopped or took it)
static void CcdShot( bool box3d, bool chip, double speed, int target, int phase, bool* tunnelled, bool* hit )
{
	lpIcTwin* t = lpIcTwin_Ground( box3d, 20, 0.0 ); // no gravity, straight shots: at 10 m/s a ball would fall 20 cm
	lpIwBodyDef p = target == CCD_PIECE ? lpIcBox( 0.025, 0.025, 0.025, 0, 0.025, 0, 2500 ) // the piece, or the wall
										: lpIcBox( 0.1, 1.0, 1.0, 0, 1.0, 0, 0 );
	int piece = target <= CCD_EDGE ? lpIcTwin_Add( t, &p ) : -1;
	piece = target == CCD_PIECE ? piece : -1;
	// the projectile starts 2 m and a phase of a tick's travel short of its target
	double lead = 2.0 + speed / 60.0 * phase / 16.0;
	// the direction's cosine and sine: 45 degrees into the ground, 5 grazing it, else level (literals: no libm in inputs)
	double c = target == CCD_GROUND ? 0.7071067811865476 : target == CCD_GRAZE ? 0.9961946980917455 : 1.0;
	double s = target == CCD_GROUND ? 0.7071067811865476 : target == CCD_GRAZE ? 0.0871557427476582 : 0.0;
	double y = target == CCD_WALL ? 1.0 : 2.0125; // the edge: 12.5 mm over the top
	y = target == CCD_PIECE ? ( chip ? 0.05 : 0.03 ) : y;
	y = target >= CCD_GROUND ? 0.025 + lead * s : y;
	lpIwBodyDef b = lpIcBox( 0.025, 0.025, 0.025, -0.125 - lead * c, y, 0, 2500 );
	b.p[0] = target >= CCD_GROUND ? -lead * c : target == CCD_PIECE ? -0.05 - lead : b.p[0];
	double q[4] = { 0.2, 0.3, 0.1, 0.93 }, l = sqrt( 0.04 + 0.09 + 0.01 + 0.93 * 0.93 );
	for ( int k = 0; chip && k < 4; ++k )
	{
		b.q[k] = q[k] / l;
	}
	b.shape = chip ? b.shape : LPK_SHAPE_SPHERE;
	b.radius = chip ? b.radius : 0.025;
	b.v[0] = speed * c;
	b.v[1] = -speed * s;
	int shot = lpIcTwin_Add( t, &b );
	*tunnelled = *hit = false;
	lpIcBodyRead last = lpIcTwin_Read( t, shot );
	for ( int k = 0; k < 2 + (int)( lead * 60.0 / speed ) + 10; ++k )
	{
		lpIcTwin_Step( t );
		lpIcBodyRead r = lpIcTwin_Read( t, shot );
		if ( piece >= 0 )
		{
			lpIcBodyRead p = lpIcTwin_Read( t, piece );
			*hit = *hit || fabs( p.v[0] ) > 1.0;
			*tunnelled = *tunnelled || ( r.p[0] > p.p[0] + 0.05 && *hit == false );
		}
		else if ( target == CCD_WALL || target == CCD_EDGE )
		{
			// through the wall's plane below its top (over the edge is no tunnel)
			double f = last.p[0] < 0.0 && r.p[0] >= 0.0 ? -last.p[0] / ( r.p[0] - last.p[0] ) : -1.0;
			*hit = *hit || r.v[0] < 0.5 * speed;
			*tunnelled = *tunnelled || ( f >= 0.0 && last.p[1] + f * ( r.p[1] - last.p[1] ) < 2.0 );
		}
		else
		{
			*hit = *hit || r.v[1] > -0.5 * speed * s;
			*tunnelled = *tunnelled || r.p[1] < 0.0;
		}
		last = r;
	}
	lpIcTwin_Destroy( t );
}

static const double ccdSpeeds[3] = { 10.0, 30.0, 68.0 };

// Box3D's runs, recorded before the integer core ran these scenes: it sweeps only against statics, so it tunnels
// through the piece (a dynamic body) in this many phases of 16 at every speed, and nowhere else
static const int ccdBox3dPiece[2][3] = { { 10, 14, 15 }, { 10, 14, 14 } };

// Every shot on a backend, printed; tunnelled and missed equal a cell's expected count: Box3D's recorded, the core's 0
// (§4's bar), the chip at 68 m/s into the wall included since the edge's slack stopped growing past 2 cm (narrow.c)
static int CcdShots( bool box3d )
{
	for ( int chip = 0; chip < 2; ++chip )
	{
		for ( int v = 0; v < 3; ++v )
		{
			printf( "  %-5s %-4s %2.0f m/s, tunnelled/missed of 16:", box3d ? "Box3D" : "core", chip ? "chip" : "ball",
					ccdSpeeds[v] );
			int bad = 0;
			for ( int target = 0; target < CCD_TARGETS; ++target )
			{
				int tunnelled = 0, missed = 0;
				for ( int phase = 0; phase < 16; ++phase )
				{
					bool tu, hit;
					CcdShot( box3d, chip != 0, ccdSpeeds[v], target, phase, &tu, &hit );
					tunnelled += tu ? 1 : 0;
					missed += hit ? 0 : 1;
				}
				int expected = box3d && target == CCD_PIECE ? ccdBox3dPiece[chip][v] : 0;
				bad += tunnelled == expected && missed == expected ? 0 : 1;
				printf( " %s %d/%d", ccdTargets[target], tunnelled, missed );
			}
			printf( "\n" );
			ENSURE( bad == 0 );
		}
	}
	return 0;
}

// The depth of two boxes' overlap by the separating axes (0 apart): the boxes' 6 face normals and 9 edge crosses
static double CcdDepth( const double pa[3], const double ra[3][3], const double ha[3], const double pb[3],
						const double rb[3][3], const double hb[3] )
{
	double axes[15][3], d[3] = { pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2] }, depth = 1e9;
	for ( int i = 0; i < 3; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			axes[i][k] = ra[k][i];
			axes[3 + i][k] = rb[k][i];
		}
	}
	for ( int i = 0; i < 9; ++i )
	{
		double *x = axes[6 + i], *u = axes[i / 3], *v = axes[3 + i % 3];
		x[0] = u[1] * v[2] - u[2] * v[1];
		x[1] = u[2] * v[0] - u[0] * v[2];
		x[2] = u[0] * v[1] - u[1] * v[0];
	}
	for ( int a = 0; a < 15; ++a )
	{
		double* x = axes[a];
		double l = sqrt( x[0] * x[0] + x[1] * x[1] + x[2] * x[2] );
		if ( l < 1e-6 )
		{
			continue;
		}
		double reach = 0.0;
		for ( int i = 0; i < 3; ++i )
		{
			reach += ha[i] * fabs( x[0] * ra[0][i] + x[1] * ra[1][i] + x[2] * ra[2][i] ) / l;
			reach += hb[i] * fabs( x[0] * rb[0][i] + x[1] * rb[1][i] + x[2] * rb[2][i] ) / l;
		}
		depth = fmin( depth, reach - fabs( x[0] * d[0] + x[1] * d[1] + x[2] * d[2] ) / l );
	}
	return fmax( depth, 0.0 );
}

static void CcdMatrix( const double q[4], double r[3][3] )
{
	double x = q[0], y = q[1], z = q[2], s = q[3];
	double m[3][3] = { { 1 - 2 * ( y * y + z * z ), 2 * ( x * y - s * z ), 2 * ( x * z + s * y ) },
					   { 2 * ( x * y + s * z ), 1 - 2 * ( x * x + z * z ), 2 * ( y * z - s * x ) },
					   { 2 * ( x * z - s * y ), 2 * ( y * z + s * x ), 1 - 2 * ( x * x + y * y ) } };
	memcpy( r, m, sizeof( m ) );
}

// pile200 (the toy's): 200 boxes of 0.2 to 0.4 m sides, turned at random, in 8 layers of 5 x 5 from 3 m up into a pit;
// the deepest overlap against the floor and walls and between boxes, m: over 300 ticks, then settled (ticks 150-299);
// the core's hash at the end (on a pool's workers when given)
static uint64_t CcdPile( bool box3d, int seed, double deepest[4], lpTaskPool* pool )
{
	lpIwDef d = lpIw_DefaultDef();
	d.pool = pool;
	lpIcTwin* t = lpIcTwin_Create( box3d, &d );
	enum
	{
		STATICS = 5,
		N = STATICS + 200
	};
	static double half[N][3], pos[N][3], rot[N][3][3];
	lpIwBodyDef pit[STATICS] = { lpIcBox( 6, 0.5, 6, 0, -0.5, 0, 0 ), lpIcBox( 0.25, 1.25, 2.5, 2.25, 1.25, 0, 0 ),
								 lpIcBox( 0.25, 1.25, 2.5, -2.25, 1.25, 0, 0 ), lpIcBox( 2.5, 1.25, 0.25, 0, 1.25, 2.25, 0 ),
								 lpIcBox( 2.5, 1.25, 0.25, 0, 1.25, -2.25, 0 ) };
	lpRandom r;
	lpRandom_Seed( &r, (uint64_t)seed, 1 );
	for ( int k = 0; k < N; ++k )
	{
		lpIwBodyDef b = k < STATICS ? pit[k] : lpIcBox( 0, 0, 0, 0, 0, 0, 1000 );
		if ( k >= STATICS )
		{
			int layer = ( k - STATICS ) / 25, cell = ( k - STATICS ) % 25;
			for ( int i = 0; i < 3; ++i )
			{
				b.half[i] = 0.1 + 0.1 * lpRandom_Float( &r );
			}
			b.p[0] = -1.4 + 0.7 * ( cell % 5 );
			b.p[1] = 3.0 + 0.7 * layer;
			b.p[2] = -1.4 + 0.7 * ( cell / 5 );
			double l = 0.0;
			for ( int i = 0; i < 4; ++i )
			{
				b.q[i] = lpRandom_Float( &r ) - 0.5;
				l += b.q[i] * b.q[i];
			}
			for ( int i = 0; i < 4; ++i )
			{
				b.q[i] /= sqrt( l );
			}
		}
		memcpy( half[k], b.half, sizeof( half[k] ) );
		memcpy( pos[k], b.p, sizeof( pos[k] ) );
		CcdMatrix( b.q, rot[k] );
		lpIcTwin_Add( t, &b );
	}
	memset( deepest, 0, 4 * sizeof( double ) );
	for ( int tick = 0; tick < 300; ++tick )
	{
		lpIcTwin_Step( t );
		for ( int k = STATICS; k < N; ++k )
		{
			lpIcBodyRead b = lpIcTwin_Read( t, k );
			memcpy( pos[k], b.p, sizeof( pos[k] ) );
			CcdMatrix( b.q, rot[k] );
		}
		for ( int k = STATICS; k < N; ++k )
		{
			for ( int j = 0; j < k; ++j )
			{
				double dx = pos[k][0] - pos[j][0], dy = pos[k][1] - pos[j][1], dz = pos[k][2] - pos[j][2];
				double reach = sqrt( half[k][0] * half[k][0] + half[k][1] * half[k][1] + half[k][2] * half[k][2] ) +
							   sqrt( half[j][0] * half[j][0] + half[j][1] * half[j][1] + half[j][2] * half[j][2] );
				if ( dx * dx + dy * dy + dz * dz < reach * reach )
				{
					double depth = CcdDepth( pos[j], rot[j], half[j], pos[k], rot[k], half[k] );
					int kind = j >= STATICS;
					deepest[kind] = fmax( deepest[kind], depth );
					deepest[2 + kind] = tick >= 150 ? fmax( deepest[2 + kind], depth ) : 0.0;
				}
			}
		}
	}
	uint64_t hash = box3d ? 0u : lpIw_Hash( lpIcTwin_World( t ) );
	lpIcTwin_Destroy( t );
	return hash;
}

// Box3D's deepest points in pile200 over 300 ticks, cm, by seed (recorded before the core ran)
static const double ccdBox3dPit[8] = { 3.0326, 1.8961, 2.0317, 1.3774, 2.1367, 1.3182, 2.3703, 1.7558 };
static const double ccdBox3dBoxes[8] = { 19.1075, 21.2675, 18.0660, 19.4769, 18.8706, 23.3583, 16.6272, 17.4452 };

// §4's sinking bars: (a) settled, every seed's deepest point at most 3 cm, both kinds; (b) over the 300 ticks (the
// drop's 12 m/s impacts) box on box, the worst of 8 seeds no deeper than Box3D's worst; (c) against the pit likewise,
// printed only: 2c's gate, with the box sweeps against statics. Box3D: the recorded numbers, within 1%. The core's
// hash the same at 8 workers on every seed
static int CcdPiles( bool box3d )
{
	double worst[2] = { 0.0, 0.0 }, d8[4];
	lpTaskPool* pool = box3d ? NULL : lpTaskPool_Create( 8 );
	int same = 0;
	for ( int seed = 1; seed <= 8; ++seed )
	{
		double d[4];
		uint64_t hash = CcdPile( box3d, seed, d, NULL );
		same += box3d || CcdPile( false, seed, d8, pool ) == hash ? 1 : 0;
		printf( "  %-5s pile200 seed %d, cm: against the pit %.4f (Box3D %.4f), box on box %.4f (Box3D %.4f); settled "
				"%.4f, %.4f\n",
				box3d ? "Box3D" : "core", seed, d[0] * 100, ccdBox3dPit[seed - 1], d[1] * 100, ccdBox3dBoxes[seed - 1],
				d[2] * 100, d[3] * 100 );
		worst[0] = fmax( worst[0], d[0] * 100 );
		worst[1] = fmax( worst[1], d[1] * 100 );
		ENSURE( !box3d || fabs( d[0] * 100 - ccdBox3dPit[seed - 1] ) <= 0.01 * ccdBox3dPit[seed - 1] );
		ENSURE( !box3d || fabs( d[1] * 100 - ccdBox3dBoxes[seed - 1] ) <= 0.01 * ccdBox3dBoxes[seed - 1] );
		ENSURE( box3d || ( d[2] <= 0.03 && d[3] <= 0.03 ) );
	}
	printf( "  %-5s pile200 worst of 8, cm: against the pit %.4f (Box3D's 3.0326: 2c's gate), box on box %.4f (bar "
			"23.3583)\n",
			box3d ? "Box3D" : "core", worst[0], worst[1] );
	printf( "  %-5s pile200 at 8 workers: %s\n", box3d ? "Box3D" : "core",
			box3d ? "not run" : same == 8 ? "the hash the same on every seed" : "a hash differs" );
	lpTaskPool_Destroy( pool );
	ENSURE( box3d || ( worst[1] <= 23.3583 && same == 8 ) );
	return 0;
}

static int TestCcdBox3D( void )
{
	return CcdShots( true ) != 0 ? 1 : CcdPiles( true );
}

static int TestCcdCore( void )
{
	return CcdShots( false ) != 0 ? 1 : CcdPiles( false );
}

int CcdTest( void )
{
	RUN_TEST( TestCcdBox3D, MECHANISM );
	RUN_TEST( TestCcdCore, MECHANISM );
	return 0;
}
