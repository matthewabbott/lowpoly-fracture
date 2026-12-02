// SPDX-License-Identifier: MIT
// Continuous collision (docs/research/m12-integer-core.md §4): a 5 cm ball and a 5 cm chip (a box, turned) at 10, 30
// and 68 m/s into a 5 cm piece, a 20 cm wall and its top edge, and the ground head on and grazing, over 16 launch
// phases of the tick: nothing tunnels and every hit lands. Sinking: pile200's deepest points over the drop (the 12 m/s
// impacts), against the statics and box on box apart. Box3D's results were pinned here before the integer core ran.
#include "test_macros.h"

#include "core.h"
#include "ictwin.h"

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

static lpIwBodyDef CcdBox( double hx, double hy, double hz, double x, double y, double z, double density )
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

// One shot: tunnelled (the projectile got past its target untouched) and hit (the target stopped or took it)
static void CcdShot( bool box3d, bool chip, double speed, int target, int phase, bool* tunnelled, bool* hit )
{
	lpIwDef d = lpIw_DefaultDef();
	d.sleep = false;
	d.gravity = 0.0; // straight shots: at 10 m/s a ball would fall 20 cm over its 2 m
	lpIcTwin* t = lpIcTwin_Create( box3d, &d );
	lpIwBodyDef ground = CcdBox( 20, 0.5, 20, 0, -0.5, 0, 0 );
	lpIcTwin_Add( t, &ground );
	int piece = -1;
	if ( target == CCD_PIECE )
	{
		lpIwBodyDef p = CcdBox( 0.025, 0.025, 0.025, 0, 0.025, 0, 2500 );
		piece = lpIcTwin_Add( t, &p );
	}
	else if ( target == CCD_WALL || target == CCD_EDGE )
	{
		lpIwBodyDef wall = CcdBox( 0.1, 1.0, 1.0, 0, 1.0, 0, 0 );
		lpIcTwin_Add( t, &wall );
	}
	// the projectile starts 2 m and a phase of a tick's travel short of its target
	double lead = 2.0 + speed / 60.0 * phase / 16.0;
	// the direction's cosine and sine: 45 degrees into the ground, 5 grazing it, else level (literals: no libm in inputs)
	double c = target == CCD_GROUND ? 0.7071067811865476 : target == CCD_GRAZE ? 0.9961946980917455 : 1.0;
	double s = target == CCD_GROUND ? 0.7071067811865476 : target == CCD_GRAZE ? 0.0871557427476582 : 0.0;
	double y = target == CCD_WALL ? 1.0 : 2.0125; // the edge: 12.5 mm over the top
	y = target == CCD_PIECE ? ( chip ? 0.05 : 0.03 ) : y;
	y = target >= CCD_GROUND ? 0.025 + lead * s : y;
	lpIwBodyDef b = CcdBox( 0.025, 0.025, 0.025, -0.125 - lead * c, y, 0, 2500 );
	b.p[0] = target >= CCD_GROUND ? -lead * c : target == CCD_PIECE ? -0.05 - lead : b.p[0];
	if ( chip )
	{
		double q[4] = { 0.2, 0.3, 0.1, 0.93 }, l = sqrt( 0.04 + 0.09 + 0.01 + 0.93 * 0.93 );
		for ( int k = 0; k < 4; ++k )
		{
			b.q[k] = q[k] / l;
		}
	}
	else
	{
		b.shape = LPK_SHAPE_SPHERE;
		b.radius = 0.025;
	}
	b.v[0] = speed * c;
	b.v[1] = -speed * s;
	int shot = lpIcTwin_Add( t, &b );
	*tunnelled = false;
	*hit = false;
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

typedef struct CcdCounts
{
	int tunnelled[2][3][CCD_TARGETS], missed[2][3][CCD_TARGETS]; // [ball, chip][10, 30, 68 m/s][target] of 16
} CcdCounts;

static const double ccdSpeeds[3] = { 10.0, 30.0, 68.0 };

static CcdCounts CcdRun( bool box3d )
{
	CcdCounts n = { 0 };
	for ( int chip = 0; chip < 2; ++chip )
	{
		for ( int v = 0; v < 3; ++v )
		{
			for ( int target = 0; target < CCD_TARGETS; ++target )
			{
				for ( int phase = 0; phase < 16; ++phase )
				{
					bool tunnelled, hit;
					CcdShot( box3d, chip != 0, ccdSpeeds[v], target, phase, &tunnelled, &hit );
					n.tunnelled[chip][v][target] += tunnelled ? 1 : 0;
					n.missed[chip][v][target] += hit ? 0 : 1;
				}
			}
		}
	}
	return n;
}

static void CcdPrint( const char* backend, const CcdCounts* n )
{
	for ( int chip = 0; chip < 2; ++chip )
	{
		for ( int v = 0; v < 3; ++v )
		{
			printf( "  %-5s %-4s %2.0f m/s, tunnelled/missed of 16:", backend, chip ? "chip" : "ball", ccdSpeeds[v] );
			for ( int target = 0; target < CCD_TARGETS; ++target )
			{
				printf( " %s %d/%d", ccdTargets[target], n->tunnelled[chip][v][target], n->missed[chip][v][target] );
			}
			printf( "\n" );
		}
	}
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
	for ( int i = 0; i < 3; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			double* x = axes[6 + 3 * i + j];
			x[0] = axes[i][1] * axes[3 + j][2] - axes[i][2] * axes[3 + j][1];
			x[1] = axes[i][2] * axes[3 + j][0] - axes[i][0] * axes[3 + j][2];
			x[2] = axes[i][0] * axes[3 + j][1] - axes[i][1] * axes[3 + j][0];
		}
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
// the deepest overlap over 300 ticks against the floor and walls and between boxes, m
static void CcdPile( bool box3d, int seed, double deepest[2] )
{
	lpIwDef d = lpIw_DefaultDef();
	lpIcTwin* t = lpIcTwin_Create( box3d, &d );
	enum
	{
		STATICS = 5,
		N = STATICS + 200
	};
	static double half[N][3], pos[N][3], rot[N][3][3];
	lpIwBodyDef pit[STATICS] = { CcdBox( 6, 0.5, 6, 0, -0.5, 0, 0 ), CcdBox( 0.25, 1.25, 2.5, 2.25, 1.25, 0, 0 ),
								 CcdBox( 0.25, 1.25, 2.5, -2.25, 1.25, 0, 0 ), CcdBox( 2.5, 1.25, 0.25, 0, 1.25, 2.25, 0 ),
								 CcdBox( 2.5, 1.25, 0.25, 0, 1.25, -2.25, 0 ) };
	lpRandom r;
	lpRandom_Seed( &r, (uint64_t)seed, 1 );
	for ( int k = 0; k < N; ++k )
	{
		lpIwBodyDef b = k < STATICS ? pit[k] : CcdBox( 0, 0, 0, 0, 0, 0, 1000 );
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
	deepest[0] = deepest[1] = 0.0;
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
					deepest[j >= STATICS] = fmax( deepest[j >= STATICS], depth );
				}
			}
		}
	}
	lpIcTwin_Destroy( t );
}

// Box3D's runs, recorded before the core ran these scenes: it sweeps only against statics, so it tunnels through the
// piece (a dynamic body) at every speed and nowhere else; its deepest points in pile200, cm, by seed
static const int ccdBox3dPiece[2][3] = { { 10, 14, 15 }, { 10, 14, 14 } };
static const double ccdBox3dPit[8] = { 3.0326, 1.8961, 2.0317, 1.3774, 2.1367, 1.3182, 2.3703, 1.7558 };
static const double ccdBox3dBoxes[8] = { 19.1075, 21.2675, 18.0660, 19.4769, 18.8706, 23.3583, 16.6272, 17.4452 };

// §4's bars: nothing tunnels and every hit lands; pile200's deepest point at most 3 cm, against the pit and box on box
#define CCD_SINK_BAR 0.03

static int CcdPiles( bool box3d )
{
	for ( int seed = 1; seed <= 8; ++seed )
	{
		double deepest[2];
		CcdPile( box3d, seed, deepest );
		printf( "  %-5s pile200 seed %d: deepest against the pit %.4f cm (Box3D %.4f), box on box %.4f cm (Box3D %.4f)\n",
				box3d ? "Box3D" : "core", seed, deepest[0] * 100, ccdBox3dPit[seed - 1], deepest[1] * 100,
				ccdBox3dBoxes[seed - 1] );
		if ( box3d )
		{
			ENSURE( fabs( deepest[0] * 100 - ccdBox3dPit[seed - 1] ) <= 0.01 * ccdBox3dPit[seed - 1] );
			ENSURE( fabs( deepest[1] * 100 - ccdBox3dBoxes[seed - 1] ) <= 0.01 * ccdBox3dBoxes[seed - 1] );
		}
		else
		{
			ENSURE( deepest[0] <= CCD_SINK_BAR && deepest[1] <= CCD_SINK_BAR );
		}
	}
	return 0;
}

// Box3D still gives what was recorded, so the bars stand on these scenes
static int TestCcdBox3D( void )
{
	CcdCounts n = CcdRun( true );
	CcdPrint( "Box3D", &n );
	for ( int chip = 0; chip < 2; ++chip )
	{
		for ( int v = 0; v < 3; ++v )
		{
			for ( int target = 0; target < CCD_TARGETS; ++target )
			{
				int piece = target == CCD_PIECE ? ccdBox3dPiece[chip][v] : 0;
				ENSURE( n.tunnelled[chip][v][target] == piece && n.missed[chip][v][target] == piece );
			}
		}
	}
	return CcdPiles( true );
}

int CcdTest( void )
{
	RUN_TEST( TestCcdBox3D, MECHANISM );
	return 0;
}
