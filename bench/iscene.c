// SPDX-License-Identifier: MIT
// iscene.c: the integer core's scenes, their hashes (iscene.h)
#include "iscene.h"
#include "ictwin.h"

#include <string.h>

// Scene 4 (3b's row 10): every joint on a ground 10 m wide, 240 ticks: row 5's ball chain (five 0.4 m links of 1 kg,
// cone 0.5) released level from a static at 3 m; row 6's 1 kg cube 1 m beside a static on a 2 m rope, dropped; a 1 m
// arm on a hinge (limits +-1.2) its servo to 0.8 rad; and 16 hubs of 0.6 m, 1.2 m apart, each with 20 cubes of 0.16 m
// welded to its four sides (one weld soft: 5 Hz), dropped from 2 m spinning, asleep by 140 (20 welds on one body, more
// than the 16 colours: rows in the remainder; 327 joints and 343 bodies awake, so 8 workers share the dispatches)
static void Joints( lpIcTwin* t )
{
	const double f[4] = { 0, 0.7071067811865476, 0, 0.7071067811865476 }, one[4] = { 0, 0, 0, 1 }; // z to x; none
	lpIwBodyDef g = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 ), a = lpIcBox( 0.05, 0.05, 0.05, 0, 3, 0, 0 );
	lpIwJointDef j = lpIw_DefaultJointDef();
	lpIcTwin_Add( t, &g );
	j.type = LPK_JOINT_BALL, j.cone = 0.5, j.bodyB = lpIcTwin_Add( t, &a );
	memcpy( j.qA, f, sizeof f ), memcpy( j.qB, f, sizeof f );
	for ( int i = 0; i < 5; ++i )
	{
		lpIwBodyDef b = lpIcBox( 0.2, 0.025, 0.025, 0.2 + 0.4 * i, 3, 0, 1000 );
		j.bodyA = j.bodyB, j.bodyB = lpIcTwin_Add( t, &b ), j.pA[0] = i ? 0.2 : 0, j.pB[0] = -0.2;
		lpIcTwin_AddJoint( t, &j );
	}
	lpIwBodyDef r = lpIcBox( 0.05, 0.05, 0.05, -3, 3, 0, 0 ), c = lpIcBox( 0.05, 0.05, 0.05, -2, 3, 0, 1000 );
	j = lpIw_DefaultJointDef(), j.type = LPK_JOINT_ROPE, j.length = 2;
	j.bodyA = lpIcTwin_Add( t, &r ), j.bodyB = lpIcTwin_Add( t, &c );
	lpIcTwin_AddJoint( t, &j );
	lpIwBodyDef h = lpIcBox( 0.1, 0.1, 0.1, 0, 1.5, -3, 0 ), arm = lpIcBox( 0.5, 0.05, 0.05, 0.6, 1.5, -3, 1000 );
	j = lpIw_DefaultJointDef(), j.type = LPK_JOINT_HINGE, j.lower = -1.2, j.upper = 1.2, j.motor = true;
	j.bodyA = lpIcTwin_Add( t, &h ), j.bodyB = lpIcTwin_Add( t, &arm ), j.pA[0] = 0.1, j.pB[0] = -0.5;
	lpIcTwin_SetServo( t, lpIcTwin_AddJoint( t, &j ), 0.8, 4, 0, 4, 200 );
	for ( int k = 0; k < 16 * 20; ++k ) // a hub's sides +x, -x, +z, -z; on each a 0.4 m square's corners and middle
	{
		double x = 1.5 + 1.2 * ( k / 20 % 4 ), z = 1.5 + 1.2 * ( k / 80 );
		lpIwBodyDef hub = lpIcBox( 0.3, 0.3, 0.3, x, 2, z, 500 );
		hub.w[0] = 1, hub.w[1] = 2 - 0.25 * ( k / 20 ), hub.w[2] = 0.5;
		j = k % 20 ? j : lpIw_DefaultJointDef();
		j.bodyA = k % 20 ? j.bodyA : lpIcTwin_Add( t, &hub );
		int m = k % 5; // 0-3 the corners, 4 the middle
		double s = k / 5 % 2 ? -0.38 : 0.38, u = m == 4 ? 0 : ( m % 2 ? 0.2 : -0.2 ), v = m == 4 ? 0 : ( m / 2 ? 0.2 : -0.2 );
		j.pA[0] = k % 20 < 10 ? s : u, j.pA[1] = v, j.pA[2] = k % 20 < 10 ? u : s, j.hertz = k % 20 == 7 ? 5 : 0;
		lpIwBodyDef b = lpIcBox( 0.08, 0.08, 0.08, x + j.pA[0], 2 + j.pA[1], z + j.pA[2], 800 );
		memcpy( b.w, hub.w, sizeof b.w ), memcpy( j.qA, one, sizeof one ), memcpy( j.qB, one, sizeof one );
		j.dampingRatio = 0.7, j.bodyB = lpIcTwin_Add( t, &b );
		lpIcTwin_AddJoint( t, &j );
	}
}

// Scene 5 (3c's row 11): an 857 kg box on four wheels (the rear two driven at 2.5 kN and held by the handbrake,
// brakes 4 kN, grip 1, sliding 0.8) on a ground 200 m wide, 240 ticks: settled for 30, launched for 80, turned for 60
// (the front two at 0.2 rad, throttle 0.4), braked from 170, the handbrake on from 200
static void Car( lpIcTwin* t, lpIwWheelDef* d, int* wheel )
{
	lpIwBodyDef g = lpIcBox( 100, 0.5, 100, 0, -0.5, 0, 0 ), c = lpIcBox( 0.85, 0.3, 2.1, 0, 1, -40, 200 );
	lpIcTwin_Add( t, &g );
	lpIwWheelDef e = { .chassis = lpIcTwin_Add( t, &c ), .mount = { 0, -0.3, 0 }, .radius = 0.36, .width = 0.24,
					   .restLength = 0.5, .maxLength = 0.5, .stiffness = 20000, .damping = 2000, .grip = 1,
					   .slidingGrip = 0.8, .handbrakeGrip = 0.5, .rollFactor = 0.5, .rollingResistance = 0.01,
					   .brakeForce = 4000, .maxSpeed = 30 };
	for ( int i = 0; i < 4; ++i ) // 0, 1 the rear; 1, 3 the left
	{
		d[i] = e, d[i].mount[0] = i & 1 ? 0.78 : -0.78, d[i].mount[2] = i & 2 ? 1.35 : -1.35;
		d[i].driveForce = i < 2 ? 2500 : 0, d[i].handbrake = i < 2;
		wheel[i] = lpIw_AddWheel( lpIcTwin_World( t ), d + i );
	}
}
static void CarTick( lpIcTwin* t, const lpIwWheelDef* d, const int* wheel, int k )
{
	lpIWorld* w = lpIcTwin_World( t );
	double p[3], q[4], flat[4] = { 0, 1, 0, 0 };
	lpIw_GetPosition( w, d[0].chassis, p );
	lpIw_GetRotation( w, d[0].chassis, q );
	for ( int i = 0; i < 4; ++i )
	{
		bool turn = i >= 2 && k >= 110 && k < 170; // 0.2 rad about y
		lpIwWheelTick s = { .frame = { 0, turn ? 0.0998334166468282 : 0, 0, turn ? 0.9950041652780258 : 1 },
							.throttle = k < 30 || k >= 170 ? 0 : ( k < 110 ? 1 : 0.4 ), .brake = k >= 170,
							.supply = 1, .handbrake = k >= 200 };
		lpIcPlaneCast( p, q, d + i, flat, 0, &s );
		s.friction = 0.6;
		lpIw_SetWheel( w, wheel[i], &s );
	}
}

// An integer-core scene, its hash (pool NULL: 1 worker): 0 stack10 (ten 0.5 m cubes, 120 ticks: asleep by 41), 1
// pile200 (as test_iccd.c's CcdPile, seed 1: 200 boxes dropped into a pit, 300 ticks), 2 S15's seam (two static slabs
// end to end, their ghost patches built in doubles and hashed too, five crates slid across: flat, pitched 3 and yawed
// 20 degrees, both; 3 and 8 m/s; 240 ticks), 3 pile200 of rocks, 4 the joints (Joints), 5 the car (Car)
uint64_t lpIScene_Run( int scene, lpTaskPool* pool )
{
	lpIwDef d = lpIw_DefaultDef();
	d.pool = pool;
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
	else if ( scene == 4 )
	{
		Joints( t );
	}
	lpIwWheelDef car[4];
	int wheel[4];
	if ( scene == 5 )
	{
		Car( t, car, wheel );
	}
	for ( int k = 0; k < ( scene == 1 || scene == 3 ? 300 : ( scene == 0 ? 120 : 240 ) ); ++k )
	{
		if ( scene == 5 )
		{
			CarTick( t, car, wheel, k );
		}
		lpIcTwin_Step( t );
	}
	uint64_t hash = lpIw_Hash( lpIcTwin_World( t ) );
	hash = scene == 2 ? lpMix64( hash ^ lpIw_HashGhosts( lpIcTwin_World( t ) ) ) : hash;
	lpIcTwin_Destroy( t );
	return hash;
}
