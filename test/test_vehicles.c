// SPDX-License-Identifier: MIT
// Vehicles: wheels that hold a chassis up, grip, stay stable at speed, and come off when they should.

#include "lpf/lplab.h"
#include "test_machines.h"
#include "test_macros.h"

#include <math.h>

// A flat static strip of ground along z, from z0 to z1, top at y = 0. An object spans +-128 m in its own frame, so a
// strip longer than 200 m is several objects end to end, each with its own transform: a car crosses their seams as it
// crosses plain ground (TestWheelHighSpeedStable does at 40 m/s; TestGroundOfTwoObjects, suite fracture, has a twin
// to compare)
static void AddStrip( Sim* s, float halfWidth, float z0, float z1 )
{
	int count = (int)ceilf( ( z1 - z0 ) / 200.0f );
	count = count < 1 ? 1 : count;
	float length = ( z1 - z0 ) / (float)count;
	for ( int k = 0; k < count; ++k )
	{
		float a = k == 0 ? z0 : z0 + (float)k * length;
		float b = k == count - 1 ? z1 : z0 + (float)( k + 1 ) * length;
		lpPartDef part = BoxPart( lpVec3_zero, (lpVec3){ halfWidth, 0.5f, 0.5f * ( b - a ) }, lp_ground );
		part.anchored = true;
		lpObjectDef def = ObjectAt( (lpPos){ 0.0f, -0.5f, 0.5f * ( a + b ) }, &part, 1, true );
		int body = lpCreateObject( s->world, &def );
		LP_ASSERT( body >= 0 );
		(void)body;
	}
}

static int AddStatic( Sim* s, lpVec3 center, lpVec3 half, lpQuat q, int material )
{
	lpPartDef part = BoxPart( lpVec3_zero, half, material );
	part.anchored = true;
	lpObjectDef def = ObjectAt( lpToPos( center ), &part, 1, true );
	def.transform.q = q;
	return lpCreateObject( s->world, &def );
}

typedef struct Car
{
	int body;
	int vehicle;
} Car;

// A box car facing +z: a wooden chassis (length 4 m, width 1.8 m, `height` thick, in `parts` slabs along z) on four
// wheels at its bottom corners, rear-wheel drive, front steering, handbrake on the rear. The chassis's bottom is at
// `bottom`; at rest on flat ground it sits about 0.72 m up.
static Car AddCar( Sim* s, lpVec3 at, lpQuat q, float bottom, float height, int parts, lpVec3 velocity )
{
	lpPartDef slabs[4];
	float length = 4.0f / (float)parts;
	for ( int i = 0; i < parts; ++i )
	{
		slabs[i] = BoxPart( (lpVec3){ 0.0f, 0.5f * height, -2.0f + ( (float)i + 0.5f ) * length },
							(lpVec3){ 0.9f, 0.5f * height, 0.5f * length }, lp_wood );
		slabs[i].color = 0x3060A0u;
		slabs[i].grainAxis = (lpVec3){ 0.0f, 0.0f, 1.0f };
	}
	lpObjectDef def = ObjectAt( (lpPos){ at.x, at.y + bottom, at.z }, slabs, parts, false );
	def.transform.q = q;
	def.linearVelocity = velocity;
	Car car;
	car.body = lpCreateObject( s->world, &def );

	lpWheelDef wheels[4];
	for ( int i = 0; i < 4; ++i )
	{
		float x = ( i & 1 ) ? 0.8f : -0.8f;
		float z = ( i & 2 ) ? 1.4f : -1.4f; // wheels 2 and 3 in front
		lpVec3 local = { x, 0.0f, z };
		lpVec3 world = lpRotateVector( q, local );
		wheels[i] = lpDefaultWheelDef();
		wheels[i].mount = (lpPos){ at.x + world.x, at.y + bottom + world.y, at.z + world.z };
		wheels[i].driveShare = ( i & 2 ) ? 0.0f : 0.5f;
		wheels[i].steerFactor = ( i & 2 ) ? 1.0f : 0.0f;
		wheels[i].handbrake = ( i & 2 ) == 0;
	}
	lpVehicleDef vd = lpDefaultVehicleDef();
	vd.body = car.body;
	vd.forward = lpRotateVector( q, (lpVec3){ 0.0f, 0.0f, 1.0f } );
	vd.up = lpRotateVector( q, (lpVec3){ 0.0f, 1.0f, 0.0f } );
	vd.wheels = wheels;
	vd.wheelCount = 4;
	car.vehicle = lpCreateVehicle( s->world, &vd );
	return car;
}

static lpWorldTransform Pose( const Sim* s, int body )
{
	lpWorldTransform xf = { 0 };
	lpWorld_GetBodyTransform( s->world, body, &xf );
	return xf;
}

static float Upright( const Sim* s, int body )
{
	return lpRotateVector( Pose( s, body ).q, (lpVec3){ 0.0f, 1.0f, 0.0f } ).y;
}

static void Drive( Sim* s, int vehicle, float throttle, float brake, float steer, bool handbrake )
{
	lpVehicleControl c = { throttle, brake, steer, handbrake };
	lpWorld_SetVehicleControl( s->world, vehicle, &c );
}

// At rest each spring carries a quarter of the car: it sags mg / 4k (g / omega^2 at the default stiffness), and the
// parked car falls asleep
static int TestWheelRestHeight( void )
{
	Sim s = CreateSim( -1 );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.85f, 0.4f, 1, lpVec3_zero );
	ENSURE( car.vehicle == 0 );
	int asleepAt = -1;
	for ( int t = 0; t < 180; ++t )
	{
		Run( &s, 1 );
		if ( asleepAt < 0 && lpPhys_IsAwake( s.world->phys, s.world->bodies.data[car.body].id ) == false )
		{
			asleepAt = t;
		}
	}
	float sag = 10.0f / ( ( 2.0f * 3.14159265f * 1.4f ) * ( 2.0f * 3.14159265f * 1.4f ) );
	for ( int i = 0; i < 4; ++i )
	{
		lpWheelState ws = lpWorld_GetWheelState( s.world, lpWorld_GetVehicleWheel( s.world, car.vehicle, i ) );
		ENSURE( ws.alive && ws.grounded );
		ENSURE_NEAR( 0.5f - ws.length, sag, 0.05f * sag );
		ENSURE_NEAR( ws.load, 0.25f * lpPhys_GetMass( s.world->phys, s.world->bodies.data[car.body].id ) * 10.0f, 30.0f );
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  sag %.3f m, asleep at tick %d, %d of %d wheels grounded\n", 0.5f - lpWorld_GetWheelState( s.world, lpWorld_GetVehicleWheel( s.world, car.vehicle, 0 ) ).length,
			asleepAt, vs.grounded, vs.attached );
	ENSURE( vs.body == car.body && vs.grounded == 4 && vs.driven == 2 && vs.steerable == 2 );
	ENSURE( asleepAt >= 0 && asleepAt < 120 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// A slab resting on a parked car freezes (it rests on a linked body at rest) and comes loose with the car: a stone
// striking the car's nose wakes it, and so does driving off, which the frozen slab must never jam
static int TestCarUnderRubbleFree( void )
{
	Sim s = CreateSim( -1 );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.85f, 0.4f, 1, lpVec3_zero );
	lpPartDef slab = BoxPart( lpVec3_zero, (lpVec3){ 0.7f, 0.1f, 0.7f }, lp_stone );
	lpObjectDef def = ObjectAt( (lpPos){ 0.0f, 1.5f, 0.0f }, &slab, 1, false );
	int rock = lpCreateObject( s.world, &def );
	const lpBody* b = s.world->bodies.data + rock;
	int frozen[2] = { -1, -1 }, woke[2] = { -1, -1 };
	for ( int round = 0; round < 2; ++round )
	{
		for ( int t = 0; t < 240 && frozen[round] < 0; ++t )
		{
			Run( &s, 1 );
			frozen[round] = b->kind == lp_kindRubble && b->frozenOnLink ? t : -1;
		}
		ENSURE( frozen[round] >= 0 );
		if ( round == 0 ) // a stone dropped on the car's nose, clear of the slab
		{
			lpPartDef stone = BoxPart( lpVec3_zero, (lpVec3){ 0.15f, 0.15f, 0.15f }, lp_stone );
			def = ObjectAt( (lpPos){ 0.0f, 2.5f, 1.6f }, &stone, 1, false );
			lpCreateObject( s.world, &def );
		}
		else
		{
			Drive( &s, car.vehicle, 1.0f, 0.0f, 0.0f, false );
		}
		for ( int t = 0; t < 40 && woke[round] < 0; ++t )
		{
			Run( &s, 1 );
			woke[round] = b->kind == lp_kindDebris ? t : -1;
		}
	}
	float z0 = (float)Pose( &s, car.body ).p.z;
	Run( &s, 120 );
	float moved = (float)Pose( &s, car.body ).p.z - z0;
	printf( "  slab frozen on the car after %d ticks, woken %d ticks after a stone hit the car; frozen again after %d, woken %d ticks "
			"after the throttle; the car drove %.2f m in 2 s\n", frozen[0], woke[0], frozen[1], woke[1], (double)moved );
	ENSURE( woke[0] >= 0 && woke[1] >= 0 );
	ENSURE( moved > 3.0f );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// 40 m/s down a long straight for ten seconds: it stays finite, upright, on course and at speed
static int TestWheelHighSpeedStable( void )
{
	Sim s = CreateSim( -1 );
	AddStrip( &s, 12.0f, -20.0f, 480.0f );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.75f, 0.4f, 1, (lpVec3){ 0.0f, 0.0f, 40.0f } );
	Drive( &s, car.vehicle, 1.0f, 0.0f, 0.0f, false );
	float worstUp = 1.0f, worstDrift = 0.0f, lowest = 1e9f, highest = -1e9f;
	for ( int t = 0; t < 600; ++t )
	{
		Run( &s, 1 );
		lpWorldTransform xf = Pose( &s, car.body );
		ENSURE( isfinite( (float)xf.p.x ) && isfinite( (float)xf.p.y ) && isfinite( (float)xf.p.z ) );
		worstUp = fminf( worstUp, Upright( &s, car.body ) );
		worstDrift = fmaxf( worstDrift, fabsf( (float)xf.p.x ) );
		if ( t > 60 )
		{
			lowest = fminf( lowest, (float)xf.p.y );
			highest = fmaxf( highest, (float)xf.p.y );
		}
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  after 600 ticks: z %.1f m, speed %.2f m/s, drift %.3f m, worst upright %.4f, bounce %.3f m\n",
			(double)Pose( &s, car.body ).p.z, vs.speed, worstDrift, worstUp, highest - lowest );
	ENSURE( worstUp > 0.99f && worstDrift < 1.0f && highest - lowest < 0.05f );
	ENSURE( vs.speed > 38.0f && vs.attached == 4 );
	DestroySim( &s );
	return 0;
}

// Full lock at 30 m/s: it slides (the tyres give at their friction circle) instead of rolling over
static int TestWheelSteerNoFlip( void )
{
	lpWorldDef ld = lpDefaultWorldDef();
	Sim s = CreateSimDef( ld, -1 );
	AddStatic( &s, (lpVec3){ 0.0f, -0.5f, 0.0f }, (lpVec3){ 120.0f, 0.5f, 120.0f }, lpQuat_identity, lp_ground );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, -100.0f }, lpQuat_identity, 0.75f, 0.4f, 1, (lpVec3){ 0.0f, 0.0f, 30.0f } );
	Drive( &s, car.vehicle, 0.0f, 0.0f, 0.0f, false );
	Run( &s, 30 );
	Drive( &s, car.vehicle, 0.0f, 0.0f, 1.0f, false );
	float worstUp = 1.0f;
	float slip = 0.0f;
	for ( int t = 0; t < 180; ++t )
	{
		Run( &s, 1 );
		worstUp = fminf( worstUp, Upright( &s, car.body ) );
		for ( int i = 0; i < 4; ++i )
		{
			slip = fmaxf( slip, lpWorld_GetWheelState( s.world, lpWorld_GetVehicleWheel( s.world, car.vehicle, i ) ).slip );
		}
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  worst upright %.3f, speed after %.1f m/s, worst slip %.1f m/s\n", worstUp, vs.speed, slip );
	ENSURE( worstUp > 0.7f && vs.grounded >= 3 );
	DestroySim( &s );
	return 0;
}

// A 20 cm kerb at 15 m/s: the wheels roll up it (the tyre's cast is round), and the car is not launched
static int TestWheelKerb( void )
{
	Sim s = CreateSim( -1 );
	AddStrip( &s, 12.0f, -40.0f, 120.0f );
	AddStatic( &s, (lpVec3){ 0.0f, 0.1f, 20.0f + 30.0f }, (lpVec3){ 8.0f, 0.1f, 30.0f }, lpQuat_identity, lp_stone );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.75f, 0.4f, 1, (lpVec3){ 0.0f, 0.0f, 15.0f } );
	Drive( &s, car.vehicle, 0.3f, 0.0f, 0.0f, false );
	Run( &s, 30 );
	float rest = (float)Pose( &s, car.body ).p.y;
	float highest = rest;
	float worstUp = 1.0f;
	for ( int t = 0; t < 120; ++t )
	{
		Run( &s, 1 );
		highest = fmaxf( highest, (float)Pose( &s, car.body ).p.y );
		worstUp = fminf( worstUp, Upright( &s, car.body ) );
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  rose %.3f m over the 0.2 m kerb, worst upright %.3f, now at z %.1f, %d wheels on\n", highest - rest, worstUp,
			(double)Pose( &s, car.body ).p.z, vs.attached );
	ENSURE( (float)Pose( &s, car.body ).p.z > 40.0f ); // it went over
	ENSURE( highest - rest < 0.5f && worstUp > 0.9f && vs.attached == 4 );
	DestroySim( &s );
	return 0;
}

// Over a row of stone balls at 15 m/s: the wheels kick them out no faster than the car + 5 m/s (a wheel's reaction on
// a light ground body is capped), and the car rides on upright with its four wheels
static int TestWheelOverBalls( void )
{
	Sim s = CreateSim( -1 );
	AddStrip( &s, 12.0f, -40.0f, 120.0f );
	int first = s.world->bodies.count;
	for ( int k = 0; k < 13; ++k ) // a row of 13 across the road, 4 m ahead
	{
		lpVec3 at = { 0.2f * (float)k - 1.2f, 0.04f, 4.0f };
		lpMakeBall( s.world, AddBox( &s, at, (lpVec3){ 0.04f, 0.04f, 0.04f }, lp_stone, false ) );
	}
	Car car = AddCar( &s, lpVec3_zero, lpQuat_identity, 0.75f, 0.4f, 1, (lpVec3){ 0.0f, 0.0f, 15.0f } );
	Drive( &s, car.vehicle, 0.3f, 0.0f, 0.0f, false );
	float fastest = 0.0f;
	for ( int t = 0; t < 90 * 13; ++t ) // 90 steps, each followed by every ball's speed
	{
		Run( &s, t % 13 == 0 ? 1 : 0 );
		lpPhysBody ball = s.world->bodies.data[first + t % 13].id;
		fastest = fmaxf( fastest, lpLength( lpPhys_GetLinearVelocity( s.world->phys, ball ) ) );
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  fastest ball %.1f m/s, car %.1f m/s, %d wheels on\n", fastest, vs.speed, vs.attached );
	ENSURE( fastest < vs.speed + 5.0f && Upright( &s, car.body ) > 0.9f && vs.attached == 4 );
	DestroySim( &s );
	return 0;
}

// A car that lost its back wheels, loaded, one front wheel holding down a hinged plank against its counterweight
static int WreckOnPlank( Sim* s, int* plank )
{
	lpPartDef parts[2] = { BoxPart( lpVec3_zero, (lpVec3){ 0.25f, 0.03f, 0.8f }, lp_wood ),
						   BoxPart( (lpVec3){ 0.0f, 0.13f, -0.6f }, (lpVec3){ 0.2f, 0.1f, 0.15f }, lp_stone ) };
	lpObjectDef def = ObjectAt( (lpPos){ -0.78f, 0.23f, 0.85f }, parts, 2, false );
	*plank = lpCreateObject( s->world, &def );
	lpLinkDef hinge = LinkAt( lp_linkHinge, -1, *plank, (lpPos){ -0.78f, 0.2f, 0.85f } );
	hinge.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
	lpCreateLink( s->world, &hinge );
	int vehicle = lpAddCar( s->world, (lpVec3){ 0.0f, 0.3f, 0.0f }, 0.0f, 0 );
	Run( s, 30 );
	lpBreakLink( s->world, s->world->vehicles.data[vehicle].links[0], false );
	lpBreakLink( s->world, s->world->vehicles.data[vehicle].links[1], false );
	AddBox( s, (lpVec3){ 0.0f, 2.2f, -0.3f }, (lpVec3){ 0.7f, 0.15f, 0.7f }, lp_stone, false );
	return lpWorld_GetVehicleState( s->world, vehicle ).body;
}

// Parked, the wreck's weight stays on the plank (in one causal unit), and it rests within 5 s for good
static int TestWreckRestsOnPlank( void )
{
	Sim s = CreateSim( -1 );
	AddStrip( &s, 12.0f, -40.0f, 40.0f );
	int plank, car = WreckOnPlank( &s, &plank ), settled = -1, held = 0, apart = 0, units[64];
	for ( int t = 0; t < 600; ++t )
	{
		Run( &s, 1 );
		bool parked = lpPhys_IsAwake( s.world->phys, s.world->bodies.data[car].id ) == false;
		bool loaded = parked && lpPhys_IsAwake( s.world->phys, s.world->bodies.data[plank].id );
		settled = parked == false ? -1 : ( settled < 0 ? t : settled );
		held += loaded && lpWorld_GetUnits( s.world, units, 64 ) > 0 ? 1 : 0;
		apart += loaded && units[car] != units[plank] ? 1 : 0;
	}
	printf( "  the car rests from step %d of 600; %d steps parked on the awake plank, %d of them apart\n", settled, held,
			apart );
	ENSURE( settled >= 0 && settled < 300 && held > 0 && apart == 0 );
	DestroySim( &s );
	return 0;
}

// At 15 m/s into a curtain of 60 falling light stones: they bounce off the front, none faster than the car + 5 m/s,
// and the car drives on, upright on four wheels
static int TestCarThroughLightStones( void )
{
	Sim s = CreateSim( -1 );
	AddStrip( &s, 12.0f, -40.0f, 120.0f );
	int first = s.world->bodies.count;
	for ( int k = 0; k < 60; ++k ) // 10 across, 6 high, 4 m ahead
	{
		lpVec3 at = { 0.18f * (float)( k % 10 ) - 0.81f, 1.3f + 0.12f * (float)( k / 10 ), 4.0f };
		lpConvertToLight( s.world, AddBox( &s, at, (lpVec3){ 0.05f, 0.05f, 0.05f }, lp_stone, false ) );
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, lpAddCar( s.world, lpVec3_zero, 0.0f, 0 ) ); // vehicle 0
	lpPhys_SetLinearVelocity( s.world->phys, s.world->bodies.data[vs.body].id, (lpVec3){ 0.0f, 0.0f, 15.0f } );
	float over = -100.0f;
	for ( int t = 0; t < 60 * 60; ++t ) // a step, then each stone's speed over the car's
	{
		Run( &s, t % 60 == 0 ? 1 : 0 );
		vs = lpWorld_GetVehicleState( s.world, 0 );
		lpVec3 v = lpPhys_GetLinearVelocity( s.world->phys, s.world->bodies.data[first + t % 60].id ); // rubble: 0
		over = fmaxf( over, lpLength( v ) - vs.speed );
	}
	printf( "  the fastest stone %.1f m/s over the car; the car at %.1f m/s\n", over, vs.speed );
	ENSURE( over < 5.0f && vs.speed > 12.0f && vs.attached == 4 && Upright( &s, vs.body ) > 0.9f );
	DestroySim( &s );
	return 0;
}

// A stone's velocity 4096 units in the last place off before it hits a moving car: after the bounce what differs
// between the two worlds lies in the stone's causal unit, which the bounce joined to the car's
static Sim StoneBeforeCar( int* stone )
{
	Sim s = CreateSimWorkers( -1, 1 );
	AddStrip( &s, 12.0f, -40.0f, 120.0f );
	*stone = AddBox( &s, (lpVec3){ 0.0f, 1.4f, 4.0f }, (lpVec3){ 0.05f, 0.05f, 0.05f }, lp_stone, false );
	lpConvertToLight( s.world, *stone );
	lpPhys_SetLinearVelocity( s.world->phys, s.world->bodies.data[*stone].id, (lpVec3){ 0.3f, 1.0f, -3.0f } );
	int car = lpWorld_GetVehicleState( s.world, lpAddCar( s.world, lpVec3_zero, 0.0f, 0 ) ).body;
	lpPhys_SetLinearVelocity( s.world->phys, s.world->bodies.data[car].id, (lpVec3){ 0.0f, 0.0f, 15.0f } );
	return s;
}

static int TestStoneBounceUnit( void )
{
	int stone;
	Sim a = StoneBeforeCar( &stone ), b = StoneBeforeCar( &stone );
	lpLab_NudgeVelocity( b.world, stone, 4096 );
	for ( int t = 0; t < 30 && a.world->bounces.count == 0; ++t )
	{
		Run( &a, 1 );
		Run( &b, 1 );
	}
	lpLabDiff diffs[16];
	int count = lpLab_Diff( a.world, b.world, diffs, 16 ), elsewhere = 0, units[256];
	ENSURE( lpWorld_GetUnits( a.world, units, 256 ) > 0 && a.world->bounces.count > 0 );
	for ( int k = 0; k < count && k < 16; ++k ) // -1: the world's (the hit, for the next tick)
	{
		int unit = lpWorld_GetElementUnit( a.world, units, diffs[k].category, diffs[k].slot );
		elsewhere += unit != units[stone] && unit != -1 ? 1 : 0;
	}
	printf( "  after the bounce %d element(s) differ, %d outside the stone's unit\n", count, elsewhere );
	ENSURE( count >= 2 && elsewhere == 0 );
	DestroySim( &a );
	DestroySim( &b );
	return 0;
}

// A light stone thrown at a parked car's windscreen bounces off it: at 15 m/s it cracks the glass (bonds break) and
// the car moves under 5 cm; at 2 m/s the glass is whole
static int TestLightStoneHitsCar( void )
{
	for ( int fast = 0; fast < 2; ++fast )
	{
		Sim s = CreateSim( -1 );
		AddStrip( &s, 12.0f, -40.0f, 40.0f );
		int car = lpWorld_GetVehicleState( s.world, lpAddCar( s.world, lpVec3_zero, 0.0f, 0 ) ).body;
		Run( &s, 60 );
		lpPos was = Pose( &s, car ).p;
		int bonds = lpWorld_GetStats( s.world ).bondCount;
		lpVec3 at = { 0.0f, (float)was.y + 0.8f, fast ? 4.0f : 1.0f }; // level with the windscreen's middle
		int stone = AddBox( &s, at, (lpVec3){ 0.05f, 0.05f, 0.05f }, lp_stone, false );
		lpConvertToLight( s.world, stone );
		lpVec3 v = { 0.0f, 0.0f, fast ? -15.0f : -2.0f };
		lpPhys_SetLinearVelocity( s.world->phys, s.world->bodies.data[stone].id, v );
		Run( &s, 120 );
		float moved = lpLength( lpSubPos( Pose( &s, car ).p, was ) ), z = (float)BodyCenter( s.world, stone ).z;
		int broke = bonds - lpWorld_GetStats( s.world ).bondCount;
		printf( "  %.0f m/s: %d bonds broke, the car moved %.3f m, the stone ends at z %.2f\n", -v.z, broke, moved, z );
		ENSURE( z > 0.5f && ( fast ? broke > 0 && moved < 0.05f : broke == 0 ) ); // the glass is at z 0.5
		DestroySim( &s );
	}
	return 0;
}

// On a 15 degree slope the handbrake holds it (the rear wheels lock); released, it rolls
static int TestWheelParkedOnSlope( void )
{
	Sim s = CreateSim( -1 );
	float angle = 15.0f * 3.14159265f / 180.0f;
	lpQuat tilt = lpMakeQuatFromAxisAngle( (lpVec3){ 1.0f, 0.0f, 0.0f }, -angle ); // rises toward +z
	AddStatic( &s, (lpVec3){ 0.0f, 3.0f, 0.0f }, (lpVec3){ 6.0f, 0.5f, 20.0f }, tilt, lp_ground );
	lpVec3 top = lpAdd( (lpVec3){ 0.0f, 3.0f, 0.0f }, lpRotateVector( tilt, (lpVec3){ 0.0f, 0.5f, 0.0f } ) );
	Car car = AddCar( &s, top, tilt, 0.8f, 0.4f, 1, lpVec3_zero );
	Drive( &s, car.vehicle, 0.0f, 0.0f, 0.0f, true );
	Run( &s, 90 );
	lpPos held = Pose( &s, car.body ).p;
	Run( &s, 120 );
	float creep = lpLength( lpSubPos( Pose( &s, car.body ).p, held ) );
	Drive( &s, car.vehicle, 0.0f, 0.0f, 0.0f, false );
	Run( &s, 120 );
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  handbrake: crept %.4f m in 2 s; released: %.2f m/s after 2 s\n", creep, vs.speed );
	ENSURE( creep < 0.01f );
	ENSURE( vs.speed < -1.0f ); // rolling back down, backwards
	DestroySim( &s );
	return 0;
}

// A wheel's mount carries its own load: a 1 m drop holds, an 8 m drop tears wheels off, and they come off as wheels
static int TestWheelBreaksOnHardLanding( void )
{
	for ( int pass = 0; pass < 2; ++pass )
	{
		Sim s = CreateSim( -1 );
		float drop = pass == 0 ? 1.0f : 8.0f;
		Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.75f + drop, 0.4f, 1, lpVec3_zero );
		int bodiesBefore = lpWorld_GetStats( s.world ).debrisBodies;
		Run( &s, 150 );
		lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
		lpStats st = lpWorld_GetStats( s.world );
		printf( "  %.0f m drop: %d wheels on, %d debris bodies (%d before)\n", drop, vs.attached, st.debrisBodies + st.rubbleBodies,
				bodiesBefore );
		if ( pass == 0 )
		{
			ENSURE( vs.attached == 4 );
		}
		else
		{
			ENSURE( vs.attached < 4 );
			ENSURE( st.debrisBodies + st.rubbleBodies >= bodiesBefore + 4 - vs.attached ); // the wheels that came off
		}
		ENSURE( lpWorld_Validate( s.world ) );
		DestroySim( &s );
	}
	return 0;
}

// A grenade at a wheel's mount: the wheel follows its piece's cells or comes off, and the world stays valid
static int TestWheelFollowsFracture( void )
{
	Sim s = CreateSim( -1 );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.75f, 0.4f, 2, lpVec3_zero );
	Run( &s, 60 );
	lpWheelState before = lpWorld_GetWheelState( s.world, lpWorld_GetVehicleWheel( s.world, car.vehicle, 3 ) );
	Grenade( &s, lpOffsetPos( before.hub.p, (lpVec3){ 0.0f, 0.4f, 0.0f } ), 6.0f );
	bool valid = true;
	for ( int t = 0; t < 120; ++t )
	{
		Run( &s, 1 );
		valid = valid && lpWorld_Validate( s.world );
	}
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, car.vehicle );
	printf( "  after the grenade: %d wheels on, %d pieces\n", vs.attached, lpWorld_GetStats( s.world ).pieceCount );
	ENSURE( valid );
	ENSURE( vs.attached >= 2 );
	DestroySim( &s );
	return 0;
}

// Cut a two-slab chassis in two: each half keeps the two wheels mounted on it
static int TestWheelSplitHalfRolls( void )
{
	Sim s = CreateSim( -1 );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.75f, 0.4f, 2, lpVec3_zero );
	Run( &s, 60 );
	const lpBody* b = s.world->bodies.data + car.body;
	int cut = 0;
	for ( int k = 0; k < b->pieces.count; ++k )
	{
		cut += Unbolt( &s, b->pieces.data[k] );
	}
	bool valid = true;
	for ( int t = 0; t < 90; ++t )
	{
		Run( &s, 1 );
		valid = valid && lpWorld_Validate( s.world );
	}
	int bodies[4];
	for ( int i = 0; i < 4; ++i )
	{
		bodies[i] = lpWorld_GetWheelState( s.world, lpWorld_GetVehicleWheel( s.world, car.vehicle, i ) ).body;
	}
	printf( "  %d bonds cut; wheels on bodies %d %d %d %d\n", cut, bodies[0], bodies[1], bodies[2], bodies[3] );
	ENSURE( valid && cut > 0 );
	ENSURE( lpWorld_GetVehicleState( s.world, car.vehicle ).attached == 4 );
	ENSURE( bodies[0] == bodies[1] && bodies[2] == bodies[3] && bodies[0] != bodies[2] );
	DestroySim( &s );
	return 0;
}

// Wheels load a structure they stand on: a heavy truck breaks a plank bridge a light car crosses
static int TestWheelLoadsBridge( void )
{
	float masses[2] = { 0.0f, 0.0f };
	int breaks[2] = { 0, 0 };
	int judged[2] = { 0, 0 };
	for ( int pass = 0; pass < 2; ++pass )
	{
		Sim s = CreateSim( -1 );
		AddStrip( &s, 12.0f, -30.0f, 0.0f );
		AddStrip( &s, 12.0f, 8.0f, 120.0f );
		// Two stone piers, and a deck of planks across the 8 m gap, nailed to them
		lpPartDef parts[6];
		int count = 0;
		for ( int k = 0; k < 2; ++k )
		{
			parts[count] = BoxPart( (lpVec3){ 0.0f, -0.5f, k == 0 ? -0.5f : 8.5f }, (lpVec3){ 3.0f, 0.5f, 0.5f },
									lp_stone );
			parts[count].anchored = true;
			count += 1;
		}
		for ( int k = 0; k < 4; ++k )
		{
			parts[count] = BoxPart( (lpVec3){ -1.05f + 0.7f * (float)k, 0.03f, 4.0f }, (lpVec3){ 0.35f, 0.03f, 5.0f },
									lp_wood );
			parts[count].grainAxis = (lpVec3){ 0.0f, 0.0f, 1.0f };
			count += 1;
		}
		lpObjectDef def = ObjectAt( (lpPos){ 0 }, parts, count, true );
		lpCreateObject( s.world, &def );
		lpWorld_SettleStructures( s.world );

		// The light car's chassis is a thin slab; the truck's is a thick one
		Car car = AddCar( &s, (lpVec3){ 0.0f, 0.06f, -12.0f }, lpQuat_identity, 0.8f, pass == 0 ? 0.2f : 0.7f, 1, lpVec3_zero );
		masses[pass] = lpPhys_GetMass( s.world->phys, s.world->bodies.data[car.body].id );
		Drive( &s, car.vehicle, 0.4f, 0.0f, 0.0f, false );
		for ( int t = 0; t < 420; ++t )
		{
			Run( &s, 1 );
			breaks[pass] += lpWorld_GetStats( s.world ).stressBreaks;
			judged[pass] += lpWorld_GetStats( s.world ).stressJudged;
		}
		printf( "  %.0f kg: %d stress checks judged, %d joints broke under it, car at z %.1f\n", masses[pass], judged[pass],
				breaks[pass], (double)Pose( &s, car.body ).p.z );
		DestroySim( &s );
	}
	ENSURE( breaks[0] == 0 && breaks[1] > 0 );
	return 0;
}

// Driving, steering and a grenade under it give the same hash at 1, 4 and 8 workers
static uint64_t DriveUnderFire( int workers )
{
	Sim s = CreateSimWorkers( -1, workers );
	AddStrip( &s, 20.0f, -40.0f, 200.0f );
	Car car = AddCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, lpQuat_identity, 0.75f, 0.4f, 2, lpVec3_zero );
	Car other = AddCar( &s, (lpVec3){ 4.0f, 0.0f, 30.0f }, lpQuat_identity, 0.75f, 0.4f, 1, lpVec3_zero );
	(void)other;
	for ( int t = 0; t < 240; ++t )
	{
		if ( t == 10 )
		{
			Drive( &s, car.vehicle, 1.0f, 0.0f, 0.0f, false );
		}
		if ( t == 90 )
		{
			Drive( &s, car.vehicle, 1.0f, 0.0f, 0.4f, false );
		}
		if ( t == 150 )
		{
			Drive( &s, car.vehicle, 0.0f, 1.0f, -0.2f, true );
		}
		if ( t == 120 )
		{
			lpWheelState ws = lpWorld_GetWheelState( s.world, lpWorld_GetVehicleWheel( s.world, car.vehicle, 0 ) );
			Grenade( &s, lpOffsetPos( ws.hub.p, (lpVec3){ 0.5f, 0.0f, 0.0f } ), 6.0f );
		}
		Run( &s, 1 );
	}
	uint64_t h = lpWorld_Hash( s.world );
	DestroySim( &s );
	return h;
}

static int TestVehicleDeterminism( void )
{
	ENSURE( SameAtWorkers( DriveUnderFire ) );
	return 0;
}

// The track's scripted drivers take their cars round the ring (kerbs, crates, a hump, a plank bridge) in under half a
// minute, upright and whole: at least two of the three (docs/catalogue.md, V10, says why not all three).
static int TestTrackLap( void )
{
	Sim s = CreateSim( lp_sceneTrack );
	int count = lpWorld_GetVehicleCapacity( s.world );
	ENSURE( count == 3 );
	float last[3], travelled[3] = { 0.0f, 0.0f, 0.0f };
	int lapAt[3] = { -1, -1, -1 };
	for ( int v = 0; v < count; ++v )
	{
		lpVehicleState vs = lpWorld_GetVehicleState( s.world, v );
		last[v] = atan2f( (float)vs.position.z, (float)vs.position.x );
	}
	bool valid = true;
	for ( int t = 0; t < 1800; ++t )
	{
		lpSceneDrive( s.world, lp_sceneTrack, t );
		Run( &s, 1 );
		for ( int v = 0; v < count; ++v )
		{
			lpVehicleState vs = lpWorld_GetVehicleState( s.world, v );
			float angle = atan2f( (float)vs.position.z, (float)vs.position.x );
			float d = angle - last[v];
			d = d > 3.14159265f ? d - 6.2831853f : ( d < -3.14159265f ? d + 6.2831853f : d );
			travelled[v] += d;
			last[v] = angle;
			if ( lapAt[v] < 0 && travelled[v] >= 6.2831853f )
			{
				lapAt[v] = t;
			}
		}
		if ( t % 30 == 0 )
		{
			valid = valid && lpWorld_Validate( s.world );
		}
	}
	int whole = 0;
	for ( int v = 0; v < count; ++v )
	{
		lpVehicleState vs = lpWorld_GetVehicleState( s.world, v );
		printf( "  car %d: lap at tick %d, %.2f laps, %d wheels on, upright %.3f, speed %.1f m/s\n", v, lapAt[v],
				travelled[v] / 6.2831853f, vs.attached, vs.up.y, vs.speed );
		whole += lapAt[v] > 0 && vs.attached == 4 && vs.up.y > 0.9f ? 1 : 0;
	}
	ENSURE( whole >= 2 );
	ENSURE( valid );
	DestroySim( &s );
	return 0;
}

typedef struct Crash
{
	float kept;		// of the car's volume, still on its body
	int carPieces;	// then
	int wallPieces; // brick pieces left standing
	float breach;	// brick volume knocked loose
	float power;
	float speedAfter;
} Crash;

// The kit car into a brick wall at a speed, coasting
static Crash CarIntoWall( float speed )
{
	Sim s = CreateSim( -1 );
	AddStatic( &s, (lpVec3){ 0.0f, 0.9f, 0.15f }, (lpVec3){ 4.0f, 0.9f, 0.15f }, lpQuat_identity, lp_brick );
	lpWorld_SettleStructures( s.world );
	int vehicle = lpAddCar( s.world, (lpVec3){ 0.0f, 0.0f, -8.0f }, 0.0f, 0 );
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, vehicle );
	const lpBody* car = s.world->bodies.data + vs.body;
	float volume = car->volume;
	lpPhys_SetLinearVelocity( s.world->phys, car->id, (lpVec3){ 0.0f, 0.0f, speed } );
	Run( &s, 120 );
	vs = lpWorld_GetVehicleState( s.world, vehicle );
	Crash c = { 0 };
	// The largest body left of the car (the moving bodies that are not brick: the ground is a structure). Not the
	// body its wheels are on: a crash that takes the last wheel off leaves the vehicle no body, and most of the car
	// in one piece all the same
	for ( int i = 0; i < s.world->bodies.count; ++i )
	{
		const lpBody* b = s.world->bodies.data + i;
		if ( b->alive == false || b->kind != lp_kindDebris || b->pieces.count == 0 ||
			 s.world->pieces.data[b->pieces.data[0]].material == lp_brick )
		{
			continue;
		}
		if ( b->volume / volume > c.kept )
		{
			c.kept = b->volume / volume;
			c.carPieces = b->pieces.count;
		}
	}
	c.power = vs.power;
	c.speedAfter = vs.speed;
	for ( int i = 0; i < s.world->pieces.count; ++i )
	{
		const lpPiece* p = s.world->pieces.data + i;
		if ( p->body < 0 || p->material != lp_brick )
		{
			continue;
		}
		if ( s.world->bodies.data[p->body].kind == lp_kindStructure )
		{
			c.wallPieces += 1;
		}
		else
		{
			c.breach += p->shape->volume;
		}
	}
	DestroySim( &s );
	return c;
}

// The harder the crash, the worse for both: at 10 m/s the wall is chipped and the bumper comes off; at 20 m/s most of
// the car is still one piece; at 30 m/s the wall is breached and the car is torn up (engine blocks torn off: less
// power), its largest part over a quarter of it (from 27 m/s the car sometimes comes apart in two: a quarter and no
// more).
static int TestCarWallCrash( void )
{
	float speeds[3] = { 10.0f, 20.0f, 30.0f };
	Crash c[3];
	for ( int k = 0; k < 3; ++k )
	{
		c[k] = CarIntoWall( speeds[k] );
		printf( "  %.0f m/s: car keeps %.0f%% (%d pieces, power %.2f, then %.1f m/s); wall %d pieces standing, %.3f m^3 knocked "
				"loose\n",
				speeds[k], 100.0f * c[k].kept, c[k].carPieces, c[k].power, c[k].speedAfter, c[k].wallPieces, c[k].breach );
	}
	ENSURE( c[0].kept > 0.9f && c[0].power == 1.0f ); // a bumper at most
	ENSURE( c[0].kept > c[1].kept && c[1].kept > c[2].kept && c[1].kept > 0.6f && c[2].kept > 0.25f );
	ENSURE( c[2].power < 1.0f && c[0].breach < c[2].breach && c[2].breach > 0.3f );
	return 0;
}

// A grenade at the fuel tank sets it off: the fuel is gone, so the engine makes no power
static int TestCarTankShot( void )
{
	Sim s = CreateSim( -1 );
	int vehicle = lpAddCar( s.world, (lpVec3){ 0.0f, 0.0f, 0.0f }, 0.0f, 1 );
	Run( &s, 30 );
	ENSURE( lpWorld_GetVehicleState( s.world, vehicle ).power == 1.0f );
	Grenade( &s, (lpPos){ 0.0f, 1.2f, -2.4f }, 12.0f );
	Run( &s, 61 );
	// The tank went off: its own blast consumed every piece of it
	int tank = 0;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( s.world ); ++i )
	{
		lpPieceInfo info = lpWorld_GetPieceInfo( s.world, i );
		tank += info.body >= 0 && info.tag == lp_tagFuelTank ? 1 : 0;
	}
	ENSURE( tank == 0 );
	lpVehicleState vs = lpWorld_GetVehicleState( s.world, vehicle );
	printf( "  after the tank went off: power %.2f, %d wheels on, %d pieces\n", vs.power, vs.attached,
			lpWorld_GetStats( s.world ).pieceCount );
	ENSURE( vs.power == 0.0f );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// A heavy blow at the front of the engine knocks its front block loose: the rest of the engine still drives the car,
// at its share
static int TestCarEngineShot( void )
{
	Sim s = CreateSim( -1 );
	int vehicle = lpAddCar( s.world, (lpVec3){ 0.0f, 0.0f, 0.0f }, 0.0f, 2 );
	Run( &s, 30 );
	lpImpactDef im = { 0 };
	im.point = (lpPos){ 0.0f, 1.0f, 1.8f }; // at the front block's face: its bolts go, the floor pan does not crack
	im.direction = (lpVec3){ 0.0f, 0.0f, -1.0f };
	im.radius = 0.5f;
	im.energy = 12000.0f;
	im.impulse = 20.0f;
	lpWorld_AddImpact( s.world, &im );
	Run( &s, 20 );
	float power = lpWorld_GetVehicleState( s.world, vehicle ).power;
	printf( "  after a blow to the engine's front block: power %.3f\n", power );
	ENSURE( power > 0.5f && power < 0.9f );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

typedef struct CastRun
{
	int mostCasts;	 // in one step
	float slowest;	 // the least distance a car went, m
	float worstTilt; // the most a chassis tilted (1 - up.y)
	int attached;	 // wheels still on, of 16
	bool valid;
} CastRun;

// Four cars driving on flat ground, `cap` wheel casts a step
static CastRun DriveFourCars( int cap )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.maxWheelCastsPerStep = cap;
	Sim s = CreateSimDef( ld, -1 );
	AddStrip( &s, 60.0f, -60.0f, 260.0f );
	Car cars[4];
	lpWorldTransform start[4];
	for ( int i = 0; i < 4; ++i )
	{
		lpVec3 at = { -42.0f + 12.0f * (float)i, 0.0f, 0.0f };
		cars[i] = AddCar( &s, at, lpQuat_identity, 0.75f, 0.4f, 1, (lpVec3){ 0.0f, 0.0f, 10.0f } );
		Drive( &s, cars[i].vehicle, 0.5f, 0.0f, 0.0f, false );
		lpWorld_GetBodyTransform( s.world, cars[i].body, start + i );
	}
	CastRun run = { 0 };
	for ( int t = 0; t < 150; ++t )
	{
		Run( &s, 1 );
		run.mostCasts = lpMaxInt( run.mostCasts, lpWorld_GetStats( s.world ).wheelCasts );
		for ( int i = 0; i < 4; ++i )
		{
			lpWorldTransform xf;
			lpWorld_GetBodyTransform( s.world, cars[i].body, &xf );
			run.worstTilt = fmaxf( run.worstTilt, 1.0f - lpRotateVector( xf.q, (lpVec3){ 0.0f, 1.0f, 0.0f } ).y );
		}
	}
	run.slowest = 1e9f;
	for ( int i = 0; i < 4; ++i )
	{
		lpWorldTransform xf;
		lpWorld_GetBodyTransform( s.world, cars[i].body, &xf );
		run.slowest = fminf( run.slowest, lpLength( lpSubPos( xf.p, start[i].p ) ) );
		run.attached += lpWorld_GetVehicleState( s.world, cars[i].vehicle ).attached;
	}
	run.valid = lpWorld_Validate( s.world );
	DestroySim( &s );
	return run;
}

// maxWheelCastsPerStep caps a step's suspension casts; a wheel not cast keeps its last contact, and over the cap every
// wheel still gets its turn (lpf.h, wheel.c): four cars on 6 casts a step for 16 wheels never cast more, and still
// drive about as far as on the default cap, upright and whole
static int TestWheelCastsCapped( void )
{
	int cap = lpDefaultWorldDef().maxWheelCastsPerStep;
	CastRun uncapped = DriveFourCars( cap );
	CastRun capped = DriveFourCars( 6 );
	printf( "  default cap: up to %d casts a step, slowest car %.1f m; 6 a step: up to %d, slowest %.1f m, "
			"tilt %.3f, %d wheels on\n",
			uncapped.mostCasts, (double)uncapped.slowest, capped.mostCasts, (double)capped.slowest,
			(double)capped.worstTilt, capped.attached );
	ENSURE( uncapped.valid && capped.valid );
	// The case: uncapped, the cars cast more than 6 a step
	ENSURE( uncapped.mostCasts > 6 && uncapped.mostCasts <= cap );
	ENSURE( capped.mostCasts <= 6 );
	ENSURE( capped.attached == 16 && capped.worstTilt < 0.05f );
	ENSURE( capped.slowest > 0.8f * uncapped.slowest );
	return 0;
}

int VehicleTest( void )
{
	RUN_TEST( TestWheelRestHeight, OUTCOME );
	RUN_TEST( TestWheelHighSpeedStable, OUTCOME );
	RUN_TEST( TestWheelSteerNoFlip, OUTCOME );
	RUN_TEST( TestWheelKerb, OUTCOME );
	RUN_TEST( TestWheelOverBalls, OUTCOME );
	RUN_TEST( TestWreckRestsOnPlank, OUTCOME );
	RUN_TEST( TestCarThroughLightStones, OUTCOME );
	RUN_TEST( TestLightStoneHitsCar, OUTCOME );
	RUN_TEST( TestStoneBounceUnit, DETERMINISM );
	RUN_TEST( TestWheelParkedOnSlope, OUTCOME );
	RUN_TEST( TestWheelBreaksOnHardLanding, OUTCOME );
	RUN_TEST( TestWheelFollowsFracture, OUTCOME );
	RUN_TEST( TestWheelSplitHalfRolls, OUTCOME );
	RUN_TEST( TestWheelLoadsBridge, OUTCOME );
	RUN_TEST( TestVehicleDeterminism, DETERMINISM );
	RUN_TEST( TestTrackLap, OUTCOME );
	RUN_TEST( TestCarWallCrash, OUTCOME );
	RUN_TEST( TestCarTankShot, OUTCOME );
	RUN_TEST( TestCarEngineShot, OUTCOME );
	RUN_TEST( TestWheelCastsCapped, MECHANISM );
	RUN_TEST( TestCarUnderRubbleFree, OUTCOME );
	return 0;
}
