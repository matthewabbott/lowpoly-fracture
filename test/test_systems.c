// SPDX-License-Identifier: MIT
// Systems: pieces remember the object and part they came from; a part can carry its own detonator.

#include "test_machines.h"
#include "test_macros.h"

#include <math.h>
#include <stdlib.h>

enum
{
	TagFrame = 1,
	TagTank = 2,
};

// A dynamic wooden frame (two slabs) with a small fuel tank of `tankMaterial` bolted under its middle; `volatileTank`
// gives the tank a detonator of its own
static int AddRigOf( Sim* s, lpVec3 at, uint32_t userId, bool volatileTank, lpMaterialId tankMaterial )
{
	lpPartDef parts[3];
	for ( int k = 0; k < 2; ++k )
	{
		parts[k] = BoxPart( (lpVec3){ 0.0f, 0.0f, k == 0 ? -0.5f : 0.5f }, (lpVec3){ 0.8f, 0.1f, 0.5f }, lp_wood );
		parts[k].system.tag = TagFrame;
		parts[k].system.carries = 0x3;
	}
	parts[2] = BoxPart( (lpVec3){ 0.0f, -0.25f, 0.0f }, (lpVec3){ 0.25f, 0.15f, 0.25f }, tankMaterial );
	parts[2].system.tag = TagTank;
	parts[2].system.sources = 0x1;
	parts[2].system.needs = 0x3; // needs above its lowest source are dropped
	if ( volatileTank )
	{
		parts[2].detonator = (lpDetonatorDef){ 12.0f, 1.5f, 60000.0f, 8.0f };
	}
	lpObjectDef def = ObjectAt( lpToPos( at ), parts, 3, false );
	def.userId = userId;
	return lpCreateObject( s->world, &def );
}

// The same with a metal tank (it never fractures)
static int AddRig( Sim* s, lpVec3 at, uint32_t userId, bool volatileTank )
{
	return AddRigOf( s, at, userId, volatileTank, lp_metal );
}

// Pieces anywhere in the world of that object and part
static int CountPieces( const Sim* s, uint32_t userId, int part, float* volume )
{
	int count = 0;
	float total = 0.0f;
	for ( int i = 0; i < lpWorld_GetPieceCapacity( s->world ); ++i )
	{
		lpPieceInfo info = lpWorld_GetPieceInfo( s->world, i );
		if ( info.body >= 0 && info.userId == userId && ( part < 0 || info.part == part ) )
		{
			count += 1;
			total += info.volume;
		}
	}
	if ( volume != NULL )
	{
		*volume = total;
	}
	return count;
}

// Where a piece is in the world
static lpPos PieceCenter( const Sim* s, int piece )
{
	lpPieceInfo info = lpWorld_GetPieceInfo( s->world, piece );
	lpWorldTransform xf;
	lpWorld_GetBodyTransform( s->world, info.body, &xf );
	lpVec3 r = lpRotateVector( xf.q, info.centroid );
	return (lpPos){ xf.p.x + (double)r.x, xf.p.y + (double)r.y, xf.p.z + (double)r.z };
}

// What the pieces of object 77 (AddRigOf: parts 0 and 1 the frame, 2 the tank) hold: whether each keeps its part's tag
// and channels, the shares of the tank's feed in all, the largest, and the worst off its volume's share of the tank
typedef struct ShareTally
{
	bool kept;
	float share, largest, worst;
} ShareTally;

static ShareTally TallyShares( const Sim* s, float tankVolume )
{
	ShareTally tally = { true, 0.0f, 0.0f, 0.0f };
	for ( int i = 0; i < lpWorld_GetPieceCapacity( s->world ); ++i )
	{
		lpPieceInfo info = lpWorld_GetPieceInfo( s->world, i );
		if ( info.body >= 0 && info.userId == 77u )
		{
			const lpPiece* p = s->world->pieces.data + i;
			tally.kept = tally.kept && info.tag == ( info.part < 2 ? TagFrame : TagTank );
			tally.kept = tally.kept && p->carries == ( info.part < 2 ? 0x3 : 0x1 ) && p->needs == 0;
			// A tank cell's share is its volume's share of the tank (the frame feeds nothing)
			float expected = info.part == 2 ? info.volume / tankVolume : 0.0f;
			tally.worst = fmaxf( tally.worst, fabsf( p->sourceShare - expected ) );
			tally.largest = info.part == 2 ? fmaxf( tally.largest, p->sourceShare ) : tally.largest;
			tally.share += p->sourceShare;
		}
	}
	return tally;
}

// Every piece made from an object keeps its object's id, its part and tag, whatever breaks it (lpf.h: fracture cells
// inherit all of a part's system); a source's cells share its feed by volume, so each holds less than the whole. The
// tank is wood here, so that it breaks (the other tests' metal one never does).
static int TestPartIdentitySurvivesFracture( void )
{
	Sim s = CreateSim( -1 );
	int body = AddRigOf( &s, (lpVec3){ 0.0f, 1.0f, 0.0f }, 77u, false, lp_wood ); // a tank that can break
	const lpBody* b = s.world->bodies.data + body;
	ENSURE( b->pieces.count == 3 );
	int tankPiece = b->pieces.data[2];
	float tankVolume = lpWorld_GetPieceInfo( s.world, tankPiece ).volume;
	for ( int k = 0; k < 3; ++k )
	{
		const lpPiece* p = s.world->pieces.data + b->pieces.data[k];
		lpPieceInfo info = lpWorld_GetPieceInfo( s.world, b->pieces.data[k] );
		ENSURE( info.userId == 77u && info.part == k );
		ENSURE( info.tag == ( k < 2 ? TagFrame : TagTank ) );
		ENSURE( p->carries == ( k < 2 ? 0x3 : 0x1 ) && p->needs == 0 ); // the tank carries what it feeds
		ENSURE( k < 2 || p->sourceShare == 1.0f );
	}
	lpImpactDef im = Blast( (lpPos){ 0.6f, 1.2f, -0.5f }, 1.2f, 90000.0f, 6.0f );
	lpWorld_AddImpact( s.world, &im );
	Run( &s, 30 );
	ENSURE( lpWorld_Validate( s.world ) );
	// A second blast at the tank, wherever the first one left it, so the source breaks too
	for ( int i = 0; i < lpWorld_GetPieceCapacity( s.world ); ++i )
	{
		lpPieceInfo info = lpWorld_GetPieceInfo( s.world, i );
		tankPiece = info.body >= 0 && info.userId == 77u && info.part == 2 ? i : tankPiece;
	}
	lpImpactDef atTank = Blast( PieceCenter( &s, tankPiece ), 0.6f, 90000.0f, 2.0f );
	lpWorld_AddImpact( s.world, &atTank );
	Run( &s, 30 );
	ENSURE( lpWorld_Validate( s.world ) );
	int frame = CountPieces( &s, 77u, 0, NULL ) + CountPieces( &s, 77u, 1, NULL );
	int tank = CountPieces( &s, 77u, 2, NULL );
	int all = CountPieces( &s, 77u, -1, NULL );
	ShareTally tally = TallyShares( &s, tankVolume );
	// The shares need not sum to 1: a merged cell is the hull of two, up to the merge's slack more than both (xmerge.h)
	printf( "  %d pieces of the object after the blasts (%d of the frame, %d of the tank); the tank's cells hold "
			"shares up to %.3f, %.3f in all (each off its volume's by %.1e)\n",
			all, frame, tank, tally.largest, tally.share, tally.worst );
	ENSURE( tally.kept );
	ENSURE( frame > 2 && tank > 1 ); // the case: the blasts broke the frame and the tank
	ENSURE( tally.worst < 1e-4f && tally.largest < 1.0f );
	DestroySim( &s );
	return 0;
}

// A part with its own detonator goes off alone: its pieces are gone, the rest of the object stays (and takes the
// blast)
static int TestPartDetonatorBlowsOnlyItsPart( void )
{
	Sim s = CreateSim( -1 );
	int body = AddRig( &s, (lpVec3){ 0.0f, 0.8f, 0.0f }, 5u, true );
	Run( &s, 30 );
	ENSURE( BodyArmed( s.world, body, NULL ) );
	// A shot at the tank sets it off
	lpImpactDef im = { 0 };
	im.point = (lpPos){ 0.0f, 0.4f, 0.3f };
	im.radius = 0.35f;
	im.energy = 4000.0f;
	lpWorld_AddImpact( s.world, &im );
	Run( &s, 2 );
	int tank = CountPieces( &s, 5u, 2, NULL );
	float frameVolume = 0.0f;
	int frame = CountPieces( &s, 5u, 0, &frameVolume );
	printf( "  after the tank went off: %d tank pieces, %d pieces of the first slab (%.3f m^3)\n", tank, frame, frameVolume );
	ENSURE( tank == 0 && frame > 0 );
	Run( &s, 60 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// An object's own detonator takes the whole object, its blast (of the detonator's radius) at the centre of mass
static int TestObjectDetonatorTakesAll( void )
{
	Sim s = CreateSim( -1 );
	lpPartDef part = BoxPart( lpVec3_zero, (lpVec3){ 0.2f, 0.2f, 0.2f }, lp_metal );
	lpPartDef parts[2] = { part, part };
	parts[1].transform.p = (lpVec3){ 0.4f, 0.0f, 0.0f };
	lpObjectDef def = ObjectAt( (lpPos){ 0.0f, 0.2f, 0.0f }, parts, 2, false );
	def.detonator = (lpDetonatorDef){ 4.5f, 1.8f, 120000.0f, 12.0f };
	def.userId = 31u;
	int body = lpCreateObject( s.world, &def );
	lpPos center = lpPhys_GetWorldCenter( s.world->phys, s.world->bodies.data[body].id );
	lpImpactDef im = Blast( (lpPos){ 0.9f, 0.2f, 0.0f }, 1.4f, 80000.0f, 6.0f );
	lpWorld_AddImpact( s.world, &im );
	Run( &s, 1 );
	ENSURE( s.world->nextImpacts.count >= 1 ); // the blast it set off, queued for the next step
	lpImpactDef blast = s.world->nextImpacts.data[0];
	ENSURE( blast.radius == 1.8f && lpLength( lpSubPos( blast.point, center ) ) < 0.05f );
	Run( &s, 1 );
	ENSURE( lpWorld_GetBodyInfo( s.world, body ).alive == false && CountPieces( &s, 31u, -1, NULL ) == 0 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// A tank torn off its frame stays volatile, and goes off once: its detonator is shared by every piece made from it
static int TestTankTornOffStaysVolatile( void )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.hitEnergy = 1e12f; // no collision impacts: every impact counted below is a blast
	Sim s = CreateSimDef( ld, -1 );
	int body = AddRig( &s, (lpVec3){ 0.0f, 0.8f, 0.0f }, 9u, true );
	Run( &s, 20 );
	// Unbolt the tank: break its bonds and let the body split
	const lpBody* b = s.world->bodies.data + body;
	int tankPiece = -1;
	for ( int k = 0; k < b->pieces.count; ++k )
	{
		tankPiece = s.world->pieces.data[b->pieces.data[k]].part == 2 ? b->pieces.data[k] : tankPiece;
	}
	ENSURE( tankPiece >= 0 );
	Unbolt( &s, tankPiece );
	Run( &s, 30 );
	int tankBody = s.world->pieces.data[tankPiece].body;
	ENSURE( tankBody >= 0 && tankBody != s.world->pieces.data[s.world->bodies.data[body].pieces.data[0]].body );
	ENSURE( BodyArmed( s.world, tankBody, NULL ) );
	ENSURE( BodyArmed( s.world, body, NULL ) == false ); // the frame is not volatile

	lpWorldTransform xf;
	lpWorld_GetBodyTransform( s.world, tankBody, &xf );
	lpImpactDef im = Blast( (lpPos){ (float)xf.p.x + 0.8f, (float)xf.p.y, (float)xf.p.z }, 1.2f, 40000.0f, 6.0f );
	lpWorld_AddImpact( s.world, &im );
	int impacts = 0;
	for ( int t = 0; t < 120; ++t )
	{
		Run( &s, 1 );
		impacts += lpWorld_GetStats( s.world ).impactsThisStep;
	}
	ENSURE( CountPieces( &s, 9u, 2, NULL ) == 0 );
	ENSURE( impacts == 2 ); // the test's blast, then the tank's: once
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

enum
{
	Fuel = 0x1, // channel 0
	Power = 0x2, // channel 1
};

// A dynamic row of 0.4 m boxes along x resting on the ground, one object; each part's system from `systems`
static int AddRow( Sim* s, lpVec3 at, const lpPartSystem* systems, int count, uint32_t userId )
{
	lpPartDef parts[16];
	for ( int k = 0; k < count; ++k )
	{
		parts[k] = BoxPart( (lpVec3){ 0.4f * (float)k, 0.0f, 0.0f }, (lpVec3){ 0.2f, 0.2f, 0.2f }, lp_metal );
		parts[k].system = systems[k];
	}
	lpObjectDef def = ObjectAt( lpToPos( at ), parts, count, false );
	def.userId = userId;
	return lpCreateObject( s->world, &def );
}

// The piece of that object and part (-1 if none)
static int PieceOf( const Sim* s, uint32_t userId, int part )
{
	for ( int i = 0; i < lpWorld_GetPieceCapacity( s->world ); ++i )
	{
		lpPieceInfo info = lpWorld_GetPieceInfo( s->world, i );
		if ( info.body >= 0 && info.userId == userId && info.part == part )
		{
			return i;
		}
	}
	return -1;
}

static float SupplyAt( const Sim* s, uint32_t userId, int part, int channel )
{
	return lpWorld_GetPieceSupply( s->world, PieceOf( s, userId, part ), channel );
}

static void CutBetween( Sim* s, uint32_t userId, int a, int b )
{
	CutBond( s, PieceOf( s, userId, a ), PieceOf( s, userId, b ) );
}

// A tank feeds fuel down a pipe to the end; cut the pipe and the far side goes dry in the same step
static int TestSupplyCut( void )
{
	Sim s = CreateSim( -1 );
	lpPartSystem row[7] = { { 0, 0, Fuel, 0 } };
	for ( int k = 1; k < 7; ++k )
	{
		row[k] = (lpPartSystem){ 0, Fuel, 0, 0 };
	}
	AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, row, 7, 1u );
	Run( &s, 1 );
	ENSURE( SupplyAt( &s, 1u, 6, 0 ) == 1.0f && SupplyAt( &s, 1u, 6, 1 ) == 0.0f );
	ENSURE( lpWorld_GetPieceInfo( s.world, PieceOf( &s, 1u, 6 ) ).supplied == Fuel );

	CutBetween( &s, 1u, 3, 4 );
	Run( &s, 1 );
	printf( "  after the cut: part 3 %.2f, part 4 %.2f, the end %.2f\n", SupplyAt( &s, 1u, 3, 0 ), SupplyAt( &s, 1u, 4, 0 ),
			SupplyAt( &s, 1u, 6, 0 ) );
	ENSURE( SupplyAt( &s, 1u, 3, 0 ) == 1.0f && SupplyAt( &s, 1u, 4, 0 ) == 0.0f && SupplyAt( &s, 1u, 6, 0 ) == 0.0f );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// A fuel line `count` boxes long, fixed to the ground, its first box the source
static int AddLine( Sim* s, int count, uint32_t userId )
{
	lpPartDef* parts = malloc( sizeof( lpPartDef ) * (size_t)count );
	for ( int k = 0; k < count; ++k )
	{
		parts[k] = BoxPart( (lpVec3){ 0.4f * (float)k - 0.2f * (float)count, 0.2f, 0.0f }, (lpVec3){ 0.2f, 0.2f, 0.2f },
							lp_metal );
		parts[k].anchored = true;
		parts[k].system = (lpPartSystem){ 0, Fuel, k == 0 ? Fuel : 0, 0 };
	}
	lpObjectDef def = ObjectAt( (lpPos){ 0 }, parts, count, true );
	def.userId = userId;
	int body = lpCreateObject( s->world, &def );
	free( parts );
	return body;
}

// The finite speed of propagation of supply (supplyHopsPerTick): two fuel lines 60 boxes long, cut near the source in
// the second. Step by step the drop runs down the line: every box whose supply differs between them lies within H d
// boxes of the cut after d steps, and the difference reaches past H (d - 1).
static int TestSupplyCone( void )
{
	enum
	{
		hopsPerTick = 4,
		count = 60
	};
	lpWorldDef def = lpDefaultWorldDef();
	def.supplyHopsPerTick = hopsPerTick;
	Sim a = CreateSimDef( def, -1 );
	Sim b = CreateSimDef( def, -1 );
	AddLine( &a, count, 1u );
	AddLine( &b, count, 1u );
	Run( &a, 2 );
	Run( &b, 2 );
	ENSURE( SupplyAt( &b, 1u, count - 1, 0 ) == 1.0f && lpWorld_Hash( a.world ) == lpWorld_Hash( b.world ) );

	CutBetween( &b, 1u, 1, 2 ); // between boxes 1 and 2
	for ( int d = 1; d <= 12; ++d )
	{
		Run( &a, 1 );
		Run( &b, 1 );
		int farthest = -1;
		for ( int part = 0; part < count; ++part )
		{
			if ( SupplyAt( &a, 1u, part, 0 ) != SupplyAt( &b, 1u, part, 0 ) )
			{
				ENSURE( part >= 2 );
				farthest = part - 2 > farthest ? part - 2 : farthest; // boxes from the cut
			}
		}
		printf( "  step %2d: the drop has run %2d boxes down the line (bound %d)\n", d, farthest + 1, hopsPerTick * d );
		ENSURE( farthest < hopsPerTick * d && farthest >= hopsPerTick * ( d - 1 ) );
	}
	DestroySim( &a );
	DestroySim( &b );
	return 0;
}

// An engine feeds power only while fuel reaches it
static int TestSupplyNeeds( void )
{
	Sim s = CreateSim( -1 );
	lpPartSystem row[4] = { { 0, 0, Fuel, 0 }, { 0, Fuel | Power, 0, 0 }, { 0, Fuel, Power, Fuel }, { 0, Power, 0, 0 } };
	AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, row, 4, 2u );
	Run( &s, 1 );
	ENSURE( SupplyAt( &s, 2u, 3, 1 ) == 1.0f );
	Unbolt( &s, PieceOf( &s, 2u, 0 ) ); // the tank comes off
	Run( &s, 1 );
	printf( "  without its tank: fuel at the engine %.2f, power at the end %.2f\n", SupplyAt( &s, 2u, 2, 0 ),
			SupplyAt( &s, 2u, 3, 1 ) );
	ENSURE( SupplyAt( &s, 2u, 2, 0 ) == 0.0f && SupplyAt( &s, 2u, 3, 1 ) == 0.0f );
	DestroySim( &s );
	return 0;
}

// An engine of two equal parts: lose one and half the power is left
static int TestSupplyShare( void )
{
	Sim s = CreateSim( -1 );
	lpPartSystem row[3] = { { 0, 0, Power, 0 }, { 0, 0, Power, 0 }, { 0, Power, 0, 0 } };
	AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, row, 3, 3u );
	Run( &s, 1 );
	ENSURE_NEAR( s.world->pieces.data[PieceOf( &s, 3u, 0 )].sourceShare, 0.5f, 1e-4f );
	ENSURE( SupplyAt( &s, 3u, 2, 1 ) == 1.0f );
	Unbolt( &s, PieceOf( &s, 3u, 0 ) );
	Run( &s, 1 );
	printf( "  half an engine: %.3f\n", SupplyAt( &s, 3u, 2, 1 ) );
	ENSURE_NEAR( SupplyAt( &s, 3u, 2, 1 ), 0.5f, 0.004f );
	DestroySim( &s );
	return 0;
}

// A hose between two objects carries fuel; cut it and the far one goes dry
static int TestSupplyOverLink( void )
{
	Sim s = CreateSim( -1 );
	lpPartSystem tank = { 0, 0, Fuel, 0 };
	lpPartSystem drum = { 0, Fuel, 0, 0 };
	int a = AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, &tank, 1, 4u );
	int b = AddRow( &s, (lpVec3){ 2.0f, 0.2f, 0.0f }, &drum, 1, 5u );
	lpLinkDef hose = LinkAt( lp_linkRope, a, b, (lpPos){ 0.2f, 0.2f, 0.0f } );
	hose.anchorB = (lpPos){ 1.8f, 0.2f, 0.0f };
	hose.carries = Fuel;
	int link = lpCreateLink( s.world, &hose );
	ENSURE( link >= 0 );
	Run( &s, 1 );
	ENSURE( SupplyAt( &s, 5u, 0, 0 ) == 1.0f && lpWorld_GetLinkState( s.world, link ).supplied == Fuel );
	lpDestroyLink( s.world, link );
	Run( &s, 1 );
	ENSURE( SupplyAt( &s, 5u, 0, 0 ) == 0.0f && SupplyAt( &s, 4u, 0, 0 ) == 1.0f );
	DestroySim( &s );
	return 0;
}

// A car whose wheels need power from an engine on its chassis: knock the engine off and it coasts
static int AddPoweredCar( Sim* s, lpVec3 at, uint32_t userId, int* vehicle )
{
	lpPartDef parts[2];
	parts[0] = BoxPart( lpVec3_zero, (lpVec3){ 0.9f, 0.15f, 2.0f }, lp_wood );
	parts[0].system.carries = Power;
	parts[1] = BoxPart( (lpVec3){ 0.0f, 0.4f, 1.2f }, (lpVec3){ 0.4f, 0.25f, 0.4f }, lp_metal );
	parts[1].system.sources = Power;
	lpObjectDef def = ObjectAt( (lpPos){ at.x, at.y + 0.9f, at.z }, parts, 2, false );
	def.userId = userId;
	int body = lpCreateObject( s->world, &def );
	lpWheelDef wheels[4];
	for ( int i = 0; i < 4; ++i )
	{
		wheels[i] = lpDefaultWheelDef();
		wheels[i].mount = (lpPos){ at.x + ( ( i & 1 ) ? 0.78f : -0.78f ), at.y + 0.75f, at.z + ( ( i & 2 ) ? 1.4f : -1.4f ) };
		wheels[i].driveShare = ( i & 2 ) ? 0.0f : 0.5f;
		wheels[i].driveNeeds = Power;
	}
	lpVehicleDef vd = lpDefaultVehicleDef();
	vd.body = body;
	vd.wheels = wheels;
	vd.wheelCount = 4;
	*vehicle = lpCreateVehicle( s->world, &vd );
	return body;
}

static int TestCutPowerCoasts( void )
{
	Sim s = CreateSim( -1 );
	int car;
	AddPoweredCar( &s, (lpVec3){ 0.0f, 0.0f, -30.0f }, 6u, &car );
	ENSURE( car >= 0 );
	lpVehicleControl go = { 1.0f, 0.0f, 0.0f, false };
	lpWorld_SetVehicleControl( s.world, car, &go );
	Run( &s, 90 );
	lpVehicleState before = lpWorld_GetVehicleState( s.world, car );
	ENSURE( before.power == 1.0f && before.speed > 3.0f );
	Unbolt( &s, PieceOf( &s, 6u, 1 ) );
	Run( &s, 1 );
	float cut = lpWorld_GetVehicleState( s.world, car ).speed;
	Run( &s, 90 );
	lpVehicleState after = lpWorld_GetVehicleState( s.world, car );
	printf( "  powered: %.2f m/s (power %.2f); engine knocked off at %.2f m/s, 1.5 s later %.2f m/s (power %.2f)\n",
			before.speed, before.power, cut, after.speed, after.power );
	ENSURE( after.power == 0.0f && after.speed < cut );
	DestroySim( &s );
	return 0;
}

// Supply under fire is the same at any worker count
static uint64_t SupplyUnderFire( int workers )
{
	Sim s = CreateSimWorkers( -1, workers );
	int car;
	AddPoweredCar( &s, (lpVec3){ 0.0f, 0.0f, 0.0f }, 7u, &car );
	lpPartSystem row[5] = { { 0, 0, Fuel, 0 }, { 0, Fuel | Power, 0, 0 }, { 0, Fuel, Power, Fuel }, { 0, Power, 0, 0 },
							{ 0, Power, 0, 0 } };
	AddRow( &s, (lpVec3){ 4.0f, 0.2f, 0.0f }, row, 5, 8u );
	lpVehicleControl go = { 1.0f, 0.0f, 0.3f, false };
	lpWorld_SetVehicleControl( s.world, car, &go );
	for ( int t = 0; t < 180; ++t )
	{
		if ( t == 40 || t == 100 )
		{
			lpImpactDef im = Blast( t == 40 ? (lpPos){ 4.8f, 0.3f, 0.5f } : (lpPos){ 0.5f, 1.2f, 3.0f }, 1.4f, 90000.0f, 6.0f );
			lpWorld_AddImpact( s.world, &im );
		}
		Run( &s, 1 );
	}
	uint64_t h = lpWorld_Hash( s.world );
	DestroySim( &s );
	return h;
}

static int TestSupplyDeterminism( void )
{
	ENSURE( SameAtWorkers( SupplyUnderFire ) );
	return 0;
}

// All 8 channels are channels (bit 7 too): in a row of carriers of every channel, parts 0 to 7 the sources of channels
// 0 to 7, every channel reaches all eight; part 8 carries only the low four, so it and part 9 past it get only those
static int TestSupplyAllChannels( void )
{
	Sim s = CreateSim( -1 );
	lpPartSystem row[10] = { 0 };
	for ( int k = 0; k < 10; ++k )
	{
		row[k].carries = k == 8 ? 0x0F : 0xFF;
		row[k].sources = k < 8 ? (uint8_t)( 1u << k ) : 0;
	}
	AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, row, 10, 9u );
	Run( &s, 1 );
	for ( int c = 0; c < 8; ++c )
	{
		for ( int k = 0; k < 10; ++k )
		{
			ENSURE( SupplyAt( &s, 9u, k, c ) == ( k < 8 || c < 4 ? 1.0f : 0.0f ) );
		}
	}
	DestroySim( &s );
	return 0;
}

// ---- pools ----

// The pool's level (0 to 1) at a row's part
static float PoolAt( const Sim* s, uint32_t userId, int part )
{
	return lpWorld_GetPiecePool( s->world, PieceOf( s, userId, part ), NULL );
}

// A tank with a pool feeds fuel down a line of 7 parts; cut 3 of them off and a leak opens for 3/7 of the pool a second,
// closing over its seal time: the level follows that, and the fuel still reaching the rest weakens once it is below 30%
static int TestPoolLeaksWhenCut( void )
{
	Sim s = CreateSim( -1 );
	lpPartSystem row[7] = { { 0, 0, Fuel, 0, 100.0f, 2.0f } };
	for ( int k = 1; k < 7; ++k )
	{
		row[k] = (lpPartSystem){ 0, Fuel, 0, 0 };
	}
	AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, row, 7, 1u );
	Run( &s, 2 );
	ENSURE( PoolAt( &s, 1u, 0 ) == 1.0f && lpWorld_GetStats( s.world ).leakingPools == 0 );
	CutBetween( &s, 1u, 3, 4 );
	Run( &s, 1 ); // the cut: the leak opens
	float leak = 0.0f;
	lpWorld_GetPiecePool( s.world, PieceOf( &s, 1u, 0 ), &leak );
	int updates = 0;
	float worst = 0.0f;
	float dt = 1.0f / 60.0f, q = 1.0f - dt / 2.0f, r0 = 100.0f * 3.0f / 7.0f;
	for ( int n = 1; n <= 360; ++n )
	{
		Run( &s, 1 );
		updates += lpWorld_GetStats( s.world ).supplyUpdates;
		float model = 100.0f - r0 * 2.0f * ( 1.0f - powf( q, (float)n ) );
		worst = fmaxf( worst, fabsf( 100.0f * PoolAt( &s, 1u, 0 ) - model ) );
	}
	float level = PoolAt( &s, 1u, 0 );
	float fuel = SupplyAt( &s, 1u, 3, 0 );
	printf( "  leak %.3f of the pool a second (3/7 = %.3f), level %.3f after 6 s (model %.3f, worst off %.2f%%), fuel down the line %.2f, "
			"%d supply updates\n",
			leak, 3.0f / 7.0f, level, 1.0f - r0 * 2.0f * ( 1.0f - powf( q, 360.0f ) ) / 100.0f, worst, fuel, updates );
	ENSURE_NEAR( leak, 3.0f / 7.0f, 0.01f );
	ENSURE( worst < 1.0f && updates <= 17 );
	ENSURE_NEAR( fuel, level / 0.3f, 0.02f ); // below 30%, the pool pushes in proportion
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// Four carriers in a ring round a pooled tank: cutting one bond of the ring leaves the line whole, and nothing leaks
static int TestPoolRingDoesNotLeak( void )
{
	Sim s = CreateSim( -1 );
	lpPartDef parts[4];
	for ( int k = 0; k < 4; ++k )
	{
		parts[k] = BoxPart( (lpVec3){ 0.4f * (float)( k % 2 ), 0.0f, 0.4f * (float)( k / 2 ) },
							(lpVec3){ 0.2f, 0.2f, 0.2f }, lp_metal );
		parts[k].system = (lpPartSystem){ 0, Fuel, 0, 0 };
	}
	parts[0].system = (lpPartSystem){ 0, 0, Fuel, 0, 100.0f, 0.0f };
	lpObjectDef def = ObjectAt( (lpPos){ 0.0f, 0.2f, 0.0f }, parts, 4, false );
	def.userId = 9u;
	lpCreateObject( s.world, &def );
	Run( &s, 2 );
	CutBetween( &s, 9u, 0, 1 ); // the ring still joins them the other way round
	Run( &s, 120 );
	float leak = 0.0f;
	float level = lpWorld_GetPiecePool( s.world, PieceOf( &s, 9u, 0 ), &leak );
	printf( "  a cut ring: level %.4f, leak %.4f\n", level, leak );
	ENSURE( level == 1.0f && leak == 0.0f && SupplyAt( &s, 9u, 1, 0 ) == 1.0f );
	DestroySim( &s );
	return 0;
}

// A heavy round into a stone conduit knocks chips out of it: a small leak, most of the pool kept
static int TestPoolChippedLineLeaksALittle( void )
{
	Sim s = CreateSim( -1 );
	lpPartDef parts[6];
	for ( int k = 0; k < 6; ++k )
	{
		parts[k] = BoxPart( (lpVec3){ 1.0f * (float)k, 0.0f, 0.0f }, (lpVec3){ 0.5f, 0.3f, 0.3f }, lp_stone );
		parts[k].system = (lpPartSystem){ 0, Fuel, 0, 0 };
	}
	parts[0].system = (lpPartSystem){ 0, 0, Fuel, 0, 100.0f, 1.0f };
	lpObjectDef def = ObjectAt( (lpPos){ 0.0f, 0.3f, 0.0f }, parts, 6, true );
	def.userId = 10u;
	lpCreateObject( s.world, &def );
	lpWorld_SettleStructures( s.world );
	Run( &s, 2 );
	lpImpactDef rifle = { 0 };
	rifle.point = (lpPos){ 3.0f, 0.6f, 0.0f };
	rifle.direction = (lpVec3){ 0.0f, -1.0f, 0.0f };
	rifle.radius = 0.4f;
	rifle.energy = 20000.0f; // a heavy round: a rifle's only scratches plate this thick
	int piecesBefore = lpWorld_GetStats( s.world ).pieceCount;
	float reachBefore = s.world->pools.data[0].reach;
	lpWorld_AddImpact( s.world, &rifle );
	Run( &s, 300 );
	float level = PoolAt( &s, 10u, 0 );
	printf( "  a heavy round into the conduit: pieces %d -> %d, reach %.4f -> %.4f, level %.3f\n", piecesBefore,
			lpWorld_GetStats( s.world ).pieceCount, reachBefore, s.world->pools.data[0].reach, level );
	ENSURE( level < 1.0f && level > 0.8f );
	DestroySim( &s );
	return 0;
}

// Pools in the hash: the same cut at any worker count leaks the same
static uint64_t CutPool( int workers )
{
	Sim s = CreateSimWorkers( -1, workers );
	lpPartSystem row[5] = { { 0, 0, Fuel, 0, 50.0f, 1.5f } };
	for ( int j = 1; j < 5; ++j )
	{
		row[j] = (lpPartSystem){ 0, Fuel, 0, 0 };
	}
	AddRow( &s, (lpVec3){ 0.0f, 0.2f, 0.0f }, row, 5, 11u );
	Run( &s, 2 );
	CutBetween( &s, 11u, 2, 3 );
	Run( &s, 120 );
	uint64_t h = lpWorld_Hash( s.world );
	DestroySim( &s );
	return h;
}

static int TestPoolDeterminism( void )
{
	ENSURE( SameAtWorkers( CutPool ) );
	return 0;
}

typedef struct FuseRun
{
	int lit;	// tick its fuse was lit (-1: never)
	int boom;	// tick it went off (-1: never)
	float slid; // m the charge moved between the two
	uint64_t hash;
} FuseRun;

// A volatile crate with a one-second fuse, knocked by a cannonball
static FuseRun Fuse( int workers )
{
	FuseRun r = { -1, -1, 0.0f, 0 };
	Sim s = CreateSimWorkers( -1, workers );
	lpPartDef crate = BoxPart( lpVec3_zero, (lpVec3){ 0.3f, 0.3f, 0.3f }, lp_wood );
	crate.detonator.triggerSpeed = 4.0f;
	crate.detonator.radius = 1.5f;
	crate.detonator.energy = 50000.0f;
	crate.detonator.speed = 10.0f;
	crate.detonator.delay = 1.0f;
	lpObjectDef def = ObjectAt( (lpPos){ 0.0f, 0.3f, 0.0f }, &crate, 1, false );
	int body = lpCreateObject( s.world, &def );
	int detonator = s.world->pieces.data[s.world->bodies.data[body].pieces.data[0]].detonator - 1;
	lpPartDef ball = BoxPart( lpVec3_zero, (lpVec3){ 0.15f, 0.15f, 0.15f }, lp_metal );
	def.transform.p = (lpPos){ -2.0f, 0.3f, 0.0f };
	def.parts = &ball;
	def.linearVelocity = (lpVec3){ 12.0f, 0.0f, 0.0f };
	lpCreateObject( s.world, &def );
	lpPos at = { 0 };
	for ( int tick = 0; tick < 180 && r.boom < 0; ++tick )
	{
		Run( &s, 1 );
		const lpDetonator* d = s.world->detonators.data + detonator;
		if ( r.lit < 0 && d->lit )
		{
			r.lit = tick;
			at = BodyCenter( s.world, body );
		}
		if ( d->armed == false )
		{
			r.boom = tick;
			r.slid = s.world->bodies.data[body].alive ? lpLength( lpSubPos( BodyCenter( s.world, body ), at ) ) : -1.0f;
		}
	}
	r.hash = lpWorld_Hash( s.world );
	DestroySim( &s );
	return r;
}

// A charge with a fuse: knocked, it does not go off at once but a second later, wherever it has slid to by then, on the
// same tick at 1, 4 and 8 workers
static int TestDetonatorDelay( void )
{
	FuseRun one = Fuse( 1 ), four = Fuse( 4 ), eight = Fuse( 8 );
	printf( "  lit at tick %d, went off at %d (%d later), having slid %.2f m\n", one.lit, one.boom, one.boom - one.lit,
			(double)one.slid );
	ENSURE( one.lit >= 0 && one.boom - one.lit >= 59 && one.boom - one.lit <= 61 );
	ENSURE( one.slid > 0.1f );
	ENSURE( four.boom == one.boom && eight.boom == one.boom && four.hash == one.hash && eight.hash == one.hash );
	return 0;
}

int SystemsTest( void )
{
	RUN_TEST( TestPartIdentitySurvivesFracture, MECHANISM );
	RUN_TEST( TestPartDetonatorBlowsOnlyItsPart, OUTCOME );
	RUN_TEST( TestObjectDetonatorTakesAll, MECHANISM );
	RUN_TEST( TestTankTornOffStaysVolatile, OUTCOME );
	RUN_TEST( TestDetonatorDelay, OUTCOME );
	RUN_TEST( TestSupplyCut, OUTCOME );
	RUN_TEST( TestSupplyCone, MECHANISM );
	RUN_TEST( TestSupplyNeeds, OUTCOME );
	RUN_TEST( TestSupplyShare, OUTCOME );
	RUN_TEST( TestSupplyOverLink, OUTCOME );
	RUN_TEST( TestCutPowerCoasts, OUTCOME );
	RUN_TEST( TestSupplyDeterminism, DETERMINISM );
	RUN_TEST( TestSupplyAllChannels, MECHANISM );
	RUN_TEST( TestPoolLeaksWhenCut, OUTCOME );
	RUN_TEST( TestPoolRingDoesNotLeak, OUTCOME );
	RUN_TEST( TestPoolChippedLineLeaksALittle, OUTCOME );
	RUN_TEST( TestPoolDeterminism, DETERMINISM );
	return 0;
}
