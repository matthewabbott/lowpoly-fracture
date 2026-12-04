// SPDX-License-Identifier: MIT
// Debris tiers: chunky fracture, ghosts and scrap, light debris, shoving, fragile rubble, budgets, deferred fracture.

#include "facet.h"
#include "test_macros.h"
#include "test_pattern.h"
#include "test_sim.h"

// A dynamic box object; returns its body index
static int AddBox( Sim* s, lpVec3 position, lpVec3 half, int material, lpVec3 velocity )
{
	lpPartDef part = lpDefaultPartDef();
	part.halfExtents = half;
	part.material = (uint8_t)material;
	lpObjectDef def = ObjectDef( &part, 1, false );
	def.transform.p = position;
	def.linearVelocity = velocity;
	return lpCreateObject( s->world, &def );
}

// Frame queries work on loose (ghost) pieces, which have no Box3D body
static int TestLooseBodyFrame( void )
{
	Sim s = CreateSim( -1 );
	int body = AddBox( &s, (lpVec3){ 1.0f, 3.0f, -2.0f }, (lpVec3){ 0.1f, 0.1f, 0.1f }, lp_stone, lpVec3_zero );
	Run( &s, 1 );
	lpConvertToGhost( s.world, body );
	ENSURE( s.world->bodies.data[body].kind == lp_kindGhost );
	int piece = s.world->bodies.data[body].pieces.data[0];
	lpVec3 local = { 0.05f, -0.02f, 0.07f };
	lpWorldTransform xf;
	ENSURE( lpWorld_GetBodyTransform( s.world, body, &xf ) );
	lpPos expected = lpTransformWorldPoint( xf, local );
	lpPos world = lpWorld_ToWorldFrame( s.world, piece, local );
	ENSURE( lpLength( lpSubPos( world, expected ) ) < 1e-5f );
	lpVec3 back = lpWorld_ToBodyFrame( s.world, piece, world );
	ENSURE( lpLength( lpSub( back, local ) ) < 1e-5f );
	DestroySim( &s );
	return 0;
}

// "Fairy dust": a body with a quarter of its gravity falls a quarter as far; a weightless one floats as a ghost and
// after promotion back to full physics; pieces that split off keep the scale
static int TestGravityScale( void )
{
	Sim s = CreateSim( -1 );
	int normal = AddBox( &s, (lpVec3){ -2.0f, 10.0f, 0.0f }, (lpVec3){ 0.2f, 0.2f, 0.2f }, lp_metal, lpVec3_zero );
	int dusted = AddBox( &s, (lpVec3){ 2.0f, 10.0f, 0.0f }, (lpVec3){ 0.2f, 0.2f, 0.2f }, lp_metal, lpVec3_zero );
	lpWorld_SetGravityScale( s.world, dusted, 0.25f );
	int floating = AddBox( &s, (lpVec3){ 6.0f, 5.0f, 0.0f }, (lpVec3){ 0.1f, 0.1f, 0.1f }, lp_stone, lpVec3_zero );
	lpWorld_SetGravityScale( s.world, floating, 0.0f );
	lpConvertToGhost( s.world, floating );

	// Two bonded halves of a weightless-ish plank, to split apart
	lpPartDef parts[2];
	for ( int i = 0; i < 2; ++i )
	{
		parts[i] = lpDefaultPartDef();
		parts[i].halfExtents = (lpVec3){ 0.3f, 0.05f, 0.1f };
		parts[i].transform.p = (lpVec3){ i == 0 ? -0.3f : 0.3f, 0.0f, 0.0f };
		parts[i].material = lp_wood;
	}
	lpObjectDef def = ObjectDef( parts, 2, false );
	def.transform.p = (lpPos){ -6.0f, 8.0f, 0.0f };
	def.gravityScale = 0.5f;
	int plank = lpCreateObject( s.world, &def );
	ENSURE( s.world->bodies.data[plank].pieces.count == 2 );
	const lpPiece* half = s.world->pieces.data + s.world->bodies.data[plank].pieces.data[1];
	ENSURE( half->bonds.count == 1 );
	lpBreakBond( s.world, half->bonds.data[0] );
	lpMarkDirty( s.world, plank );

	Run( &s, 30 );
	float dropNormal = 10.0f - BodyY( &s, normal );
	float dropDusted = 10.0f - BodyY( &s, dusted );
	float ghostY = BodyY( &s, floating );
	printf( "  after 0.5 s: normal box fell %.3f m, dusted %.3f m, weightless ghost at %.4f m\n", (double)dropNormal,
			(double)dropDusted, (double)ghostY );
	ENSURE( dropNormal > 1.0f );
	ENSURE_NEAR( dropDusted / dropNormal, 0.25f, 0.02f );
	// The plank split in two; both halves kept its scale: they fell half as far as the box (they started at 8 m)
	int halves = 0;
	for ( int i = 0; i < s.world->bodies.count; ++i )
	{
		const lpBody* b = s.world->bodies.data + i;
		if ( b->alive && b->pieces.count > 0 && s.world->pieces.data[b->pieces.data[0]].material == lp_wood )
		{
			halves += 1;
			ENSURE_NEAR( ( 8.0f - BodyY( &s, i ) ) / dropNormal, 0.5f, 0.02f );
		}
	}
	ENSURE( halves == 2 );
	ENSURE( s.world->bodies.data[floating].kind == lp_kindGhost );
	ENSURE_NEAR( ghostY, 5.0f, 1e-3f );

	// Promoted back to full physics, it still floats
	lpWorld_PromoteBody( s.world, floating );
	lpBodyInfo promoted = lpWorld_GetBodyInfo( s.world, floating );
	ENSURE( promoted.kind == lp_kindDebris && promoted.tier == lp_tierFull );
	Run( &s, 30 );
	ENSURE_NEAR( BodyY( &s, floating ), 5.0f, 1e-2f );

	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

static int TestSliverAbsorption( void )
{
	lpPoly slab;
	lpPoly_MakeBox( &slab, (lpVec3){ 1.5f, 1.0f, 0.15f }, lpTransform_identity, 0 );
	float slabVolume;
	lpVec3 c;
	lpPoly_ComputeMass( &slab, &slabVolume, &c );

	for ( int seed = 0; seed < 20; ++seed )
	{
		lpFractureInput input = { 0 };
		input.parent = &slab;
		input.impact = (lpVec3){ -0.4f + 0.04f * (float)seed, 0.1f, 0.15f };
		input.radius = 0.6f;
		input.fragmentSize = 0.16f;
		input.plateSize = 1.2f;
		input.maxCells = 28;
		input.absorbVolume = 0.002f;
		input.pattern = lp_breakImpact;
		input.axis = (lpVec3){ 1.0f, 0.0f, 0.0f };
		input.seed = (uint64_t)seed;

		lpShape* cells[LP_MAX_SITES];
		int sites[LP_MAX_SITES];
		int count = PatternCells( &input, cells, sites, NULL, NULL );
		ENSURE( count >= 4 );
		float sum = 0.0f;
		for ( int i = 0; i < count; ++i )
		{
			sum += cells[i]->volume;
			bool outside = lpDistance( cells[i]->centroid, input.impact ) > input.radius;
			ENSURE( outside == false || cells[i]->volume >= input.absorbVolume );
			lpShape_Destroy( cells[i] );
		}
		ENSURE_NEAR( sum, slabVolume, 2e-3f * slabVolume );
	}
	return 0;
}

// Shooting through the middle of a log: splinters fly off as ghosts and particles, and two rough ends of a handful
// of triangles remain.
static int TestLogEnds( void )
{
	Sim s = CreateSim( -1 );
	lpVec3 points[16];
	for ( int i = 0; i < 8; ++i )
	{
		lpCosSin cs = lpComputeCosSin( 0.7853982f * (float)i );
		points[i] = (lpVec3){ -1.5f, 0.2f * cs.cosine, 0.2f * cs.sine };
		points[8 + i] = (lpVec3){ 1.5f, 0.2f * cs.cosine, 0.2f * cs.sine };
	}
	lpPartDef part = lpDefaultPartDef();
	part.points = points;
	part.pointCount = 16;
	part.material = lp_wood;
	part.grainAxis = (lpVec3){ 1.0f, 0.0f, 0.0f };
	lpObjectDef def = ObjectDef( &part, 1, false );
	def.transform.p = (lpVec3){ 0.0f, 0.21f, 0.0f };
	lpCreateObject( s.world, &def );
	Run( &s, 30 );

	lpImpactDef im = { .point = { 0.0f, 0.41f, 0.0f }, .direction = { 0.0f, -1.0f, 0.0f }, .radius = 0.7f,
			.energy = 25000.0f };
	lpWorld_AddImpact( s.world, &im );
	for ( int i = 0; i < 180; ++i )
	{
		Run( &s, 1 );
		ENSURE( lpWorld_Validate( s.world ) );
	}

	// Two ends of one piece each, plus splinters in the cheap tiers (anything smaller than an end)
	static lpVertex vertices[LP_MAX_PIECE_VERTICES];
	int ends = 0;
	int splinters = 0;
	for ( int b = 0; b < s.world->bodies.count; ++b )
	{
		lpBody* body = s.world->bodies.data + b;
		if ( body->alive == false || body->kind == lp_kindStructure )
		{
			continue;
		}
		if ( body->volume < 0.05f )
		{
			splinters += 1;
			continue;
		}
		ENSURE( body->kind == lp_kindDebris || body->kind == lp_kindRubble );
		int triangles = 0;
		for ( int k = 0; k < body->pieces.count; ++k )
		{
			triangles += lpWorld_BuildPieceMesh( s.world, body->pieces.data[k], vertices, LP_MAX_PIECE_VERTICES ) / 3;
		}
		printf( "  end %d: %.3f m^3, %d pieces, %d triangles\n", ends, (double)body->volume, body->pieces.count, triangles );
		ENSURE( body->pieces.count == 1 );
		ENSURE( triangles < 60 );
		ends += 1;
	}
	printf( "  ends %d, splinters %d\n", ends, splinters );
	ENSURE( ends == 2 );
	ENSURE( splinters > 0 );
	DestroySim( &s );
	return 0;
}

// A blast on a glass pane: its ghost-sized shards fly as balls, two-way, and come to rest on the ground or the wall
static int TestBallsLand( void )
{
	Sim s = CreateSim( lp_sceneWall );
	lpImpactDef im = { .point = { -3.0f, 1.6f, 1.02f }, .direction = { 0.0f, 0.0f, -1.0f }, .radius = 1.4f,
					   .energy = 80000.0f, .impulse = 12.0f, .explosion = true };
	lpWorld_AddImpact( s.world, &im );
	Run( &s, 300 );
	ENSURE( lpWorld_Validate( s.world ) );
	int made = 0, moving = 0, astray = 0;
	for ( int b = 0; b < s.world->bodies.count; ++b )
	{
		const lpBody* body = s.world->bodies.data + b;
		float y = body->alive && body->ball ? (float)BodyCenter( s.world, b ).y : 0.0f;
		made += body->alive && body->ball ? 1 : 0;
		moving += body->alive && body->ball && body->kind == lp_kindDebris && lpPhys_IsAwake( s.world->phys, body->id );
		astray += y < -0.05f || y > 4.2f ? 1 : 0; // the ground, or on top of the 4 m stone wall
	}
	printf( "  balls after 5 s: %d, %d still moving, %d off the ground and the wall\n", made, moving, astray );
	ENSURE( made > 5 && moving == 0 && astray == 0 );
	DestroySim( &s );
	return 0;
}

// Light debris falls through a crate (it cannot push dynamic bodies) and lands on the ground
static int TestLightIgnoresDebris( void )
{
	Sim s = CreateSim( -1 );
	int crate = AddBox( &s, (lpVec3){ 0.0f, 0.5f, 0.0f }, (lpVec3){ 0.5f, 0.5f, 0.5f }, lp_wood, lpVec3_zero );
	int chunk = AddBox( &s, (lpVec3){ 0.0f, 3.0f, 0.0f }, (lpVec3){ 0.08f, 0.08f, 0.08f }, lp_stone, lpVec3_zero );
	lpConvertToLight( s.world, chunk );
	Run( &s, 120 );
	ENSURE( lpWorld_Validate( s.world ) );
	float y = BodyY( &s, chunk );
	printf( "  light chunk rests at y = %.3f (crate top is 1.0)\n", (double)y );
	ENSURE( y < 0.2f );
	ENSURE( BodyY( &s, crate ) > 0.45f );
	DestroySim( &s );
	return 0;
}

static float CrateX( bool withRubble )
{
	Sim s = CreateSim( -1 );
	int rubble = -1;
	if ( withRubble )
	{
		rubble = AddBox( &s, (lpVec3){ 4.0f, 0.1f, 0.0f }, (lpVec3){ 0.1f, 0.1f, 0.1f }, lp_stone, lpVec3_zero );
		lpConvertToLight( s.world, rubble );
		Run( &s, 60 ); // settles and freezes
	}
	int crate = AddBox( &s, (lpVec3){ 0.0f, 0.6f, 0.0f }, (lpVec3){ 0.6f, 0.6f, 0.6f }, lp_stone, (lpVec3){ 8.0f, 0.0f, 0.0f } );
	float x = 0.0f;
	Run( &s, 45 );
	lpWorldTransform xf;
	lpWorld_GetBodyTransform( s.world, crate, &xf );
	x = (float)xf.p.x;
	if ( withRubble )
	{
		lpBody* r = s.world->bodies.data + rubble;
		lpWorldTransform rx;
		lpWorld_GetBodyTransform( s.world, rubble, &rx );
		printf( "  rubble kind %d at x = %.2f (was 4.0)\n", r->kind, (double)rx.p.x );
		if ( lpAbsFloat( (float)rx.p.x - 4.0f ) < 0.05f && lpAbsFloat( (float)rx.p.z ) < 0.05f )
		{
			x = -1000.0f; // not shoved
		}
	}
	DestroySim( &s );
	return x;
}

// A heavy crate sliding through light rubble flings it aside and is not slowed by it
static int TestShove( void )
{
	float clear = CrateX( false );
	float through = CrateX( true );
	printf( "  crate x after 0.75 s: %.3f clear, %.3f through rubble\n", (double)clear, (double)through );
	ENSURE( through > -999.0f );
	ENSURE_NEAR( through, clear, 0.02f );
	return 0;
}

// Full rubble is static but fragile: something hitting it knocks it loose
static int TestFragileRubble( void )
{
	Sim s = CreateSim( -1 );
	int rock = AddBox( &s, (lpVec3){ 0.0f, 0.3f, 0.0f }, (lpVec3){ 0.3f, 0.3f, 0.3f }, lp_stone, lpVec3_zero );
	Run( &s, 90 );
	ENSURE( s.world->bodies.data[rock].kind == lp_kindRubble );
	// Slides in at about 2.7 m/s after friction: above the wake speed, below the damage speed
	AddBox( &s, (lpVec3){ -1.2f, 0.3f, 0.0f }, (lpVec3){ 0.3f, 0.3f, 0.3f }, lp_stone, (lpVec3){ 4.0f, 0.0f, 0.0f } );
	int woke = -1;
	for ( int i = 0; i < 60 && woke < 0; ++i )
	{
		Run( &s, 1 );
		if ( s.world->bodies.data[rock].kind == lp_kindDebris )
		{
			woke = i;
		}
	}
	printf( "  rubble woke after %d ticks\n", woke );
	ENSURE( woke >= 0 );
	DestroySim( &s );
	return 0;
}

// The overpass's fallen deck, one body of about 1,900 pieces lying on the stones it crushed, is frozen by tick 1200
// with little else awake (the stones pinched under it never fall asleep in the physics engine: their position
// correction counts as speed), and a blast on it wakes it. By tick 450 it rests or not by the draw (other world seeds
// settle later)
static int TestFallenDeckRests( void )
{
	Sim s = CreateSim( lp_sceneOverpass );
	for ( int t = 0; t < 1200; ++t )
	{
		lpSceneDrive( s.world, lp_sceneOverpass, t );
		Run( &s, 1 );
	}
	int deck = 0;
	for ( int i = 1; i < s.world->bodies.count; ++i )
	{
		const lpBody* b = s.world->bodies.data + i;
		deck = b->alive && b->pieces.count > s.world->bodies.data[deck].pieces.count ? i : deck;
	}
	const lpBody* b = s.world->bodies.data + deck;
	int awake = lpWorld_GetStats( s.world ).awakeDebris;
	bool frozen = b->kind == lp_kindRubble;
	int piece = b->pieces.data[b->pieces.count / 2];
	lpImpactDef im = { .point = lpWorld_ToWorldFrame( s.world, piece, s.world->pieces.data[piece].shape->centroid ),
					   .direction = { 0.0f, -1.0f, 0.0f }, .radius = 1.0f, .energy = 2000.0f, .impulse = 200.0f };
	lpWorld_AddImpact( s.world, &im );
	Run( &s, 1 );
	printf( "  tick 1200: the deck (%d pieces) is %s, %d debris bodies awake; after a blast on it: %s\n", b->pieces.count,
			frozen ? "rubble" : "moving", awake, b->kind == lp_kindRubble ? "rubble" : "moving" );
	ENSURE( b->pieces.count > 1000 && frozen );
	ENSURE( awake < 40 );
	ENSURE( b->kind == lp_kindDebris );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// A box frozen at the bottom of a sleeping stack: the engine wakes the stack and drops the box's contacts as it turns
// static, and the state hash sees every body that changed (lpPhys_SetDynamic)
static int TestFreezeWakesIsland( void )
{
	Sim s = CreateSim( -1 );
	s.world->def.freezeRubble = false; // the stack falls asleep whole
	int box[3];
	for ( int i = 0; i < 3; ++i )
	{
		lpVec3 at = { 0.0f, 0.25f + 0.5f * (float)i, 0.0f };
		box[i] = AddBox( &s, at, (lpVec3){ 0.25f, 0.25f, 0.25f }, lp_wood, lpVec3_zero );
	}
	Run( &s, 120 );
	char message[256]; // the kept hash, up to date before the freeze
	ENSURE( lpWorld_CheckHash( s.world, message, (int)sizeof( message ) ) );
	lpBody* b = s.world->bodies.data + box[0];
	ENSURE( lpPhys_IsAwake( s.world->phys, s.world->bodies.data[box[2]].id ) == false );
	b->kind = lp_kindRubble; // as lpFreezeBody does
	lpPhys_SetDynamic( s.world->phys, b->id, false );
	lpHashMark( s.world, box[0] ); // checked at once, as a freeze after the physics step is at the end of its step
	ENSURE( lpWorld_CheckHash( s.world, message, (int)sizeof( message ) ) || printf( "  %s\n", message ) < 0 );
	DestroySim( &s );
	return 0;
}

// The kept hash against a full one every tick (read: false reads nothing, the hash only at the end) through a stack
// falling asleep, a box dropped on it (woken by the hit), a box broken, two made in one tick, a sleeper removed and
// two turned static (made again cold); the run's last hash, or 0 when the kept one differed or the stack did not
// sleep and wake
static uint64_t KeptRun( int engine, int workers, bool read )
{
	int physics = lpDefaultWorldDef().physics;
	lpSetDefaultPhysics( engine );
	Sim s = CreateSimWorkers( -1, workers );
	lpSetDefaultPhysics( physics );
	s.world->def.freezeRubble = false, s.world->def.debrisScale = 0.0f; // every piece full debris: no ball or light
	int box[5];
	for ( int i = 0; i < 5; ++i )
	{
		lpVec3 at = { i < 3 ? 0.0f : 2.0f * (float)( i - 2 ), 0.25f + 0.5f * (float)( i < 3 ? i : 0 ), 0.0f };
		box[i] = AddBox( &s, at, (lpVec3){ 0.25f, 0.25f, 0.25f }, lp_wood, lpVec3_zero );
	}
	char message[256];
	bool ok = true, slept = false, woke = false;
	const char* name = engine == lp_physicsInteger ? "integer" : "Box3D";
	for ( int tick = 0; tick < 420 && ok; ++tick )
	{
		if ( tick == 150 )
		{
			AddBox( &s, (lpVec3){ 0.1f, 3.0f, 0.0f }, (lpVec3){ 0.1f, 0.1f, 0.1f }, lp_stone, lpVec3_zero );
		}
		if ( tick == 250 ) // its pieces made as the step ends, built by the next read or step
		{
			lpImpactDef im = { .point = { 4.0f, 0.5f, 0.0f }, .direction = { 0.0f, -1.0f, 0.0f }, .radius = 0.5f,
							   .energy = 20000.0f };
			lpWorld_AddImpact( s.world, &im );
		}
		if ( tick == 300 ) // two bodies made between steps: built by the next read or step, in the order made
		{
			AddBox( &s, (lpVec3){ -3.0f, 0.25f, 0.0f }, (lpVec3){ 0.25f, 0.25f, 0.25f }, lp_wood, lpVec3_zero );
			AddBox( &s, (lpVec3){ -3.0f, 0.8f, 0.0f }, (lpVec3){ 0.25f, 0.25f, 0.25f }, lp_wood, lpVec3_zero );
			ok = !read || lpWorld_CheckHash( s.world, message, (int)sizeof( message ) );
		}
		if ( tick == 360 )
		{
			lpConvertToGhost( s.world, box[3] );
			for ( int i = 0; i < 2; ++i ) // two freezes in one step, built by the next read or step
			{
				lpBody* b = s.world->bodies.data + box[i];
				b->kind = lp_kindRubble; // as lpFreezeBody does: filed as rubble, then static
				lpFileBody( s.world, box[i] );
				lpPhys_SetDynamic( s.world->phys, b->id, false );
				lpHashMark( s.world, box[i] );
			}
			ok = !read || lpWorld_CheckHash( s.world, message, (int)sizeof( message ) ); // at once, as a freeze's
			lpConvertToGhost( s.world, box[1] ); // frozen, then gone: its rows dropped once (made cold, or removed)
		}
		Run( &s, 1 );
		bool asleep = read && !lpPhys_IsAwake( s.world->phys, s.world->bodies.data[box[2]].id );
		slept = slept || ( tick < 150 && asleep ), woke = woke || ( slept && tick > 150 && !asleep );
		ok = ok && ( !read || lpWorld_CheckHash( s.world, message, (int)sizeof( message ) ) );
		if ( !ok )
		{
			printf( "  %s, tick %d: %s\n", name, tick, message );
		}
	}
	uint64_t hash = lpWorld_Hash( s.world );
	int bodies = s.world->bodies.count;
	if ( read )
	{
		printf( "  %-7s: the kept hash %s the full one over 420 ticks (asleep %d, woken by the drop %d, %d bodies)\n",
				name, ok ? "equals" : "differs from", slept, woke, bodies );
	}
	DestroySim( &s );
	return ok && ( slept || !read ) && ( woke || !read ) ? hash : 0;
}

// The kept hash equals a full one every tick on both engines (KeptRun): a sleeping body's contacts stay in the hash
// (the integer core's slots are the rows it carries, a sleeper's kept ones too, as Box3D's every contact). Reading
// changes nothing: on the integer engine, the runs that read every tick and those that never read end on one hash, at
// 1 and 8 workers (a read builds what calls left to build, phys_int.c, as the step would)
static int TestHashKeptRows( void )
{
	uint64_t box3d = KeptRun( lp_physicsBox3D, 1, true ), read1 = KeptRun( lp_physicsInteger, 1, true );
	uint64_t none1 = KeptRun( lp_physicsInteger, 1, false ), read8 = KeptRun( lp_physicsInteger, 8, true );
	uint64_t none8 = KeptRun( lp_physicsInteger, 8, false );
	printf( "  integer's last hash: read every tick %016llx at 1 worker, %016llx at 8; never read %016llx, %016llx\n",
			(unsigned long long)read1, (unsigned long long)read8, (unsigned long long)none1, (unsigned long long)none8 );
	ENSURE( box3d != 0 && read1 != 0 );
	ENSURE( none1 == read1 && read8 == read1 && none8 == read1 );
	return 0;
}

// With tiny budgets, bodies move down the ladder and the caps hold once the ladder has caught up
static int TestBudgetLadder( void )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.maxFullDebris = 10;
	ld.maxLightDebris = 30;
	ld.maxGhosts = 60;
	ld.maxRubblePieces = 40;
	ld.maxScrapPieces = 50;
	Sim s = CreateSimDef( ld, lp_sceneWall );
	int demotions = 0;
	for ( int tick = 0; tick < 420; ++tick )
	{
		lpSceneBombard( s.world, lp_sceneWall, tick, 20 );
		Run( &s, 1 );
		ENSURE( lpWorld_Validate( s.world ) );
		demotions += lpWorld_GetStats( s.world ).demotionsThisStep;
	}
	Run( &s, 120 ); // let the ladder catch up
	lpStats st = lpWorld_GetStats( s.world );
	int rubblePieces = 0, scrapPieces = 0;
	for ( int b = 0; b < s.world->bodies.count; ++b )
	{
		lpBody* body = s.world->bodies.data + b;
		if ( body->alive && body->kind == lp_kindRubble )
		{
			rubblePieces += body->pieces.count;
		}
		if ( body->alive && body->kind == lp_kindScrap && body->sinkTicks == 0 )
		{
			scrapPieces += body->pieces.count;
		}
	}
	printf( "  demotions %d; full %d, light %d, ghosts %d, rubble pieces %d, scrap pieces %d\n", demotions, st.fullDebris,
			st.lightDebris, st.ghostBodies, rubblePieces, scrapPieces );
	ENSURE( demotions > 0 );
	ENSURE( st.fullDebris <= ld.maxFullDebris );
	ENSURE( st.lightDebris <= ld.maxLightDebris );
	ENSURE( st.ghostBodies <= ld.maxGhosts );
	ENSURE( rubblePieces <= ld.maxRubblePieces );
	ENSURE( scrapPieces <= ld.maxScrapPieces );
	DestroySim( &s );
	return 0;
}

static int DeferredRun( int budget, int* maxJobs, int* totalFractures, int* leftover )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.maxFractureJobsPerStep = budget;
	Sim s = CreateSimDef( ld, lp_sceneWall );
	lpImpactDef im = { 0 };
	im.point = (lpPos){ 0.0f, 2.0f, -8.7f }; // the stone wall
	im.radius = 2.5f;
	im.energy = 600000.0f;
	im.impulse = 10.0f;
	im.explosion = true;
	lpWorld_AddImpact( s.world, &im );
	*maxJobs = 0;
	*totalFractures = 0;
	for ( int i = 0; i < 90; ++i )
	{
		Run( &s, 1 );
		ENSURE( lpWorld_Validate( s.world ) );
		lpStats st = lpWorld_GetStats( s.world );
		*maxJobs = st.fracturesThisStep > *maxJobs ? st.fracturesThisStep : *maxJobs;
		*totalFractures += st.fracturesThisStep;
	}
	*leftover = lpWorld_GetStats( s.world ).deferredJobs;
	DestroySim( &s );
	return 0;
}

// A small per-step fracture budget spreads a big blast over several steps; the work all drains
static int TestDeferredFracture( void )
{
	int maxA, totalA, leftA, maxB, totalB, leftB;
	ENSURE( DeferredRun( 1000, &maxA, &totalA, &leftA ) == 0 );
	ENSURE( DeferredRun( 2, &maxB, &totalB, &leftB ) == 0 );
	printf( "  unlimited: %d fractures (max %d in a step); budget 2: %d fractures (max %d in a step), %d left\n", totalA, maxA,
			totalB, maxB, leftB );
	ENSURE( maxA > 2 );
	ENSURE( maxB <= 2 ); // the budget is per step, shared by all impacts
	ENSURE( leftB == 0 );
	ENSURE( totalB > totalA / 2 );
	return 0;
}

// A weightless stone slab, its frame's origin 3 m from it, flying and spinning, broken by a pushless impact (`crack`)
// or cut in two along its middle: every new body leaves with the motion the slab had at its centre of mass (a body made
// at the parent's frame once also got its spin's velocity about that origin again: chips flew at hundreds of m/s).
static float BreakSpinningSlab( bool crack, float finer, int* made )
{
	lpWorldDef ld = lpDefaultWorldDef();
	ld.finerFragments = finer; // at 1 the crack makes balls
	Sim s = CreateSimDef( ld, -1 );
	lpPartDef parts[2];
	for ( int k = 0; k < 2; ++k )
	{
		parts[k] = lpDefaultPartDef();
		parts[k].halfExtents = (lpVec3){ 0.3f, 0.2f, 0.3f };
		parts[k].transform.p = (lpVec3){ 3.0f + 0.6f * (float)k, 0.0f, 0.0f };
		parts[k].material = lp_stone;
	}
	lpObjectDef def = ObjectDef( parts, 2, false );
	def.transform.p = (lpPos){ 0.0f, 10.0f, 0.0f };
	def.gravityScale = 0.0f;
	def.linearVelocity = (lpVec3){ 0.0f, 0.0f, 2.0f };
	def.angularVelocity = (lpVec3){ 0.0f, 3.0f, 5.0f };
	int body = lpCreateObject( s.world, &def );
	Run( &s, 2 );

	lpBodyInfo before = lpWorld_GetBodyInfo( s.world, body );
	lpPos center = BodyCenter( s.world, body );
	lpPos at = lpTransformPoint( before.transform, (lpVec3){ 3.3f, 0.2f, 0.0f } );
	if ( crack )
	{
		lpImpactDef im = { .point = at,
				.direction = lpRotateVector( before.transform.q, (lpVec3){ 0.0f, -1.0f, 0.0f } ), .radius = 0.25f,
				.energy = 3000.0f };
		lpWorld_AddImpact( s.world, &im );
	}
	else
	{
		lpBody* b = s.world->bodies.data + body;
		for ( int k = 0; k < b->pieces.count; ++k )
		{
			lpPiece* p = s.world->pieces.data + b->pieces.data[k];
			while ( p->bonds.count > 0 )
			{
				lpBreakBond( s.world, p->bonds.data[p->bonds.count - 1] );
			}
		}
		lpMarkDirty( s.world, body );
	}
	Run( &s, 1 );

	// The slab's motion, a step on: its centre moved with it, its spin is unchanged (nothing pushed it)
	lpVec3 atV = lpAdd( before.linearVelocity, lpCross( before.angularVelocity, lpSubPos( at, center ) ) );
	at = lpOffsetPos( at, lpMulSV( 1.0f / 60.0f, atV ) ); // the impact point, carried a step with the slab
	center = lpOffsetPos( center, lpMulSV( 1.0f / 60.0f, before.linearVelocity ) );
	float worst = 0.0f;
	*made = 0;
	for ( int i = 0; i < lpWorld_GetBodyCapacity( s.world ); ++i )
	{
		lpBodyInfo b = lpWorld_GetBodyInfo( s.world, i );
		if ( b.alive == false || b.kind != lp_kindDebris )
		{
			continue;
		}
		lpVec3 r = lpSubPos( BodyCenter( s.world, i ), center );
		lpVec3 expected = lpAdd( before.linearVelocity, lpCross( before.angularVelocity, r ) );
		lpVec3 off = lpSub( b.linearVelocity, expected );
		if ( s.world->bodies.data[i].ball != lp_ballNone ) // and a ball its kick away from the impact, up to 2 m/s
		{
			lpVec3 a = lpNormalize( lpSubPos( BodyCenter( s.world, i ), at ) );
			off = lpSub( off, lpMulSV( lpClampFloat( lpDot( off, a ), 0.0f, 2.0f ), a ) );
		}
		float error = lpLength( off );
		worst = error > worst ? error : worst;
		*made += i == body ? 0 : 1;
	}
	printf( "  %s (finer %g): %d new bodies, the worst off the slab's motion by %.3f m/s\n", crack ? "cracked" : "cut",
			(double)finer, *made, (double)worst );
	DestroySim( &s );
	return worst;
}

static int TestBrokenPiecesKeepMotion( void )
{
	int made = 0;
	for ( int finer = 0; finer < 2; ++finer )
	{
		float cracked = BreakSpinningSlab( true, (float)finer, &made );
		ENSURE( made > 0 && cracked < 0.5f );
		float cut = BreakSpinningSlab( false, (float)finer, &made );
		ENSURE( made > 0 && cut < 0.5f );
	}
	return 0;
}

// Rubble lingers after a fight: a 10 s barrage on the town, then a minute of calm at the default budgets. What the fight
// knocked loose is still there, settled (frozen as rubble, landed as scrap), not tidied away.
static int TestRubbleLingers( void )
{
	Sim s = CreateSimWorkers( lp_sceneTown, 4 );
	float before = LooseVolume( s.world );
	for ( int tick = 0; tick < 600; ++tick )
	{
		lpSceneBombard( s.world, lp_sceneTown, tick, 3 );
		Run( &s, 1 );
	}
	float fought = LooseVolume( s.world ) - before;
	Run( &s, 3600 );
	float calm = LooseVolume( s.world ) - before;
	lpStats st = lpWorld_GetStats( s.world );
	int settled = st.rubbleBodies + st.scrapBodies;
	printf( "  loose after the fight %.1f m^3, after a minute's calm %.1f m^3; %d settled (rubble and scrap), %d debris (%d awake)\n",
			(double)fought, (double)calm, settled, st.debrisBodies, st.awakeDebris );
	ENSURE( fought > 10.0f && calm > 0.9f * fought );
	// Enough settled that "under 1% awake" says something (with a hundred, one awake body would be 1%): a precondition,
	// not a count of the town's rubble
	ENSURE( settled > 100 );
	ENSURE( st.awakeDebris * 100 < settled );
	DestroySim( &s );
	return 0;
}

// lpWorld_GetMovingBodies lists every body a step moved: under the siege's shots each body that lived through a step
// with its transform changed is in the list read after it, the ones that froze into rubble or landed as scrap too
static int TestMovingBodiesListed( void )
{
	Sim s = CreateSimWorkers( lp_sceneKeep, 4 );
	int cap = 1 << 16, missed = 0, moved = 0;
	lpBodyInfo* was = calloc( (size_t)cap, sizeof( lpBodyInfo ) );
	int* list = malloc( sizeof( int ) * (size_t)cap );
	char* listed = malloc( (size_t)cap );
	for ( int tick = 0; tick < 300; ++tick )
	{
		lpSceneBombard( s.world, lp_sceneKeep, tick, 4 );
		Run( &s, 1 );
		int n = lpWorld_GetMovingBodies( s.world, list, cap ), bodies = lpWorld_GetBodyCapacity( s.world );
		ENSURE( n <= cap && bodies <= cap );
		memset( listed, 0, (size_t)cap );
		for ( int k = 0; k < n; ++k )
		{
			ENSURE( k == 0 || list[k] > list[k - 1] ); // index order
			listed[list[k]] = 1;
		}
		for ( int i = 0; i < bodies; ++i )
		{
			lpBodyInfo now = lpWorld_GetBodyInfo( s.world, i );
			bool same = now.alive && was[i].alive && now.generation == was[i].generation;
			bool changed = same && memcmp( &now.transform, &was[i].transform, sizeof( now.transform ) ) != 0;
			moved += changed ? 1 : 0;
			missed += changed && listed[i] == 0 ? 1 : 0;
			was[i] = now;
		}
	}
	printf( "  %d moves of a body over 300 steps, %d not listed\n", moved, missed );
	ENSURE( moved > 10000 && missed == 0 );
	free( was );
	free( list );
	free( listed );
	DestroySim( &s );
	return 0;
}

// A frozen cube of `half` at x along the axis (z across it); its body
static int FrozenBox( Sim* s, float x, float z, float half, int material )
{
	int body = AddBox( s, (lpVec3){ x, half, z }, (lpVec3){ half, half, half }, material, lpVec3_zero );
	Run( s, 150 );
	return body;
}

static float BodyX( Sim* s, int body )
{
	lpWorldTransform xf;
	lpWorld_GetBodyTransform( s->world, body, &xf );
	return (float)xf.p.x;
}

// Blowers at x, 0.2 m up, along +x (dir 1) or -x (-1), held for `ticks`
static lpBlowDef BlowerAt( float x, float dir )
{
	lpBlowDef blow = lpDefaultBlowDef();
	blow.origin = (lpPos){ x, 0.2f, 0.0f };
	blow.direction = (lpVec3){ dir, 0.0f, 0.0f };
	return blow;
}

static void BlowFor( Sim* s, const lpBlowDef* blows, int count, int ticks )
{
	for ( int tick = 0; tick < ticks; ++tick )
	{
		for ( int i = 0; i < count; ++i )
		{
			lpWorld_Blow( s->world, blows + i );
		}
		Run( s, 1 );
	}
}

// The blower clears loose stones (37 kg) from its nozzle out past half its range, and a 103 kg stone block and a 307 kg
// wooden one at its nozzle stay put (the second and third blowers)
static int TestBlowerClears( void )
{
	Sim s = CreateSim( -1 );
	int stones[4], block = FrozenBox( &s, -0.6f, 0.0f, 0.175f, lp_stone );
	for ( int i = 0; i < 4; ++i )
	{
		stones[i] = FrozenBox( &s, 0.5f + (float)i, 0.0f, 0.125f, lp_stone );
	}
	int wood = FrozenBox( &s, 0.8f, 3.0f, 0.4f, lp_wood );
	lpBlowDef blows[3] = { BlowerAt( 0.0f, 1.0f ), BlowerAt( -0.2f, -1.0f ), BlowerAt( 0.0f, 1.0f ) };
	blows[2].origin.z = 3.0f;
	BlowFor( &s, blows, 3, 300 );
	float nearest = 100.0f;
	for ( int i = 0; i < 4; ++i )
	{
		nearest = lpMinFloat( nearest, BodyX( &s, stones[i] ) );
	}
	printf( "  stones from 0.5 to 3.5 m: the nearest at %.2f m after 5 s; blocks moved %.3f m (stone), %.3f m (wood)\n",
			(double)nearest, (double)( -0.6f - BodyX( &s, block ) ), (double)( BodyX( &s, wood ) - 0.8f ) );
	ENSURE( nearest > 4.0f && lpAbsFloat( BodyX( &s, block ) + 0.6f ) < 0.01f );
	ENSURE( lpAbsFloat( BodyX( &s, wood ) - 0.8f ) < 0.01f );
	DestroySim( &s );
	return 0;
}

// Frozen rubble the air cannot move does not wake: a heavy block nearer the nozzle leaves the step's one wake to the
// stone behind it
static int TestBlowerWakesWhatMoves( void )
{
	Sim s = CreateSim( -1 );
	int block = FrozenBox( &s, 1.0f, 0.3f, 0.3f, lp_stone );
	int stone = FrozenBox( &s, 2.0f, -0.3f, 0.125f, lp_stone );
	lpBlowDef blow = BlowerAt( 0.0f, 1.0f );
	blow.maxWakes = 1;
	BlowFor( &s, &blow, 1, 1 );
	ENSURE( s.world->bodies.data[block].kind == lp_kindRubble && s.world->bodies.data[stone].kind == lp_kindDebris );
	DestroySim( &s );
	return 0;
}

// What a wall shields stays put
static int TestBlowerShielded( void )
{
	Sim s = CreateSim( -1 );
	int stone = FrozenBox( &s, 3.0f, 0.0f, 0.125f, lp_stone );
	lpPartDef part = lpDefaultPartDef();
	part.halfExtents = (lpVec3){ 0.1f, 1.0f, 1.0f };
	part.anchored = true;
	lpObjectDef def = ObjectDef( &part, 1, true );
	def.transform.p = (lpPos){ 1.5f, 1.0f, 0.0f };
	lpCreateObject( s.world, &def );
	lpBlowDef blow = BlowerAt( 0.0f, 1.0f );
	BlowFor( &s, &blow, 1, 60 );
	ENSURE( s.world->bodies.data[stone].kind == lp_kindRubble && lpAbsFloat( BodyX( &s, stone ) - 3.0f ) < 0.01f );
	DestroySim( &s );
	return 0;
}

// The class-pair table decides every pair when it is not the default's shape: two structures that never meet set to
// nothing make it so, and the worlds stay the same bit for bit; the session names the entry, and only that one
static int TestPairTable( void )
{
	const int scenes[2][2] = { { lp_sceneTrack, 30 }, { lp_sceneYard, 12 } };
	for ( int k = 0; k < 2; ++k )
	{
		lpWorldDef def = lpDefaultWorldDef();
		def.pairModes[lp_pairStructure][lp_pairStructure] = lp_modeNothing;
		Sim a = CreateSim( scenes[k][0] );
		Sim b = CreateSimDef( def, scenes[k][0] );
		ENSURE( a.world->pairFiltersAll == false && b.world->pairFiltersAll );
		for ( int tick = 0; tick < 240; ++tick )
		{
			lpSceneBombard( a.world, scenes[k][0], tick, scenes[k][1] );
			lpSceneBombard( b.world, scenes[k][0], tick, scenes[k][1] );
			lpSceneDrive( a.world, scenes[k][0], tick );
			lpSceneDrive( b.world, scenes[k][0], tick );
			lpWorld_Step( a.world, 1.0f / 60.0f, 4 );
			lpWorld_Step( b.world, 1.0f / 60.0f, 4 );
			ENSURE( lpWorld_Hash( a.world ) == lpWorld_Hash( b.world ) );
		}
		static char textA[16384], textB[16384];
		ENSURE( lpWorld_DescribeSession( a.world, textA, sizeof( textA ) ) < (int)sizeof( textA ) );
		ENSURE( lpWorld_DescribeSession( b.world, textB, sizeof( textB ) ) < (int)sizeof( textB ) );
		char key[64];
		ENSURE( strstr( textA, "pair." ) == NULL && lpSessionCompare( textA, textB, key, sizeof( key ) ) == false );
		ENSURE( strcmp( key, "pair.structure.structure" ) == 0 );
		printf( "  %-6s 240 ticks: the same with every pair asking the table\n", lpSceneName( scenes[k][0] ) );
		DestroySim( &a );
		DestroySim( &b );
	}
	// Tables Box3D cannot honour are refused: rubble yielding, a car bounced off the ground, half a solve, no mode
	const int bad[4][4] = { { lp_pairRubble, lp_pairChassis, lp_modeOneWay, lp_modeNothing },
							{ lp_pairChassis, lp_pairGround, lp_modeOneWay, lp_modeNothing },
							{ lp_pairChassis, lp_pairLimb, lp_modeNothing, lp_modeSolve },
							{ lp_pairFull, lp_pairFull, 3, 3 } };
	for ( int k = 0; k < 4; ++k )
	{
		lpWorldDef def = lpDefaultWorldDef();
		def.pairModes[bad[k][0]][bad[k][1]] = (uint8_t)bad[k][2];
		def.pairModes[bad[k][1]][bad[k][0]] = (uint8_t)bad[k][3];
		ENSURE( lpCreateWorld( &def ) == NULL );
	}
	return 0;
}

int DebrisTest( void )
{
	RUN_TEST( TestBlowerClears, OUTCOME );
	RUN_TEST( TestBlowerWakesWhatMoves, MECHANISM );
	RUN_TEST( TestBlowerShielded, OUTCOME );
	RUN_TEST( TestRubbleLingers, OUTCOME );
	RUN_TEST( TestMovingBodiesListed, MECHANISM );
	RUN_TEST( TestBrokenPiecesKeepMotion, OUTCOME );
	RUN_TEST( TestLooseBodyFrame, MECHANISM );
	RUN_TEST( TestGravityScale, OUTCOME );
	RUN_TEST( TestSliverAbsorption, OUTCOME );
	RUN_TEST( TestLogEnds, OUTCOME );
	RUN_TEST( TestBallsLand, OUTCOME );
	RUN_TEST( TestLightIgnoresDebris, MECHANISM );
	RUN_TEST( TestPairTable, MECHANISM );
	RUN_TEST( TestShove, OUTCOME );
	RUN_TEST( TestFragileRubble, OUTCOME );
	RUN_TEST( TestFreezeWakesIsland, MECHANISM );
	RUN_TEST( TestHashKeptRows, MECHANISM );
	RUN_TEST( TestFallenDeckRests, OUTCOME );
	RUN_TEST( TestBudgetLadder, OUTCOME );
	RUN_TEST( TestDeferredFracture, MECHANISM );
	return 0;
}
