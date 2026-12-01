// SPDX-License-Identifier: MIT
// Cuts (lpCutDef): a blade slices what is softer than its edge through, or sticks; what it parts stays parted.

#include "test_machines.h"
#include "test_macros.h"

#include <math.h>
#include <string.h>

static lpCutDef Stroke( lpPos start, lpVec3 edge, lpVec3 sweep, float energy, float hardness )
{
	lpCutDef cut = { 0 };
	cut.start = start;
	cut.edge = edge;
	cut.sweep = sweep;
	cut.energy = energy;
	cut.hardness = hardness;
	return cut;
}

// The last step's only report
static lpCutReport OnlyReport( const Sim* s )
{
	int count = 0;
	const lpCutReport* reports = lpWorld_GetCutReports( s->world, &count );
	lpCutReport none = { 0 };
	none.stop = 255;
	return count == 1 ? reports[0] : none;
}

// Pieces of a material, live, into `pieces` (at most 16); how many
static int PiecesOf( const Sim* s, int material, int* pieces )
{
	int n = 0;
	for ( int i = 0; i < s->world->pieces.count; ++i )
	{
		const lpPiece* p = s->world->pieces.data + i;
		if ( p->body >= 0 && p->material == material && n < 16 )
		{
			pieces[n++] = i;
		}
	}
	return n;
}

// Bonds between live pieces of a material: on one side of the height y (world, by centroid), across it
static void BondsBySide( const Sim* s, int material, float y, int* same, int* across )
{
	*same = 0;
	*across = 0;
	for ( int i = 0; i < lpWorld_GetBondCapacity( s->world ); ++i )
	{
		lpBondInfo b = lpWorld_GetBondInfo( s->world, i );
		if ( b.alive == false || s->world->pieces.data[b.pieceA].material != material )
		{
			continue;
		}
		const lpShape* a = s->world->pieces.data[b.pieceA].shape;
		const lpShape* c = s->world->pieces.data[b.pieceB].shape;
		bool aAbove = lpWorld_ToWorldFrame( s->world, b.pieceA, a->centroid ).y > y;
		bool cAbove = lpWorld_ToWorldFrame( s->world, b.pieceB, c->centroid ).y > y;
		*same += aAbove == cAbove ? 1 : 0;
		*across += aAbove != cAbove ? 1 : 0;
	}
}

// The face of `a` on a plane `b` has the negation of, with the same corners: the cut faces of two halves
static bool CutFacesMatch( const lpShape* a, const lpShape* b )
{
	for ( int f = 0; f < a->faceCount; ++f )
	{
		lpIPlane flipped = lpIPlane_Negate( a->planes[f] );
		int g = 0;
		while ( g < b->faceCount && lpIPlane_Equal( b->planes + g, &flipped ) == false )
		{
			g += 1;
		}
		if ( g == b->faceCount )
		{
			continue;
		}
		const lpFace* fa = a->faces + f;
		const lpFace* fb = b->faces + g;
		bool same = fa->count == fb->count;
		for ( int i = 0; i < fa->count && same; ++i )
		{
			lpVec3 v = a->vertices[a->indices[fa->first + i]];
			bool found = false;
			for ( int k = 0; k < fb->count && found == false; ++k )
			{
				lpVec3 u = b->vertices[b->indices[fb->first + k]];
				found = u.x == v.x && u.y == v.y && u.z == v.z;
			}
			same = found;
		}
		return same;
	}
	return false;
}

// K1: a log on the ground sliced through by a sword (the stroke ends in the ground, which stops it) falls in two halves
// whose cut faces match; with half the energy the sword sticks in the log
static int TestSliceLog( void )
{
	for ( int half = 0; half < 2; ++half )
	{
		Sim s = CreateSim( -1 );
		int log = AddBox( &s, (lpVec3){ 0.0f, 0.075f, 0.0f }, (lpVec3){ 0.6f, 0.075f, 0.075f }, lp_wood, false );
		Run( &s, 30 );
		int pieces[16];
		ENSURE( PiecesOf( &s, lp_wood, pieces ) == 1 );
		float volume = s.world->pieces.data[pieces[0]].shape->volume;
		float cost = 0.15f * 0.15f * lpDefaultMaterials()[lp_wood].cutResistance;
		float energy = ( half ? 0.75f : 1.5f ) * cost;
		lpVec3 edge = { 0.0f, 0.0f, 0.6f }, sweep = { 0.0f, -0.6f, 0.0f };
		lpCutDef cut = Stroke( (lpPos){ 0.1f, 0.5f, -0.3f }, edge, sweep, energy, 5.5f );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		lpCutReport r = OnlyReport( &s );
		int n = PiecesOf( &s, lp_wood, pieces );
		printf( "  %.0f J for %.0f J of section: %d pieces cut, stop %d, %.0f J left, %d wood pieces\n", (double)energy,
				(double)cost, r.pieces, r.stop, (double)r.energyLeft, n );
		if ( half )
		{
			ENSURE( r.stop == lp_cutSpent && r.pieces == 0 && n == 1 && r.piece == pieces[0] );
			ENSURE( lpWorld_GetPieceInfo( s.world, r.piece ).body == log );
			ENSURE_NEAR( r.point.x, 0.1f, 1e-3f );
			ENSURE_NEAR( r.point.y, 0.15f, 0.01f ); // at the log's top
		}
		else
		{
			// The ground stopped it, the log cut all the same: it sank into the ground by the contact's slop (cut.c's
			// LP_CUT_SLACK; at 0 the ground stops the edge first and nothing is cut)
			ENSURE( r.stop == lp_cutHard && r.pieces == 1 && n == 2 );
			const lpShape* a = s.world->pieces.data[pieces[0]].shape;
			const lpShape* b = s.world->pieces.data[pieces[1]].shape;
			ENSURE( s.world->pieces.data[pieces[0]].body != s.world->pieces.data[pieces[1]].body );
			ENSURE( CutFacesMatch( a, b ) );
			ENSURE_REL( a->volume + b->volume, volume, 1e-5 );
			Run( &s, 10 ); // the halves lie where they were cut: nothing throws them
			for ( int k = 0; k < 2; ++k )
			{
				lpBodyInfo body = lpWorld_GetBodyInfo( s.world, s.world->pieces.data[pieces[k]].body );
				ENSURE( lpLength( body.linearVelocity ) < 0.5f );
			}
		}
		Run( &s, 60 );
		ENSURE( lpWorld_Validate( s.world ) );
		DestroySim( &s );
	}
	// Two cuts in one step, the second through the half the first made: three pieces, a report each in call order
	Sim s = CreateSim( -1 );
	AddBox( &s, (lpVec3){ 0.0f, 0.075f, 0.0f }, (lpVec3){ 0.6f, 0.075f, 0.075f }, lp_wood, false );
	Run( &s, 30 );
	for ( int k = 0; k < 2; ++k )
	{
		lpCutDef cut = Stroke( (lpPos){ k == 0 ? 0.1f : -0.3f, 0.5f, -0.3f }, (lpVec3){ 0.0f, 0.0f, 0.6f },
							   (lpVec3){ 0.0f, -0.6f, 0.0f }, 1000.0f, 5.5f );
		lpWorld_AddCut( s.world, &cut );
	}
	Run( &s, 1 );
	int count = 0, pieces[16];
	const lpCutReport* r = lpWorld_GetCutReports( s.world, &count );
	ENSURE( count == 2 && r[0].pieces == 1 && r[1].pieces == 1 && PiecesOf( &s, lp_wood, pieces ) == 3 );
	DestroySim( &s );
	return 0;
}

// A sign on two ropes (1000 N each) from a fixed beam; its body
static int SignOnRopes( Sim* s, int* left, int* right )
{
	int beam = AddBox( s, (lpVec3){ 0.0f, 4.0f, 0.0f }, (lpVec3){ 1.0f, 0.1f, 0.1f }, lp_wood, true );
	int sign = AddBox( s, (lpVec3){ 0.0f, 2.5f, 0.0f }, (lpVec3){ 0.6f, 0.3f, 0.025f }, lp_wood, false );
	int ends[2];
	for ( int k = 0; k < 2; ++k )
	{
		float x = k == 0 ? -0.5f : 0.5f;
		lpLinkDef def = LinkAt( lp_linkRope, beam, sign, (lpPos){ x, 3.9f, 0.0f } );
		def.anchorB = (lpPos){ x, 2.8f, 0.0f };
		def.maxForce = 1000.0f;
		ends[k] = lpCreateLink( s->world, &def );
	}
	*left = ends[0];
	*right = ends[1];
	return sign;
}

// K3: a level stroke through a rope parts it and the sign swings on the other; the same stroke stopped first by a
// metal plate leaves both
static int TestSliceRope( void )
{
	for ( int plate = 0; plate < 2; ++plate )
	{
		Sim s = CreateSim( -1 );
		int left, right;
		int sign = SignOnRopes( &s, &left, &right );
		if ( plate )
		{
			AddBox( &s, (lpVec3){ -0.5f, 3.35f, 0.25f }, (lpVec3){ 0.4f, 0.2f, 0.03f }, lp_metal, true );
		}
		Run( &s, 10 );
		lpVec3 edge = { 0.6f, 0.0f, 0.0f }, sweep = { 0.0f, 0.0f, -1.0f };
		lpCutDef cut = Stroke( (lpPos){ -0.8f, 3.35f, 0.5f }, edge, sweep, 150.0f, 5.5f );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		lpCutReport r = OnlyReport( &s );
		Run( &s, 60 );
		bool l = lpWorld_GetLinkState( s.world, left ).alive, rr = lpWorld_GetLinkState( s.world, right ).alive;
		printf( "  %s: stop %d at depth %.2f m; ropes %s, %s; the sign at y %.2f\n",
				plate ? "behind a plate" : "in the open", r.stop, (double)r.depth, l ? "holds" : "cut",
				rr ? "holds" : "cut", (double)BodyY( &s, sign ) );
		ENSURE( lpWorld_Validate( s.world ) );
		ENSURE( rr && l == ( plate == 1 ) );
		ENSURE( r.stop == ( plate ? lp_cutHard : lp_cutThrough ) );
		ENSURE( BodyY( &s, sign ) > 1.5f ); // hanging, or swinging on one
		DestroySim( &s );
	}
	return 0;
}

typedef struct InFlight
{
	uint64_t hash;
	int bodies;
	float mass, massBefore;
	float worstSpeed; // m/s off the crate's rigid motion at a half's centre
} InFlight;

// A spinning wooden crate thrown through a stroke
static InFlight SliceInFlight( int workers )
{
	InFlight out = { 0 };
	Sim s = CreateSimWorkers( -1, workers );
	lpPartDef part = BoxPart( lpVec3_zero, (lpVec3){ 0.2f, 0.2f, 0.2f }, lp_wood );
	lpObjectDef def = ObjectAt( (lpPos){ 0.0f, 4.0f, 0.0f }, &part, 1, false );
	def.linearVelocity = (lpVec3){ 3.0f, 0.0f, 0.0f };
	def.angularVelocity = (lpVec3){ 2.0f, 5.0f, 1.0f };
	int crate = lpCreateObject( s.world, &def );
	Run( &s, 5 );
	lpBodyInfo before = lpWorld_GetBodyInfo( s.world, crate );
	lpPos com = BodyCenter( s.world, crate );
	out.massBefore = lpPhys_GetMass( s.world->phys, s.world->bodies.data[crate].id );
	lpCutDef cut = Stroke( (lpPos){ com.x + 0.05f, com.y + 1.0f, com.z - 1.0f }, (lpVec3){ 0.0f, 0.0f, 2.0f },
						   (lpVec3){ 0.0f, -2.0f, 0.0f }, 5000.0f, 5.5f );
	lpWorld_AddCut( s.world, &cut );
	Run( &s, 1 );
	int pieces[16];
	int n = PiecesOf( &s, lp_wood, pieces );
	for ( int i = 0; i < n; ++i )
	{
		int body = s.world->pieces.data[pieces[i]].body;
		bool seen = false;
		for ( int k = 0; k < i; ++k )
		{
			seen = seen || s.world->pieces.data[pieces[k]].body == body;
		}
		if ( seen )
		{
			continue;
		}
		out.bodies += 1;
		out.mass += lpPhys_GetMass( s.world->phys, s.world->bodies.data[body].id );
		lpBodyInfo b = lpWorld_GetBodyInfo( s.world, body );
		lpVec3 r = lpSubPos( BodyCenter( s.world, body ), com );
		lpVec3 rigid = lpAdd( before.linearVelocity, lpCross( before.angularVelocity, r ) );
		out.worstSpeed = lpMaxFloat( out.worstSpeed, lpLength( lpSub( b.linearVelocity, rigid ) ) );
	}
	Run( &s, 60 );
	out.hash = lpWorld_Validate( s.world ) ? lpWorld_Hash( s.world ) : 0;
	DestroySim( &s );
	return out;
}

// K5: a spinning crate sliced in flight goes on as two bodies, each with the crate's rigid motion at its centre
static int TestSliceInFlight( void )
{
	InFlight one = SliceInFlight( 1 ), four = SliceInFlight( 4 );
	printf( "  %d bodies, %.4f of %.4f kg; worst %.3f m/s off the rigid motion; hashes %016llx %016llx\n", one.bodies,
			(double)one.mass, (double)one.massBefore, (double)one.worstSpeed, (unsigned long long)one.hash,
			(unsigned long long)four.hash );
	ENSURE( one.bodies == 2 );
	ENSURE_REL( one.mass, one.massBefore, 1e-4 );
	ENSURE( one.worstSpeed < 0.5f );
	ENSURE( one.hash != 0 && one.hash == four.hash );
	return 0;
}

// A tree: a wooden trunk 0.5 m square and 6 m tall, standing in the ground; its body
static int AddTree( Sim* s )
{
	return AddBox( s, (lpVec3){ 0.0f, 3.0f, 0.0f }, (lpVec3){ 0.25f, 3.0f, 0.25f }, lp_wood, true );
}

// An axe's blow at the trunk from -x, 0.5 m up: a 15 cm edge, level, swept 0.8 m into it, the notch opening upward;
// `rise` m higher and tilted down by `tilt` radians
static lpCutDef AxeBlow( float energy, float rise, float tilt )
{
	lpCutDef cut = Stroke( (lpPos){ -0.35f, 0.5f + rise, -0.075f }, (lpVec3){ 0.0f, 0.0f, 0.15f },
						   (lpVec3){ 0.8f, -0.8f * tilt, 0.0f }, energy, 5.0f );
	cut.wedge = 0.6f;
	return cut;
}

// Where the trunk's top is (world): its piece's centre of the top face; the trunk's pieces on the stump's body
static lpPos TreeTop( const Sim* s, int tree, int* standing )
{
	lpPos top = { 0.0f, -100.0f, 0.0f };
	*standing = 0;
	for ( int i = 0; i < s->world->pieces.count; ++i )
	{
		const lpPiece* p = s->world->pieces.data + i;
		if ( p->body < 0 || p->material != lp_wood )
		{
			continue;
		}
		*standing += p->body == tree ? 1 : 0;
		if ( p->shape->bounds.upperBound.y > 3.0f - 1e-3f )
		{
			top = lpWorld_ToWorldFrame( s->world, i, (lpVec3){ 0.0f, 3.0f, 0.0f } );
		}
	}
	return top;
}

// Blows every 0.5 s until the tree goes (the trunk off the stump's body, or its top moved 5 cm); the blows it took
// (0: it stood 12), and how far its top went in 8 s after
static int FellTree( float energy, lpPos* fell, bool* sameFloor, bool* stoodTwo )
{
	Sim s = CreateSim( -1 );
	int tree = AddTree( &s );
	Run( &s, 10 );
	int standing;
	lpPos top0 = TreeTop( &s, tree, &standing );
	int blows = 0;
	*sameFloor = true;
	*stoodTwo = false;
	for ( int blow = 1; blow <= 12 && blows == 0; ++blow )
	{
		// a swing is not a machine: each a few millimetres off the last, and a degree
		float rise = blow % 2 == 0 ? 0.004f : -0.003f;
		lpCutDef cut = AxeBlow( energy, blow == 1 ? 0.0f : rise, blow == 1 ? 0.0f : 0.017f * (float)( blow % 3 - 1 ) );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		lpCutReport r = OnlyReport( &s );
		Run( &s, 29 );
		lpPos top = TreeTop( &s, tree, &standing );
		float moved = lpLength( lpSubPos( top, top0 ) );
		printf( "  %.0f J blow %d: %d pieces, bite to %.3f m (stop %d), top moved %.3f m, %d pieces standing\n",
				(double)energy, blow, r.pieces, (double)r.depth, r.stop, (double)moved, standing );
		*stoodTwo = *stoodTwo || ( blow == 2 && moved < 0.05f );
		// still standing: the stump and the trunk above its notch, no slab between floors; else it goes
		*sameFloor = *sameFloor && standing <= 2;
		blows = standing < 2 || moved > 0.05f ? blow : 0;
	}
	Run( &s, 450 );
	*fell = lpSubPos( TreeTop( &s, tree, &standing ), top0 );
	DestroySim( &s );
	return blows;
}

// K4: a tree falls after a number of axe blows, toward the notch
static int TestTreeFelled( void )
{
	lpPos fell, fell2;
	bool same, same2, stood, stood2;
	int blows = FellTree( 300.0f, &fell, &same, &stood );
	int blows2 = FellTree( 600.0f, &fell2, &same2, &stood2 );
	printf( "  felled in %d blows of 300 J (top moved %.2f, %.2f m), %d of 600 J\n", blows, (double)fell.x,
			(double)fell.y, blows2 );
	ENSURE( stood && blows > 2 && blows <= 12 );
	ENSURE( fell.x < -2.0f && fell.y < -2.0f ); // toward the notch's side, and down
	ENSURE( same && same2 );
	ENSURE( blows2 > 0 && blows2 < blows );

	// A blow 1.5 cm above the notch's floor takes that floor: its hinge (where the part above meets the floor) is where
	// its energy paid to
	Sim s = CreateSim( -1 );
	int tree = AddTree( &s );
	float hinge = 1.0f, paid = 0.0f;
	for ( int blow = 0; blow < 2; ++blow )
	{
		lpCutDef cut = AxeBlow( 300.0f, blow == 0 ? 0.0f : 0.015f, 0.0f );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		paid = (float)cut.start.x + OnlyReport( &s ).depth;
	}
	for ( int i = 0; i < s.world->pieces.count; ++i )
	{
		const lpShape* shape = s.world->pieces.data[i].body == tree ? s.world->pieces.data[i].shape : NULL;
		for ( int k = 0; shape != NULL && shape->centroid.y > -2.5f && k < shape->vertexCount; ++k )
		{
			bool onFloor = lpAbsFloat( shape->vertices[k].y + 2.5f ) < 1e-4f; // the floor, 0.5 m up
			hinge = onFloor ? lpMinFloat( hinge, shape->vertices[k].x ) : hinge;
		}
	}
	printf( "  a blow 1.5 cm above the floor: paid to x %.4f, hinge at %.4f\n", (double)paid, (double)hinge );
	ENSURE_NEAR( hinge, paid, 2e-3f );

	// A cut is not a generation: after a third blow a blast still breaks the trunk; a chip smaller than a ghost is not
	// cut (the edge passes through it)
	lpCutDef cut = AxeBlow( 300.0f, 0.0f, 0.0f );
	lpWorld_AddCut( s.world, &cut );
	Run( &s, 1 );
	int chip = AddBox( &s, (lpVec3){ -1.5f, 0.08f, 0.0f }, (lpVec3){ 0.08f, 0.08f, 0.08f }, lp_wood, true );
	ENSURE( 0.16f * 0.16f * 0.16f < lpGhostVolume( s.world, lp_wood ) );
	lpCutDef past = Stroke( (lpPos){ -1.5f, 0.3f, -0.5f }, (lpVec3){ 0.0f, 0.0f, 1.0f }, (lpVec3){ 0.0f, -0.4f, 0.0f },
							1000.0f, 5.5f );
	lpWorld_AddCut( s.world, &past );
	Run( &s, 1 );
	lpCutReport r = OnlyReport( &s );
	ENSURE( r.pieces == 0 && r.stop == lp_cutHard && lpWorld_GetPieceInfo( s.world, r.piece ).body != chip );
	int pieces = s.world->pieces.count;
	lpImpactDef blast = Blast( (lpPos){ 0.0f, 3.0f, 0.0f }, 1.4f, 20000.0f, 0.0f );
	lpWorld_AddImpact( s.world, &blast );
	Run( &s, 1 );
	printf( "  after 3 blows a blast makes %d pieces\n", s.world->pieces.count - pieces );
	ENSURE( s.world->pieces.count > pieces );
	DestroySim( &s );
	return 0;
}

// The test's flesh and bone in the plaster and glass slots: flesh any edge cuts, bone harder than a sword
static lpWorldDef FleshAndBone( lpMaterialDef table[lp_materialCount] )
{
	memcpy( table, lpDefaultMaterials(), sizeof( lpMaterialDef ) * lp_materialCount );
	table[lp_plaster].name = "flesh";
	table[lp_plaster].density = 1000.0f;
	table[lp_plaster].hardness = 1.0f;
	table[lp_plaster].cutResistance = 2000.0f;
	table[lp_plaster].joint = lp_jointSolid;
	table[lp_glass].name = "bone";
	table[lp_glass].density = 1900.0f;
	table[lp_glass].hardness = 6.0f;
	table[lp_glass].cutResistance = 50000.0f;
	table[lp_glass].joint = lp_jointSolid;
	lpWorldDef def = lpDefaultWorldDef();
	def.materials = table;
	return def;
}

// K2: a sword stroke down through an arm welded at the shoulder, flesh over bone over flesh, stops in the bone: the
// flesh above it is cut and the forearm stays on the arm; a harder edge takes the forearm off. With a slab of flesh
// beside the bone reaching past it (dearer than the stroke has left after the flesh above), the flesh above is cut all
// the same: what reaches past the stop costs nothing.
static int TestSliceStopsAtBone( void )
{
	for ( int k = 0; k < 3; ++k )
	{
		bool harder = k == 1, beside = k == 2;
		lpMaterialDef table[lp_materialCount];
		Sim s = CreateSimDef( FleshAndBone( table ), -1 );
		// along +x from the shoulder at x 0, 0.8 m long and 0.1 m deep: flesh y 0.03..0.07, bone -0.03..0.03, flesh
		// -0.07..-0.03, at 2 m
		lpPartDef parts[4] = {
			BoxPart( (lpVec3){ 0.4f, 0.0f, 0.07f }, (lpVec3){ 0.4f, 0.09f, 0.02f }, lp_plaster ), // the slab: 14 J
			BoxPart( (lpVec3){ 0.4f, 0.05f, 0.0f }, (lpVec3){ 0.4f, 0.02f, 0.05f }, lp_plaster ), // 8 J
			BoxPart( (lpVec3){ 0.4f, 0.0f, 0.0f }, (lpVec3){ 0.4f, 0.03f, 0.05f }, lp_glass ),
			BoxPart( (lpVec3){ 0.4f, -0.05f, 0.0f }, (lpVec3){ 0.4f, 0.02f, 0.05f }, lp_plaster ),
		};
		lpObjectDef object = ObjectAt( (lpPos){ 0.0f, 2.0f, 0.0f }, parts + ( beside ? 0 : 1 ), beside ? 4 : 3, false );
		int arm = lpCreateObject( s.world, &object );
		lpLinkDef weld = LinkAt( lp_linkWeld, -1, arm, (lpPos){ 0.02f, 2.0f, 0.0f } );
		weld.maxForce = 0.0f;
		weld.maxTorque = 0.0f;
		ENSURE( arm >= 0 && lpCreateLink( s.world, &weld ) >= 0 );
		Run( &s, 10 );
		lpVec3 edge = { 0.0f, 0.0f, 0.4f }, sweep = { 0.0f, -0.6f, 0.0f };
		lpCutDef cut = Stroke( (lpPos){ 0.5f, 2.3f, -0.2f }, edge, sweep,
							   harder ? 2000.0f : beside ? 20.0f : 150.0f, harder ? 7.0f : 5.5f );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		lpCutReport r = OnlyReport( &s );
		// the forearm: the outer half of the upper flesh, by a point in it
		int outer = -1;
		for ( int i = 0; i < s.world->pieces.count; ++i )
		{
			const lpPiece* p = s.world->pieces.data + i;
			lpVec3 c = p->shape->centroid;
			outer = p->body >= 0 && p->material == lp_plaster && c.x > 0.5f && c.y > 0.03f && c.z < 0.05f ? i : outer;
		}
		ENSURE( outer >= 0 );
		lpPos before = lpWorld_ToWorldFrame( s.world, outer, (lpVec3){ 0.65f, 0.05f, 0.0f } );
		Run( &s, 59 );
		lpPos after = lpWorld_ToWorldFrame( s.world, outer, (lpVec3){ 0.65f, 0.05f, 0.0f } );
		int forearm = s.world->pieces.data[outer].body;
		printf( "  %s edge: %d pieces cut, stop %d at y %.3f; the forearm on body %d (the arm's: %d), dropped %.2f m\n",
				harder ? "a harder" : beside ? "beside the bone, a sword's" : "a sword's", r.pieces, r.stop,
				(double)r.point.y, forearm, arm, (double)( before.y - after.y ) );
		ENSURE( lpWorld_Validate( s.world ) );
		if ( harder )
		{
			ENSURE( r.pieces == 3 && forearm != arm && before.y - after.y > 0.5f );
		}
		else
		{
			ENSURE( r.pieces == 1 && r.stop == lp_cutHard );
			ENSURE( s.world->pieces.data[r.piece].material == lp_glass );
			ENSURE_NEAR( r.point.y, 2.03f, 0.01f );
			ENSURE( forearm == arm && before.y - after.y < 0.05f );
		}
		DestroySim( &s );
	}
	return 0;
}

// K6: a stone lintel on mortared stone posts, cut through at mid-span by a hard edge: both halves fall; uncut, it
// stands
static int TestSliceLintel( void )
{
	for ( int cutIt = 0; cutIt < 2; ++cutIt )
	{
		Sim s = CreateSim( -1 );
		lpPartDef parts[3] = {
			BoxPart( (lpVec3){ -1.4f, 1.0f, 0.0f }, (lpVec3){ 0.1f, 1.0f, 0.15f }, lp_stone ),
			BoxPart( (lpVec3){ 1.4f, 1.0f, 0.0f }, (lpVec3){ 0.1f, 1.0f, 0.15f }, lp_stone ),
			BoxPart( (lpVec3){ 0.0f, 2.15f, 0.0f }, (lpVec3){ 1.6f, 0.15f, 0.15f }, lp_stone ),
		};
		parts[0].anchored = true;
		parts[1].anchored = true;
		lpObjectDef object = ObjectAt( (lpPos){ 0.0f, 0.0f, 0.0f }, parts, 3, true );
		ENSURE( lpCreateObject( s.world, &object ) >= 0 );
		Run( &s, 10 );
		if ( cutIt )
		{
			lpCutDef cut = Stroke( (lpPos){ 0.0f, 2.6f, -0.4f }, (lpVec3){ 0.0f, 0.0f, 0.8f },
								   (lpVec3){ 0.0f, -0.6f, 0.0f }, 20000.0f, 7.0f );
			lpWorld_AddCut( s.world, &cut );
		}
		Run( &s, 180 );
		// the lintel's pieces: their highest centroid
		float highest = -10.0f;
		int lintel = 0;
		for ( int i = 0; i < s.world->pieces.count; ++i )
		{
			const lpPiece* p = s.world->pieces.data + i;
			if ( p->body >= 0 && p->part == 2 && p->shape->volume > 0.01f )
			{
				highest = lpMaxFloat( highest, (float)lpWorld_ToWorldFrame( s.world, i, p->shape->centroid ).y );
				lintel += 1;
			}
		}
		printf( "  %s: %d lintel pieces, the highest at y %.2f after 3 s\n", cutIt ? "cut" : "uncut", lintel,
				(double)highest );
		ENSURE( lpWorld_Validate( s.world ) );
		ENSURE( cutIt ? lintel == 2 && highest < 1.0f : lintel == 1 && highest > 2.1f );
		DestroySim( &s );
	}
	return 0;
}

// The lumber scene under scripts/lumber_cuts.txt (slices through three logs, a sword stroke, axe blows at a tree), or
// that script written out as lines and read back (a replay); every tick's hash, and the pieces the strokes cut
static void CutRun( int workers, bool replay, uint64_t* hashes, int ticks, int* piecesCut, bool verbose )
{
	Sim s = CreateSimWorkers( lp_sceneLumber, workers );
	lpScript script = { 0 }, copy = { 0 };
	LoadRepoScript( &script, "lumber_cuts.txt" );
	for ( int i = 0; i < script.count && replay; ++i )
	{
		char line[512];
		lpScriptFormat( line, (int)sizeof( line ), script.commands + i );
		lpScriptParseLine( &copy, line );
	}
	const lpScript* play = replay ? &copy : &script;
	int next = 0, cut = 0;
	for ( int t = 0; t < ticks; ++t )
	{
		next = lpScriptPlay( s.world, play, next );
		Run( &s, 1 );
		hashes[t] = lpWorld_Hash( s.world );
		int count = 0;
		const lpCutReport* reports = lpWorld_GetCutReports( s.world, &count );
		for ( int i = 0; i < count; ++i )
		{
			cut += reports[i].pieces;
			if ( verbose )
			{
				printf( "    tick %d: %d pieces cut, stop %d at depth %.3f m\n", t, reports[i].pieces, reports[i].stop,
						(double)reports[i].depth );
			}
		}
	}
	*piecesCut = script.count > 0 && play->count == script.count ? cut : -1;
	lpScriptFree( &script );
	lpScriptFree( &copy );
	DestroySim( &s );
}

// D14: cuts are the same at any worker count, and on replay, every tick
static int TestCutDeterminism( void )
{
	enum
	{
		ticks = 400
	};
	static uint64_t runs[4][ticks];
	int workers[4] = { 1, 4, 8, 1 }, cut[4];
	for ( int k = 0; k < 4; ++k )
	{
		CutRun( workers[k], k == 3, runs[k], ticks, cut + k, k == 0 );
	}
	int first = -1;
	for ( int t = 0; t < ticks && first < 0; ++t )
	{
		bool same = runs[0][t] == runs[1][t] && runs[0][t] == runs[2][t] && runs[0][t] == runs[3][t];
		first = same ? -1 : t;
	}
	printf( "  %d ticks at 1, 4 and 8 workers and replayed, %d pieces cut: %s (final %016llx)\n", ticks, cut[0],
			first < 0 ? "the same" : "differ", (unsigned long long)runs[0][ticks - 1] );
	ENSURE( cut[0] >= 8 && cut[3] == cut[0] ); // its case happened: three logs halved, a tree notched
	ENSURE( first < 0 );
	return 0;
}

// Each way an edge stops, the order of ties, what it spends; the step's job budget
static int TestCutStops( void )
{
	// A plank, 0.2 m wide and 0.1 m thick, held fixed at 1 m; strokes down across it, 1 m long
	struct
	{
		float energy, hardness, edge, sweep;
		int material;
		int stop;
		int pieces;
	} cases[] = {
		{ 400.0f, 5.5f, 0.6f, 1.0f, lp_wood, lp_cutThrough, 1 },
		{ 400.0f, 5.5f, 0.6f, 1.0f, lp_stone, lp_cutHard, 0 },
		{ 1e12f, 11.0f, 0.6f, 1.0f, lp_metal, lp_cutHard, 0 }, // unbreakable
		{ 100.0f, 5.5f, 0.6f, 1.0f, lp_wood, lp_cutSpent, 0 },
		{ 400.0f, 5.5f, 0.1f, 1.0f, lp_wood, lp_cutWide, 0 },
		{ 400.0f, 5.5f, 0.6f, 0.5f, lp_wood, lp_cutShort, 0 },
		{ 400.0f, 3.0f, 0.6f, 1.0f, lp_wood, lp_cutHard, 0 }, // as hard as the wood
	};
	for ( int c = 0; c < (int)( sizeof( cases ) / sizeof( cases[0] ) ); ++c )
	{
		Sim s = CreateSim( -1 );
		int plank = AddBox( &s, (lpVec3){ 0.0f, 1.0f, 0.0f }, (lpVec3){ 0.5f, 0.05f, 0.1f }, cases[c].material, true );
		lpCutDef cut = Stroke( (lpPos){ 0.05f, 1.5f, -0.5f * cases[c].edge }, (lpVec3){ 0.0f, 0.0f, cases[c].edge },
							   (lpVec3){ 0.0f, -cases[c].sweep, 0.0f }, cases[c].energy, cases[c].hardness );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		lpCutReport r = OnlyReport( &s );
		float spent = cases[c].pieces * 0.02f * lpDefaultMaterials()[cases[c].material].cutResistance;
		printf( "  case %d: stop %d, %d pieces, %.1f J left, depth %.3f m, in piece %d\n", c, r.stop, r.pieces,
				(double)r.energyLeft, (double)r.depth, r.piece );
		ENSURE( r.stop == cases[c].stop && r.pieces == cases[c].pieces );
		ENSURE_REL( r.energyLeft, cases[c].energy - spent, 1e-3 );
		ENSURE( r.stop == lp_cutThrough ? r.piece == -1 : lpWorld_GetPieceInfo( s.world, r.piece ).body == plank );
		ENSURE_NEAR( r.depth, r.stop == lp_cutThrough ? cases[c].sweep : 0.45f, 1e-3f );
		ENSURE( lpWorld_Validate( s.world ) );
		DestroySim( &s );
	}

	// Three planks of one body side by side, reached at once: with two jobs a step, the first two by index are cut,
	// and the edge stops at the third for the budget; the next step's stroke cuts it
	lpWorldDef def = lpDefaultWorldDef();
	def.maxFractureJobsPerStep = 2;
	def.fullFractureJobsPerStep = 2;
	Sim s = CreateSimDef( def, -1 );
	lpPartDef parts[3];
	for ( int k = 0; k < 3; ++k )
	{
		parts[k] = BoxPart( (lpVec3){ 0.0f, 0.0f, 0.5f * (float)( k - 1 ) }, (lpVec3){ 0.5f, 0.05f, 0.1f }, lp_wood );
		parts[k].anchored = true;
	}
	lpObjectDef object = ObjectAt( (lpPos){ 0.0f, 1.0f, 0.0f }, parts, 3, true );
	ENSURE( lpCreateObject( s.world, &object ) >= 0 );
	lpCutDef cut = Stroke( (lpPos){ 0.05f, 1.5f, -0.8f }, (lpVec3){ 0.0f, 0.0f, 1.6f }, (lpVec3){ 0.0f, -1.0f, 0.0f },
						   1000.0f, 5.5f );
	int before[16], after[16];
	ENSURE( PiecesOf( &s, lp_wood, before ) == 3 );
	lpWorld_AddCut( s.world, &cut );
	Run( &s, 1 );
	lpCutReport r = OnlyReport( &s );
	int n = PiecesOf( &s, lp_wood, after );
	bool third = false; // the third plank whole
	for ( int i = 0; i < n; ++i )
	{
		third = third || after[i] == before[2];
	}
	printf( "  budget of 2: stop %d, %d pieces, %d wood pieces\n", r.stop, r.pieces, n );
	ENSURE( r.stop == lp_cutBudget && r.pieces == 2 && r.piece == -1 && n == 5 && third );
	ENSURE_REL( r.energyLeft, 1000.0f - 2.0f * 0.02f * lpDefaultMaterials()[lp_wood].cutResistance, 1e-3 );
	lpWorld_AddCut( s.world, &cut );
	Run( &s, 1 );
	r = OnlyReport( &s );
	ENSURE( r.stop == lp_cutThrough && r.pieces == 1 && PiecesOf( &s, lp_wood, after ) == 6 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

// What one cut parts is not welded back: two bricks side by side, bonded, sliced level through both. Each half meets
// the other brick's halves along an edge on the plane, within the weld margin: only the halves on one side are bonded.
static int TestCutNoWeldAcross( void )
{
	Sim s = CreateSim( -1 );
	lpPartDef parts[2];
	for ( int k = 0; k < 2; ++k )
	{
		lpVec3 at = { k == 0 ? -0.15f : 0.15f, 0.0f, 0.0f };
		parts[k] = BoxPart( at, (lpVec3){ 0.15f, 0.075f, 0.05f }, lp_brick );
		parts[k].anchored = true;
	}
	lpObjectDef object = ObjectAt( (lpPos){ 0.0f, 1.0f, 0.0f }, parts, 2, true );
	ENSURE( lpCreateObject( s.world, &object ) >= 0 );
	int same, across;
	BondsBySide( &s, lp_brick, 0.0f, &same, &across );
	ENSURE( same == 1 && across == 0 );
	lpCutDef cut = Stroke( (lpPos){ -0.5f, 1.01f, 0.3f }, (lpVec3){ 1.0f, 0.0f, 0.0f }, (lpVec3){ 0.0f, 0.0f, -0.6f },
						   10000.0f, 7.0f );
	lpWorld_AddCut( s.world, &cut );
	Run( &s, 1 );
	int pieces[16];
	int n = PiecesOf( &s, lp_brick, pieces );
	BondsBySide( &s, lp_brick, 1.01f, &same, &across );
	printf( "  %d brick pieces after the slice: %d bonds on one side of it, %d across\n", n, same, across );
	ENSURE( OnlyReport( &s ).pieces == 2 && n == 4 );
	ENSURE( across == 0 && same == 2 ); // the upper halves hold each other, as do the lower
	Run( &s, 60 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );

	// A second blow on a notch, a little higher: it takes the notch's floor and opens only the roof, so the trunk's
	// part beyond the new roof is tried against the stump again, and their hinge holds
	s = CreateSim( -1 );
	int tree = AddTree( &s );
	for ( int blow = 0; blow < 2; ++blow )
	{
		lpCutDef cut = AxeBlow( 300.0f, blow == 0 ? 0.0f : 0.005f, blow == 0 ? 0.0f : 0.017f );
		lpWorld_AddCut( s.world, &cut );
		Run( &s, 1 );
		int standing;
		TreeTop( &s, tree, &standing );
		BondsBySide( &s, lp_wood, 0.5f, &same, &across );
		printf( "  blow %d on a notch: %d pieces cut, bite %.3f m, %d trunk pieces standing, %d bonds across it\n",
				blow + 1, OnlyReport( &s ).pieces, (double)OnlyReport( &s ).depth, standing, across );
		ENSURE( OnlyReport( &s ).pieces == 1 && standing == 2 && across == 1 );
	}
	Run( &s, 30 );
	ENSURE( lpWorld_Validate( s.world ) );
	DestroySim( &s );
	return 0;
}

int CutTest( void )
{
	RUN_TEST( TestSliceLog, OUTCOME );
	RUN_TEST( TestSliceRope, OUTCOME );
	RUN_TEST( TestSliceInFlight, OUTCOME );
	RUN_TEST( TestTreeFelled, OUTCOME );
	RUN_TEST( TestSliceStopsAtBone, OUTCOME );
	RUN_TEST( TestSliceLintel, OUTCOME );
	RUN_TEST( TestCutDeterminism, DETERMINISM );
	RUN_TEST( TestCutStops, MECHANISM );
	RUN_TEST( TestCutNoWeldAcross, MECHANISM );
	return 0;
}
