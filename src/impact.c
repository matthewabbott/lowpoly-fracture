// SPDX-License-Identifier: MIT
// Impacts: which pieces a blast, shot or hard collision reaches, fracturing them in three phases (see "fracture
// jobs"), damaging bonds, detonators, blast forces on debris, and turning physics hit events into impacts.

#include "fracture.h"
#include "tasks.h"
#include "world.h"

#include <math.h>
#include <stdio.h>

static lpAABB lpInflatedBox( lpPos center, float r )
{
	lpVec3 c = lpToVec3( center );
	return (lpAABB){ lpSub( c, (lpVec3){ r, r, r } ), lpAdd( c, (lpVec3){ r, r, r } ) };
}

// Energy density (J/m^2) delivered at distance d from an impact
static float lpImpactDensity( const lpImpactDef* impact, float d )
{
	if ( d >= impact->radius )
	{
		return 0.0f;
	}
	float x = d < 0.0f ? 0.0f : d / impact->radius;
	float f = ( 1.0f - x ) * ( 1.0f - x );
	return impact->energy * f / ( LP_PI * impact->radius * impact->radius );
}

// ---- fracture jobs ----
//
// An impact fractures its pieces in three phases, which keeps the result independent of the thread count:
// 1. choose the pieces and snapshot their inputs (sequential, in piece order)
// 2. compute cells, physics hulls and sibling bonds for every piece (parallel; each job a pure function of its input)
// 3. swap parents for their cells (sequential, in job order)

// Radius inside which an impact breaks a material's bonds, and throws out the cells of the pieces it fractures:
// (1 - x)^2 >= strength * pi R^2 / E
static float lpBreakRadius( const lpWorld* w, const lpMaterialDef* m, const lpImpactDef* impact )
{
	float fragment = m->fragmentSize * w->def.fragmentScale;
	float ratio = m->bondStrength * LP_PI * impact->radius * impact->radius / impact->energy;
	float xb = ratio < 1.0f ? 1.0f - sqrtf( ratio ) : 0.0f;
	return lpMaxFloat( impact->radius * xb, 1.5f * fragment );
}

// Finer fragments (lpWorldDef.finerFragments, 1 by default): a stylized truncated power law of loose sizes per material.
// A cell splitting in two with probability q at each size gives N(>L) ~ L^-D with D = 3 log2(2q) (a binary Turcotte
// cascade: D 2.2 for rock, between his 2.0 and 2.6; a pane's cells split across it, so its law is in area,
// tau = 1 + log2(2q), 1.6 as Kadono's plates). The floor (cube-root edge at the impact, m) grows by `growth` per break
// radius out: fine near, coarse far. Setting s multiplies the splits a job may make by s and lowers the floor by sqrt(s).
typedef struct lpFinerLaw
{
	float q, floor, growth;
	int budget;
} lpFinerLaw;

static const lpFinerLaw lp_finerLaws[lp_materialCount] = {
	[lp_stone] = { 0.831f, 0.03f, 3.0f, 32 },
	[lp_concrete] = { 0.831f, 0.03f, 3.0f, 32 },
	[lp_glass] = { 0.758f, 0.012f, 2.0f, 32 },
};

static void lpSetFinerLaw( lpWorld* w, lpFractureJob* job, int material )
{
	float s = w->def.finerFragments;
	const lpFinerLaw* law = lp_finerLaws + material;
	bool on = s > 0.0f && law->budget > 0;
	job->cascadeQ = on ? law->q : 0.0f;
	job->cascadeFloor = on ? law->floor * w->def.fragmentScale / sqrtf( s ) : 0.0f;
	job->cascadeGrowth = on ? law->growth : 0.0f;
	int budget = on ? lpFloatToInt( (float)law->budget * s ) : 0;
	budget = budget > LP_MAX_SITES ? LP_MAX_SITES : budget;
	// the step's splits, reserved in the order jobs are prepared (a total order); what a job leaves is given back
	w->stats.finerCapped += budget > w->splitsLeft ? 1 : 0;
	job->cascadeBudget = budget > w->splitsLeft ? w->splitsLeft : budget;
	w->splitsLeft -= job->cascadeBudget;
}

void lpPrepareFractureJob( lpWorld* w, lpFractureJob* job, int pieceIndex, lpVec3 localImpact, const lpImpactDef* impact,
						   bool snap, bool underLoad )
{
	lpPiece* piece = w->pieces.data + pieceIndex;
	const lpMaterialDef* m = lpMaterial( w, piece->material );
	float fragment = m->fragmentSize * w->def.fragmentScale;
	float breakRadius = lpBreakRadius( w, m, impact );

	job->piece = pieceIndex;
	job->underLoad = underLoad;
	job->leftWhole = false;
	job->impact = *impact;
	lpFractureInput* input = &job->input;
	memset( input, 0, sizeof( *input ) );
	lpFractureJob_SetPiece( job, piece->shape, piece->grain, localImpact ); // the frame, the impact in it, the grid
	job->particleVolume = lpParticleVolume( w, piece->material );
	job->ghostVolume = lpGhostVolume( w, piece->material );
	job->lightVolume = lpLightVolume( w, piece->material );
	job->mergeSlack = lpMaterial( w, piece->material )->mergeSlack;
	job->chipSplits = lpMaterial( w, piece->material )->chipSplits;
	lpSetFinerLaw( w, job, piece->material );
	job->cellCount = 0;
	job->bondCount = 0;
	memset( &job->stats, 0, sizeof( job->stats ) );

	input->radius = breakRadius;
	input->fragmentSize = fragment;
	input->maxCells = m->maxCells;
	input->plateSize = m->plateSize * w->def.fragmentScale;
	input->courseHeight = m->courseHeight * w->def.fragmentScale;
	input->brickLength = m->brickLength * w->def.fragmentScale;
	// The masonry plan comes from the impact alone (its point set with the piece): the radius it damages bonds out to,
	// and a seed from its own fields
	input->outerRadius = impact->radius;
	uint32_t bits[5];
	memcpy( bits + 0, &impact->point.x, sizeof( float ) );
	memcpy( bits + 1, &impact->point.y, sizeof( float ) );
	memcpy( bits + 2, &impact->point.z, sizeof( float ) );
	memcpy( bits + 3, &impact->radius, sizeof( float ) );
	memcpy( bits + 4, &impact->energy, sizeof( float ) );
	input->planSeed = lpHashWords( lpMix64( w->def.seed ^ 0x4D41534F4E525955ull ), bits, sizeof( bits ) );
	input->absorbVolume = lpMaxFloat( job->particleVolume, 0.1f * job->ghostVolume ); // slivers merge into neighbours
	input->pattern = (lpPatternId)m->pattern;
	input->axis = piece->axis;
	input->stretch = m->grainStretch;
	input->interiorMaterial = piece->material;
	input->snap = snap;
	input->seed = lpMix64( w->def.seed ^ ( w->tick << 24 ) ^ ( (uint64_t)pieceIndex << 1 ) ^ piece->generation );
}

// Phase 2, on the task pool: each job is a pure function of its snapshot (fracture.c). A job cuts in its worker's
// room, which the worker makes the first time it needs it.
static void lpRunFractureJob( int index, int worker, void* context )
{
	lpWorld* w = context;
	lpFractureJob* job = w->jobs + index;
	if ( w->fractureWork[worker] == NULL )
	{
		w->fractureWork[worker] = lpFractureWork_Create();
	}
	lpFracture_RunJobIn( job, w->fractureWork[worker] );
}

// A blast under load left the piece whole where it would have cracked: it is marked (a byte that only counts; the
// state hash has it, and a game reads it from lpPieceInfo)
static void lpLeaveWhole( lpWorld* w, int pieceIndex )
{
	lpPiece* piece = w->pieces.data + pieceIndex;
	if ( piece->weakened < 255 )
	{
		piece->weakened += 1;
		lpHashMarkPiece( w, pieceIndex );
	}
	w->stats.piecesLeftWhole += 1;
}

// A cut's cell and a neighbour of its piece, kept apart: the weld margin would rejoin them across the cut. So for each
// plane the cut opened, a cell on one side of it (closed) is not tried against a neighbour with no vertex strictly on
// that side, exactly: the halves of a neighbour the same cut crossed lie on the plane, never strictly beyond it.
static bool lpCutParts( const lpWorld* w, const lpFractureJob* job, int opened, int cell, int neighbor )
{
	const lpShape* a = w->pieces.data[cell].shape;
	const lpShape* b = w->pieces.data[neighbor].shape;
	for ( int k = 0; k < job->input.cutCount; ++k )
	{
		int side = ( opened >> k & 1 ) != 0 ? lpShape_Side( a, job->input.cuts + k ) : 3;
		if ( side != 3 && ( lpShape_Side( b, job->input.cuts + k ) & side ) == 0 )
		{
			return true;
		}
	}
	return false;
}

// Phase 3: replace the parent piece by its cells. Ownership of cells and hulls moves to the new pieces. Cells the
// pattern left whole for refracturing (masonry over the cell limit) are pushed onto `refracture`: they keep the parent's
// depth, and their bonds take no damage (the cells the impact refractures them into do), marked as damaged by it.
typedef LP_ARRAY( int ) lpIntArray;

static void lpIntegrateFractureJob( lpWorld* w, lpFractureJob* job, uint32_t serial, lpIntArray* refracture )
{
	w->stats.clipFailures += job->stats.failureCount;
	w->stats.voronoiCpuMs += job->stats.voronoiMs;
	w->stats.mergeCpuMs += job->stats.mergeMs;
	w->stats.hullCpuMs += job->stats.hullMs;
	w->stats.cellBondCpuMs += job->stats.bondMs;
	w->stats.chipCpuMs += job->stats.chipMs;
	int pieceIndex = job->piece;
	lpPiece* piece = w->pieces.data + pieceIndex;
	if ( job->leftWhole && piece->body >= 0 )
	{
		lpLeaveWhole( w, pieceIndex );
	}
	if ( job->cellCount < 2 || piece->body < 0 )
	{
		lpFracture_FreeJob( job );
		return;
	}
	float gravityScale = w->bodies.data[piece->body].gravityScale; // ejecta keep it

	int bodyIndex = piece->body;
	lpBody* body = w->bodies.data + bodyIndex;
	lpWorldTransform xf = lpPhys_GetTransform( w->phys, body->id );
	bool isDynamic = body->kind == lp_kindDebris;
	lpVec3 v = isDynamic ? lpPhys_GetLinearVelocity( w->phys, body->id ) : lpVec3_zero;
	lpVec3 omega = isDynamic ? lpPhys_GetAngularVelocity( w->phys, body->id ) : lpVec3_zero;
	lpVec3 localCenter = isDynamic ? lpPhys_GetLocalCenter( w->phys, body->id ) : lpVec3_zero;
	lpVec3 originV = lpOriginVelocity( v, omega, xf.q, localCenter ); // for a cell made a body

	// Former neighbors, then retire the parent
	int neighbors[256];
	int neighborCount = 0;
	while ( piece->bonds.count > 0 )
	{
		int bondIndex = piece->bonds.data[piece->bonds.count - 1];
		lpBond* bond = w->bonds.data + bondIndex;
		int other = bond->a == pieceIndex ? bond->b : bond->a;
		// Each neighbour once: every cell is tried against it once, for the one contact they can have (were it tried
		// twice, a cell would be bonded to it twice over the same patch)
		bool seen = false;
		for ( int k = 0; k < neighborCount && seen == false; ++k )
		{
			seen = neighbors[k] == other;
		}
		if ( seen == false && neighborCount < 256 )
		{
			neighbors[neighborCount++] = other;
		}
		lpBreakBond( w, bondIndex );
	}

	uint8_t material = piece->material;
	uint8_t joint = piece->joint;
	uint32_t color = piece->color;
	lpVec3 axis = piece->axis;
	int8_t grain[3] = { piece->grain[0], piece->grain[1], piece->grain[2] };
	uint8_t weakened = piece->weakened;
	int depth = piece->depth + ( job->input.cutCount > 0 ? 0 : 1 ); // a cut is not a generation
	bool anchored = piece->anchored;
	lpIPlane anchorPlane = piece->anchorPlane;
	lpVec6 parentX = piece->stressX; // kept cells start their stress solve where the parent was, moved rigidly
	lpVec3 parentCenter = piece->shape->centroid;
	lpPiece identity = *piece; // who it was: its object, part and channels go to its cells
	float parentVolume = piece->shape->volume;

	int opened = 0; // the cut planes that part the piece (a deepening chop's floor does not)
	for ( int k = 0; k < job->input.cutCount; ++k )
	{
		opened |= lpShape_Side( piece->shape, job->input.cuts + k ) == 3 ? 1 << k : 0;
	}

	uint64_t shapeTicks = lpGetTicks();
	lpDetachPieceShape( w, pieceIndex );
	w->stats.shapeMs += lpGetMilliseconds( shapeTicks );
	for ( int i = 0; i < body->pieces.count; ++i )
	{
		if ( body->pieces.data[i] == pieceIndex )
		{
			memmove( body->pieces.data + i, body->pieces.data + i + 1, sizeof( int ) * (size_t)( body->pieces.count - i - 1 ) );
			body->pieces.count -= 1;
			body->topology += 1; // (breaking its bonds did, unless it had none)
			lpFileBody( w, bodyIndex );
			break;
		}
	}
	body->volume -= piece->shape->volume;
	lpDetachLinks( w, pieceIndex, job->cells, job->cellCount );
	lpFreePieceSlot( w, pieceIndex );
	piece = NULL;

	int cellToPiece[LP_MAX_SITES];
	int children[LP_MAX_SITES];
	int childCount = 0;
	int ejected = 0;
	float ejectedVolume = 0.0f;
	for ( int i = 0; i < job->cellCount; ++i )
	{
		lpShape* cell = job->cells[i];
		lpPhysHull* hull = job->hulls[i];
		uint8_t cls = job->cellClass[i];
		job->cells[i] = NULL;
		job->hulls[i] = NULL;
		cellToPiece[i] = -1;
		if ( ( cls == lp_cellKeep || cls == lp_cellLight || cls == lp_cellFull ) && hull == NULL )
		{
			cls = lp_cellPuff; // no valid hull (a sliver)
		}

		// Velocity of the parent at the cell
		lpVec3 cellV = v;
		if ( isDynamic )
		{
			cellV = lpFrameVelocity( v, omega, xf.q, localCenter, cell->centroid );
		}

		if ( cls != lp_cellKeep )
		{
			ejectedVolume += cell->volume;
		}
		if ( cls == lp_cellPuff )
		{
			lpVec3 away = lpNormalize( lpSub( cell->centroid, job->localImpact ) );
			lpVec3 pv = lpAdd( cellV, lpRotateVector( xf.q, lpMulSV( 2.0f, away ) ) );
			lpEmitParticle( w, xf, cell->centroid, pv, lpCbrt( cell->volume ), material );
			lpShape_Destroy( cell );
			if ( hull != NULL )
			{
				lpPhys_DestroyHull( hull );
			}
			continue;
		}

		int childIndex = lpAllocPiece( w );
		lpPiece* child = w->pieces.data + childIndex;
		child->shape = cell;
		child->hull = hull;
		child->material = material;
		child->color = color;
		child->axis = axis;
		memcpy( child->grain, grain, sizeof( grain ) );
		child->weakened = weakened;
		child->joint = joint;
		bool again = cls == lp_cellKeep && job->cellSites[i] == LP_SITE_REFRACTURE;
		child->depth = (uint8_t)( again ? depth - 1 : ( depth > 255 ? 255 : depth ) );
		child->seed = (uint32_t)lpMix64( w->def.seed ^ w->pieceSerial++ );
		child->anchorPlane = anchorPlane;
		child->key = lpCellKey( identity.key, i );
		child->userId = identity.userId;
		child->part = identity.part;
		child->tag = identity.tag;
		child->carries = identity.carries;
		child->sources = identity.sources;
		child->needs = identity.needs;
		child->sourceShare = identity.sourceShare * cell->volume / parentVolume;
		child->detonator = cls == lp_cellKeep ? identity.detonator : 0; // a chip thrown clear is no longer volatile
		child->pool = cls == lp_cellKeep ? identity.pool : 0;

		if ( cls == lp_cellKeep )
		{
			child->anchored = anchored && lpShape_HasFaceOn( cell, &anchorPlane ); // exactly: no tolerance
			child->stressX.f = lpAdd( parentX.f, lpCross( parentX.t, lpSub( cell->centroid, parentCenter ) ) );
			child->stressX.t = parentX.t;
			if ( lpAttachPiece( w, childIndex, bodyIndex ) == false )
			{
				lpFreePieceSlot( w, childIndex );
				continue;
			}
			cellToPiece[i] = childIndex;
			children[childCount++] = childIndex;
			if ( again && refracture != NULL )
			{
				lpArray_Push( *refracture, childIndex );
			}
			continue;
		}

		ejected += 1;
		// A ghost-sized cell is a ball (debris.c); a light one light debris; the rest full debris
		uint8_t tier = cls == lp_cellLight ? lp_tierLight : lp_tierFull;
		lpVec3 bodyV = originV;
		if ( job->input.cutCount == 2 && job->cellSites[i] == LP_SITE_LOOSE )
		{
			// A chop's chip (outside both its planes) flies out of the notch at 2 m/s, the top of a ball's kick: a
			// light chip left lying in the notch soaked up the next blow. (A cut's other cells are kept.)
			lpVec3 away = lpNormalize( lpSub( cell->centroid, job->localImpact ) );
			bodyV = lpAdd( bodyV, lpRotateVector( xf.q, lpMulSV( 2.0f, away ) ) );
		}
		lpVec3 bodyOmega = omega;
		if ( cls == lp_cellGhost )
		{
			// A ball gets a little tumble, seeded from the piece, and a small kick away from the impact, so the chips of
			// one cell spread instead of flying as a clump
			lpRandom rng;
			lpRandom_Seed( &rng, child->seed, 17 );
			lpVec3 spin; // one draw per statement: C leaves the order inside an initializer open
			spin.x = lpRandom_Range( &rng, -6.0f, 6.0f );
			spin.y = lpRandom_Range( &rng, -6.0f, 6.0f );
			spin.z = lpRandom_Range( &rng, -6.0f, 6.0f );
			lpVec3 away = lpNormalize( lpSub( cell->centroid, job->localImpact ) );
			bodyV = lpAdd( bodyV, lpRotateVector( xf.q, lpMulSV( lpRandom_Range( &rng, 0.5f, 2.0f ), away ) ) );
			bodyOmega = lpAdd( omega, spin );
			// bodyV is the body origin's (the object's): the spin about the ball's centre must not move that centre
			bodyV = lpSub( bodyV, lpCross( spin, lpRotateVector( xf.q, cell->centroid ) ) );
		}
		int debris = lpCreateBodyInternal( w, xf, true, lp_kindDebris, tier, bodyV, bodyOmega, gravityScale );
		w->bodies.data[debris].ball = cls == lp_cellGhost ? lp_ballFlying : lp_ballNone;
		if ( lpAttachPiece( w, childIndex, debris ) )
		{
			lpApplyMass( w, w->bodies.data + debris );
		}
		else
		{
			lpFreePieceSlot( w, childIndex );
			lpDestroyBody( w, debris, false );
		}
		body = w->bodies.data + bodyIndex; // the body array may have moved
	}
	job->cellCount = 0;
	lpAttachLinks( w, cellToPiece );

	// Impact dust in the colour of what broke. Cosmetic: it hashes its own randomness from the tick and the piece and
	// never touches simulation state.
	if ( ejectedVolume > 0.0f )
	{
		int motes = 3 + (int)( 9.0f * lpMinFloat( 1.0f, ejectedVolume / 0.02f ) );
		uint64_t h = lpMix64( ( w->tick << 20 ) ^ (uint64_t)pieceIndex );
		for ( int k = 0; k < motes; ++k )
		{
			h = lpMix64( h + (uint64_t)k );
			float rx = (float)( h & 0xFFFF ) / 65535.0f - 0.5f;
			float ry = (float)( ( h >> 16 ) & 0xFFFF ) / 65535.0f;
			float rz = (float)( ( h >> 32 ) & 0xFFFF ) / 65535.0f - 0.5f;
			float rs = (float)( ( h >> 48 ) & 0xFFFF ) / 65535.0f;
			lpVec3 dustV = lpAdd( v, (lpVec3){ 4.0f * rx, 0.5f + 2.5f * ry, 4.0f * rz } );
			lpEmitParticle( w, xf, job->localImpact, dustV, 0.02f + 0.03f * rs, material );
		}
	}

	uint64_t bondTicks = lpGetTicks();
	for ( int i = 0; i < job->bondCount; ++i )
	{
		lpCellBond cb = job->bonds[i];
		int a = cellToPiece[cb.a];
		int b = cellToPiece[cb.b];
		if ( a >= 0 && b >= 0 )
		{
			// Cells of one piece: its own material holds them, cracked by the blow that broke it. Far from the
			// impact the stone is whole; near it the cracks barely hold, and past the break radius not at all.
			// The damage at the seam's centroid: a masonry seam never runs far from its zone (fracture.c)
			float damage = lpImpactDensity( &job->impact, lpDistance( cb.contact.centroid, job->localImpact ) );
			uint8_t cellJoint = job->input.pattern == lp_breakMasonry ? lpMaterial( w, job->input.interiorMaterial )->cellJoint
																	  : lp_jointSolid;
			int bi = lpAddBond( w, a, b, &cb.contact, cellJoint );
			lpBond* bond = w->bonds.data + bi;
			if ( job->cellSites[cb.a] == LP_SITE_REFRACTURE || job->cellSites[cb.b] == LP_SITE_REFRACTURE )
			{
				bond->lastImpact = serial; // provisional: what the cell is refractured into takes the damage
				damage = 0.0f;
			}
			bond->health -= damage;
			if ( bond->health <= 0.0f )
			{
				lpBreakBond( w, bi );
			}
		}
	}
	for ( int i = 0; i < childCount; ++i )
	{
		for ( int n = 0; n < neighborCount; ++n )
		{
			if ( opened == 0 || lpCutParts( w, job, opened, children[i], neighbors[n] ) == false )
			{
				lpTryBond( w, children[i], neighbors[n], pieceIndex );
			}
		}
	}
	w->stats.bondMs += lpGetMilliseconds( bondTicks );

	if ( body->kind != lp_kindStructure && body->pieces.count > 0 )
	{
		lpApplyMass( w, body );
	}

	w->stats.fracturesThisStep += 1;
	w->stats.cellsThisStep += childCount + ejected;
	lpMarkDirty( w, bodyIndex );
}

// Queue the blast of an armed piece's detonator for the next step, and remove the pieces that share it from its body
// then. The first piece of a detonator to go off disarms it: a tank torn in two explodes once. With a delay, this lights
// its fuse instead (lpBurnFuses sets it off).
static void lpDetonateNow( lpWorld* w, int pieceIndex );

void lpDetonate( lpWorld* w, int pieceIndex )
{
	const lpPiece* piece = w->pieces.data + pieceIndex;
	if ( piece->detonator == 0 || piece->body < 0 || w->detonators.data[piece->detonator - 1].armed == false )
	{
		return;
	}
	lpDetonator* d = w->detonators.data + piece->detonator - 1;
	if ( d->def.delay > 0.0f )
	{
		if ( d->lit == false )
		{
			d->lit = true;
			d->fuse = d->def.delay;
		}
		return;
	}
	lpDetonateNow( w, pieceIndex );
}

void lpBurnFuses( lpWorld* w, float timeStep )
{
	for ( int i = 0; i < w->detonators.count; ++i )
	{
		lpDetonator* d = w->detonators.data + i;
		if ( d->armed == false || d->lit == false )
		{
			continue;
		}
		d->fuse -= timeStep;
		if ( d->fuse > 0.0f )
		{
			continue;
		}
		// Out: it goes off from the first piece that still carries it (in piece order); with none left, it fizzles
		int piece = -1;
		for ( int k = 0; k < w->pieces.count && piece < 0; ++k )
		{
			piece = w->pieces.data[k].body >= 0 && w->pieces.data[k].detonator == i + 1 ? k : -1;
		}
		if ( piece >= 0 )
		{
			lpDetonateNow( w, piece );
		}
		d->armed = false;
	}
}

static void lpDetonateNow( lpWorld* w, int pieceIndex )
{
	const lpPiece* piece = w->pieces.data + pieceIndex;
	lpDetonator* d = w->detonators.data + piece->detonator - 1;
	d->armed = false;
	const lpBody* b = w->bodies.data + piece->body;

	// At the centre of the pieces that go: the body's centre of mass when they are all of it
	lpWorldTransform xf = lpGetTransform( w, b );
	lpVec3 center = lpVec3_zero;
	float volume = 0.0f;
	bool whole = true;
	for ( int k = 0; k < b->pieces.count; ++k )
	{
		const lpPiece* p = w->pieces.data + b->pieces.data[k];
		if ( p->detonator == piece->detonator )
		{
			center = lpMulAdd( center, p->shape->volume, p->shape->centroid );
			volume += p->shape->volume;
		}
		whole = whole && p->detonator == piece->detonator;
	}
	lpImpactDef blast = { 0 };
	if ( whole )
	{
		blast.point = LP_PHYS_NULL( b->id ) == false ? lpPhys_GetWorldCenter( w->phys, b->id ) : b->com;
	}
	else
	{
		blast.point = lpTransformWorldPoint( xf, lpMulSV( 1.0f / volume, center ) );
	}
	blast.radius = lpMinFloat( d->def.radius, w->def.maxImpactRadius );
	blast.energy = d->def.energy;
	blast.impulse = d->def.speed;
	blast.explosion = true;
	lpArray_Push( w->nextImpacts, blast );
	lpPendingBlast pending = { piece->body, b->generation, piece->detonator };
	lpArray_Push( w->pendingDestroy, pending );
}

typedef struct lpFractureCandidate
{
	uint32_t distanceBits; // non-negative floats order like their bits
	int piece;
	lpVec3 local;
} lpFractureCandidate;

static int lpCompareFractureCandidates( const void* a, const void* b )
{
	const lpFractureCandidate* x = a;
	const lpFractureCandidate* y = b;
	if ( x->distanceBits != y->distanceBits )
	{
		return x->distanceBits < y->distanceBits ? -1 : 1;
	}
	return ( x->piece > y->piece ) - ( x->piece < y->piece );
}

lpFractureJob* lpNextJob( lpWorld* w )
{
	if ( w->jobCount == w->jobCapacity )
	{
		int capacity = w->jobCapacity < 8 ? 8 : 2 * w->jobCapacity;
		w->jobs = lpRealloc( w->jobs, sizeof( lpFractureJob ) * (size_t)capacity );
		for ( int k = w->jobCapacity; k < capacity; ++k )
		{
			w->jobs[k].bonds = lpAlloc( sizeof( lpCellBond ) * LP_MAX_CELL_BONDS );
		}
		w->jobCapacity = capacity;
	}
	return w->jobs + w->jobCount++;
}

// Whether an impact fractures a piece: breakable, not too deep or too small, and hit hard enough where it is nearest.
// local: the impact's point in the piece's body frame; distance: from there to the piece (negative inside it).
static bool lpFractureQualifies( const lpWorld* w, const lpImpactDef* impact, int pieceIndex, lpVec3* local, float* distance )
{
	const lpPiece* p = w->pieces.data + pieceIndex;
	if ( p->body < 0 || p->shape == NULL || LP_PHYS_NULL( p->shapeId ) )
	{
		return false;
	}
	const lpMaterialDef* m = lpMaterial( w, p->material );
	if ( m->breakable == false || p->depth >= w->def.maxDepth )
	{
		return false;
	}
	float fragment = m->fragmentSize * w->def.fragmentScale;
	if ( p->shape->radius < 1.5f * fragment )
	{
		return false;
	}
	lpWorldTransform xf = lpPhys_GetTransform( w->phys, w->bodies.data[p->body].id );
	*local = lpInvTransformWorldPoint( xf, impact->point );
	*distance = lpShape_SignedDistance( p->shape, *local );
	return lpImpactDensity( impact, *distance ) >= m->fractureEnergy;
}

// ---- fracture under load (lpWorldDef.fullFractureJobsPerStep: N) ----
//
// Past a step's first N jobs, a piece a blast would throw nothing out of is left whole and marked weakened
// (lpLeaveWhole), where in full it cracks into plates that stay: most of what a blast costs and the least it shows.
// - Out of reach (before any job): the whole piece lies beyond the break radius, so none of its cells could fly.
// - Nothing thrown out (in the job, lpFractureJob.underLoad): the pattern stops when no cell's centroid is inside the
//   break radius. The first rule is this one decided early.
// A job with ejecta runs to its end, so what a blast throws out is the same either way. Only the impact and grain
// patterns have these rules; a snap, a pane and masonry always cut in full.
//
// The rung is fixed job by job, serially, before any job runs, from counts every machine has (for lockstep, the same
// as fixing it when the tick starts), nearest pieces first. Every job launched in full counts toward N, whatever its
// pattern; the step's impacts share N by distance rank (lpPlanImpacts). Work deferred by maxFractureJobsPerStep was
// past N when its impact happened, so it stays under load and takes nothing from this step's N; a snap the stress
// check deferred is a job in full like any other.

int lpShareFullJobs( const int* counts, int impactCount, int budget, int* shares )
{
	for ( int i = 0; i < impactCount; ++i )
	{
		shares[i] = 0;
	}
	bool any = budget > 0;
	for ( int rank = 0; any; ++rank )
	{
		any = false;
		for ( int i = 0; i < impactCount && budget > 0; ++i )
		{
			if ( counts[i] > rank )
			{
				shares[i] += 1;
				budget -= 1;
				any = true;
			}
		}
		any = any && budget > 0;
	}
	return budget;
}

void lpPlanImpacts( lpWorld* w )
{
	int count = w->impacts.count;
	int full = w->def.fullFractureJobsPerStep;
	w->impactLimits.count = 0;
	for ( int i = 0; i < count; ++i )
	{
		lpArray_Push( w->impactLimits, full );
	}
	int budget = full - w->fullJobsThisStep; // what the deferred work left
	if ( count < 2 || budget <= 0 || full >= w->def.maxFractureJobsPerStep )
	{
		return; // one impact has it all; or there is nothing to share, or no need
	}

	// How many pieces each impact would fracture, as the world is now (an impact changes the pieces the next one
	// finds, so this is the plan's estimate, not what they will take), no more than the budget each
	int* counts = lpAlloc( sizeof( int ) * 2 * (size_t)count );
	int* shares = counts + count;
	for ( int i = 0; i < count; ++i )
	{
		const lpImpactDef* impact = w->impacts.data + i;
		counts[i] = 0;
		if ( impact->radius <= 0.0f || impact->energy <= 0.0f )
		{
			continue;
		}
		lpQueryPieces( w, lpInflatedBox( impact->point, impact->radius ) );
		for ( int k = 0; k < w->scratchPieces.count && counts[i] < budget; ++k )
		{
			lpVec3 local;
			float distance;
			counts[i] += lpFractureQualifies( w, impact, w->scratchPieces.data[k], &local, &distance ) ? 1 : 0;
		}
	}
	// An impact may use its share and what the ones before it left (and what the plan had over: the estimates are low
	// when an earlier impact makes pieces for a later one)
	int limit = w->fullJobsThisStep + lpShareFullJobs( counts, count, budget, shares );
	for ( int i = 0; i < count; ++i )
	{
		limit += shares[i];
		w->impactLimits.data[i] = limit;
	}
	lpFree( counts );
}

// Refracture the qualifying candidates of an impact, nearest first, within the step's job budget. The rest wait
// for the next step (the hole appears now, its outer refractures one step later). Deterministic: the budget is a
// count and every order is a total order. spill: the candidates are work an earlier step deferred for its budget.
static void lpFractureCandidates( lpWorld* w, const lpImpactDef* impact, uint32_t serial, const int* candidates, int count,
								  bool snap, bool spill )
{
	lpFractureCandidate* list = lpAlloc( sizeof( lpFractureCandidate ) * (size_t)( count > 0 ? count : 1 ) );
	int n = 0;
	for ( int i = 0; i < count; ++i )
	{
		lpVec3 local;
		float d;
		if ( lpFractureQualifies( w, impact, candidates[i], &local, &d ) )
		{
			float key = d > 0.0f ? d : 0.0f;
			uint32_t bits;
			memcpy( &bits, &key, sizeof( bits ) );
			list[n++] = (lpFractureCandidate){ bits, candidates[i], local };
		}
	}
	if ( n > 1 )
	{
		qsort( list, (size_t)n, sizeof( lpFractureCandidate ), lpCompareFractureCandidates );
	}

	int budget = w->def.maxFractureJobsPerStep - w->jobsThisStep;
	budget = budget < 0 ? 0 : budget;
	bool never = w->def.fullFractureJobsPerStep >= w->def.maxFractureJobsPerStep; // never under load
	w->jobCount = 0;
	for ( int i = 0; i < n; ++i )
	{
		int pieceIndex = list[i].piece;
		const lpMaterialDef* m = lpMaterial( w, w->pieces.data[pieceIndex].material );
		bool full = never || ( ( spill == false || snap ) && w->fullJobsThisStep < w->fullJobLimit );
		bool cheap = full == false && lpFracture_HasCheapForm( m->pattern, snap );
		w->stats.jobsUnderLoad += full ? 0 : 1;
		float distance;
		memcpy( &distance, &list[i].distanceBits, sizeof( distance ) );
		if ( cheap && distance > lpBreakRadius( w, m, impact ) )
		{
			lpLeaveWhole( w, pieceIndex ); // out of reach
			w->stats.piecesOutOfReach += 1;
		}
		else if ( w->jobCount < budget )
		{
			lpPrepareFractureJob( w, lpNextJob( w ), pieceIndex, list[i].local, impact, snap, cheap );
			w->fullJobsThisStep += full ? 1 : 0;
		}
		else
		{
			lpDeferredJob deferred = { pieceIndex, w->pieces.data[pieceIndex].generation, serial, *impact, snap };
			lpArray_Push( w->deferred, deferred );
		}
	}
	lpFree( list );
	w->jobsThisStep += w->jobCount;

	lpIntArray refracture = { 0 };
	lpRunFractureJobs( w, serial, &refracture );

	// What the jobs left whole for refracturing goes at once, as this impact's next wave (within the step's job
	// budget: the rest waits in the deferred queue). A masonry plan only leaves single courses, which always fit.
	if ( refracture.count > 0 )
	{
		lpFractureCandidates( w, impact, serial, refracture.data, refracture.count, snap, spill );
	}
	lpArray_Free( refracture );
}

void lpRunFractureJobs( lpWorld* w, uint32_t serial, void* refracture )
{
	uint64_t cellTicks = lpGetTicks();
	lpTaskPool_ParallelForWorkers( w->tasks, w->jobCount, lpRunFractureJob, w );
	w->stats.cellMs += lpGetMilliseconds( cellTicks );

	for ( int i = 0; i < w->jobCount; ++i )
	{
		if ( w->fractureHook != NULL )
		{
			// (what the integration reads of a job: what the job made, and what it was given)
			uint64_t digest = lpFractureJob_Digest( w->jobs + i );
			uint64_t given = lpFractureJob_InputDigest( w->jobs + i );
			w->fractureHook( w->fractureHookContext, w->jobs + i );
			if ( lpFractureJob_Digest( w->jobs + i ) != digest || lpFractureJob_InputDigest( w->jobs + i ) != given )
			{
				lpAssertFailed( "a fracture hook changed its job", __FILE__, __LINE__ ); // in every build
			}
		}
		lpIntegrateFractureJob( w, w->jobs + i, serial, refracture );
		w->splitsLeft += w->jobs[i].cascadeBudget - w->jobs[i].stats.cascadeSplits;
		w->stats.finerSplits += w->jobs[i].stats.cascadeSplits;
	}
	w->jobCount = 0;
}

void lpWorld_SetFractureHook( lpWorld* world, lpFractureHook* fn, void* context )
{
	world->fractureHook = fn;
	world->fractureHookContext = context;
}

// Blasts and shots damage links like bonds, by the energy density at the anchor, anywhere along a rope (a shot
// through a rope cuts it), or anywhere on a tyre. Each link takes each impact at most once, even when its fracture
// work was deferred.
static void lpDamageLinks( lpWorld* w, const lpImpactDef* impact, uint32_t serial )
{
	for ( int i = 0; i < w->links.count; ++i )
	{
		lpLink* l = w->links.data + i;
		if ( l->alive == false || l->def.strength <= 0.0f || l->lastImpact == serial )
		{
			continue;
		}
		l->lastImpact = serial;
		lpVec3 a = lpSubPos( l->points[0], impact->point );
		float d = lpLength( a );
		if ( l->def.type == lp_linkRope )
		{
			d = lpSegmentDistance( a, lpSubPos( l->points[1], impact->point ) );
		}
		else if ( l->wheel >= 0 )
		{
			d = lpSegmentDistance( a, lpSubPos( l->points[1], impact->point ) ) - w->wheels.data[l->wheel].def.radius;
			d = lpMaxFloat( d, 0.0f );
		}
		float density = lpImpactDensity( impact, d );
		if ( density > 0.0f )
		{
			l->health -= density;
			if ( l->health <= 0.0f )
			{
				lpBreakLink( w, i, true );
			}
		}
	}
}

// Damage bonds near an impact (including fresh ones). Each bond takes each impact at most once, even when part of
// the impact's fracture work was deferred to a later step.
static void lpDamageBonds( lpWorld* w, const lpImpactDef* impact, uint32_t serial )
{
	lpQueryPieces( w, lpInflatedBox( impact->point, impact->radius ) );
	for ( int i = 0; i < w->scratchPieces.count; ++i )
	{
		lpPiece* p = w->pieces.data + w->scratchPieces.data[i];
		if ( p->body < 0 )
		{
			continue;
		}
		lpWorldTransform xf = lpPhys_GetTransform( w->phys, w->bodies.data[p->body].id );
		lpVec3 local = lpInvTransformWorldPoint( xf, impact->point );

		for ( int k = 0; k < p->bonds.count; )
		{
			int bondIndex = p->bonds.data[k];
			lpBond* bond = w->bonds.data + bondIndex;
			if ( bond->lastImpact == serial )
			{
				k += 1;
				continue;
			}
			bond->lastImpact = serial;
			lpHashMarkPiece( w, bond->a ); // the bond is hashed with its lower piece
			float density = lpImpactDensity( impact, lpDistance( bond->centroid, local ) );
			bond->health -= density;
			if ( bond->health <= 0.0f )
			{
				lpBreakBond( w, bondIndex ); // removes it from p->bonds, so k stays
				lpMarkDirty( w, p->body );
			}
			else
			{
				k += 1;
				if ( density > 0.0f && w->bodies.data[p->body].kind == lp_kindStructure )
				{
					// Weaker, not broken: its joints are judged again against the forces they carry
					lpTouchPiece( w, bond->a );
					lpTouchPiece( w, bond->b );
					w->bodies.data[p->body].rejudge = true;
					lpMarkDirty( w, p->body );
				}
			}
		}
	}
}

void lpProcessImpact( lpWorld* w, const lpImpactDef* impact )
{
	if ( impact->radius <= 0.0f || impact->energy <= 0.0f )
	{
		return;
	}
	w->impactSerial += 1;
	uint32_t serial = w->impactSerial;

	lpQueryPieces( w, lpInflatedBox( impact->point, impact->radius ) );

	// Copy: fracturing reuses the scratch query array
	int candidateCount = w->scratchPieces.count;
	int* candidates = lpAlloc( sizeof( int ) * (size_t)( candidateCount > 0 ? candidateCount : 1 ) );
	if ( candidateCount > 0 ) // an empty query's data may be NULL, which memcpy may not take even for no bytes
	{
		memcpy( candidates, w->scratchPieces.data, sizeof( int ) * (size_t)candidateCount );
	}

	// Anything frozen nearby comes back to life; volatile things caught in the blast go off (next step)
	for ( int i = 0; i < candidateCount; ++i )
	{
		lpPiece* p = w->pieces.data + candidates[i];
		if ( p->body < 0 )
		{
			continue;
		}
		lpWakeRubble( w, p->body );
		lpBody* b = w->bodies.data + p->body;
		if ( p->detonator != 0 && w->detonators.data[p->detonator - 1].armed )
		{
			lpWorldTransform xf = lpPhys_GetTransform( w->phys, b->id );
			float d = lpShape_SignedDistance( p->shape, lpInvTransformWorldPoint( xf, impact->point ) );
			if ( lpImpactDensity( impact, d ) > 150.0f )
			{
				lpDetonate( w, candidates[i] );
			}
		}
	}

	lpFractureCandidates( w, impact, serial, candidates, candidateCount, false, false );
	lpFree( candidates );
	lpDamageBonds( w, impact, serial );
	lpDamageLinks( w, impact, serial );

	w->stats.impactsThisStep += 1;
	if ( w->def.debugLog )
	{
		printf( "[lpf] tick %llu impact at (%.2f %.2f %.2f) r %.2f E %.0f%s: %d candidates, fractures so far %d\n",
				(unsigned long long)w->tick, (double)impact->point.x, (double)impact->point.y, (double)impact->point.z,
				(double)impact->radius, (double)impact->energy, impact->explosion ? " (blast)" : "", candidateCount,
				w->stats.fracturesThisStep );
	}
}

// Fracture work left over from earlier steps goes first, grouped by the impact it belongs to
void lpProcessDeferred( lpWorld* w )
{
	if ( w->deferred.count == 0 )
	{
		return;
	}
	int count = w->deferred.count;
	lpDeferredJob* pending = lpAlloc( sizeof( lpDeferredJob ) * (size_t)count );
	memcpy( pending, w->deferred.data, sizeof( lpDeferredJob ) * (size_t)count );
	w->deferred.count = 0;

	int* pieces = lpAlloc( sizeof( int ) * (size_t)count );
	for ( int first = 0; first < count; )
	{
		int last = first;
		while ( last + 1 < count && pending[last + 1].impactSerial == pending[first].impactSerial )
		{
			last += 1;
		}
		int n = 0;
		for ( int i = first; i <= last; ++i )
		{
			lpPiece* p = w->pieces.data + pending[i].piece;
			if ( p->body >= 0 && p->generation == pending[i].generation )
			{
				pieces[n++] = pending[i].piece;
			}
		}
		if ( n > 1 )
		{
			qsort( pieces, (size_t)n, sizeof( int ), lpCompareInt );
		}
		lpImpactDef impact = pending[first].impact;
		lpFractureCandidates( w, &impact, pending[first].impactSerial, pieces, n, pending[first].snap, true );
		if ( pending[first].snap == false )
		{
			lpDamageBonds( w, &impact, pending[first].impactSerial );
			lpDamageLinks( w, &impact, pending[first].impactSerial );
		}
		first = last + 1;
	}
	lpFree( pieces );
	lpFree( pending );
}

void lpApplyForces( lpWorld* w )
{
	for ( int i = 0; i < w->forces.count; ++i )
	{
		lpForce force = w->forces.data[i];
		if ( force.impulse <= 0.0f )
		{
			continue;
		}

		// One impulse per loose body near the impact. Explosions push radially and set a speed (m/s, falling off with
		// distance) so light and heavy chunks fly alike; directional hits give an impulse (N*s) capped at 12 m/s.
		// The radial push is applied slightly off center toward the blast, which gives flying chunks some spin.
		lpQueryPieces( w, lpInflatedBox( force.point, force.radius ) );
		w->stamp += 1;
		for ( int k = 0; k < w->scratchPieces.count; ++k )
		{
			lpPiece* p = w->pieces.data + w->scratchPieces.data[k];
			if ( p->body < 0 )
			{
				continue;
			}
			lpBody* b = w->bodies.data + p->body;
			if ( b->kind != lp_kindDebris || b->stamp == w->stamp )
			{
				continue;
			}
			b->stamp = w->stamp;
			lpPos center = lpPhys_GetWorldCenter( w->phys, b->id );
			float d = lpLength( lpSubPos( center, force.point ) );
			if ( d > force.radius )
			{
				continue;
			}
			float f = 1.0f - d / force.radius;
			float mass = lpPhys_GetMass( w->phys, b->id );
			if ( force.explosion )
			{
				lpVec3 away = d > 1e-4f ? lpMulSV( 1.0f / d, lpSubPos( center, force.point ) ) : (lpVec3){ 0.0f, 1.0f, 0.0f };
				// A blast on a surface breaches it: bias the push along the incoming direction, plus a little lift
				away = lpAdd( away, force.direction );
				away = lpNormalize( lpAdd( away, (lpVec3){ 0.0f, 0.35f, 0.0f } ) );
				float speed = force.impulse * f;
				lpVec3 extent = lpPhys_GetMaxExtent( w->phys, b->id );
				lpPos at = lpOffsetPos( center, lpMulSV( -0.3f * lpLength( extent ), away ) );
				lpPhys_ApplyImpulse( w->phys, b->id, lpMulSV( mass * speed, away ), at, true );
			}
			else
			{
				float impulse = lpMinFloat( force.impulse * f, w->def.pushSpeedCap * mass );
				lpPhys_ApplyImpulse( w->phys, b->id, lpMulSV( impulse, force.direction ), center, true );
			}
			lpWakeRubbleOnLink( w, p->body );
		}
		lpApplyLooseForce( w, &force );
	}
	w->forces.count = 0;
}

static int lpCompareHits( const void* a, const void* b )
{
	const lpHitCandidate* x = a;
	const lpHitCandidate* y = b;
	if ( x->energy != y->energy )
	{
		return x->energy > y->energy ? -1 : 1;
	}
	return ( x->key > y->key ) - ( x->key < y->key );
}

static float lpPieceMass( const lpWorld* w, int piece )
{
	if ( piece < 0 )
	{
		return 0.0f;
	}
	lpPhysBody body = w->bodies.data[w->pieces.data[piece].body].id;
	return lpPhys_IsDynamic( w->phys, body ) ? lpPhys_GetMass( w->phys, body ) : 0.0f;
}

// A hard hit on a moving body that solves its stress jolts the moving bodies its links join to it, which solve theirs
// too (a foot landing loads the femur through the knee): they are checked with it, each at most every 10 steps, and
// their links' loads as they build (lpRecheckStructures)
static void lpJoltLinked( lpWorld* w, int bodyIndex )
{
	const lpBody* body = w->bodies.data + bodyIndex;
	for ( int i = 0; i < body->pieces.count; ++i )
	{
		const lpPiece* p = w->pieces.data + body->pieces.data[i];
		for ( int k = 0; k < p->links.count; ++k )
		{
			const lpLink* l = w->links.data + p->links.data[k];
			for ( int e = 0; e < 2; ++e )
			{
				int other = l->ends[e].piece >= 0 ? w->pieces.data[l->ends[e].piece].body : -1;
				lpBody* b = other >= 0 && other != bodyIndex ? w->bodies.data + other : NULL;
				if ( b != NULL && b->solveStress && b->kind == lp_kindDebris && w->tick >= b->hitCheckTick + 10 )
				{
					b->hitCheckTick = w->tick;
					b->joltTick = w->tick + 1;
					lpRequestStressCheck( w, other, false );
				}
			}
		}
	}
}

// Collisions hard enough to hurt become impacts for the next step
void lpCollectHits( lpWorld* w )
{
	w->scratchHits.count = 0;

	// The stress checks, wakes and detonations below act in a total order of the hits, not the report order
	const lpPhysHit* hits;
	int hitCount = lpPhys_GetHits( w->phys, &hits );
	for ( int n = 0; n < hitCount; ++n )
	{
		const lpPhysHit* e = hits + n;
		if ( e->speed < w->def.wakeSpeed || ( e->pieceA < 0 && e->pieceB < 0 ) )
		{
			continue;
		}
		int pieces[2] = { e->pieceA, e->pieceB };
		for ( int k = 0; k < 2; ++k )
		{
			lpWakeRubbleOnLink( w, pieces[k] >= 0 ? w->pieces.data[pieces[k]].body : -1 ); // a linked body knocked
		}

		// Something landed on or knocked a structure: its loads changed, so its stresses are checked again
		for ( int k = 0; k < 2; ++k )
		{
			if ( pieces[k] >= 0 )
			{
				int bi = w->pieces.data[pieces[k]].body;
				lpBody* hit = bi >= 0 ? w->bodies.data + bi : NULL;
				if ( hit != NULL && hit->kind == lp_kindStructure && w->tick >= hit->hitCheckTick + 30 )
				{
					hit->hitCheckTick = w->tick;
					lpRequestStressCheck( w, bi, false );
				}
				// A moving body that solves its stress feels a hard hit through its own acceleration: check it then
				// (at most every 10 steps), while the hit is in its contacts
				else if ( hit != NULL && hit->solveStress && hit->kind == lp_kindDebris && e->speed >= w->def.hitSpeed &&
						  w->tick >= hit->hitCheckTick + 10 )
				{
					hit->hitCheckTick = w->tick;
					hit->hitPoint = lpInvTransformWorldPoint( lpPhys_GetTransform( w->phys, hit->id ), e->point );
					hit->hitMaterial = w->pieces.data[pieces[k]].material;
					hit->hitTick = w->tick + 1; // + 1: never 0 once set
					hit->joltTick = w->tick + 1;
					lpRequestStressCheck( w, bi, false );
					lpJoltLinked( w, bi );
				}
			}
		}

		// Fragile rubble: a moving body bumping into it knocks it loose (strong static friction, not cement)
		if ( pieces[0] >= 0 && pieces[1] >= 0 )
		{
			int bodyA = w->pieces.data[pieces[0]].body;
			int bodyB = w->pieces.data[pieces[1]].body;
			const lpBody* a = w->bodies.data + bodyA;
			const lpBody* b = w->bodies.data + bodyB;
			if ( a->kind == lp_kindRubble && b->kind == lp_kindDebris && lpCanKnockLoose( w, a, b, e->speed ) )
			{
				lpWakeRubble( w, bodyA );
			}
			else if ( b->kind == lp_kindRubble && a->kind == lp_kindDebris && lpCanKnockLoose( w, b, a, e->speed ) )
			{
				lpWakeRubble( w, bodyB );
			}
		}
		// Volatile objects go off on a hard enough knock: at their own trigger speed, which may be below the speed
		// where collisions start to damage (a hit is reported from the lower of hitSpeed and wakeSpeed)
		for ( int k = 0; k < 2; ++k )
		{
			int detonator = pieces[k] >= 0 ? w->pieces.data[pieces[k]].detonator : 0;
			if ( detonator != 0 && w->detonators.data[detonator - 1].armed &&
				 e->speed >= w->detonators.data[detonator - 1].def.triggerSpeed )
			{
				lpDetonate( w, pieces[k] );
			}
		}
		if ( e->speed < w->def.hitSpeed )
		{
			continue;
		}

		float crush;
		float energy = lpHitEnergy( w, pieces[0], pieces[1], e->speed, &crush );
		// Crumpling spreads the blow over the face that hit, not the first corner that touched
		lpPos point = e->point;
		if ( crush > 0.0f )
		{
			lpPhys_GetContactCentroid( w->phys, n, &point );
		}
		if ( energy < w->def.hitEnergy )
		{
			continue;
		}

		lpHitCandidate hit = { energy, point, e->pair };
		lpArray_Push( w->scratchHits, hit );
	}
}

float lpHitEnergy( const lpWorld* w, int pieceA, int pieceB, float speed, float* crush )
{
	float ma = lpPieceMass( w, pieceA );
	float mb = lpPieceMass( w, pieceB );
	float mass = ( ma > 0.0f && mb > 0.0f ) ? ma * mb / ( ma + mb ) : lpMaxFloat( ma, mb );
	float energy = 0.5f * mass * speed * speed;
	// Crumpling soaks up most of a crash first: the more crushable of the two decides
	int pieces[2] = { pieceA, pieceB };
	*crush = 0.0f;
	for ( int k = 0; k < 2; ++k )
	{
		*crush = pieces[k] >= 0 ? lpMaxFloat( *crush, lpMaterial( w, w->pieces.data[pieces[k]].material )->crush ) : *crush;
	}
	return energy * ( 1.0f - *crush );
}

void lpEmitHits( lpWorld* w )
{
	if ( w->scratchHits.count > 1 )
	{
		qsort( w->scratchHits.data, (size_t)w->scratchHits.count, sizeof( lpHitCandidate ), lpCompareHits );
	}

	int count = w->scratchHits.count < w->def.maxHitImpacts ? w->scratchHits.count : w->def.maxHitImpacts;
	for ( int i = 0; i < count; ++i )
	{
		lpHitCandidate hit = w->scratchHits.data[i];
		lpImpactDef impact = { 0 };
		impact.point = hit.point;
		impact.radius = lpClampFloat( w->def.hitRadiusScale * lpCbrt( hit.energy ), w->def.hitRadiusMin, w->def.hitRadiusMax );
		impact.radius = lpMinFloat( impact.radius, w->def.maxImpactRadius ); // how far one step's impact reaches
		impact.energy = hit.energy;
		lpArray_Push( w->nextImpacts, impact );
	}
}
