// SPDX-License-Identifier: MIT
// The step: pulls, wakes, freezing settled debris into rubble, and the fixed order of everything in lpWorld_Step.

#include "tasks.h"
#include "world.h"

#include <math.h>
#include <stdio.h>

static void lpApplyWakes( lpWorld* w )
{
	for ( int i = 0; i < w->pendingWakes.count; ++i )
	{
		lpWake wake = w->pendingWakes.data[i];
		lpVec3 r = { wake.radius, wake.radius, wake.radius };
		lpQueryPieces( w, (lpAABB){ lpSub( wake.center, r ), lpAdd( wake.center, r ) } );
		for ( int k = 0; k < w->scratchPieces.count; ++k )
		{
			lpPiece* p = w->pieces.data + w->scratchPieces.data[k];
			if ( p->body >= 0 )
			{
				lpWakeRubble( w, p->body );
			}
		}
	}
	w->pendingWakes.count = 0;
}

static int lpComparePendingBlast( const void* a, const void* b )
{
	const lpPendingBlast* x = a;
	const lpPendingBlast* y = b;
	if ( x->body != y->body )
	{
		return ( x->body > y->body ) - ( x->body < y->body );
	}
	if ( x->generation != y->generation )
	{
		return ( x->generation > y->generation ) - ( x->generation < y->generation );
	}
	return ( x->detonator > y->detonator ) - ( x->detonator < y->detonator );
}

// The pieces of a body that share a detonator go up in its blast: the whole body when they are all of it (or it is a
// ghost or scrap), else only they, and what is left is split next
static void lpDestroyDetonated( lpWorld* w, int bodyIndex, int detonator )
{
	lpBody* b = w->bodies.data + bodyIndex;
	bool whole = true;
	for ( int k = 0; k < b->pieces.count && b->kind != lp_kindGhost && b->kind != lp_kindScrap; ++k )
	{
		whole = whole && w->pieces.data[b->pieces.data[k]].detonator == detonator;
	}
	if ( whole )
	{
		lpDestroyBody( w, bodyIndex, true );
		return;
	}
	lpWorldTransform xf = lpGetTransform( w, b );
	int kept = 0;
	for ( int k = 0; k < b->pieces.count; ++k )
	{
		int pieceIndex = b->pieces.data[k];
		lpPiece* p = w->pieces.data + pieceIndex;
		if ( p->detonator != detonator )
		{
			b->pieces.data[kept++] = pieceIndex;
			continue;
		}
		while ( p->bonds.count > 0 )
		{
			lpBreakBond( w, p->bonds.data[p->bonds.count - 1] );
		}
		lpEmitParticle( w, xf, p->shape->centroid, lpVec3_zero, lpMinFloat( lpCbrt( p->shape->volume ), 0.3f ), p->material );
		b->volume -= p->shape->volume;
		lpDetachPieceShape( w, pieceIndex );
		lpFreePieceSlot( w, pieceIndex );
	}
	b->pieces.count = kept;
	lpFileBody( w, bodyIndex );
	b->topology += 1;
	if ( lpPhys_IsDynamic( w->phys, b->id ) )
	{
		lpApplyMass( w, b );
	}
	lpMarkDirty( w, bodyIndex );
}

void lpWorld_Pull( lpWorld* w, int piece, lpVec3 localPoint, lpPos target, float maxAccel, float maxMass )
{
	uint32_t generation = piece >= 0 && piece < w->pieces.count ? w->pieces.data[piece].generation : 0;
	lpPull pull = { piece, generation, localPoint, target, maxAccel, maxMass };
	lpArray_Push( w->pulls, pull );
}

lpVec3 lpWorld_ToBodyFrame( const lpWorld* w, int piece, lpPos worldPoint )
{
	const lpPiece* p = w->pieces.data + piece;
	if ( p->body < 0 )
	{
		return lpVec3_zero;
	}
	return lpInvTransformWorldPoint( lpGetTransform( w, w->bodies.data + p->body ), worldPoint );
}

lpPos lpWorld_ToWorldFrame( const lpWorld* w, int piece, lpVec3 localPoint )
{
	const lpPiece* p = w->pieces.data + piece;
	if ( p->body < 0 )
	{
		return lpToPos( localPoint );
	}
	return lpTransformWorldPoint( lpGetTransform( w, w->bodies.data + p->body ), localPoint );
}

// Spring-damper toward the target, mass-normalized and clamped, with gravity compensation up to maxMass
static void lpApplyPulls( lpWorld* w )
{
	for ( int i = 0; i < w->pulls.count; ++i )
	{
		lpPull pull = w->pulls.data[i];
		if ( pull.piece < 0 || pull.piece >= w->pieces.count || w->pieces.data[pull.piece].generation != pull.generation ||
			 w->pieces.data[pull.piece].body < 0 )
		{
			continue;
		}
		int bodyIndex = w->pieces.data[pull.piece].body;
		lpBody* b = w->bodies.data + bodyIndex;
		if ( b->kind == lp_kindStructure )
		{
			continue;
		}
		// Whatever is grabbed gets full physics back
		if ( b->kind == lp_kindGhost || b->kind == lp_kindScrap || b->tier == lp_tierLight )
		{
			lpConvertToFull( w, bodyIndex );
			b = w->bodies.data + bodyIndex;
		}
		lpWakeRubble( w, bodyIndex );
		lpWakeRubbleOnLink( w, bodyIndex );

		lpPos point = lpTransformWorldPoint( lpPhys_GetTransform( w->phys, b->id ), pull.localPoint );
		lpVec3 v = lpPhys_GetPointVelocity( w->phys, b->id, point );
		lpVec3 error = lpSubPos( pull.target, point );
		lpVec3 accel = lpSub( lpMulSV( w->def.pullStiffness, error ), lpMulSV( w->def.pullDamping, v ) );
		float a = lpLength( accel );
		if ( a > pull.maxAccel )
		{
			accel = lpMulSV( pull.maxAccel / a, accel );
		}
		float mass = lpPhys_GetMass( w->phys, b->id );
		float m = lpMinFloat( mass, pull.maxMass );
		lpVec3 g = lpMulSV( b->gravityScale, w->def.gravity );
		lpVec3 force = lpSub( lpMulSV( m, accel ), lpMulSV( m, g ) );
		lpPhys_ApplyForce( w->phys, b->id, force, point, true );
		// A little angular damping so held things do not spin forever
		lpVec3 omega = lpPhys_GetAngularVelocity( w->phys, b->id );
		lpPhys_SetAngularVelocity( w->phys, b->id, lpMulSV( w->def.pullSpinKeep, omega ) );
	}
	w->pulls.count = 0;
}

void lpWorld_Step( lpWorld* w, float timeStep, int subStepCount )
{
	lpGuardFp( w ); // a library or driver may have changed this thread's control word since the last step
	w->stats.impactsThisStep = 0;
	w->stats.fracturesThisStep = 0;
	w->stats.jobsUnderLoad = 0;
	w->stats.piecesLeftWhole = 0;
	w->stats.piecesOutOfReach = 0;
	w->stats.cellsThisStep = 0;
	w->stats.splitsThisStep = 0;
	w->stats.cellMs = 0.0f;
	w->stats.hullMs = 0.0f;
	w->stats.shapeMs = 0.0f;
	w->stats.bondMs = 0.0f;
	w->stats.splitMs = 0.0f;
	w->stats.voronoiCpuMs = 0.0f;
	w->stats.mergeCpuMs = 0.0f;
	w->stats.hullCpuMs = 0.0f;
	w->stats.cellBondCpuMs = 0.0f;
	w->stats.chipCpuMs = 0.0f;
	w->stats.stressMs = 0.0f;
	w->stats.stressIterations = 0;
	w->stats.stressBreaks = 0;
	w->stats.stressSolves = 0;
	w->stats.stressJudged = 0;
	w->stats.stressReduced = 0;
	w->stats.stressDissolved = 0;
	w->stats.stressAudits = 0;
	w->stats.stressWaiting = 0;
	w->stats.linkBreaks = 0;
	w->stats.linkRebuilds = 0;
	w->stats.wheelCasts = 0;
	w->stats.supplyUpdates = 0;
	w->stats.motorSets = 0;
	w->stats.footCasts = 0;
	w->stats.leakingPools = 0;
	w->stressWork = 0;
	w->stats.demotionsThisStep = 0;
	memset( w->stats.shedThisStep, 0, sizeof( w->stats.shedThisStep ) );
	w->stats.ghostCasts = 0;
	w->particles.count = 0;
	w->jobsThisStep = 0;
	// The step's finer splits: fewer in proportion past 500 moving debris bodies (a kept count of filed bodies)
	int64_t moving = w->classBodies[lp_classDebris] > 500 ? w->classBodies[lp_classDebris] : 500;
	int64_t splits = lpFloatToInt( (float)w->def.finerSplitsPerStep * w->def.finerFragments );
	w->splitsLeft = (int)( splits * 500 / moving );
	w->stats.finerSplits = 0;
	w->stats.finerCapped = 0;
	w->fullJobsThisStep = 0;
	w->fullJobLimit = w->def.fullFractureJobsPerStep;
	w->freezesThisStep = 0;
	// The bodies that may move in this step: those filed to move now; lpFileBody adds those filed so in it
	for ( int k = 0; k < w->movedBits.count; ++k )
	{
		w->movedBits.data[k] = 0;
		for ( int c = lp_classStructure; c <= lp_classFlying; ++c )
		{
			w->movedBits.data[k] |= k < w->classBits[c].count ? w->classBits[c].data[k] : 0ull;
		}
	}
	w->stats.commandsApplied = 0;
	w->stats.commandsDropped = 0;

	// This tick's commands, in (peer, seq) order, before anything else the step does
	w->cutReports.count = 0;
	lpApplyCommands( w );

	uint64_t ticks = lpGetTicks();

	// Pieces that detonated last step are consumed by their own blast: the whole body when they were all of it, else
	// only they. A body that is already gone may have had its slot reused since, so the generation must match too.
	if ( w->pendingDestroy.count > 1 )
	{
		qsort( w->pendingDestroy.data, (size_t)w->pendingDestroy.count, sizeof( lpPendingBlast ), lpComparePendingBlast );
	}
	for ( int i = 0; i < w->pendingDestroy.count; ++i )
	{
		lpPendingBlast pending = w->pendingDestroy.data[i];
		const lpBody* b = w->bodies.data + pending.body;
		if ( b->alive && b->generation == pending.generation )
		{
			lpDestroyDetonated( w, pending.body, pending.detonator );
		}
	}
	w->pendingDestroy.count = 0;
	lpSpawnLostWheels( w ); // wheels that came off last step

	// Cuts, in the order they were added: a swing never waits behind a barrage
	lpProcessCuts( w );

	// Fracture work deferred by earlier steps' budgets
	lpProcessDeferred( w );

	// Impacts: tool impacts in call order, then last step's collision impacts
	for ( int i = 0; i < w->nextImpacts.count; ++i )
	{
		lpArray_Push( w->impacts, w->nextImpacts.data[i] );
	}
	w->nextImpacts.count = 0;

	lpPlanImpacts( w );
	for ( int i = 0; i < w->impacts.count; ++i )
	{
		lpImpactDef impact = w->impacts.data[i];
		w->fullJobLimit = i < w->impactLimits.count ? w->impactLimits.data[i] : w->def.fullFractureJobsPerStep;
		lpProcessImpact( w, &impact );
		if ( impact.impulse > 0.0f )
		{
			// A blast pushes past what it breaks, but no further than one step's impact reaches (maxImpactRadius)
			float reach = impact.explosion ? lpMinFloat( 1.5f * impact.radius, w->def.maxImpactRadius ) : impact.radius;
			lpForce force = { impact.point, impact.direction, reach, impact.impulse, impact.explosion };
			lpArray_Push( w->forces, force );
		}
	}
	w->impacts.count = 0;

	// Split what came apart, then the stress check of the structures updated, solved in parallel
	uint64_t splitTicks = lpGetTicks();
	lpUpdateDirtyBodies( w );
	lpCheckStructures( w, false );
	w->stats.splitMs = lpGetMilliseconds( splitTicks );

	lpApplyWakes( w );
	lpApplyForces( w );
	lpApplyPulls( w );
	lpSyncLinks( w ); // every body of this step exists now
	lpBlow( w, timeStep );
	lpApplySupplyWaves( w );
	lpDrainPools( w, timeStep );
	lpUpdateSupply( w );
	w->stats.fractureMs = lpGetMillisecondsAndReset( &ticks );
	lpStepRigs( w, timeStep );
	w->stats.rigMs = lpGetMillisecondsAndReset( &ticks );
	lpDriveMotors( w );
	w->stats.fractureMs += lpGetMillisecondsAndReset( &ticks );
	lpStepVehicles( w, timeStep );
	w->stats.vehicleMs = lpGetMillisecondsAndReset( &ticks );

	lpPhys_Step( w->phys, timeStep, subStepCount );
	w->lastTimeStep = timeStep;
	w->stats.physicsMs = lpGetMillisecondsAndReset( &ticks );
	lpPollLinks( w, timeStep ); // before anything below can destroy a body under a joint
	lpTrackMovingBodies( w );

	lpStepGhosts( w, timeStep );
	lpShove( w, timeStep );
	lpCollectHits( w );
	lpSettleBalls( w ); // after the hits: the step's hit events name the shapes it replaces
	lpBounceLight( w, timeStep );
	lpEmitHits( w );
	lpBurnFuses( w, timeStep );
	lpFreezeOrKill( w );
	lpEnforceBudgets( w );
	lpHashTakeChanges( w ); // what the physics engine did and was told: rehashed by the next lpWorld_Hash

	// Counters
	w->stats.structureBodies = 0;
	w->stats.unsettledStructures = 0;
	w->stats.debrisBodies = 0;
	w->stats.awakeDebris = 0;
	w->stats.rubbleBodies = 0;
	w->stats.fullDebris = 0;
	w->stats.lightDebris = 0;
	w->stats.ghostBodies = 0;
	w->stats.scrapBodies = 0;
	w->stats.ballBodies = 0;
	w->stats.clusteredPieces = 0;
	w->stats.provisionalStructures = 0;
	w->stats.auditBacklog = w->audits.count;
	// Rubble and standing scrap by their classes' kept counts; the other classes walked
	w->stats.rubbleBodies = w->classBodies[lp_classRubble];
	w->stats.scrapBodies = w->classBodies[lp_classScrap];
	int pieceCount = w->classPieces[lp_classRubble] + w->classPieces[lp_classScrap];
	for ( int i = lpNextFiled( w, lp_classStructure, 0 ); i >= 0; i = lpNextFiled( w, lp_classStructure, i + 1 ) )
	{
		lpBody* b = w->bodies.data + i;
		pieceCount += b->pieces.count;
		w->stats.structureBodies += 1;
		w->stats.unsettledStructures += b->unsettled ? 1 : 0;
		w->stats.provisionalStructures += b->provisional ? 1 : 0;
		for ( int k = 0; k < b->pieces.count && b->clusters > 0; ++k )
		{
			w->stats.clusteredPieces += w->pieces.data[b->pieces.data[k]].cluster != 0 ? 1 : 0;
		}
	}
	for ( int i = lpNextFiled( w, lp_classFlying, 0 ); i >= 0; i = lpNextFiled( w, lp_classFlying, i + 1 ) )
	{
		lpBody* b = w->bodies.data + i;
		pieceCount += b->pieces.count;
		w->stats.ghostBodies += b->kind == lp_kindGhost ? 1 : 0;
		w->stats.scrapBodies += b->kind == lp_kindScrap ? 1 : 0; // sinking
	}
	for ( int i = lpNextFiled( w, lp_classDebris, 0 ); i >= 0; i = lpNextFiled( w, lp_classDebris, i + 1 ) )
	{
		lpBody* b = w->bodies.data + i;
		pieceCount += b->pieces.count;
		w->stats.debrisBodies += 1;
		w->stats.ballBodies += b->ball ? 1 : 0;
		w->stats.fullDebris += b->tier == lp_tierFull ? 1 : 0;
		w->stats.lightDebris += b->tier == lp_tierLight ? 1 : 0;
		w->stats.awakeDebris += lpPhys_IsAwake( w->phys, b->id ) ? 1 : 0;
	}
	w->stats.pieceCount = pieceCount;
	w->stats.bondCount = w->bondCount;
	w->stats.linkCount = w->linkCount;
	w->stats.deferredJobs = w->deferred.count;
	w->stats.fpRepairs = w->fpRepairs + lpTaskPool_FpRepairs( w->tasks );
	lpPhysCounters counters = lpPhys_GetCounters( w->phys );
	w->stats.shapes = counters.shapes;
	w->stats.contacts = counters.contacts;
	w->stats.awakeContacts = counters.awakeContacts;
	w->stats.updateMs = lpGetMillisecondsAndReset( &ticks );
#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
	lpCheckFiling( w ); // the kept counts against a walk of every body
#endif

	w->tick += 1;
}
