// SPDX-License-Identifier: MIT

#include "wcensus.h"

#include "phys_extra.h"

#include <stdlib.h>

static const float lp_weldMargin = 0.03f; // the weld margin as a true distance: the bound of "within it and refused"

// The kind of a shared-face bond by the exact planes of its two faces: the face of a that the contact's normal is
// (the one with the largest patch), and of b's faces that the float test pairs with it (opposite within its angle, and
// within its tolerance at the patch: measured here at the contact's centroid) the most opposite one.
static int lpFaceKindOf( const lpShape* a, const lpShape* b, float tolerance, const lpContact* contact )
{
	lpContact exact;
	if ( lpShape_ContactExact( a, b, &exact ) && exact.area >= LP_BOND_MIN_AREA )
	{
		return lp_faceExact;
	}
	int fa = 0;
	lpVec3 n = contact->normal;
	while ( fa < a->faceCount - 1 && ( a->faces[fa].plane.normal.x != n.x || a->faces[fa].plane.normal.y != n.y ||
									   a->faces[fa].plane.normal.z != n.z ) )
	{
		fa += 1;
	}
	lpPlane planeA = a->faces[fa].plane;
	int fb = -1;
	float most = 0.0f;
	for ( int f = 0; f < b->faceCount; ++f )
	{
		lpPlane planeB = b->faces[f].plane;
		float dot = lpDot( planeA.normal, planeB.normal );
		float gap = lpAbsFloat( lpDot( planeB.normal, contact->centroid ) - planeB.offset );
		if ( dot <= -0.999f && gap <= tolerance && ( fb < 0 || dot < most ) )
		{
			fb = f;
			most = dot;
		}
	}
	if ( fb < 0 )
	{
		return lp_faceTilted;
	}
	const lpIPlane* p = a->planes + fa;
	const lpIPlane* q = b->planes + fb;
	if ( p->n[0] == -q->n[0] && p->n[1] == -q->n[1] && p->n[2] == -q->n[2] )
	{
		// A grid unit along the normal's largest component is that component in d
		int64_t gap = llabs( (long long)( p->d + q->d ) );
		int64_t unit = llabs( (long long)p->n[0] );
		unit = llabs( (long long)p->n[1] ) > unit ? llabs( (long long)p->n[1] ) : unit;
		unit = llabs( (long long)p->n[2] ) > unit ? llabs( (long long)p->n[2] ) : unit;
		return gap <= unit ? lp_faceUnit : lp_faceApart;
	}
	double u[3] = { (double)p->n[0], (double)p->n[1], (double)p->n[2] };
	double m[3] = { (double)q->n[0], (double)q->n[1], (double)q->n[2] };
	double c[3] = { u[1] * m[2] - u[2] * m[1], u[2] * m[0] - u[0] * m[2], u[0] * m[1] - u[1] * m[0] };
	double sin2 = ( c[0] * c[0] + c[1] * c[1] + c[2] * c[2] ) /
				  ( ( u[0] * u[0] + u[1] * u[1] + u[2] * u[2] ) * ( m[0] * m[0] + m[1] * m[1] + m[2] * m[2] ) );
	return sin2 < 1e-12 ? lp_faceTurned : lp_faceTilted;
}

void lpWeldCensus_Finish( lpWeldCensus* census )
{
	lpWeldTally* t = census->at + 1;
	t->worstClipTicks = census->stepClipTicks > t->worstClipTicks ? census->stepClipTicks : t->worstClipTicks;
	if ( census->stepTicks > t->worstTicks )
	{
		t->worstTicks = census->stepTicks;
		t->worstTick = census->tick;
	}
	census->stepTicks = 0;
	census->stepClipTicks = 0;
}

// How the bond in this slot was made, when lpTryBond made it (lpBondMade)
static uint8_t lpBondKindOf( const lpWeldCensus* census, const lpWorld* w, int bond )
{
	return bond < census->made.count && census->made.data[bond].generation == w->bonds.data[bond].generation
			   ? census->made.data[bond].kind
			   : 0;
}

// Before a job's cells become pieces: how the piece about to break holds each of its neighbours
static void lpWeldCensusJob( void* context, const lpFractureJob* job )
{
	lpWeldCensus* census = context;
	if ( census->nextHook != NULL )
	{
		census->nextHook( census->nextContext, job );
	}
	const lpWorld* w = census->world;
	const lpPiece* piece = w->pieces.data + job->piece;
	census->parent = job->piece;
	census->neighborCount = 0;
	for ( int i = 0; i < piece->bonds.count && census->neighborCount < 256; ++i )
	{
		int index = piece->bonds.data[i];
		const lpBond* bond = w->bonds.data + index;
		census->neighbors[census->neighborCount] = bond->a == job->piece ? bond->b : bond->a;
		census->neighborKind[census->neighborCount++] = lpBondKindOf( census, w, index );
	}
}

// One pair lpTryBond tried
static void lpWeldCensusPair( void* context, const lpWorld* w, const lpBondTry* tried )
{
	lpWeldCensus* census = context;
	bool inStep = tried->parent >= 0;
	lpWeldTally* t = census->at + ( inStep ? 1 : 0 );
	const lpShape* sa = w->pieces.data[tried->a].shape;
	const lpShape* sb = w->pieces.data[tried->b].shape;
	uint8_t kind = 0;
	t->tried += 1;
	if ( tried->byFace )
	{
		t->byFace += 1;
		t->faceKinds[lpFaceKindOf( sa, sb, tried->tolerance, tried->contact )] += 1;
	}
	else
	{
		// The weld test again, for what decided it and what it cost, and what it decided by true distance
		if ( inStep && census->tick != w->tick )
		{
			lpWeldCensus_Finish( census );
			census->tick = w->tick;
		}
		t->examined += 1;
		uint64_t t0 = lpGetTicks();
		uint64_t clipTicks = t->stats.clipTicks;
		bool welds = lpShape_NearlyOverlapExact( sa, sb, LP_WELD_MARGIN_GRID, census->work, &t->stats, NULL );
		uint64_t t1 = lpGetTicks();
		t->ticks += t1 - t0;
		if ( inStep )
		{
			census->stepTicks += t1 - t0;
			census->stepClipTicks += t->stats.clipTicks - clipTicks;
		}
		t->disagreed += welds != ( tried->bond >= 0 ) ? 1 : 0;

		// The true distance by GJK, in both orders: the larger
		bool fits = sa->vertexCount <= LP_PHYS_MAX_POINTS && sb->vertexCount <= LP_PHYS_MAX_POINTS;
		float forth = fits ? lpPhys_HullDistance( sa->vertices, sa->vertexCount, sb->vertices, sb->vertexCount ) : 0.0f;
		float back = fits ? lpPhys_HullDistance( sb->vertices, sb->vertexCount, sa->vertices, sa->vertexCount ) : 0.0f;
		float distance = forth > back ? forth : back;
		t->gjkTwoAnswers += lpAbsFloat( forth - back ) > 1e-4f ? 1 : 0;
		static const float edges[LP_WELD_BINS - 1] = { 1e-4f, 1e-3f, 1e-2f, 0.03f, 0.035f, 0.0425f, 0.06f };
		int bin = 0;
		while ( bin < LP_WELD_BINS - 1 && distance >= edges[bin] )
		{
			bin += 1;
		}
		kind = bin > 0 ? 2 : 1;
		if ( welds )
		{
			lpWeldPair pair = { w->tick, tried->a, tried->b, distance };
			t->welds += 1;
			t->bins[bin] += 1;
			if ( t->welds == 1 || distance > t->farthest.distance )
			{
				t->farthest = pair;
			}
		}
		else if ( fits && distance < lp_weldMargin - 1e-4f )
		{
			t->missed += 1;
			if ( t->missed == 1 )
			{
				t->firstMissed = (lpWeldPair){ w->tick, tried->a, tried->b, distance };
			}
		}
		if ( inStep && bin > 0 && welds )
		{
			// By how the parent held this neighbour
			uint8_t held = 0;
			LP_ASSERT( tried->parent == census->parent );
			for ( int n = 0; n < census->neighborCount; ++n )
			{
				held = census->neighbors[n] == tried->b ? census->neighborKind[n] : held;
			}
			int reach = bin - 1 < 3 ? bin - 1 : 3;
			t->gaps[held][reach] += 1;
		}
	}
	if ( tried->bond >= 0 )
	{
		lpBondMade none = { 0, 0 };
		while ( census->made.count <= tried->bond )
		{
			lpArray_Push( census->made, none );
		}
		census->made.data[tried->bond] = (lpBondMade){ w->bonds.data[tried->bond].generation, kind };
	}
}

lpWeldCensus* lpWeldCensus_Create( lpWorld* world )
{
	lpWeldCensus* census = calloc( 1, sizeof( lpWeldCensus ) );
	census->world = world;
	census->work = malloc( sizeof( lpWeldWork ) );
	census->parent = -1;
	census->nextHook = world->fractureHook;
	census->nextContext = world->fractureHookContext;
	lpWorld_SetFractureHook( world, lpWeldCensusJob, census );
	lpWorld_SetBondHook( world, lpWeldCensusPair, census );
	return census;
}

void lpWeldCensus_Destroy( lpWeldCensus* census )
{
	if ( census == NULL )
	{
		return;
	}
	lpArray_Free( census->made );
	free( census->work );
	free( census );
}
