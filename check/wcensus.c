// SPDX-License-Identifier: MIT

#include "wcensus.h"

#include "phys_extra.h"

#include <stdarg.h>
#include <stdio.h>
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

int lpWeldCensus_Violations( const lpWeldCensus* census )
{
	return (int)( census->at[0].missed + census->at[1].missed + census->at[0].disagreed + census->at[1].disagreed );
}

int lpWeldCensus_Json( lpWeldCensus* census, bool times, char* out, int capacity )
{
	lpCheckText text = { out, capacity, 0 };
	if ( times )
	{
		lpWeldCensus_Finish( census );
		const lpWeldTally* c = census->at;
		const lpWeldTally* step = census->at + 1;
		lpCheckText_Append( &text,
							"\"creationMs\": %.4f, \"stepMs\": %.4f, \"stepClipMs\": %.4f, \"worstStepMs\": %.4f, "
							"\"worstStepClipMs\": %.4f, \"worstStepTick\": %llu",
							lpTicksToMilliseconds( c->ticks ), lpTicksToMilliseconds( step->ticks ),
							lpTicksToMilliseconds( step->stats.clipTicks ), lpTicksToMilliseconds( step->worstTicks ),
							lpTicksToMilliseconds( step->worstClipTicks ), (unsigned long long)step->worstTick );
		return text.length;
	}
	for ( int c = 0; c < 2; ++c )
	{
		const lpWeldTally* tally = census->at + c;
		const lpWeldStats* stats = &tally->stats;
		const int64_t* k = tally->faceKinds;
		lpCheckText_Append( &text,
							"%s\"%s\": {\"tried\": %lld, \"byFace\": %lld, "
							"\"faceKinds\": [%lld, %lld, %lld, %lld, %lld], \"examined\": %lld, \"welds\": %lld, "
							"\"missed\": %lld, \"gjkTwoAnswers\": %lld, \"bins\": [",
							c == 0 ? "" : ", ", c == 0 ? "creation" : "step", (long long)tally->tried,
							(long long)tally->byFace,
							(long long)k[lp_faceExact], (long long)k[lp_faceUnit], (long long)k[lp_faceApart],
							(long long)k[lp_faceTurned], (long long)k[lp_faceTilted], (long long)tally->examined,
							(long long)tally->welds, (long long)tally->missed, (long long)tally->gjkTwoAnswers );
		for ( int b = 0; b < LP_WELD_BINS; ++b )
		{
			lpCheckText_Append( &text, "%s%lld", b == 0 ? "" : ", ", (long long)tally->bins[b] );
		}
		lpCheckText_Append( &text,
							"], \"farthest\": %.5f, \"checkedYes\": %lld, \"checkedNo\": %lld, \"clippedYes\": %lld, "
							"\"clippedNo\": %lld, \"notAsked\": %lld, \"clipPlanes\": %lld, \"gaps\": [",
							tally->welds > 0 ? (double)tally->farthest.distance : 0.0,
							(long long)stats->directions[lp_weldCheckedYes],
							(long long)stats->directions[lp_weldCheckedNo],
							(long long)stats->directions[lp_weldClippedYes],
							(long long)stats->directions[lp_weldClippedNo],
							(long long)stats->directions[lp_weldNotAsked],
							(long long)stats->clips );
		for ( int p = 0; p < 3; ++p )
		{
			const int64_t* g = tally->gaps[p];
			lpCheckText_Append( &text, "%s[%lld, %lld, %lld, %lld]", p == 0 ? "" : ", ", (long long)g[0],
								(long long)g[1], (long long)g[2], (long long)g[3] );
		}
		lpCheckText_Append( &text, "]}" );
	}
	return text.length;
}

void lpWeldCensus_Print( lpWeldCensus* census )
{
	static char text[8192];
	printf( "        weld census (faceKinds: the shared faces on exactly opposite planes, antiparallel a grid unit "
			"apart, farther apart, tilted by under 1e-6 rad, by more; bins: the welds by true distance to 0.1 mm, 1 mm, "
			"1 cm, 3 cm, 3.5 cm, 4.25 cm, 6 cm, farther; farthest: m;\n        checkedYes/No: a vertex inside every "
			"grown plane / a grown plane with nothing inside; clippedYes/No: kept a volume or not; gaps: welds in the "
			"step across more than 0.1 mm, by how the parent held that neighbour (by a face, welded where they touch, "
			"welded across more than 0.1 mm) to 1 mm, 1 cm, 3 cm, farther; stepMs: the check and its clips, stepClipMs "
			"the clips)\n" );
	lpWeldCensus_Json( census, false, text, (int)sizeof( text ) );
	lpCheckText_Print( text );
	lpWeldCensus_Json( census, true, text, (int)sizeof( text ) );
	lpCheckText_Print( text );
	for ( int c = 0; c < 2; ++c )
	{
		const lpWeldPair* farthest = &census->at[c].farthest;
		if ( census->at[c].welds > 0 )
		{
			printf( "        the farthest weld %s: %.2f cm (tick %llu, pieces %d and %d)\n",
					c == 0 ? "at creation" : "in the step",
					100.0 * (double)farthest->distance, (unsigned long long)farthest->tick, farthest->a, farthest->b );
		}
		const lpWeldPair* missed = &census->at[c].firstMissed;
		if ( census->at[c].missed > 0 )
		{
			printf( "        WITHIN THE MARGIN AND REFUSED: the first %.3f cm apart, tick %llu, pieces %d and %d\n",
					100.0 * (double)missed->distance, (unsigned long long)missed->tick, missed->a, missed->b );
		}
	}
}

void lpCheckText_Append( lpCheckText* text, const char* format, ... )
{
	va_list args;
	va_start( args, format );
	int room = text->size - text->length;
	char* end = text->data != NULL && room > 0 ? text->data + text->length : NULL;
	int n = vsnprintf( end, room > 0 ? (size_t)room : 0, format, args );
	va_end( args );
	text->length += n > 0 ? n : 0;
}

void lpCheckText_Print( const char* members )
{
	int column = 0;
	printf( "        " );
	for ( const char* c = members; *c != 0; ++c )
	{
		if ( c[0] == ',' && c[1] == ' ' && c[2] == '"' && column > 90 ) // between members, never inside an array
		{
			printf( ",\n        " );
			column = 0;
			c += 1;
			continue;
		}
		putchar( *c );
		column += 1;
	}
	printf( "\n" );
}

static bool lpBondGeometryFails( lpWeldWork* work, const char* message, int bond, int a, int b )
{
	lpFree( work );
	fprintf( stderr, "lpWorld_ValidateBondGeometry: bond %d joins pieces %d and %d, %s\n", bond, a, b, message );
	return false;
}

bool lpWorld_ValidateBondGeometry( const lpWorld* w )
{
	lpWeldWork* work = NULL;
	for ( int i = 0; i < w->bonds.count; ++i )
	{
		const lpBond* bond = w->bonds.data + i;
		if ( bond->alive == false )
		{
			continue;
		}
		// One bond a pair: a second bond would count its patch twice (twice the strength and the stiffness; and each
		// cell of a later fracture bonded to the neighbour once per bond)
		const lpPiece* pa = w->pieces.data + bond->a;
		for ( int k = 0; k < pa->bonds.count; ++k )
		{
			const lpBond* other = w->bonds.data + pa->bonds.data[k];
			if ( pa->bonds.data[k] > i && other->alive && other->a == bond->a && other->b == bond->b )
			{
				return lpBondGeometryFails( work, "which have a bond already", pa->bonds.data[k], bond->a, bond->b );
			}
		}
		// lpTryBond's question for a weld, with half a centimetre to spare. A bond by a shared face passes it too: its
		// faces are within 2 mm of each other where they overlap.
		const lpShape* a = w->pieces.data[bond->a].shape;
		const lpShape* b = w->pieces.data[bond->b].shape;
		work = work == NULL ? lpAlloc( sizeof( lpWeldWork ) ) : work;
		if ( lpShape_NearlyOverlapExact( a, b, LP_WELD_CHECK_GRID, work, NULL, NULL ) == false )
		{
			return lpBondGeometryFails( work, "that do not touch", i, bond->a, bond->b );
		}
	}
	lpFree( work );
	return true;
}
