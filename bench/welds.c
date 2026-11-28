// SPDX-License-Identifier: MIT

#include "welds.h"

#include "phys_extra.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

// The kind of a shared-face bond by the exact planes of its two faces: the face of a that the contact's normal is
// (the one with the largest patch), and of b's faces that the float test pairs with it (opposite within its angle, and
// within its tolerance at the patch: measured here at the contact's centroid) the most opposite one.
static int FaceKind( const lpShape* a, const lpShape* b, float tolerance, const lpContact* contact )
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

lpWeldCensus* lpBenchWelds_Begin( lpWorld* world )
{
	lpWeldCensus* census = calloc( 1, sizeof( lpWeldCensus ) );
	census->distance = lpPhys_HullDistance;
	census->faceKind = FaceKind;
	lpWorld_SetWeldCensus( world, census );
	return census;
}

int lpBenchWelds_Violations( const lpWeldCensus* census )
{
	return (int)( census->at[0].missed + census->at[1].missed );
}

static void PrintTally( const lpWeldTally* t, const char* when, bool inStep )
{
	const lpWeldStats* s = &t->stats;
	printf( "        welds %s: %lld pairs tried, %lld by a shared face, %lld examined: %lld welded\n", when, (long long)t->tried,
			(long long)t->byFace, (long long)t->examined, (long long)t->welds );
	if ( t->byFace > 0 )
	{
		const int64_t* k = t->faceKinds;
		printf( "          the shared faces by their exact planes: %lld on exactly opposite planes; %lld not (antiparallel a grid "
				"unit apart %lld, farther apart %lld; tilted by under 1e-6 rad %lld, by more %lld)\n",
				(long long)k[lp_faceExact], (long long)( t->byFace - k[lp_faceExact] ), (long long)k[lp_faceUnit],
				(long long)k[lp_faceApart], (long long)k[lp_faceTurned], (long long)k[lp_faceTilted] );
	}
	if ( t->examined == 0 )
	{
		return;
	}
	printf( "          by true distance (to 0.1 mm, 1 mm, 1 cm, 3 cm, 3.5 cm, 4.25 cm, 6 cm, farther):" );
	for ( int b = 0; b < LP_WELD_BINS; ++b )
	{
		printf( " %lld", (long long)t->bins[b] );
	}
	if ( t->welds > 0 )
	{
		const lpWeldPair* p = &t->farthest;
		printf( "; farthest %.2f cm (tick %llu, pieces %d and %d)", 100.0 * (double)p->distance, (unsigned long long)p->tick, p->a,
				p->b );
	}
	printf( "\n          by direction: %lld a vertex inside every grown plane, %lld a grown plane with nothing inside, %lld "
			"clipped (%lld kept a volume, %lld did not; %lld planes), %lld not asked\n",
			(long long)s->directions[lp_weldCheckedYes], (long long)s->directions[lp_weldCheckedNo],
			(long long)( s->directions[lp_weldClippedYes] + s->directions[lp_weldClippedNo] ), (long long)s->directions[lp_weldClippedYes],
			(long long)s->directions[lp_weldClippedNo], (long long)s->clips, (long long)s->directions[lp_weldNotAsked] );
	double clipMs = lpTicksToMilliseconds( s->clipTicks );
	double ms = lpTicksToMilliseconds( t->ticks );
	printf( "          time: %.3f ms (the check %.3f, the clips %.3f)", ms, ms - clipMs, clipMs );
	if ( inStep )
	{
		printf( "; worst step: %.3f ms at tick %llu (clips up to %.3f)", lpTicksToMilliseconds( t->worstTicks ),
				(unsigned long long)t->worstTick, lpTicksToMilliseconds( t->worstClipTicks ) );
	}
	printf( "\n" );
	if ( inStep )
	{
		static const char* parents[3] = { "bonded by a face", "welded where they touch", "welded across more than 0.1 mm" };
		printf( "          welds across more than 0.1 mm, by how the parent held that neighbour (to 1 mm, 1 cm, 3 cm, farther):" );
		for ( int p = 0; p < 3; ++p )
		{
			const int64_t* g = t->gaps[p];
			printf( "%s %s %lld (%lld, %lld, %lld, %lld)", p == 0 ? "" : ";", parents[p], (long long)( g[0] + g[1] + g[2] + g[3] ),
					(long long)g[0], (long long)g[1], (long long)g[2], (long long)g[3] );
		}
		printf( "\n" );
	}
	if ( t->gjkTwoAnswers > 0 )
	{
		printf( "          GJK gave two distances more than 0.1 mm apart for %lld pairs, by which shape came first (the larger "
				"is taken)\n",
				(long long)t->gjkTwoAnswers );
	}
	if ( t->missed > 0 )
	{
		const lpWeldPair* p = &t->firstMissed;
		printf( "          WITHIN THE MARGIN AND REFUSED: %lld (the first %.3f cm apart, tick %llu, pieces %d and %d)\n",
				(long long)t->missed, 100.0 * (double)p->distance, (unsigned long long)p->tick, p->a, p->b );
	}
}

void lpBenchWelds_Print( lpWeldCensus* census )
{
	lpWeldCensus_Finish( census );
	PrintTally( census->at, "when objects are made", false );
	PrintTally( census->at + 1, "in the step", true );
}

static int Put( char* out, int capacity, int at, const char* format, ... )
{
	if ( at >= capacity )
	{
		return at;
	}
	va_list args;
	va_start( args, format );
	int n = vsnprintf( out + at, (size_t)( capacity - at ), format, args );
	va_end( args );
	return n > 0 ? at + n : at;
}

int lpBenchWelds_Counts( const lpWeldCensus* census, char* out, int capacity )
{
	int at = 0;
	for ( int c = 0; c < 2; ++c )
	{
		const lpWeldTally* t = census->at + c;
		const lpWeldStats* s = &t->stats;
		at = Put( out, capacity, at,
				  "%s\"%s\": {\"tried\": %lld, \"byFace\": %lld, \"faceKinds\": [%lld, %lld, %lld, %lld, %lld], \"examined\": %lld, "
				  "\"welds\": %lld, \"missed\": %lld, \"gjkTwoAnswers\": %lld, \"bins\": [",
				  c == 0 ? "" : ", ", c == 0 ? "creation" : "step", (long long)t->tried, (long long)t->byFace,
				  (long long)t->faceKinds[lp_faceExact], (long long)t->faceKinds[lp_faceUnit], (long long)t->faceKinds[lp_faceApart],
				  (long long)t->faceKinds[lp_faceTurned], (long long)t->faceKinds[lp_faceTilted], (long long)t->examined,
				  (long long)t->welds, (long long)t->missed, (long long)t->gjkTwoAnswers );
		for ( int b = 0; b < LP_WELD_BINS; ++b )
		{
			at = Put( out, capacity, at, "%s%lld", b == 0 ? "" : ", ", (long long)t->bins[b] );
		}
		at = Put( out, capacity, at,
				  "], \"farthest\": %.5f, \"checkedYes\": %lld, \"checkedNo\": %lld, \"clippedYes\": %lld, \"clippedNo\": %lld, "
				  "\"notAsked\": %lld, \"clipPlanes\": %lld, \"gaps\": [",
				  t->welds > 0 ? (double)t->farthest.distance : 0.0, (long long)s->directions[lp_weldCheckedYes],
				  (long long)s->directions[lp_weldCheckedNo], (long long)s->directions[lp_weldClippedYes],
				  (long long)s->directions[lp_weldClippedNo], (long long)s->directions[lp_weldNotAsked], (long long)s->clips );
		for ( int p = 0; p < 3; ++p )
		{
			const int64_t* g = t->gaps[p];
			at = Put( out, capacity, at, "%s[%lld, %lld, %lld, %lld]", p == 0 ? "" : ", ", (long long)g[0], (long long)g[1],
					  (long long)g[2], (long long)g[3] );
		}
		at = Put( out, capacity, at, "]}" );
	}
	return at;
}

int lpBenchWelds_Times( lpWeldCensus* census, char* out, int capacity )
{
	lpWeldCensus_Finish( census );
	const lpWeldTally* c = census->at;
	const lpWeldTally* t = census->at + 1;
	return Put( out, capacity, 0,
				"\"creationMs\": %.4f, \"stepMs\": %.4f, \"stepClipMs\": %.4f, \"worstStepMs\": %.4f, \"worstStepClipMs\": %.4f, "
				"\"worstStepTick\": %llu",
				lpTicksToMilliseconds( c->ticks ), lpTicksToMilliseconds( t->ticks ), lpTicksToMilliseconds( t->stats.clipTicks ),
				lpTicksToMilliseconds( t->worstTicks ), lpTicksToMilliseconds( t->worstClipTicks ),
				(unsigned long long)t->worstTick );
}
