// SPDX-License-Identifier: MIT

#include "welds.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

lpWeldCensus* lpBenchWelds_Begin( lpWorld* world )
{
	return lpWeldCensus_Create( world );
}

int lpBenchWelds_Violations( const lpWeldCensus* census )
{
	return (int)( census->at[0].missed + census->at[1].missed + census->at[0].disagreed + census->at[1].disagreed );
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
