// SPDX-License-Identifier: MIT

#include "welds.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

lpWeldCensus* lpBenchWelds_Begin( lpWorld* world )
{
	lpWeldCensus* census = calloc( 1, sizeof( lpWeldCensus ) );
	census->distance = lpPhys_HullDistance;
	lpWorld_SetWeldCensus( world, census );
	return census;
}

int lpBenchWelds_Violations( const lpWeldCensus* census )
{
	return (int)( census->at[0].missed + census->at[1].missed );
}

static const char* s_setNames[lp_weldSetCount] = { "float test", "exact test", "new with the exact test", "lost with it" };
static const char* s_setKeys[lp_weldSetCount] = { "float", "exact", "new", "lost" };

static void PrintTally( const lpWeldTally* t, const char* when, bool inStep )
{
	const lpWeldStats* s = &t->stats;
	printf( "        welds %s: %lld pairs tried, %lld by a shared face, %lld examined (%lld with a float piece): the float test "
			"welds %lld (%lld by GJK alone), the exact test %lld: same %lld, new %lld, lost %lld\n",
			when, (long long)t->tried, (long long)t->byFace, (long long)t->examined, (long long)t->floatPairs,
			(long long)t->sets[lp_weldsFloat], (long long)t->byGjk, (long long)t->sets[lp_weldsExact], (long long)t->same,
			(long long)t->sets[lp_weldsOnlyExact], (long long)t->sets[lp_weldsOnlyFloat] );
	if ( t->examined == 0 )
	{
		return;
	}
	printf( "          by true distance (to 0.1 mm, 1 mm, 1 cm, 3 cm, 3.5 cm, 4.25 cm, 6 cm, farther):\n" );
	for ( int k = 0; k < lp_weldSetCount; ++k )
	{
		printf( "            %-24s", s_setNames[k] );
		for ( int b = 0; b < LP_WELD_BINS; ++b )
		{
			printf( " %6lld", (long long)t->bins[k][b] );
		}
		if ( t->sets[k] > 0 )
		{
			const lpWeldPair* p = t->farthest + k;
			printf( "   farthest %.2f cm (tick %llu, pieces %d and %d)", 100.0 * (double)p->distance, (unsigned long long)p->tick, p->a,
					p->b );
		}
		printf( "\n" );
	}
	printf( "          the exact test, by direction: %lld a vertex inside every grown plane, %lld a grown plane with nothing "
			"inside, %lld clipped (%lld kept a volume, %lld did not; %lld planes), %lld not asked\n",
			(long long)s->directions[lp_weldCheckedYes], (long long)s->directions[lp_weldCheckedNo],
			(long long)( s->directions[lp_weldClippedYes] + s->directions[lp_weldClippedNo] ), (long long)s->directions[lp_weldClippedYes],
			(long long)s->directions[lp_weldClippedNo], (long long)s->clips, (long long)s->directions[lp_weldNotAsked] );
	double clipMs = lpTicksToMilliseconds( s->clipTicks );
	double exactMs = lpTicksToMilliseconds( t->exactTicks );
	printf( "          time: float test %.3f ms, exact test %.3f ms (its check %.3f, its clips %.3f)",
			lpTicksToMilliseconds( t->floatTicks ), exactMs, exactMs - clipMs, clipMs );
	if ( inStep )
	{
		printf( "; worst step: float %.3f ms, exact %.3f ms at tick %llu (clips up to %.3f)",
				lpTicksToMilliseconds( t->worstFloatTicks ), lpTicksToMilliseconds( t->worstExactTicks ),
				(unsigned long long)t->worstTick, lpTicksToMilliseconds( t->worstClipTicks ) );
	}
	printf( "\n" );
	if ( inStep )
	{
		for ( int k = 0; k < 2; ++k )
		{
			static const char* parents[3] = { "bonded by a face", "welded where they touch", "welded across more than 0.1 mm" };
			printf( "          welds across more than 0.1 mm, %s, by how the parent held that neighbour (to 1 mm, 1 cm, 3 cm, "
					"farther):",
					s_setNames[k] );
			for ( int p = 0; p < 3; ++p )
			{
				const int64_t* g = t->gaps[k][p];
				printf( "%s %s %lld (%lld, %lld, %lld, %lld)", p == 0 ? "" : ";", parents[p], (long long)( g[0] + g[1] + g[2] + g[3] ),
						(long long)g[0], (long long)g[1], (long long)g[2], (long long)g[3] );
			}
			printf( "\n" );
		}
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
		printf( "          WITHIN THE MARGIN AND REFUSED by the exact test: %lld (the first %.3f cm apart, tick %llu, pieces %d "
				"and %d)\n",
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
				  "%s\"%s\": {\"tried\": %lld, \"byFace\": %lld, \"examined\": %lld, \"floatPairs\": %lld, \"byGjk\": %lld, "
				  "\"same\": %lld, \"missed\": %lld, \"gjkTwoAnswers\": %lld",
				  c == 0 ? "" : ", ", c == 0 ? "creation" : "step", (long long)t->tried, (long long)t->byFace, (long long)t->examined,
				  (long long)t->floatPairs, (long long)t->byGjk, (long long)t->same, (long long)t->missed, (long long)t->gjkTwoAnswers );
		for ( int k = 0; k < lp_weldSetCount; ++k )
		{
			at = Put( out, capacity, at, ", \"%s\": %lld, \"%sBins\": [", s_setKeys[k], (long long)t->sets[k], s_setKeys[k] );
			for ( int b = 0; b < LP_WELD_BINS; ++b )
			{
				at = Put( out, capacity, at, "%s%lld", b == 0 ? "" : ", ", (long long)t->bins[k][b] );
			}
			at = Put( out, capacity, at, "], \"%sFarthest\": %.5f", s_setKeys[k], t->sets[k] > 0 ? (double)t->farthest[k].distance : 0.0 );
		}
		at = Put( out, capacity, at,
				  ", \"checkedYes\": %lld, \"checkedNo\": %lld, \"clippedYes\": %lld, \"clippedNo\": %lld, \"notAsked\": %lld, "
				  "\"clipPlanes\": %lld, \"gaps\": [",
				  (long long)s->directions[lp_weldCheckedYes], (long long)s->directions[lp_weldCheckedNo],
				  (long long)s->directions[lp_weldClippedYes], (long long)s->directions[lp_weldClippedNo],
				  (long long)s->directions[lp_weldNotAsked], (long long)s->clips );
		for ( int k = 0; k < 2; ++k )
		{
			for ( int p = 0; p < 3; ++p )
			{
				const int64_t* g = t->gaps[k][p];
				at = Put( out, capacity, at, "%s[%lld, %lld, %lld, %lld]", k + p == 0 ? "" : ", ", (long long)g[0], (long long)g[1],
						  (long long)g[2], (long long)g[3] );
			}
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
				"\"creationFloatMs\": %.4f, \"creationExactMs\": %.4f, \"stepFloatMs\": %.4f, \"stepExactMs\": %.4f, \"stepClipMs\": %.4f, "
				"\"worstStepFloatMs\": %.4f, \"worstStepExactMs\": %.4f, \"worstStepClipMs\": %.4f, \"worstStepTick\": %llu",
				lpTicksToMilliseconds( c->floatTicks ), lpTicksToMilliseconds( c->exactTicks ), lpTicksToMilliseconds( t->floatTicks ),
				lpTicksToMilliseconds( t->exactTicks ), lpTicksToMilliseconds( t->stats.clipTicks ),
				lpTicksToMilliseconds( t->worstFloatTicks ), lpTicksToMilliseconds( t->worstExactTicks ),
				lpTicksToMilliseconds( t->worstClipTicks ), (unsigned long long)t->worstTick );
}
