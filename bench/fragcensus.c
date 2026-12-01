// SPDX-License-Identifier: MIT
// --frag-census path: every cell every fracture job makes, a line each (tools/frag-census.py reads it): the job's tick,
// material, pattern and impact; the cell's fate, volume, longest chord, thinnest width and distance from the impact.
// Through the fracture hook (world.h), so it cannot change the simulation.
#include "fragcensus.h"

#include "fracture.h"
#include "world.h"

#include <float.h>
#include <stdlib.h>

struct lpFragCensus
{
	FILE* out;
	lpWorld* world;
	lpFractureHook* nextHook;
	void* nextContext;
	int jobs;
};

static void lpFragCensusJob( void* context, const lpFractureJob* job )
{
	lpFragCensus* c = context;
	if ( c->nextHook != NULL )
	{
		c->nextHook( c->nextContext, job );
	}
	int index = c->jobs++;
	int64_t tick = c->world->tick;
	for ( int i = 0; i < job->cellCount; ++i )
	{
		const lpShape* s = job->cells[i];
		float chord = 0.0f;
		for ( int a = 0; a < s->vertexCount; ++a )
		{
			for ( int b = a + 1; b < s->vertexCount; ++b )
			{
				chord = lpMaxFloat( chord, lpDistance( s->vertices[a], s->vertices[b] ) );
			}
		}
		float width = FLT_MAX;
		for ( int f = 0; f < s->faceCount; ++f )
		{
			lpVec3 n = s->faces[f].plane.normal;
			float lo = FLT_MAX, hi = -FLT_MAX;
			for ( int a = 0; a < s->vertexCount; ++a )
			{
				float d = lpDot( n, s->vertices[a] );
				lo = lpMinFloat( lo, d );
				hi = lpMaxFloat( hi, d );
			}
			width = lpMinFloat( width, hi - lo );
		}
		fprintf( c->out, "%d %lld %d %d %d %d %d %.4g %.4g %.4g %.4g %.4g %.4g %.4g %d %d\n", index, (long long)tick,
				 (int)job->input.interiorMaterial, (int)job->input.pattern, (int)job->input.snap, job->input.cutCount,
				 (int)job->cellClass[i], (double)s->volume, (double)chord, (double)width,
				 (double)lpDistance( s->centroid, job->localImpact ), (double)job->input.radius,
				 (double)job->input.fragmentSize, (double)job->impact.energy, job->cellCount, s->faceCount );
	}
	if ( job->cellCount == 0 )
	{
		fprintf( c->out, "%d %lld %d %d %d %d -1 0 0 0 0 %.4g %.4g %.4g 0 0\n", index, (long long)tick,
				 (int)job->input.interiorMaterial, (int)job->input.pattern, (int)job->input.snap, job->input.cutCount,
				 (double)job->input.radius, (double)job->input.fragmentSize, (double)job->impact.energy );
	}
}

lpFragCensus* lpFragCensus_Begin( const char* path, lpWorld* world )
{
	FILE* out = fopen( path, "w" );
	if ( out == NULL )
	{
		printf( "cannot write %s\n", path );
		return NULL;
	}
	lpFragCensus* c = calloc( 1, sizeof( lpFragCensus ) );
	c->out = out;
	c->world = world;
	fprintf( out, "job tick material pattern snap cuts class volume chord width dist radius fragment energy cells faces\n" );
	c->nextHook = world->fractureHook;
	c->nextContext = world->fractureHookContext;
	lpWorld_SetFractureHook( world, lpFragCensusJob, c );
	return c;
}

void lpFragCensus_End( lpFragCensus* c, lpWorld* world )
{
	if ( c == NULL )
	{
		return;
	}
	lpWorld_SetFractureHook( world, c->nextHook, c->nextContext );
	fclose( c->out );
	free( c );
}
