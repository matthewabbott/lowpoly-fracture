// SPDX-License-Identifier: MIT

#include "fcheck.h"

#include "world.h"
#include "whull.h"
#include "xmerge.h"
#include "xpoly.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

// ---- snapshots ----

typedef struct lpWriter
{
	uint8_t data[LP_JOB_SNAPSHOT_MAX];
	int size;
} lpWriter;

static void lpPutU8( lpWriter* w, uint32_t v )
{
	if ( w->size < LP_JOB_SNAPSHOT_MAX )
	{
		w->data[w->size] = (uint8_t)v;
	}
	w->size += 1;
}

static void lpPutU16( lpWriter* w, uint32_t v )
{
	lpPutU8( w, v & 0xFFu );
	lpPutU8( w, ( v >> 8 ) & 0xFFu );
}

static void lpPutU32( lpWriter* w, uint32_t v )
{
	for ( int k = 0; k < 4; ++k )
	{
		lpPutU8( w, ( v >> ( 8 * k ) ) & 0xFFu );
	}
}

static void lpPutU64( lpWriter* w, uint64_t v )
{
	lpPutU32( w, (uint32_t)( v & 0xFFFFFFFFu ) );
	lpPutU32( w, (uint32_t)( v >> 32 ) );
}

static uint32_t lpBitsOf( float x )
{
	uint32_t u;
	memcpy( &u, &x, 4 );
	return u;
}

static void lpPutF32( lpWriter* w, float x )
{
	lpPutU32( w, lpBitsOf( x ) );
}

static void lpPutVec3( lpWriter* w, lpVec3 v )
{
	lpPutF32( w, v.x );
	lpPutF32( w, v.y );
	lpPutF32( w, v.z );
}

static uint64_t lpChecksum( const uint8_t* data, int size )
{
	return lpMix64( lpHashBytes( LP_HASH_INIT, data, (size_t)size ) );
}

// The job's fields a snapshot holds before its polyhedron, in their order, and what a read takes: an int in [lo, hi], a
// float or each of a vector's within +-hi (m for coordinates and lengths)
typedef enum lpSnapKind
{
	lp_snapInt,
	lp_snapByte,
	lp_snapBool,
	lp_snapU64,
	lp_snapF32,
	lp_snapVec3,
} lpSnapKind;

typedef struct lpSnapField
{
	int offset;
	lpSnapKind kind;
	double lo, hi;
} lpSnapField;

#define LP_SNAP_FAR 1e4

static const lpSnapField lp_snapFields[] = {
	{ (int)offsetof( lpFractureJob, piece ), lp_snapInt, -1, INT32_MAX },
	{ (int)offsetof( lpFractureJob, localImpact ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, center ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, impact.point ), lp_snapVec3, 0, 1e7 },
	{ (int)offsetof( lpFractureJob, impact.direction ), lp_snapVec3, 0, 1e3 },
	{ (int)offsetof( lpFractureJob, impact.radius ), lp_snapF32, 0, 1e7 },
	{ (int)offsetof( lpFractureJob, impact.energy ), lp_snapF32, 0, 1e30 },
	{ (int)offsetof( lpFractureJob, impact.impulse ), lp_snapF32, 0, 1e30 },
	{ (int)offsetof( lpFractureJob, impact.explosion ), lp_snapBool, 0, 1 },
	{ (int)offsetof( lpFractureJob, particleVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, ghostVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, lightVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, mergeSlack ), lp_snapF32, 0, 100 },
	{ (int)offsetof( lpFractureJob, chipSplits ), lp_snapInt, 0, 64 },
	{ (int)offsetof( lpFractureJob, input.impact ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.radius ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.fragmentSize ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.plateSize ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.maxCells ), lp_snapInt, 0, 1 << 20 },
	{ (int)offsetof( lpFractureJob, input.absorbVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, input.pattern ), lp_snapInt, lp_breakImpact, lp_breakMasonry },
	{ (int)offsetof( lpFractureJob, input.axis ), lp_snapVec3, 0, 2 },
	{ (int)offsetof( lpFractureJob, input.stretch ), lp_snapF32, 0, 1e3 },
	{ (int)offsetof( lpFractureJob, input.interiorMaterial ), lp_snapByte, 0, lp_materialCount - 1 },
	{ (int)offsetof( lpFractureJob, input.seed ), lp_snapU64, 0, 0 },
	{ (int)offsetof( lpFractureJob, input.snap ), lp_snapBool, 0, 1 },
	{ (int)offsetof( lpFractureJob, input.courseHeight ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.brickLength ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.gridOrigin ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.gridImpact ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.outerRadius ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.planSeed ), lp_snapU64, 0, 0 },
};

int lpFractureJob_Write( const lpFractureJob* job, uint8_t* bytes, int capacity )
{
	lpWriter* w = lpAlloc( sizeof( lpWriter ) );
	w->size = 0;
	lpPutU8( w, 'L' );
	lpPutU8( w, 'P' );
	lpPutU8( w, 'F' );
	lpPutU8( w, 'J' );
	lpPutU32( w, LP_JOB_SNAPSHOT_VERSION );
	for ( int k = 0; k < (int)( sizeof( lp_snapFields ) / sizeof( lp_snapFields[0] ) ); ++k )
	{
		const char* place = (const char*)job + lp_snapFields[k].offset;
		switch ( lp_snapFields[k].kind )
		{
			case lp_snapInt:
				lpPutU32( w, (uint32_t)*(const int*)place );
				break;
			case lp_snapByte:
				lpPutU8( w, *(const uint8_t*)place );
				break;
			case lp_snapBool:
				lpPutU8( w, *(const bool*)place ? 1u : 0u );
				break;
			case lp_snapU64:
				lpPutU64( w, *(const uint64_t*)place );
				break;
			case lp_snapF32:
				lpPutF32( w, *(const float*)place );
				break;
			case lp_snapVec3:
				lpPutVec3( w, *(const lpVec3*)place );
				break;
		}
	}

	const lpPoly* poly = &job->poly;
	lpPutU32( w, (uint32_t)poly->vertexCount );
	lpPutU32( w, (uint32_t)poly->faceCount );
	lpPutU32( w, (uint32_t)poly->indexCount );
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		lpPutVec3( w, poly->vertices[i] );
	}
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpFace* face = poly->faces + f;
		lpPutVec3( w, face->plane.normal );
		lpPutF32( w, face->plane.offset );
		lpPutU16( w, face->first );
		lpPutU8( w, face->count );
		lpPutU8( w, face->material );
		lpPutU32( w, (uint32_t)face->tag );
	}
	for ( int i = 0; i < poly->indexCount; ++i )
	{
		lpPutU8( w, poly->indices[i] );
	}

	// The exact form: the snapped axis, then a plane per face and a triple per vertex
	for ( int k = 0; k < 3; ++k )
	{
		lpPutU8( w, (uint8_t)job->grain[k] );
	}
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		for ( int k = 0; k < 3; ++k )
		{
			lpPutU32( w, (uint32_t)job->planes[f].n[k] );
		}
		lpPutU64( w, (uint64_t)job->planes[f].d );
	}
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			lpPutU8( w, job->triples[i][k] );
		}
	}
	lpPutU8( w, job->underLoad ? 1u : 0u );
	LP_ASSERT( w->size + 8 <= LP_JOB_SNAPSHOT_MAX );
	lpPutU64( w, lpChecksum( w->data, w->size ) );

	int size = w->size;
	if ( bytes != NULL && size <= capacity )
	{
		memcpy( bytes, w->data, (size_t)size );
	}
	lpFree( w );
	return size;
}

typedef struct lpReader
{
	const uint8_t* data;
	int size;
	int at;
	bool bad;
} lpReader;

static uint32_t lpGetU8( lpReader* r )
{
	if ( r->at >= r->size )
	{
		r->bad = true;
		return 0;
	}
	return r->data[r->at++];
}

static uint32_t lpGetU16( lpReader* r )
{
	uint32_t lo = lpGetU8( r );
	return lo | ( lpGetU8( r ) << 8 );
}

static uint32_t lpGetU32( lpReader* r )
{
	uint32_t v = 0;
	for ( int k = 0; k < 4; ++k )
	{
		v |= lpGetU8( r ) << ( 8 * k );
	}
	return v;
}

static uint64_t lpGetU64( lpReader* r )
{
	uint64_t lo = lpGetU32( r );
	return lo | ( (uint64_t)lpGetU32( r ) << 32 );
}

// A finite float within +-limit, or the reader goes bad
static float lpGetF32( lpReader* r, float limit )
{
	uint32_t bits = lpGetU32( r );
	float x;
	memcpy( &x, &bits, 4 );
	if ( ( bits & 0x7F800000u ) == 0x7F800000u || ( fabsf( x ) <= limit ) == false )
	{
		r->bad = true;
		return 0.0f;
	}
	return x;
}

static lpVec3 lpGetVec3( lpReader* r, float limit )
{
	lpVec3 v;
	v.x = lpGetF32( r, limit );
	v.y = lpGetF32( r, limit );
	v.z = lpGetF32( r, limit );
	return v;
}

// An int in [lo, hi], or the reader goes bad
static int lpGetInt( lpReader* r, int lo, int hi )
{
	int32_t v = (int32_t)lpGetU32( r );
	if ( v < lo || v > hi )
	{
		r->bad = true;
		return lo;
	}
	return v;
}

static void lpCheckRange( lpReader* r, float x, float lo, float hi )
{
	r->bad = r->bad || ( x >= lo && x <= hi ) == false;
}

bool lpFractureJob_Read( lpFractureJob* job, const uint8_t* bytes, int size )
{
	lpCellBond* bonds = job->bonds;
	memset( job, 0, sizeof( *job ) );
	job->bonds = bonds;
	job->input.parent = &job->poly;
	if ( bytes == NULL || size < 16 || size > LP_JOB_SNAPSHOT_MAX )
	{
		return false;
	}
	uint64_t stored = 0;
	for ( int k = 0; k < 8; ++k )
	{
		stored |= (uint64_t)bytes[size - 8 + k] << ( 8 * k );
	}
	if ( stored != lpChecksum( bytes, size - 8 ) )
	{
		return false;
	}

	lpReader reader = { bytes, size - 8, 0, false };
	lpReader* r = &reader;
	const float far = (float)LP_SNAP_FAR;
	uint32_t magic = lpGetU32( r );
	uint32_t version = lpGetU32( r );
	if ( magic != ( 'L' | ( 'P' << 8 ) | ( 'F' << 16 ) | ( (uint32_t)'J' << 24 ) ) ||
		version != LP_JOB_SNAPSHOT_VERSION )
	{
		return false;
	}
	for ( int k = 0; k < (int)( sizeof( lp_snapFields ) / sizeof( lp_snapFields[0] ) ); ++k )
	{
		const lpSnapField* field = lp_snapFields + k;
		char* place = (char*)job + field->offset;
		uint32_t byte;
		switch ( field->kind )
		{
			case lp_snapInt:
				*(int*)place = lpGetInt( r, (int)field->lo, (int)field->hi );
				break;
			case lp_snapByte:
			case lp_snapBool:
				byte = lpGetU8( r );
				r->bad = r->bad || byte > (uint32_t)field->hi;
				if ( field->kind == lp_snapBool )
				{
					*(bool*)place = byte == 1u;
				}
				else
				{
					*(uint8_t*)place = (uint8_t)byte;
				}
				break;
			case lp_snapU64:
				*(uint64_t*)place = lpGetU64( r );
				break;
			case lp_snapF32:
				*(float*)place = lpGetF32( r, (float)field->hi );
				break;
			case lp_snapVec3:
				*(lpVec3*)place = lpGetVec3( r, (float)field->hi );
				break;
		}
	}
	lpFractureInput* in = &job->input;
	// What the patterns divide by or count with must be sane: a masonry grid finer than a millimetre would overflow the
	// course arithmetic, a fragment size of zero would ask for unbounded sites
	lpCheckRange( r, in->fragmentSize, 1e-4f, far );
	lpCheckRange( r, in->radius, 0.0f, far );
	lpCheckRange( r, in->outerRadius, 0.0f, far );
	r->bad = r->bad || ( in->courseHeight != 0.0f && ( in->courseHeight >= 1e-3f ) == false );
	r->bad = r->bad || ( in->brickLength != 0.0f && ( in->brickLength >= 1e-3f ) == false );

	lpPoly* poly = &job->poly;
	poly->vertexCount = lpGetInt( r, 4, LP_POLY_MAX_VERTICES );
	poly->faceCount = lpGetInt( r, 4, LP_POLY_MAX_FACES );
	poly->indexCount = lpGetInt( r, 12, LP_POLY_MAX_INDICES );
	if ( r->bad )
	{
		memset( poly, 0, sizeof( *poly ) );
		return false;
	}
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		poly->vertices[i] = lpGetVec3( r, far );
	}
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		lpFace* face = poly->faces + f;
		face->plane.normal = lpGetVec3( r, 2.0f );
		face->plane.offset = lpGetF32( r, 2.0f * far );
		face->first = (uint16_t)lpGetU16( r );
		face->count = (uint8_t)lpGetU8( r );
		face->material = (uint8_t)lpGetU8( r );
		face->tag = (int32_t)lpGetU32( r );
		r->bad = r->bad || face->count < 3 || (int)face->first + (int)face->count > poly->indexCount;
	}
	for ( int i = 0; i < poly->indexCount; ++i )
	{
		poly->indices[i] = (uint8_t)lpGetU8( r );
		r->bad = r->bad || poly->indices[i] >= poly->vertexCount;
	}

	for ( int k = 0; k < 3; ++k )
	{
		job->grain[k] = (int8_t)lpGetU8( r );
		r->bad = r->bad || job->grain[k] > LP_GRAIN_AXIS_MAX || job->grain[k] < -LP_GRAIN_AXIS_MAX;
	}
	r->bad = r->bad || ( job->grain[0] == 0 && job->grain[1] == 0 && job->grain[2] == 0 );
	for ( int f = 0; f < poly->faceCount && r->bad == false; ++f )
	{
		for ( int k = 0; k < 3; ++k )
		{
			job->planes[f].n[k] = (int32_t)lpGetU32( r );
		}
		job->planes[f].d = (int64_t)lpGetU64( r );
		r->bad = r->bad || lpIPlane_IsValid( job->planes + f ) == false;
	}
	for ( int i = 0; i < poly->vertexCount && r->bad == false; ++i )
	{
		// Three faces of the polyhedron whose planes meet in one point (the job makes its vertices from them)
		lpIVertex met;
		uint8_t* t = job->triples[i];
		for ( int k = 0; k < 3; ++k )
		{
			t[k] = (uint8_t)lpGetU8( r );
			r->bad = r->bad || t[k] >= poly->faceCount;
		}
		r->bad = r->bad || lpIVertex_FromPlanes( job->planes + t[0], job->planes + t[1], job->planes + t[2], &met ) == false;
	}
	uint32_t underLoad = lpGetU8( r );
	r->bad = r->bad || underLoad > 1u;
	job->underLoad = underLoad == 1u;
	if ( r->bad || r->at != r->size )
	{
		memset( job, 0, sizeof( *job ) );
		job->bonds = bonds;
		job->input.parent = &job->poly;
		return false;
	}
	return true;
}

lpFractureJob* lpFractureJob_Create( void )
{
	lpFractureJob* job = lpAlloc( sizeof( lpFractureJob ) );
	memset( job, 0, sizeof( *job ) );
	job->bonds = lpAlloc( sizeof( lpCellBond ) * LP_MAX_CELL_BONDS );
	job->input.parent = &job->poly;
	return job;
}

void lpFractureJob_Destroy( lpFractureJob* job )
{
	if ( job == NULL )
	{
		return;
	}
	lpFracture_FreeJob( job );
	lpFree( job->bonds );
	lpFree( job );
}

// The fields, in the struct's order; a key is the field's name unless given

const lpCountField lp_fractureStatsFields[] = {
	{ "failureCount", (int)offsetof( lpFractureStats, failureCount ), lp_countInt },
	{ "sitesDrawn", (int)offsetof( lpFractureStats, sitesDrawn ), lp_countInt },
	{ "siteDraws", (int)offsetof( lpFractureStats, siteDraws ), lp_countInt },
	{ "siteGiveUps", (int)offsetof( lpFractureStats, siteGiveUps ), lp_countInt },
	{ "leftWhole", (int)offsetof( lpFractureStats, leftWhole ), lp_countInt },
	{ "leftWholeCells", (int)offsetof( lpFractureStats, leftWholeCells ), lp_countInt },
	{ "sliversAbsorbed", (int)offsetof( lpFractureStats, sliversAbsorbed ), lp_countInt },
	{ "cellsDropped", (int)offsetof( lpFractureStats, cellsDropped ), lp_countInt },
	{ "cutsRefused", (int)offsetof( lpFractureStats, cutsRefused ), lp_countInt },
	{ "radialTrees", (int)offsetof( lpFractureStats, radialTrees ), lp_countInt },
	{ "patternCells", (int)offsetof( lpFractureStats, patternCells ), lp_countInt },
	{ "cellsRefractured", (int)offsetof( lpFractureStats, cellsRefractured ), lp_countInt },
	{ "dustVolume", (int)offsetof( lpFractureStats, dustVolume ), lp_countFloat },
	{ "sliverVolume", (int)offsetof( lpFractureStats, sliverVolume ), lp_countFloat },
	{ "noHullVolume", (int)offsetof( lpFractureStats, noHullVolume ), lp_countFloat },
	{ "hullFailVolume", (int)offsetof( lpFractureStats, hullFailVolume ), lp_countFloat },
	{ "droppedVolume", (int)offsetof( lpFractureStats, droppedVolume ), lp_countFloat },
	{ "mergeTried", (int)offsetof( lpFractureStats, mergeTried ), lp_countInt },
	{ "mergeTooBig", (int)offsetof( lpFractureStats, mergeTooBig ), lp_countInt },
	{ "mergeTooManyEdges", (int)offsetof( lpFractureStats, mergeTooManyEdges ), lp_countInt },
	{ "mergePrerejected", (int)offsetof( lpFractureStats, mergePrerejected ), lp_countInt },
	{ "mergeHulls", (int)offsetof( lpFractureStats, mergeHulls ), lp_countInt },
	{ "mergeAccepted", (int)offsetof( lpFractureStats, mergeAccepted ), lp_countInt },
	{ "mergeRetagged", (int)offsetof( lpFractureStats, mergeRetagged ), lp_countInt },
	{ "mergeBridges", (int)offsetof( lpFractureStats, mergeBridges ), lp_countInt },
	{ "bondsByTag", (int)offsetof( lpFractureStats, bondsByTag ), lp_countInt },
	{ "bondFacetsJoined", (int)offsetof( lpFractureStats, bondFacetsJoined ), lp_countInt },
	{ "bondsByContact", (int)offsetof( lpFractureStats, bondsByContact ), lp_countInt },
	{ "hullsBuilt", (int)offsetof( lpFractureStats, hullsBuilt ), lp_countInt },
	{ "hullsFaces", (int)offsetof( lpFractureStats, hullsFaces ), lp_countInt },
	{ "hullsWelded", (int)offsetof( lpFractureStats, hullsWelded ), lp_countInt },
	{ "hullsReduced", (int)offsetof( lpFractureStats, hullsReduced ), lp_countInt },
	{ "reducedVolume", (int)offsetof( lpFractureStats, reducedVolume ), lp_countFloat },
	{ "hullFailsOther", (int)offsetof( lpFractureStats, hullFailsOther ), lp_countInt },
	{ "hullFailsThin", (int)offsetof( lpFractureStats, hullFailsThin ), lp_countInt },
	{ "thinVolume", (int)offsetof( lpFractureStats, thinVolume ), lp_countFloat },
	{ "ghostsChipped", (int)offsetof( lpFractureStats, ghostsChipped ), lp_countInt },
	{ "chipsMade", (int)offsetof( lpFractureStats, chipsMade ), lp_countInt },
	{ "exactClips", (int)offsetof( lpFractureStats, exactClips ), lp_countInt },
	{ "clipOverflows", (int)offsetof( lpFractureStats, clipOverflows ), lp_countInt },
	{ "siteDuplicates", (int)offsetof( lpFractureStats, siteDuplicates ), lp_countInt },
	{ "sitesOutside", (int)offsetof( lpFractureStats, sitesOutside ), lp_countInt },
	{ "sitesUnbisected", (int)offsetof( lpFractureStats, sitesUnbisected ), lp_countInt },
	{ "planeRejects", (int)offsetof( lpFractureStats, planeRejects ), lp_countInt },
	{ "partitionsDiscarded", (int)offsetof( lpFractureStats, partitionsDiscarded ), lp_countInt },
	{ "outputCells", (int)offsetof( lpFractureStats, outputCells ), lp_countInt },
	{ "maxFaces", (int)offsetof( lpFractureStats, maxFaces ), lp_countIntMax },
	{ "maxVertices", (int)offsetof( lpFractureStats, maxVertices ), lp_countIntMax },
	{ "faceBins", (int)offsetof( lpFractureStats, faceBins ), lp_countBins },
	{ "vertexBins", (int)offsetof( lpFractureStats, vertexBins ), lp_countBins },
	{ "voronoiMs", (int)offsetof( lpFractureStats, voronoiMs ), lp_countMs },
	{ "mergeMs", (int)offsetof( lpFractureStats, mergeMs ), lp_countMs },
	{ "hullMs", (int)offsetof( lpFractureStats, hullMs ), lp_countMs },
	{ "bondMs", (int)offsetof( lpFractureStats, bondMs ), lp_countMs },
	{ "chipMs", (int)offsetof( lpFractureStats, chipMs ), lp_countMs },
};
const int lp_fractureStatsFieldCount = (int)( sizeof( lp_fractureStatsFields ) / sizeof( lp_fractureStatsFields[0] ) );

const lpCountField lp_fractureCheckFields[] = {
	{ "checkedJobs", (int)offsetof( lpFractureCheck, jobs ), lp_countInt },
	{ "checkedPatternCells", (int)offsetof( lpFractureCheck, patternCells ), lp_countInt },
	{ "checkedOutputCells", (int)offsetof( lpFractureCheck, outputCells ), lp_countInt },
	{ "tilingViolations", (int)offsetof( lpFractureCheck, tilingViolations ), lp_countInt },
	{ "tilingGaps", (int)offsetof( lpFractureCheck, tilingGaps ), lp_countInt },
	{ "tilingMaxError", (int)offsetof( lpFractureCheck, tilingMaxError ), lp_countDoubleMax },
	{ "overlapPairs", (int)offsetof( lpFractureCheck, overlapPairs ), lp_countInt },
	{ "overlapViolations", (int)offsetof( lpFractureCheck, overlapViolations ), lp_countInt },
	{ "overlapMax", (int)offsetof( lpFractureCheck, overlapMax ), lp_countDoubleMax },
	{ "overlapMaxRelative", (int)offsetof( lpFractureCheck, overlapMaxRelative ), lp_countDoubleMax },
	{ "overlapTotal", (int)offsetof( lpFractureCheck, overlapTotal ), lp_countDouble },
	{ "siblingFaces", (int)offsetof( lpFractureCheck, siblingFaces ), lp_countInt },
	{ "siblingExact", (int)offsetof( lpFractureCheck, siblingExact ), lp_countInt },
	{ "siblingCovered", (int)offsetof( lpFractureCheck, siblingCovered ), lp_countInt },
	{ "siblingNear", (int)offsetof( lpFractureCheck, siblingNear ), lp_countInt },
	{ "siblingUnmatched", (int)offsetof( lpFractureCheck, siblingUnmatched ), lp_countInt },
	{ "siblingMaxDistance", (int)offsetof( lpFractureCheck, siblingMaxDistance ), lp_countDoubleMax },
	{ "siblingUnmatchedArea", (int)offsetof( lpFractureCheck, siblingUnmatchedArea ), lp_countDouble },
	{ "siblingMaxUnmatchedArea", (int)offsetof( lpFractureCheck, siblingMaxUnmatchedArea ), lp_countDoubleMax },
	{ "invalidCells", (int)offsetof( lpFractureCheck, invalidCells ), lp_countInt },
	{ "exactCells", (int)offsetof( lpFractureCheck, exactCells ), lp_countInt },
	{ "floatDegenerateFaces", (int)offsetof( lpFractureCheck, floatDegenerateFaces ), lp_countInt },
	{ "floatSameVertices", (int)offsetof( lpFractureCheck, floatSameVertices ), lp_countInt },
	{ "maxConvexExcess", (int)offsetof( lpFractureCheck, maxConvexExcess ), lp_countDoubleMax },
	{ "maxPlanarity", (int)offsetof( lpFractureCheck, maxPlanarity ), lp_countDoubleMax },
	{ "keepersChecked", (int)offsetof( lpFractureCheck, keepersChecked ), lp_countInt },
	{ "containViolations", (int)offsetof( lpFractureCheck, containViolations ), lp_countInt },
	{ "maxContainExcess", (int)offsetof( lpFractureCheck, maxContainExcess ), lp_countDoubleMax },
	{ "chipSets", (int)offsetof( lpFractureCheck, chipSets ), lp_countInt },
	{ "chipViolations", (int)offsetof( lpFractureCheck, chipViolations ), lp_countInt },
	{ "chipMaxTilingError", (int)offsetof( lpFractureCheck, chipMaxTilingError ), lp_countDoubleMax },
	{ "chipMaxOverlap", (int)offsetof( lpFractureCheck, chipMaxOverlap ), lp_countDoubleMax },
	{ "chipMismatches", (int)offsetof( lpFractureCheck, chipMismatches ), lp_countInt },
	{ "hulls.cells", (int)offsetof( lpFractureCheck, hullCells ), lp_countInt },
	{ "hulls.faces", (int)offsetof( lpFractureCheck, hullsFaces ), lp_countInt },
	{ "hulls.welded", (int)offsetof( lpFractureCheck, hullsWelded ), lp_countInt },
	{ "hulls.reduced", (int)offsetof( lpFractureCheck, hullsReduced ), lp_countInt },
	{ "hulls.none", (int)offsetof( lpFractureCheck, hullsNone ), lp_countInt },
	{ "hulls.invalid", (int)offsetof( lpFractureCheck, hullsInvalid ), lp_countInt },
	{ "hulls.maxEdges", (int)offsetof( lpFractureCheck, hullMaxEdges ), lp_countIntMax },
	{ "hulls.reducedLoss", (int)offsetof( lpFractureCheck, hullReducedLoss ), lp_countDouble },
	{ "hulls.maxOffPlane", (int)offsetof( lpFractureCheck, hullMaxOffPlane ), lp_countDoubleMax },
	{ "hulls.maxOutside", (int)offsetof( lpFractureCheck, hullMaxOutside ), lp_countDoubleMax },
	{ "hulls.maxCut", (int)offsetof( lpFractureCheck, hullMaxCut ), lp_countDoubleMax },
	{ "hulls.maxVolumeOff", (int)offsetof( lpFractureCheck, hullMaxVolumeOff ), lp_countDoubleMax },
	{ "validatorOverflows", (int)offsetof( lpFractureCheck, validatorOverflows ), lp_countInt },
	{ "measuresHalved", (int)offsetof( lpFractureCheck, measuresHalved ), lp_countInt },
};
const int lp_fractureCheckFieldCount = (int)( sizeof( lp_fractureCheckFields ) / sizeof( lp_fractureCheckFields[0] ) );

const lpCountField lp_shapeCensusFields[] = {
	{ "shapes", (int)offsetof( lpShapeCensus, shapes ), lp_countInt },
	{ "maxCoordinate", (int)offsetof( lpShapeCensus, maxCoordinate ), lp_countDoubleMax },
	{ "beyondRange", (int)offsetof( lpShapeCensus, beyondRange ), lp_countInt },
	{ "minEdge", (int)offsetof( lpShapeCensus, minEdge ), lp_countDoubleMin },
	{ "minFaceArea", (int)offsetof( lpShapeCensus, minFaceArea ), lp_countDoubleMin },
	{ "closePairs", (int)offsetof( lpShapeCensus, closePairs ), lp_countInt },
	{ "gridCollisions", (int)offsetof( lpShapeCensus, gridCollisions ), lp_countInt },
	{ "maxFaces", (int)offsetof( lpShapeCensus, maxFaces ), lp_countIntMax },
	{ "maxVertices", (int)offsetof( lpShapeCensus, maxVertices ), lp_countIntMax },
};
const int lp_shapeCensusFieldCount = (int)( sizeof( lp_shapeCensusFields ) / sizeof( lp_shapeCensusFields[0] ) );

void lpCountFields_Add( const lpCountField* fields, int count, void* total, const void* one )
{
	for ( int k = 0; k < count; ++k )
	{
		char* sum = (char*)total + fields[k].offset;
		const char* add = (const char*)one + fields[k].offset;
		switch ( fields[k].kind )
		{
			case lp_countInt:
				*(int*)sum += *(const int*)add;
				break;
			case lp_countIntMax:
				*(int*)sum = *(const int*)add > *(int*)sum ? *(const int*)add : *(int*)sum;
				break;
			case lp_countBins:
				for ( int bin = 0; bin < LP_CELL_BINS; ++bin )
				{
					( (int*)sum )[bin] += ( (const int*)add )[bin];
				}
				break;
			case lp_countFloat:
			case lp_countMs:
				*(float*)sum += *(const float*)add;
				break;
			case lp_countDouble:
				*(double*)sum += *(const double*)add;
				break;
			case lp_countDoubleMax:
				*(double*)sum = *(const double*)add > *(double*)sum ? *(const double*)add : *(double*)sum;
				break;
			case lp_countDoubleMin:
				*(double*)sum = *(const double*)add < *(double*)sum ? *(const double*)add : *(double*)sum;
				break;
		}
	}
}

void lpFractureStats_Add( lpFractureStats* total, const lpFractureStats* one )
{
	lpCountFields_Add( lp_fractureStatsFields, lp_fractureStatsFieldCount, total, one );
}

// ---- geometry in double ----

typedef struct lpD3
{
	double x, y, z;
} lpD3;

static lpD3 lpD( lpVec3 v )
{
	return (lpD3){ v.x, v.y, v.z };
}

static lpD3 lpDSub( lpD3 a, lpD3 b )
{
	return (lpD3){ a.x - b.x, a.y - b.y, a.z - b.z };
}

static lpD3 lpDAdd( lpD3 a, lpD3 b )
{
	return (lpD3){ a.x + b.x, a.y + b.y, a.z + b.z };
}

static lpD3 lpDScale( double s, lpD3 a )
{
	return (lpD3){ s * a.x, s * a.y, s * a.z };
}

static double lpDDot( lpD3 a, lpD3 b )
{
	return a.x * b.x + a.y * b.y + a.z * b.z;
}

static lpD3 lpDCross( lpD3 a, lpD3 b )
{
	return (lpD3){ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}

static double lpDLength( lpD3 a )
{
	return sqrt( lpDDot( a, a ) );
}

static lpD3 lpFaceNormal( const lpFace* face )
{
	return lpD( face->plane.normal );
}

// A face's area vector by Newell's method (its length is the area), in double
static lpD3 lpFaceAreaVector( const lpVec3* vertices, const uint8_t* indices, const lpFace* face )
{
	lpD3 n = { 0.0, 0.0, 0.0 };
	lpD3 a = lpD( vertices[indices[face->first]] );
	for ( int k = 1; k + 1 < face->count; ++k )
	{
		lpD3 b = lpD( vertices[indices[face->first + k]] );
		lpD3 c = lpD( vertices[indices[face->first + k + 1]] );
		n = lpDAdd( n, lpDCross( lpDSub( b, a ), lpDSub( c, a ) ) );
	}
	return lpDScale( 0.5, n );
}

// ---- 2D, in a face's plane ----

enum
{
	lp_maxLoop2 = 600
};

typedef struct lpLoop2
{
	int count;
	double x[lp_maxLoop2];
	double y[lp_maxLoop2];
} lpLoop2;

static double lpLoop2Area( const lpLoop2* p )
{
	double a2 = 0.0;
	for ( int i = 0; i < p->count; ++i )
	{
		int j = ( i + 1 ) % p->count;
		a2 += p->x[i] * p->y[j] - p->x[j] * p->y[i];
	}
	return 0.5 * a2;
}

// The part of in on the left of a -> b
static void lpLoop2Clip( const lpLoop2* in, double ax, double ay, double bx, double by, lpLoop2* out )
{
	out->count = 0;
	for ( int i = 0; i < in->count; ++i )
	{
		int j = ( i + 1 ) % in->count;
		double sp = ( bx - ax ) * ( in->y[i] - ay ) - ( by - ay ) * ( in->x[i] - ax );
		double sq = ( bx - ax ) * ( in->y[j] - ay ) - ( by - ay ) * ( in->x[j] - ax );
		if ( sp >= 0.0 && out->count < lp_maxLoop2 )
		{
			out->x[out->count] = in->x[i];
			out->y[out->count++] = in->y[i];
		}
		if ( ( sp >= 0.0 ) != ( sq >= 0.0 ) && out->count < lp_maxLoop2 )
		{
			double t = sp / ( sp - sq );
			out->x[out->count] = in->x[i] + t * ( in->x[j] - in->x[i] );
			out->y[out->count++] = in->y[i] + t * ( in->y[j] - in->y[i] );
		}
	}
}

// Area of the intersection of two convex loops, a counter-clockwise; b either way. scratch holds two loops.
static double lpIntersectionArea( const lpLoop2* a, const lpLoop2* b, lpLoop2* scratch )
{
	bool ccw = lpLoop2Area( b ) >= 0.0;
	lpLoop2* src = scratch;
	lpLoop2* dst = scratch + 1;
	*src = *a;
	for ( int k = 0; k < b->count && src->count > 0; ++k )
	{
		int e0 = ccw ? k : ( k + 1 ) % b->count; // a clockwise loop's edges, each reversed
		int e1 = ccw ? ( k + 1 ) % b->count : k;
		lpLoop2Clip( src, b->x[e0], b->y[e0], b->x[e1], b->y[e1], dst );
		lpLoop2* t = src;
		src = dst;
		dst = t;
	}
	return src->count >= 3 ? fabs( lpLoop2Area( src ) ) : 0.0;
}

static void lpPlaneBasis( lpD3 n, lpD3* u, lpD3* w )
{
	lpD3 t = fabs( n.x ) < 0.57 ? (lpD3){ 1.0, 0.0, 0.0 } : (lpD3){ 0.0, 1.0, 0.0 };
	*u = lpDCross( t, n );
	*u = lpDScale( 1.0 / lpDLength( *u ), *u );
	*w = lpDCross( n, *u );
}

static void lpProjectFace( const lpShape* s, int f, lpD3 u, lpD3 w, lpLoop2* out )
{
	const lpFace* face = s->faces + f;
	out->count = face->count;
	for ( int k = 0; k < face->count; ++k )
	{
		lpD3 p = lpD( s->vertices[s->indices[face->first + k]] );
		out->x[k] = lpDDot( p, u );
		out->y[k] = lpDDot( p, w );
	}
}

static double lpSegmentDistanceD( lpD3 p, lpD3 a, lpD3 b )
{
	lpD3 ab = lpDSub( b, a );
	double l2 = lpDDot( ab, ab );
	double t = l2 > 0.0 ? lpDDot( lpDSub( p, a ), ab ) / l2 : 0.0;
	t = t < 0.0 ? 0.0 : ( t > 1.0 ? 1.0 : t );
	return lpDLength( lpDSub( p, lpDAdd( a, lpDScale( t, ab ) ) ) );
}

// Distance from p to face f of s (a convex polygon, counter-clockwise about its normal)
static double lpFaceDistance( lpD3 p, const lpShape* s, int f )
{
	const lpFace* face = s->faces + f;
	lpD3 n = lpFaceNormal( face );
	double h = lpDDot( n, p ) - face->plane.offset;
	lpD3 q = lpDSub( p, lpDScale( h, n ) );
	bool inside = true;
	double best = DBL_MAX;
	for ( int k = 0; k < face->count; ++k )
	{
		lpD3 a = lpD( s->vertices[s->indices[face->first + k]] );
		lpD3 b = lpD( s->vertices[s->indices[face->first + ( k + 1 ) % face->count]] );
		inside = inside && lpDDot( lpDCross( lpDSub( b, a ), lpDSub( q, a ) ), n ) >= 0.0;
		double e = lpSegmentDistanceD( p, a, b );
		best = e < best ? e : best;
	}
	return inside ? fabs( h ) : best;
}

// ---- the checks ----

void lpShapeCensus_Init( lpShapeCensus* census )
{
	memset( census, 0, sizeof( *census ) );
	census->minEdge = DBL_MAX;
	census->minFaceArea = DBL_MAX;
}

// The nearest grid point (exact: a float times a power of two, then floor)
static lpD3 lpGridRound( lpVec3 v )
{
	return (lpD3){ floor( (double)v.x / LP_CHECK_GRID + 0.5 ), floor( (double)v.y / LP_CHECK_GRID + 0.5 ),
				   floor( (double)v.z / LP_CHECK_GRID + 0.5 ) };
}

void lpShapeCensus_Add( lpShapeCensus* census, const lpShape* s )
{
	census->shapes += 1;
	census->maxFaces = s->faceCount > census->maxFaces ? s->faceCount : census->maxFaces;
	census->maxVertices = s->vertexCount > census->maxVertices ? s->vertexCount : census->maxVertices;
	lpD3 grid[LP_POLY_MAX_VERTICES];
	int count = s->vertexCount < LP_POLY_MAX_VERTICES ? s->vertexCount : LP_POLY_MAX_VERTICES;
	for ( int i = 0; i < count; ++i )
	{
		grid[i] = lpGridRound( s->vertices[i] );
	}
	for ( int i = 0; i < count; ++i )
	{
		lpVec3 v = s->vertices[i];
		double m = fabs( (double)v.x );
		m = fabs( (double)v.y ) > m ? fabs( (double)v.y ) : m;
		m = fabs( (double)v.z ) > m ? fabs( (double)v.z ) : m;
		census->maxCoordinate = m > census->maxCoordinate ? m : census->maxCoordinate;
		census->beyondRange += m > LP_CHECK_RANGE ? 1 : 0;
		for ( int j = i + 1; j < count; ++j )
		{
			lpVec3 o = s->vertices[j];
			lpD3 d = lpDSub( lpD( v ), lpD( o ) );
			census->closePairs += lpDDot( d, d ) < LP_CHECK_GRID * LP_CHECK_GRID ? 1 : 0;
			bool same = v.x == o.x && v.y == o.y && v.z == o.z;
			bool snapped = grid[i].x == grid[j].x && grid[i].y == grid[j].y && grid[i].z == grid[j].z;
			census->gridCollisions += snapped && same == false ? 1 : 0;
		}
	}
	for ( int f = 0; f < s->faceCount; ++f )
	{
		const lpFace* face = s->faces + f;
		for ( int k = 0; k < face->count; ++k )
		{
			lpD3 a = lpD( s->vertices[s->indices[face->first + k]] );
			lpD3 b = lpD( s->vertices[s->indices[face->first + ( k + 1 ) % face->count]] );
			double e = lpDLength( lpDSub( b, a ) );
			census->minEdge = e < census->minEdge ? e : census->minEdge;
		}
		double area = lpDLength( lpFaceAreaVector( s->vertices, s->indices, face ) );
		census->minFaceArea = area < census->minFaceArea ? area : census->minFaceArea;
	}
}

void lpFractureCheck_Init( lpFractureCheck* check )
{
	memset( check, 0, sizeof( *check ) );
	lpShapeCensus_Init( &check->census );
}

static double lpMaxD( double a, double b )
{
	return a > b ? a : b;
}

void lpFractureCheck_Add( lpFractureCheck* total, const lpFractureCheck* one )
{
	lpCountFields_Add( lp_fractureCheckFields, lp_fractureCheckFieldCount, total, one );
	lpCountFields_Add( lp_shapeCensusFields, lp_shapeCensusFieldCount, &total->census, &one->census );
}

int lpFractureCheck_Violations( const lpFractureCheck* c )
{
	// A measurement that ran out of room is a check not made: it counts as a violation
	return c->tilingViolations + c->overlapViolations + c->siblingNear + c->siblingUnmatched + c->invalidCells +
		   c->containViolations + c->chipViolations + c->chipMismatches + c->hullsNone + c->hullsInvalid +
		   c->validatorOverflows;
}

// ---- the checks on exact cells ----
//
// A cell with its exact form is judged on it: volumes from the exact points (precise to 2^-50 of the cell's size),
// overlap by exact clips, validity by the exact validator, containment by classification. Its floats are each the
// nearest to an exact point, so they lie off their planes by rounding, and two points of a cluster may round to one
// float: those are measured (the census, the largest excess) and are not violations.

// A cell's exact form. Every shape the engine makes has one, and the checks are made on it.
static void lpXOf( const lpShape* shape, lpXPoly* out )
{
	bool exact = lpShape_ToXPoly( shape, out );
	LP_ASSERT( exact );
	(void)exact;
}

static double lpXVolume( const lpShape* shape, lpXPoly* room )
{
	double volume, centroid[3];
	lpXOf( shape, room );
	lpXPoly_ComputeMassPrecise( room, &volume, centroid );
	return volume;
}

// The area of an exact polyhedron's face (grid units squared), from its exact points taken relative to a grid point
// near it: precise to about 2^-50 of the face's size
static double lpXFaceArea( const lpXPoly* poly, int f )
{
	const lpXFace* face = poly->faces + f;
	const uint8_t* loop = poly->indices + face->first;
	int64_t g[3];
	for ( int i = 0; i < 3; ++i )
	{
		g[i] = (int64_t)floor( poly->approx[loop[0]][i] + 0.5 );
	}
	lpD3 p[LP_XPOLY_MAX_VERTICES];
	for ( int k = 0; k < face->count; ++k )
	{
		const lpIVertex* v = poly->vertices + loop[k];
		double w = lpI128_ToDouble( v->w );
		p[k].x = lpI128_ToDouble( lpI128_Sub( v->x, lpI128_Mul( v->w, g[0] ) ) ) / w;
		p[k].y = lpI128_ToDouble( lpI128_Sub( v->y, lpI128_Mul( v->w, g[1] ) ) ) / w;
		p[k].z = lpI128_ToDouble( lpI128_Sub( v->z, lpI128_Mul( v->w, g[2] ) ) ) / w;
	}
	lpD3 sum = { 0.0, 0.0, 0.0 };
	for ( int k = 1; k + 1 < face->count; ++k )
	{
		sum = lpDAdd( sum, lpDCross( lpDSub( p[k], p[0] ), lpDSub( p[k + 1], p[0] ) ) );
	}
	return 0.5 * lpDLength( sum );
}

// What is left of a inside b's planes (all of them, or all but face `skip` of b): its volume, or with `on` the area of
// the face it keeps on that plane. Exact clips, so the volume is exactly zero when a and b only touch. The polyhedron
// between two clips can have more faces or vertices than one holds (a's and b's together: two many-sided cells): a is
// then cut in two across its longest side by a grid plane and the halves are measured, LP_CHECK_SPLITS deep (counted
// in halved: no job of the exit check needs it). Negative when that was not enough: a check not made, a violation.
#define LP_CHECK_SPLITS 6

static double lpXClippedMeasure( const lpXPoly* a, const lpXPoly* b, int skip, const lpIPlane* on, int depth, int* halved )
{
	lpXPoly* scratch = lpAlloc( 2 * sizeof( lpXPoly ) );
	const lpXPoly* current = a;
	int next = 0;
	bool room = true, empty = false;
	for ( int f = 0; f < b->faceCount && room && empty == false; ++f )
	{
		if ( f == skip )
		{
			continue;
		}
		lpClipResult result = lpXPoly_Clip( current, &b->faces[f].plane, 0, LP_TAG_CUT, scratch + next );
		if ( result == lp_clipCut )
		{
			current = scratch + next;
			next ^= 1;
		}
		empty = result == lp_clipEmpty;
		room = result == lp_clipCut || result == lp_clipEmpty || result == lp_clipUnchanged;
	}
	double measure = 0.0;
	if ( room && empty == false && on == NULL )
	{
		double centroid[3];
		lpXPoly_ComputeMassPrecise( current, &measure, centroid );
	}
	for ( int q = 0; q < current->faceCount && room && empty == false && on != NULL; ++q )
	{
		measure += lpIPlane_Equal( &current->faces[q].plane, on ) ? lpXFaceArea( current, q ) : 0.0;
	}
	if ( room == false )
	{
		measure = -1.0;
		double lo[3] = { DBL_MAX, DBL_MAX, DBL_MAX }, hi[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
		for ( int i = 0; i < a->vertexCount; ++i )
		{
			for ( int k = 0; k < 3; ++k )
			{
				lo[k] = a->approx[i][k] < lo[k] ? a->approx[i][k] : lo[k];
				hi[k] = a->approx[i][k] > hi[k] ? a->approx[i][k] : hi[k];
			}
		}
		int axis = hi[0] - lo[0] >= hi[1] - lo[1] ? 0 : 1;
		axis = hi[axis] - lo[axis] >= hi[2] - lo[2] ? axis : 2;
		lpIPlane plane = { { 0, 0, 0 }, (int64_t)floor( 0.5 * ( lo[axis] + hi[axis] ) ) };
		plane.n[axis] = 1;
		lpIPlane flipped = lpIPlane_Negate( plane );
		if ( depth < LP_CHECK_SPLITS && lpXPoly_Clip( a, &plane, 0, LP_TAG_CUT, scratch ) == lp_clipCut &&
			 lpXPoly_Clip( a, &flipped, 0, LP_TAG_CUT, scratch + 1 ) == lp_clipCut )
		{
			*halved += depth == 0 ? 1 : 0;
			double behind = lpXClippedMeasure( scratch, b, skip, on, depth + 1, halved );
			double front = lpXClippedMeasure( scratch + 1, b, skip, on, depth + 1, halved );
			measure = behind < 0.0 || front < 0.0 ? -1.0 : behind + front;
		}
	}
	lpFree( scratch );
	return measure;
}

double lpFractureCheck_Tiling( lpFractureCheck* check, const lpXPoly* parent, lpShape* const* cells, int count )
{
	lpXPoly* room = lpAlloc( sizeof( lpXPoly ) );
	double whole, centroid[3];
	lpXPoly_ComputeMassPrecise( parent, &whole, centroid );
	double sum = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		sum += lpXVolume( cells[i], room );
	}
	lpFree( room );
	double error = whole > 0.0 ? fabs( sum - whole ) / whole : ( sum != 0.0 ? 1.0 : 0.0 );
	check->tilingViolations += error > LP_CHECK_TILING ? 1 : 0;
	check->tilingGaps += error > 1e-3 ? 1 : 0;
	check->tilingMaxError = lpMaxD( check->tilingMaxError, error );
	return error;
}

void lpFractureCheck_Overlap( lpFractureCheck* check, lpShape* const* cells, int count )
{
	// The cells are clipped exactly: each made a polyhedron once
	lpXPoly* xcells = lpAlloc( sizeof( lpXPoly ) * (size_t)( count > 0 ? count : 1 ) );
	for ( int i = 0; i < count; ++i )
	{
		lpXOf( cells[i], xcells + i );
	}
	for ( int i = 0; i < count; ++i )
	{
		for ( int j = i + 1; j < count; ++j )
		{
			if ( lpBoxesTouch( cells[i]->bounds, cells[j]->bounds, 0.0f ) == false )
			{
				continue;
			}
			check->overlapPairs += 1;
			double v = lpXClippedMeasure( xcells + i, xcells + j, -1, NULL, 0, &check->measuresHalved );
			if ( v < 0.0 )
			{
				check->validatorOverflows += 1;
				continue;
			}
			if ( v > 0.0 )
			{
				double smaller = cells[i]->volume < cells[j]->volume ? cells[i]->volume : cells[j]->volume;
				check->overlapViolations += 1;
				check->overlapTotal += v;
				check->overlapMax = lpMaxD( check->overlapMax, v );
				check->overlapMaxRelative = lpMaxD( check->overlapMaxRelative, smaller > 0.0 ? v / smaller : 1.0 );
			}
		}
	}
	lpFree( xcells );
}

static bool lpSameLoop( const lpShape* a, const lpFace* fa, const lpShape* b, const lpFace* fb )
{
	if ( fa->count != fb->count )
	{
		return false;
	}
	for ( int k = 0; k < fa->count; ++k )
	{
		lpVec3 v = a->vertices[a->indices[fa->first + k]];
		bool found = false;
		for ( int j = 0; j < fb->count && found == false; ++j )
		{
			lpVec3 o = b->vertices[b->indices[fb->first + j]];
			found = v.x == o.x && v.y == o.y && v.z == o.z;
		}
		if ( found == false )
		{
			return false;
		}
	}
	return true;
}

// Face f of exact cell a against the other cells' faces on its exactly negated plane. 1: its twin, the same points
// (by incidence). 2: covered: the parts of it the others' faces hold add up to it. 0: neither. The part a face g of
// cell b holds is the face that a clipped by b's other planes keeps on f's plane (g is b's section by that plane, and b
// is convex), so it is found by exact clips and measured from exact points (lpXClippedMeasure); cells that share no volume
// (check b) cover no part twice. xcells: every cell.
static int lpXSiblingFace( lpFractureCheck* check, lpShape* const* cells, const lpXPoly* xcells, int count, int a, int f )
{
	const lpXPoly* xa = xcells + a;
	const lpXFace* face = xa->faces + f;
	lpIPlane opposite = lpIPlane_Negate( face->plane );
	double area = lpXFaceArea( xa, f );
	double covered = 0.0;
	lpAABB box = { cells[a]->vertices[xa->indices[face->first]], cells[a]->vertices[xa->indices[face->first]] };
	for ( int k = 0; k < face->count; ++k )
	{
		box.lowerBound = lpMin( box.lowerBound, cells[a]->vertices[xa->indices[face->first + k]] );
		box.upperBound = lpMax( box.upperBound, cells[a]->vertices[xa->indices[face->first + k]] );
	}
	for ( int b = 0; b < count; ++b )
	{
		if ( b == a || lpBoxesTouch( box, cells[b]->bounds, 1e-3f ) == false )
		{
			continue;
		}
		const lpXPoly* xb = xcells + b;
		int g = 0;
		while ( g < xb->faceCount && lpIPlane_Equal( &xb->faces[g].plane, &opposite ) == false )
		{
			g += 1;
		}
		if ( g == xb->faceCount )
		{
			continue;
		}
		const lpXFace* other = xb->faces + g;
		bool same = other->count == face->count;
		for ( int k = 0; k < face->count && same; ++k )
		{
			bool found = false;
			for ( int j = 0; j < other->count && found == false; ++j )
			{
				found = lpXPoly_SamePoint( xa, xa->indices[face->first + k], xb, xb->indices[other->first + j] );
			}
			same = found;
		}
		if ( same )
		{
			return 1;
		}
		double held = lpXClippedMeasure( xa, xb, g, &face->plane, 0, &check->measuresHalved );
		check->validatorOverflows += held < 0.0 ? 1 : 0;
		covered += held > 0.0 ? held : 0.0;
	}
	return fabs( area - covered ) <= 1e-12 * area ? 2 : 0;
}

// planes: the parent's exact planes. A cell's face is a cut face when it is tagged with a site or a plane, or when its
// plane is none of the parent's.
void lpFractureCheck_Siblings( lpFractureCheck* check, const lpIPlane* planes, int planeCount, lpShape* const* cells,
							   int count )
{
	lpLoop2* loops = lpAlloc( 4 * sizeof( lpLoop2 ) ); // the face, a neighbour's face, and scratch
	lpLoop2* mine = loops;
	lpLoop2* theirs = loops + 1;
	double distance[256];
	// The faces are matched exactly; one that is neither twinned nor covered so is a violation, which the float
	// measure below then sizes (near, or unmatched)
	lpXPoly* xcells = lpAlloc( sizeof( lpXPoly ) * (size_t)( count > 0 ? count : 1 ) );
	for ( int i = 0; i < count; ++i )
	{
		lpXOf( cells[i], xcells + i );
	}
	for ( int a = 0; a < count; ++a )
	{
		const lpShape* sa = cells[a];
		for ( int f = 0; f < sa->faceCount; ++f )
		{
			bool cut = sa->faces[f].tag >= 0;
			if ( cut == false )
			{
				cut = true;
				for ( int g = 0; g < planeCount && cut; ++g )
				{
					cut = lpIPlane_Equal( sa->planes + f, planes + g ) == false;
				}
			}
			if ( cut == false )
			{
				continue;
			}
			const lpFace* face = sa->faces + f;
			check->siblingFaces += 1;
			int verdict = lpXSiblingFace( check, cells, xcells, count, a, f );
			check->siblingExact += verdict == 1 ? 1 : 0;
			check->siblingCovered += verdict == 2 ? 1 : 0;
			if ( verdict != 0 )
			{
				continue;
			}
			lpD3 n = lpFaceNormal( face );
			lpD3 u, w;
			lpPlaneBasis( n, &u, &w );
			lpProjectFace( sa, f, u, w, mine );
			double area = fabs( lpLoop2Area( mine ) );
			lpAABB box = { sa->vertices[sa->indices[face->first]], sa->vertices[sa->indices[face->first]] };
			for ( int k = 0; k < face->count; ++k )
			{
				box.lowerBound = lpMin( box.lowerBound, sa->vertices[sa->indices[face->first + k]] );
				box.upperBound = lpMax( box.upperBound, sa->vertices[sa->indices[face->first + k]] );
				distance[k] = DBL_MAX;
			}

			bool exact = false; // the same loop in floats (the exact points differ, or it would be a twin)
			double covered = 0.0;
			int covers = 0;
			for ( int b = 0; b < count && exact == false; ++b )
			{
				const lpShape* sb = cells[b];
				if ( b == a || lpBoxesTouch( box, sb->bounds, 1e-3f ) == false )
				{
					continue;
				}
				for ( int g = 0; g < sb->faceCount && exact == false; ++g )
				{
					const lpFace* other = sb->faces + g;
					if ( lpDDot( n, lpFaceNormal( other ) ) >= -0.9999 ||
						 fabs( (double)face->plane.offset + (double)other->plane.offset ) >= 1e-3 )
					{
						continue;
					}
					lpPlane p = face->plane, q = other->plane;
					bool negated = q.normal.x == -p.normal.x && q.normal.y == -p.normal.y && q.normal.z == -p.normal.z &&
								   q.offset == -p.offset;
					if ( negated && lpSameLoop( sa, face, sb, other ) )
					{
						exact = true;
						break;
					}
					lpProjectFace( sb, g, u, w, theirs );
					double shared = lpIntersectionArea( mine, theirs, loops + 2 );
					if ( shared <= 0.0 )
					{
						continue;
					}
					covered += shared;
					covers += 1;
					for ( int k = 0; k < face->count && k < 256; ++k )
					{
						double d = lpFaceDistance( lpD( sa->vertices[sa->indices[face->first + k]] ), sb, g );
						distance[k] = d < distance[k] ? d : distance[k];
					}
				}
			}
			// Not matched exactly: near when the floats are the same loop or cover it within tolerance, else unmatched
			double uncovered = area - covered > 0.0 ? area - covered : 0.0;
			if ( exact || ( covers > 0 && ( uncovered <= 1e-3 * area || uncovered <= 1e-8 ) ) )
			{
				check->siblingNear += 1;
				for ( int k = 0; k < face->count && k < 256; ++k )
				{
					check->siblingMaxDistance = lpMaxD( check->siblingMaxDistance, distance[k] );
				}
			}
			else
			{
				check->siblingUnmatched += 1;
				check->siblingUnmatchedArea += uncovered;
				check->siblingMaxUnmatchedArea = lpMaxD( check->siblingMaxUnmatchedArea, uncovered );
			}
		}
	}
	lpFree( xcells );
	lpFree( loops );
}

// A cell is valid when the exact validator takes its form (a closed oriented 2-manifold with every vertex exactly
// on its faces and strictly inside the others: convex and planar by that). How far its floats lie off their planes is
// rounding: measured, not a violation.
static void lpCheckCell( lpFractureCheck* check, const lpShape* s )
{
	lpXPoly* x = lpAlloc( sizeof( lpXPoly ) );
	lpXOf( s, x );
	check->invalidCells += lpXPoly_Validate( x ) != NULL ? 1 : 0;
	lpFree( x );
	double excess = 0.0, planarity = 0.0;
	for ( int f = 0; f < s->faceCount; ++f )
	{
		const lpFace* face = s->faces + f;
		lpD3 n = lpFaceNormal( face );
		check->floatDegenerateFaces += lpDLength( lpFaceAreaVector( s->vertices, s->indices, face ) ) == 0.0 ? 1 : 0;
		for ( int i = 0; i < s->vertexCount; ++i )
		{
			excess = lpMaxD( excess, lpDDot( n, lpD( s->vertices[i] ) ) - face->plane.offset );
		}
		for ( int k = 0; k < face->count; ++k )
		{
			int i = s->indices[face->first + k];
			planarity = lpMaxD( planarity, fabs( lpDDot( n, lpD( s->vertices[i] ) ) - face->plane.offset ) );
		}
	}
	for ( int i = 0; i < s->vertexCount; ++i )
	{
		for ( int j = i + 1; j < s->vertexCount; ++j )
		{
			lpVec3 a = s->vertices[i], b = s->vertices[j];
			check->floatSameVertices += a.x == b.x && a.y == b.y && a.z == b.z ? 1 : 0;
		}
	}
	check->exactCells += 1;
	check->maxConvexExcess = lpMaxD( check->maxConvexExcess, excess );
	check->maxPlanarity = lpMaxD( check->maxPlanarity, planarity );
}

void lpFractureCheck_Hull( lpFractureCheck* check, const lpShape* cell, const lpPhysHull* hull, int path, bool welded )
{
	if ( lpShape_IsThin( cell ) )
	{
		return; // no hull, by rule
	}
	check->hullCells += 1;
	if ( hull == NULL )
	{
		check->hullsNone += 1;
		return;
	}
	lpHullReport r;
	lpPhysHull_Measure( hull, cell, &r );
	double off = fabs( (double)r.volume - (double)cell->volume ) / (double)cell->volume;
	// A hull from the cell's faces is the cell: within a hull's edges, each plane within LP_HULL_WELD_PLANE of its own
	// vertices, convex and holding the cell to 20 um, the cell's volume to a thousandth; the distances measured in
	// floats, so each with two float steps at the cell's farthest coordinate
	lpAABB b = cell->bounds;
	float reach = lpMaxFloat( lpMaxFloat( lpMaxFloat( fabsf( b.lowerBound.x ), fabsf( b.upperBound.x ) ),
										  lpMaxFloat( fabsf( b.lowerBound.y ), fabsf( b.upperBound.y ) ) ),
							  lpMaxFloat( fabsf( b.lowerBound.z ), fabsf( b.upperBound.z ) ) );
	float rounding = 2.0f * FLT_EPSILON * lpMaxFloat( reach, 1.0f );
	bool notCell = path == lp_hullPathFaces &&
				   ( r.edgeCount > LP_PHYS_MAX_HULL_EDGES || r.offPlane > LP_HULL_WELD_PLANE + rounding ||
					 r.outside >= 2e-5f + rounding || r.cut >= 2e-5f + rounding || off >= 1e-3 );
	check->hullsInvalid += lpPhys_IsValidHull( hull ) && notCell == false ? 0 : 1;
	check->hullsFaces += path == lp_hullPathFaces ? 1 : 0;
	check->hullsWelded += path == lp_hullPathFaces && welded ? 1 : 0;
	if ( path == lp_hullPathReduced )
	{
		check->hullsReduced += 1;
		check->hullReducedLoss += r.volume < cell->volume ? (double)cell->volume - (double)r.volume : 0.0;
	}
	check->hullMaxEdges = r.edgeCount > check->hullMaxEdges ? r.edgeCount : check->hullMaxEdges;
	check->hullMaxOffPlane = lpMaxD( check->hullMaxOffPlane, (double)r.offPlane );
	check->hullMaxOutside = lpMaxD( check->hullMaxOutside, (double)r.outside );
	check->hullMaxCut = lpMaxD( check->hullMaxCut, (double)r.cut );
	check->hullMaxVolumeOff = lpMaxD( check->hullMaxVolumeOff, off );
}

void lpFractureCheck_Cells( lpFractureCheck* check, lpShape* const* cells, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		lpCheckCell( check, cells[i] );
		lpShapeCensus_Add( &check->census, cells[i] );
	}
}

// How far the vertices of inner reach outside outer's face planes (negative: strictly inside)
static double lpExcess( const lpShape* inner, const lpShape* outer )
{
	double excess = -DBL_MAX;
	for ( int f = 0; f < outer->faceCount; ++f )
	{
		lpD3 n = lpFaceNormal( outer->faces + f );
		for ( int i = 0; i < inner->vertexCount; ++i )
		{
			excess = lpMaxD( excess, lpDDot( n, lpD( inner->vertices[i] ) ) - outer->faces[f].plane.offset );
		}
	}
	return excess;
}

static bool lpBoundsInside( lpAABB inner, lpAABB outer, float margin )
{
	return inner.lowerBound.x >= outer.lowerBound.x - margin && inner.lowerBound.y >= outer.lowerBound.y - margin &&
		   inner.lowerBound.z >= outer.lowerBound.z - margin && inner.upperBound.x <= outer.upperBound.x + margin &&
		   inner.upperBound.y <= outer.upperBound.y + margin && inner.upperBound.z <= outer.upperBound.z + margin;
}

void lpFractureCheck_Containment( lpFractureCheck* check, lpShape* const* inner, int innerCount, lpShape* const* outer,
								  int outerCount )
{
	lpXPoly* xouter = lpAlloc( sizeof( lpXPoly ) * (size_t)( outerCount + 1 ) );
	for ( int o = 0; o < outerCount; ++o )
	{
		lpXOf( outer[o], xouter + o );
	}
	for ( int i = 0; i < innerCount; ++i )
	{
		double best = DBL_MAX;
		// Inside when one cell's planes hold every vertex, exactly (the floats' excess is then rounding)
		bool held = false;
		lpXOf( inner[i], xouter + outerCount );
		for ( int o = 0; o < outerCount && held == false; ++o )
		{
			held = lpXPoly_Contains( xouter + o, xouter + outerCount );
		}
		if ( held )
		{
			check->keepersChecked += 1;
			continue;
		}
		// In none: a violation, sized by how far its floats reach out of the cell that holds them best
		for ( int pass = 0; pass < 2 && best == DBL_MAX; ++pass )
		{
			for ( int o = 0; o < outerCount; ++o )
			{
				if ( pass == 0 && lpBoundsInside( inner[i]->bounds, outer[o]->bounds, 1e-3f ) == false )
				{
					continue; // the second pass tries every cell
				}
				double e = lpExcess( inner[i], outer[o] );
				best = e < best ? e : best;
			}
		}
		check->keepersChecked += 1;
		check->containViolations += 1;
		check->maxContainExcess = lpMaxD( check->maxContainExcess, best );
	}
	lpFree( xouter );
}

void lpFractureCheck_Chips( lpFractureCheck* check, const lpShape* cell, lpShape* const* chips, int count )
{
	lpXPoly* xchips = lpAlloc( sizeof( lpXPoly ) * (size_t)( count > 0 ? count : 1 ) );
	double whole = lpXVolume( cell, xchips );
	double sum = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		lpXOf( chips[i], xchips + i );
		double volume, centroid[3];
		lpXPoly_ComputeMassPrecise( xchips + i, &volume, centroid );
		sum += volume;
	}
	double error = whole > 0.0 ? fabs( sum - whole ) / whole : 1.0;
	double overlap = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		for ( int j = i + 1; j < count; ++j )
		{
			double v = lpXClippedMeasure( xchips + i, xchips + j, -1, NULL, 0, &check->measuresHalved );
			check->validatorOverflows += v < 0.0 ? 1 : 0;
			overlap = lpMaxD( overlap, v );
		}
	}
	lpFree( xchips );
	check->chipSets += 1;
	check->chipViolations += error > LP_CHECK_TILING || overlap > 0.0 ? 1 : 0;
	check->chipMaxTilingError = lpMaxD( check->chipMaxTilingError, error );
	check->chipMaxOverlap = lpMaxD( check->chipMaxOverlap, overlap );
}

void lpFractureJob_Validate( const lpFractureJob* job, lpFractureCheck* check )
{
	if ( job->cellCount < 2 )
	{
		return; // the piece stayed whole
	}
	check->jobs += 1;
	check->outputCells += job->cellCount;

	// a to c: the pattern again (a pure function of the snapshot), in the body frame, against the parent there: the
	// job's own exact polyhedron
	lpShape** pattern = lpAlloc( sizeof( lpShape* ) * LP_MAX_SITES );
	int* sites = lpAlloc( sizeof( int ) * LP_MAX_SITES );
	lpFractureWork* work = lpFractureWork_Create();
	int count = lpFracture_RunPattern( job, work, pattern, sites, NULL, NULL );
	lpFractureWork_Destroy( work );
	check->patternCells += count;
	lpXPoly* xparent = lpAlloc( sizeof( lpXPoly ) );
	lpXPoly_FromForm( job->poly.faces, job->poly.faceCount, job->poly.indices, job->poly.indexCount, job->poly.vertexCount,
					  job->planes, (const uint8_t( * )[3])job->triples, xparent );
	lpFractureCheck_Tiling( check, xparent, pattern, count );
	lpFree( xparent );
	lpFractureCheck_Overlap( check, pattern, count );
	lpFractureCheck_Siblings( check, job->planes, job->poly.faceCount, pattern, count );

	// The job again without its chips, from its own snapshot: the cells after the merge and before the chips
	lpFractureJob* plain = NULL;
	const lpFractureJob* merged = job;
	if ( job->chipSplits > 0 )
	{
		uint8_t* bytes = lpAlloc( LP_JOB_SNAPSHOT_MAX );
		plain = lpFractureJob_Create();
		int size = lpFractureJob_Write( job, bytes, LP_JOB_SNAPSHOT_MAX );
		bool read = lpFractureJob_Read( plain, bytes, size );
		lpFree( bytes );
		if ( read )
		{
			plain->chipSplits = 0;
			lpFracture_RunJob( plain );
			plain->chipSplits = job->chipSplits;
			merged = plain;
		}
		else
		{
			check->chipMismatches += 1; // its own snapshot did not read back: never
			lpFractureJob_Destroy( plain );
			plain = NULL;
		}
	}

	// e: the keepers before the merge (classified as the job did) inside its cells after
	lpShape** keepers = lpAlloc( sizeof( lpShape* ) * LP_MAX_SITES );
	int keeperCount = 0;
	for ( int i = 0; i < count; ++i )
	{
		if ( lpFracture_ClassifyCell( job, pattern[i], sites[i] ) == lp_cellKeep )
		{
			keepers[keeperCount++] = pattern[i];
		}
	}
	lpFractureCheck_Containment( check, keepers, keeperCount, merged->cells, merged->cellCount );
	lpFree( keepers );

	// f: the chips made again tile their ghost cell, and with the cells left whole they are the job's own, in its order
	if ( plain != NULL )
	{
		int cellCount = plain->cellCount;
		for ( int i = 0; i < plain->cellCount; ++i )
		{
			lpShape* chips[4];
			int chipCount = 0;
			if ( plain->cellClass[i] == lp_cellGhost )
			{
				chipCount = lpFracture_ChipGhost( plain, i, cellCount, chips, NULL );
			}
			const lpShape* first = chipCount > 0 ? chips[0] : plain->cells[i];
			bool same = i < job->cellCount && job->cells[i]->digest == first->digest;
			for ( int k = 1; k < chipCount; ++k )
			{
				int at = cellCount + k - 1;
				same = same && at < job->cellCount && job->cells[at]->digest == chips[k]->digest;
			}
			check->chipMismatches += same ? 0 : 1;
			if ( chipCount > 0 )
			{
				lpFractureCheck_Chips( check, plain->cells[i], chips, chipCount );
				cellCount += chipCount - 1;
			}
			for ( int k = 0; k < chipCount; ++k )
			{
				lpShape_Destroy( chips[k] );
			}
		}
		check->chipMismatches += cellCount == job->cellCount ? 0 : 1;
	}

	// d and g: the job's own cells
	lpFractureCheck_Cells( check, job->cells, job->cellCount );

	// h: the hulls of those that need one, as the job made them
	for ( int i = 0; i < job->cellCount; ++i )
	{
		uint8_t cls = job->cellClass[i];
		if ( cls == lp_cellKeep || cls == lp_cellLight || cls == lp_cellFull )
		{
			lpFractureCheck_Hull( check, job->cells[i], job->hulls[i], job->hullPaths[i], job->hullWelded[i] );
		}
	}

	for ( int i = 0; i < count; ++i )
	{
		lpShape_Destroy( pattern[i] );
	}
	lpFree( pattern );
	lpFree( sites );
	lpFractureJob_Destroy( plain );
}

// ---- the parts a scene authored ----

void lpWorld_CensusParts( const lpWorld* world, lpPartCensus* census )
{
	memset( census, 0, sizeof( *census ) );
	lpShapeCensus_Init( &census->all );
	lpShapeCensus_Init( &census->noGround );
	for ( int i = 0; i < world->pieces.count; ++i )
	{
		const lpPiece* p = world->pieces.data + i;
		if ( p->body < 0 || p->shape == NULL )
		{
			continue;
		}
		census->parts += 1;
		lpShapeCensus_Add( &census->all, p->shape );
		if ( p->material == lp_ground )
		{
			census->groundParts += 1;
		}
		else
		{
			lpShapeCensus_Add( &census->noGround, p->shape );
		}
	}
}
