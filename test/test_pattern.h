// SPDX-License-Identifier: MIT
// The pattern stage of a fracture job on a polyhedron of the test's own. The engine has one fracture path (fracture.h:
// exact, from a piece's exact shape), so a test that wants the cells of a pattern makes the job a piece would give:
// the parent made exact as an authored part of its corners is, the cut in a frame at its centroid as impact.c sets it
// up, and the cells out in the parent's own frame.
#pragma once

#include "fcheck.h"
#include "fracture.h"
#include "geom.h"
#include "xhull.h"
#include "xpoly.h"

#include <stdlib.h>
#include <string.h>

// The exact shape of some points, made as an authored part is (clusters and all); NULL when it makes none
static inline lpShape* ExactShape( const lpVec3* points, int count, uint8_t material )
{
	lpXPoly* exact = malloc( sizeof( lpXPoly ) + sizeof( lpXWork ) );
	lpShape* shape = NULL;
	if ( lpXPoly_FromPoints( points, count, material, exact, (lpXWork*)( exact + 1 ) ) == lp_xBuilt )
	{
		shape = lpShape_CreateExact( exact );
	}
	free( exact );
	return shape;
}

// The job of input, which is in the parent's own frame (its parent's corners and its impact), the frame of a piece's
// body: the job's copy is in the job's frame, and the masonry grid starts at the parent frame's origin with the
// plan about the impact, as for a piece (input's gridOrigin and gridImpact are not read). NULL when the corners make
// no exact polyhedron. `made` (may be NULL) receives the exact parent's float polyhedron: the cells tile it, and its
// corners are the test's rounded to the grid. Free with lpFractureJob_Destroy.
static inline lpFractureJob* PatternJob( const lpFractureInput* input, lpPoly* made )
{
	const lpPoly* parent = input->parent;
	lpShape* shape = ExactShape( parent->vertices, parent->vertexCount, parent->faces[0].material );
	if ( shape == NULL )
	{
		return NULL;
	}
	lpFractureJob* job = lpFractureJob_Create();
	job->center = shape->centroid;
	lpShape_ToPoly( shape, &job->poly );
	if ( made != NULL )
	{
		*made = job->poly;
	}
	memcpy( job->planes, shape->planes, sizeof( lpIPlane ) * (size_t)shape->faceCount );
	memcpy( job->triples, shape->triples, 3 * (size_t)shape->vertexCount );
	lpShape_Destroy( shape );
	int32_t g[3] = { 1, 0, 0 };
	if ( lpLengthSquared( input->axis ) > 0.0f )
	{
		lpGeom_SnapAxis( lpNormalize( input->axis ), g );
	}
	for ( int i = 0; i < 3; ++i )
	{
		job->grain[i] = (int8_t)g[i];
	}
	lpPoly_Translate( &job->poly, lpNeg( job->center ) );
	job->localImpact = input->impact;
	job->input = *input;
	job->input.parent = &job->poly;
	job->input.impact = lpSub( input->impact, job->center );
	job->input.gridOrigin = lpNeg( job->center );
	job->input.gridImpact = input->impact;
	return job;
}

// The cells of input's pattern (new shapes, the caller's) and their count; -1 when the parent cannot be made exact.
// sites and stats may be NULL.
static inline int PatternCells( const lpFractureInput* input, lpShape** cells, int* sites, lpFractureStats* stats, lpPoly* made )
{
	lpFractureJob* job = PatternJob( input, made );
	if ( job == NULL )
	{
		return -1;
	}
	int ignored[LP_MAX_SITES];
	lpFractureWork* work = lpFractureWork_Create();
	int count = lpFracture_RunPattern( job, work, cells, sites != NULL ? sites : ignored, stats, NULL );
	lpFractureWork_Destroy( work );
	lpFractureJob_Destroy( job );
	return count;
}
