// SPDX-License-Identifier: MIT
// Box3D's quickhull for the tests that test it or measure ours against it (src/phys_extra.h). The engine calls
// neither quickhull nor GJK since milestone 11a's C8: a piece's polyhedron is exact (xhull.h) and its physics hull
// comes from its own faces (whull.h).
#pragma once

#include "phys_extra.h"
#include "poly.h"

// Quickhull's hull as a float polyhedron: its vertices, loops and planes. False when it has more than a polyhedron
// holds.
static inline bool QuickPolyFromHull( lpPoly* poly, const lpPhysHull* hull, uint8_t material )
{
	if ( hull == NULL )
	{
		return false;
	}
	int vertexCount = lpPhys_GetHullVertexCount( hull );
	int faceCount = lpPhys_GetHullFaceCount( hull );
	if ( vertexCount > LP_POLY_MAX_VERTICES || faceCount > LP_POLY_MAX_FACES )
	{
		return false;
	}
	for ( int i = 0; i < vertexCount; ++i )
	{
		poly->vertices[i] = lpPhys_GetHullPoint( hull, i );
	}
	poly->vertexCount = vertexCount;

	int indexCount = 0;
	for ( int f = 0; f < faceCount; ++f )
	{
		lpFace* face = poly->faces + f;
		face->first = (uint16_t)indexCount;
		face->material = material;
		face->tag = LP_TAG_EXTERIOR;
		face->plane = lpPhys_GetHullPlane( hull, f );
		int room = LP_POLY_MAX_INDICES - indexCount;
		int count = lpPhys_GetHullFace( hull, f, poly->indices + indexCount, room < 255 ? room : 255 );
		if ( count < 0 )
		{
			return false;
		}
		indexCount += count;
		face->count = (uint8_t)count;
	}
	poly->faceCount = faceCount;
	poly->indexCount = indexCount;
	return true;
}

// The float polyhedron of some points, by quickhull. False when quickhull builds none.
static inline bool QuickPoly( lpPoly* poly, const lpVec3* points, int count, uint8_t material )
{
	lpPhysHull* hull = lpPhys_CreateHull( points, count, LP_POLY_MAX_VERTICES );
	if ( hull == NULL )
	{
		return false;
	}
	bool ok = QuickPolyFromHull( poly, hull, material );
	lpPhys_DestroyHull( hull );
	return ok;
}

// Quickhull of a shape's vertices; none for a thin shape, as the engine made none (lpShape_IsThin)
static inline lpPhysHull* QuickHull( const lpShape* shape )
{
	if ( lpShape_IsThin( shape ) )
	{
		return NULL;
	}
	return lpPhys_CreateHull( shape->vertices, shape->vertexCount, LP_PHYS_MAX_POINTS );
}
