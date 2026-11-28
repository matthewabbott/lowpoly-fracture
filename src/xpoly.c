// SPDX-License-Identifier: MIT

#include "xpoly.h"

#include <math.h>

void lpXPoly_Copy( lpXPoly* out, const lpXPoly* in )
{
	LP_ASSERT( out != in );
	size_t vertexCount = (size_t)in->vertexCount;
	out->vertexCount = in->vertexCount;
	out->faceCount = in->faceCount;
	out->indexCount = in->indexCount;
	memcpy( out->vertices, in->vertices, sizeof( lpIVertex ) * vertexCount );
	memcpy( out->approx, in->approx, sizeof( in->approx[0] ) * vertexCount );
	memcpy( out->triples, in->triples, sizeof( in->triples[0] ) * vertexCount );
	memcpy( out->faces, in->faces, sizeof( lpXFace ) * (size_t)in->faceCount );
	memcpy( out->indices, in->indices, (size_t)in->indexCount );
}

static void lpXApprox( const lpIVertex* v, double out[3] )
{
	double w = lpI128_ToDouble( v->w ); // as lpGeom_Ratio, bit for bit
	out[0] = lpI128_ToDouble( v->x ) / w;
	out[1] = lpI128_ToDouble( v->y ) / w;
	out[2] = lpI128_ToDouble( v->z ) / w;
}

// ---- the clip ----

// A polyhedron's topology as the clip reads it, from either form (the vertices' points stay with the caller)
typedef struct lpXClipIn
{
	int vertexCount;
	int faceCount;
	const lpXFace* faces;
	const uint8_t* indices;
	const uint8_t ( *triples )[3];
} lpXClipIn;

// And as it writes it, with what the caller needs to place the vertices: the input vertex each kept one is (kept output
// vertices come first, in input order: map), and the two input faces of each edge crossing the plane, whose meeting with
// the plane is output vertex keptCount + c
typedef struct lpXClipOut
{
	lpXFace* faces;
	uint8_t* indices;
	uint8_t ( *triples )[3];
	int vertexCount;
	int faceCount;
	int indexCount;
	int keptCount;
	int crossCount;
	int map[LP_XPOLY_MAX_VERTICES]; // input vertex -> output vertex, or -1
	int8_t crossFaces[LP_XPOLY_MAX_VERTICES][2];
} lpXClipOut;

// The edges a clip finds crossing its plane, keyed by their sorted vertex pair (lpXClipTopology)
typedef struct lpXCrossings
{
	uint8_t a[LP_XPOLY_MAX_VERTICES];
	uint8_t b[LP_XPOLY_MAX_VERTICES];
	int count;
} lpXCrossings;

// The crossing of face f's edge cur -> next: found (the edge's other face named it) or made, with its output vertex
// (counted in outVertexCount, a corner of the cap). Its index, or -1 when the output is out of vertices.
static int lpXCrossingOf( lpXCrossings* crossings, int8_t ( *crossFaces )[2], int* outVertexCount, bool* onCap, int8_t* capNext,
						  int8_t ( *capFaces )[2], int cur, int next, int f )
{
	uint8_t a = (uint8_t)( cur < next ? cur : next );
	uint8_t b = (uint8_t)( cur < next ? next : cur );
	int c = 0;
	while ( c < crossings->count && ( crossings->a[c] != a || crossings->b[c] != b ) )
	{
		c += 1;
	}
	if ( c < crossings->count )
	{
		LP_ASSERT( crossFaces[c][1] < 0 );
		crossFaces[c][1] = (int8_t)f;
		return c;
	}
	if ( *outVertexCount >= LP_XPOLY_MAX_VERTICES )
	{
		return -1;
	}
	crossings->a[c] = a;
	crossings->b[c] = b;
	crossFaces[c][0] = (int8_t)f;
	crossFaces[c][1] = -1;
	crossings->count += 1;
	int v = ( *outVertexCount )++;
	onCap[v] = true;
	capNext[v] = -1;
	capFaces[v][0] = -1;
	capFaces[v][1] = -1;
	return c;
}

// The clip's one implementation of its decisions, for lpXPoly_ClipCounted and lpXCell_Clip: from every vertex's exact
// class (side: -1 inside, 0 on the plane, 1 outside), the faces kept and cut, their loops, the cap, every vertex's triple
// and the crossings. Counted into stats; the caller counts nothing.
static lpClipResult lpXClipTopology( const lpXClipIn* in, const int8_t* side, const lpIPlane* plane, uint8_t material, int32_t tag,
									 lpXClipOut* out, lpXClipStats* stats )
{
	int vertexCount = in->vertexCount;
	int insideCount = 0;
	int outsideCount = 0;
	for ( int i = 0; i < vertexCount; ++i )
	{
		insideCount += side[i] < 0 ? 1 : 0;
		outsideCount += side[i] > 0 ? 1 : 0;
	}
	if ( stats != NULL )
	{
		stats->clips += 1;
		stats->classifications += vertexCount;
	}

	// Nothing outside (a vertex, an edge or a face may lie in the plane): the closed half-space holds it all. Nothing
	// strictly inside: what is left is a face, an edge or a vertex at most, no volume.
	if ( outsideCount == 0 )
	{
		if ( stats != NULL )
		{
			stats->unchanged += 1;
		}
		return lp_clipUnchanged;
	}
	if ( insideCount == 0 )
	{
		if ( stats != NULL )
		{
			stats->empty += 1;
		}
		return lp_clipEmpty;
	}

	// A proper cut: the plane goes through the interior, so no face lies in it, the cap is a convex polygon, and every
	// vertex on the plane is one of its corners.
	lpClipResult result = lp_clipOverflow;
	int* map = out->map;
	uint8_t( *triples )[3] = out->triples;
	int8_t capNext[LP_XPOLY_MAX_VERTICES]; // the cap's loop: capNext[b] = a for a face's cut edge a -> b
	int8_t capFaces[LP_XPOLY_MAX_VERTICES][2]; // the faces of the two cap edges at an on-plane vertex (out indices)
	bool onCap[LP_XPOLY_MAX_VERTICES];
	int outVertexCount = 0;
	for ( int i = 0; i < vertexCount; ++i )
	{
		if ( side[i] > 0 )
		{
			map[i] = -1;
			continue;
		}
		int v = outVertexCount++;
		map[i] = v;
		memcpy( triples[v], in->triples[i], sizeof( triples[v] ) ); // input faces, remapped below
		onCap[v] = side[i] == 0;
		capNext[v] = -1;
		capFaces[v][0] = -1;
		capFaces[v][1] = -1;
	}
	int keptCount = outVertexCount;

	// Edges crossing the plane strictly (one end inside, one outside), keyed by their sorted vertex pair: the new vertex
	// is made once (by the caller), from the edge's two faces and the plane, after both faces have named themselves
	lpXCrossings crossings;
	crossings.count = 0;
	int8_t( *crossFaces )[2] = out->crossFaces;

	int faceMap[LP_XPOLY_MAX_FACES];
	int outFaceCount = 0;
	int outIndexCount = 0;
	int capEdges = 0;
	for ( int f = 0; f < in->faceCount; ++f )
	{
		const lpXFace* face = in->faces + f;
		const uint8_t* loop = in->indices + face->first;
		int count = face->count;

		// Kept only with a vertex strictly inside: a face meeting the plane in a vertex or an edge from outside has
		// nothing left with area. Its classes at once, without a branch a vertex (C2b): the smallest, the largest, and
		// how many vertices lie on the plane.
		int lowest = 1;
		int highest = -1;
		int onPlane = 0;
		for ( int k = 0; k < count; ++k )
		{
			int s = side[loop[k]];
			lowest = s < lowest ? s : lowest;
			highest = s > highest ? s : highest;
			onPlane += s == 0 ? 1 : 0;
		}
		if ( lowest >= 0 )
		{
			faceMap[f] = -1;
			continue;
		}
		if ( outFaceCount + 1 >= LP_XPOLY_MAX_FACES ) // and the cap
		{
			goto done;
		}

		int first = outIndexCount;
		if ( highest < 0 )
		{
			// Strictly inside: kept as it is, its loop mapped (what the general loop below makes of it: no crossing, no
			// vertex on the plane, so no cut edge)
			if ( outIndexCount + count > LP_XPOLY_MAX_INDICES )
			{
				goto done;
			}
			for ( int k = 0; k < count; ++k )
			{
				out->indices[outIndexCount + k] = (uint8_t)map[loop[k]];
			}
			outIndexCount += count;
			int g = outFaceCount++;
			faceMap[f] = g;
			lpXFace* outFace = out->faces + g;
			*outFace = *face;
			outFace->first = (uint16_t)first;
			continue;
		}
		if ( onPlane == 0 )
		{
			// Across the plane with no vertex on it: one run of vertices inside and one outside, so one edge leaves the
			// inside (exit) and one comes back (entry). What the general loop below makes of it, without its branch a
			// vertex: the inside run with the two crossings where they fall, the crossings found in loop order, and the
			// cut edge from the exit's crossing to the entry's.
			int exitK = 0;
			int entryK = 0;
			int kept = 0;
			for ( int k = 0; k < count; ++k )
			{
				int a = side[loop[k]] < 0 ? 1 : 0;
				int b = side[loop[k + 1 < count ? k + 1 : 0]] < 0 ? 1 : 0;
				exitK = a > b ? k : exitK;
				entryK = a < b ? k : entryK;
				kept += a;
			}
			if ( outIndexCount + kept + 2 > LP_XPOLY_MAX_INDICES )
			{
				goto done;
			}
			int firstK = entryK < exitK ? entryK : exitK;
			int secondK = entryK < exitK ? exitK : entryK;
			int c0 = lpXCrossingOf( &crossings, crossFaces, &outVertexCount, onCap, capNext, capFaces, loop[firstK],
									loop[firstK + 1 < count ? firstK + 1 : 0], f );
			if ( c0 < 0 )
			{
				goto done;
			}
			int c1 = lpXCrossingOf( &crossings, crossFaces, &outVertexCount, onCap, capNext, capFaces, loop[secondK],
									loop[secondK + 1 < count ? secondK + 1 : 0], f );
			if ( c1 < 0 )
			{
				goto done;
			}
			uint8_t entryVertex = (uint8_t)( keptCount + ( entryK < exitK ? c0 : c1 ) );
			uint8_t exitVertex = (uint8_t)( keptCount + ( entryK < exitK ? c1 : c0 ) );
			uint8_t* o = out->indices + outIndexCount;
			int n = 0;
			if ( entryK < exitK )
			{
				// Entry, the inside run, exit
				o[n++] = entryVertex;
				for ( int k = entryK + 1; k <= exitK; ++k )
				{
					o[n++] = (uint8_t)map[loop[k]];
				}
				o[n++] = exitVertex;
			}
			else
			{
				// The run's start, exit, entry, the run's end
				for ( int k = 0; k <= exitK; ++k )
				{
					o[n++] = (uint8_t)map[loop[k]];
				}
				o[n++] = exitVertex;
				o[n++] = entryVertex;
				for ( int k = entryK + 1; k < count; ++k )
				{
					o[n++] = (uint8_t)map[loop[k]];
				}
			}
			LP_ASSERT( n == kept + 2 );
			outIndexCount += n;
			int g = outFaceCount++;
			faceMap[f] = g;
			lpXFace* outFace = out->faces + g;
			*outFace = *face;
			outFace->first = (uint16_t)first;
			outFace->count = (uint8_t)n;
			if ( capNext[entryVertex] >= 0 || capFaces[exitVertex][1] >= 0 )
			{
				LP_ASSERT( false ); // a vertex on two cut edges of one side: the input is not a valid polyhedron
				result = lp_clipFailed;
				goto done;
			}
			capNext[entryVertex] = (int8_t)exitVertex;
			capFaces[entryVertex][0] = (int8_t)g;
			capFaces[exitVertex][1] = (int8_t)g;
			capEdges += 1;
			continue;
		}

		// The general case: a face with vertices on the plane
		for ( int k = 0; k < count; ++k )
		{
			int cur = loop[k];
			int next = loop[k + 1 < count ? k + 1 : 0];
			if ( side[cur] <= 0 )
			{
				if ( outIndexCount >= LP_XPOLY_MAX_INDICES )
				{
					goto done;
				}
				out->indices[outIndexCount++] = (uint8_t)map[cur];
			}
			if ( side[cur] * side[next] < 0 )
			{
				int c = lpXCrossingOf( &crossings, crossFaces, &outVertexCount, onCap, capNext, capFaces, cur, next, f );
				if ( c < 0 || outIndexCount >= LP_XPOLY_MAX_INDICES )
				{
					goto done;
				}
				out->indices[outIndexCount++] = (uint8_t)( keptCount + c );
			}
		}

		int outCount = outIndexCount - first;
		LP_ASSERT( outCount >= 3 );
		int g = outFaceCount++;
		faceMap[f] = g;
		lpXFace* outFace = out->faces + g;
		*outFace = *face;
		outFace->first = (uint16_t)first;
		outFace->count = (uint8_t)outCount;

		// Its cut edge: the one pair of neighbours on the plane (the face meets the plane in a chord, of which a strictly
		// convex polygon has at most two corners); the cap runs it the other way
		const uint8_t* outLoop = out->indices + first;
		for ( int k = 0; k < outCount; ++k )
		{
			int a = outLoop[k];
			int b = outLoop[k + 1 < outCount ? k + 1 : 0];
			if ( onCap[a] && onCap[b] )
			{
				if ( capNext[b] >= 0 || capFaces[a][1] >= 0 )
				{
					LP_ASSERT( false ); // a vertex on two cut edges of one side: the input is not a valid polyhedron
					result = lp_clipFailed;
					goto done;
				}
				capNext[b] = (int8_t)a;
				capFaces[b][0] = (int8_t)g;
				capFaces[a][1] = (int8_t)g;
				capEdges += 1;
				break;
			}
		}
	}

	// The cap: last, after the kept faces
	int cap = outFaceCount;
	if ( cap >= LP_XPOLY_MAX_FACES || outIndexCount + capEdges > LP_XPOLY_MAX_INDICES )
	{
		goto done;
	}

	// The new vertices' triples: the edge's two faces and the cap (the caller makes each from the two faces' planes and
	// the cutting plane, which Cramer's rule gives the same from either face's side and from the negated plane: geom.h)
	for ( int c = 0; c < crossings.count; ++c )
	{
		LP_ASSERT( crossFaces[c][1] >= 0 );
		if ( crossFaces[c][1] < 0 )
		{
			result = lp_clipFailed; // an edge in one face only: the input is not closed
			goto done;
		}
		int v = keptCount + c;
		triples[v][0] = (uint8_t)faceMap[crossFaces[c][0]];
		triples[v][1] = (uint8_t)faceMap[crossFaces[c][1]];
		triples[v][2] = (uint8_t)cap;
	}

	// Kept vertices' triples in the new face indices; one that lost a face lay on the plane, and takes the cap and the
	// faces of its two cap edges, whose planes meet only there
	int repicked = 0;
	for ( int v = 0; v < keptCount; ++v )
	{
		uint8_t* t = triples[v];
		int t0 = faceMap[t[0]], t1 = faceMap[t[1]], t2 = faceMap[t[2]];
		if ( t0 >= 0 && t1 >= 0 && t2 >= 0 )
		{
			t[0] = (uint8_t)t0;
			t[1] = (uint8_t)t1;
			t[2] = (uint8_t)t2;
			continue;
		}
		LP_ASSERT( onCap[v] && capFaces[v][0] >= 0 && capFaces[v][1] >= 0 );
		if ( capFaces[v][0] < 0 || capFaces[v][1] < 0 )
		{
			result = lp_clipFailed;
			goto done;
		}
		t[0] = (uint8_t)cap;
		t[1] = (uint8_t)capFaces[v][0];
		t[2] = (uint8_t)capFaces[v][1];
		repicked += 1;
	}

	// Chain the cap from its lowest vertex
	{
		int start = 0;
		while ( start < outVertexCount && capNext[start] < 0 )
		{
			start += 1;
		}
		int capFirst = outIndexCount;
		int v = start;
		int capCount = 0;
		do
		{
			if ( v < 0 || capCount >= capEdges )
			{
				LP_ASSERT( false ); // the cut edges do not close into one loop: the input is not a valid polyhedron
				result = lp_clipFailed;
				goto done;
			}
			out->indices[outIndexCount++] = (uint8_t)v;
			capCount += 1;
			v = capNext[v];
		}
		while ( v != start );
		if ( capCount != capEdges || capCount < 3 )
		{
			LP_ASSERT( false );
			result = lp_clipFailed;
			goto done;
		}
		lpXFace* capFace = out->faces + cap;
		capFace->plane = *plane;
		capFace->first = (uint16_t)capFirst;
		capFace->count = (uint8_t)capCount;
		capFace->material = material;
		capFace->tag = tag;
	}

	out->vertexCount = outVertexCount;
	out->faceCount = cap + 1;
	out->indexCount = outIndexCount;
	out->keptCount = keptCount;
	out->crossCount = crossings.count;
	result = lp_clipCut;
	if ( stats != NULL )
	{
		stats->cut += 1;
		stats->touching += insideCount + outsideCount < vertexCount ? 1 : 0;
		stats->vertices += crossings.count;
		stats->repicked += repicked;
	}

done:
	if ( stats != NULL && result == lp_clipOverflow )
	{
		stats->overflows += 1;
	}
	return result;
}

// Crossing c's new vertex, where its edge's two faces meet the plane
static void lpXCrossing( const lpXClipIn* in, const lpXClipOut* out, int c, const lpIPlane* plane, lpIVertex* vertex )
{
	bool met = lpIVertex_FromPlanes( &in->faces[out->crossFaces[c][0]].plane, &in->faces[out->crossFaces[c][1]].plane, plane,
									 vertex );
	LP_ASSERT( met ); // the edge crosses the plane strictly, so its line and the plane meet in one point
	(void)met;
}

lpClipResult lpXPoly_ClipCounted( const lpXPoly* in, const lpIPlane* plane, uint8_t material, int32_t tag, lpXPoly* out,
								  lpXClipStats* stats )
{
	LP_ASSERT( in != out );
	int8_t side[LP_XPOLY_MAX_VERTICES];
	lpDPlane doubles = lpIPlane_ToDouble( plane );
	for ( int i = 0; i < in->vertexCount; ++i )
	{
		side[i] = (int8_t)lpIVertex_ClassifyFrom( in->vertices + i, in->approx[i], plane, &doubles );
	}
	lpXClipIn view = { in->vertexCount, in->faceCount, in->faces, in->indices, (const uint8_t( * )[3])in->triples };
	lpXClipOut cut;
	cut.faces = out->faces;
	cut.indices = out->indices;
	cut.triples = out->triples;
	lpClipResult result = lpXClipTopology( &view, side, plane, material, tag, &cut, stats );
	if ( result != lp_clipCut )
	{
		return result;
	}
	for ( int i = 0; i < in->vertexCount; ++i )
	{
		int v = cut.map[i];
		if ( v >= 0 )
		{
			out->vertices[v] = in->vertices[i];
			memcpy( out->approx[v], in->approx[i], sizeof( out->approx[v] ) );
		}
	}
	for ( int c = 0; c < cut.crossCount; ++c )
	{
		int v = cut.keptCount + c;
		lpXCrossing( &view, &cut, c, plane, out->vertices + v );
		lpXApprox( out->vertices + v, out->approx[v] );
	}
	out->vertexCount = cut.vertexCount;
	out->faceCount = cut.faceCount;
	out->indexCount = cut.indexCount;
	return lp_clipCut;
}

lpClipResult lpXPoly_Clip( const lpXPoly* in, const lpIPlane* plane, uint8_t material, int32_t tag, lpXPoly* out )
{
	return lpXPoly_ClipCounted( in, plane, material, tag, out, NULL );
}

// ---- the vertex pool ----

void lpXPool_Load( lpXPool* pool, const lpXPoly* poly, lpXCell* cell )
{
	size_t vertexCount = (size_t)poly->vertexCount;
	memcpy( pool->vertices, poly->vertices, sizeof( lpIVertex ) * vertexCount );
	memcpy( pool->approx, poly->approx, sizeof( poly->approx[0] ) * vertexCount );
	pool->count = poly->vertexCount;
	pool->base = poly->vertexCount;
	pool->compactions = 0;
	cell->vertexCount = poly->vertexCount;
	cell->faceCount = poly->faceCount;
	cell->indexCount = poly->indexCount;
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		cell->refs[i] = (uint16_t)i;
	}
	memcpy( cell->triples, poly->triples, sizeof( poly->triples[0] ) * vertexCount );
	memcpy( cell->faces, poly->faces, sizeof( lpXFace ) * (size_t)poly->faceCount );
	memcpy( cell->indices, poly->indices, (size_t)poly->indexCount );
}

void lpXPool_Reserve( lpXPool* pool, lpXCell* cell )
{
	if ( pool->count + LP_XPOLY_MAX_VERTICES <= LP_XPOOL_CAPACITY )
	{
		return;
	}
	// The cell's references increase, so each vertex above the base moves down (or stays) and none is overwritten before
	// it moves
	int to = pool->base;
	for ( int i = 0; i < cell->vertexCount; ++i )
	{
		int from = cell->refs[i];
		if ( from < pool->base )
		{
			continue;
		}
		LP_ASSERT( from >= to );
		if ( from != to )
		{
			pool->vertices[to] = pool->vertices[from];
			memcpy( pool->approx[to], pool->approx[from], sizeof( pool->approx[to] ) );
		}
		cell->refs[i] = (uint16_t)to;
		to += 1;
	}
	pool->count = to;
	pool->compactions += 1;
}

lpClipResult lpXCell_Clip( const lpXCell* in, lpXPool* pool, const lpIPlane* plane, uint8_t material, int32_t tag, lpXCell* out,
						   lpXClipStats* stats )
{
	LP_ASSERT( in != out );
	int8_t side[LP_XPOLY_MAX_VERTICES];
	lpDPlane doubles = lpIPlane_ToDouble( plane );
	for ( int i = 0; i < in->vertexCount; ++i )
	{
		int ref = in->refs[i];
		side[i] = (int8_t)lpIVertex_ClassifyFrom( pool->vertices + ref, pool->approx[ref], plane, &doubles );
	}
	lpXClipIn view = { in->vertexCount, in->faceCount, in->faces, in->indices, (const uint8_t( * )[3])in->triples };
	lpXClipOut cut;
	cut.faces = out->faces;
	cut.indices = out->indices;
	cut.triples = out->triples;
	lpClipResult result = lpXClipTopology( &view, side, plane, material, tag, &cut, stats );
	if ( result != lp_clipCut )
	{
		return result;
	}
	if ( pool->count + cut.crossCount > LP_XPOOL_CAPACITY )
	{
		LP_ASSERT( false ); // the caller did not reserve
		if ( stats != NULL )
		{
			stats->overflows += 1;
		}
		return lp_clipOverflow;
	}
	for ( int i = 0; i < in->vertexCount; ++i )
	{
		int v = cut.map[i];
		if ( v >= 0 )
		{
			out->refs[v] = in->refs[i];
		}
	}
	for ( int c = 0; c < cut.crossCount; ++c )
	{
		int p = pool->count + c;
		lpXCrossing( &view, &cut, c, plane, pool->vertices + p );
		lpXApprox( pool->vertices + p, pool->approx[p] );
		out->refs[cut.keptCount + c] = (uint16_t)p;
	}
	pool->count += cut.crossCount;
	out->vertexCount = cut.vertexCount;
	out->faceCount = cut.faceCount;
	out->indexCount = cut.indexCount;
	return lp_clipCut;
}

void lpXCell_Copy( lpXCell* out, const lpXCell* in )
{
	LP_ASSERT( out != in );
	size_t vertexCount = (size_t)in->vertexCount;
	out->vertexCount = in->vertexCount;
	out->faceCount = in->faceCount;
	out->indexCount = in->indexCount;
	memcpy( out->refs, in->refs, sizeof( in->refs[0] ) * vertexCount );
	memcpy( out->triples, in->triples, sizeof( in->triples[0] ) * vertexCount );
	memcpy( out->faces, in->faces, sizeof( lpXFace ) * (size_t)in->faceCount );
	memcpy( out->indices, in->indices, (size_t)in->indexCount );
}

void lpXCell_ToPoly( const lpXCell* cell, const lpXPool* pool, lpXPoly* out )
{
	size_t vertexCount = (size_t)cell->vertexCount;
	out->vertexCount = cell->vertexCount;
	out->faceCount = cell->faceCount;
	out->indexCount = cell->indexCount;
	for ( int i = 0; i < cell->vertexCount; ++i )
	{
		int p = cell->refs[i];
		out->vertices[i] = pool->vertices[p];
		memcpy( out->approx[i], pool->approx[p], sizeof( out->approx[i] ) );
	}
	memcpy( out->triples, cell->triples, sizeof( cell->triples[0] ) * vertexCount );
	memcpy( out->faces, cell->faces, sizeof( lpXFace ) * (size_t)cell->faceCount );
	memcpy( out->indices, cell->indices, (size_t)cell->indexCount );
}

// ---- building ----

// Box vertex i has coordinates (i&1 ? +r : -r, i&2 ? +r : -r, i&4 ? +r : -r); loops counter clockwise from outside,
// faces +x, -x, +y, -y, +z, -z (as poly.c's box)
static const uint8_t lp_xBoxLoops[6][4] = {
	{ 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 }, { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 },
};

static const lpIPlane lp_rangePlanes[6] = {
	{ { 1, 0, 0 }, LP_GRID_RANGE },	 { { -1, 0, 0 }, LP_GRID_RANGE }, { { 0, 1, 0 }, LP_GRID_RANGE },
	{ { 0, -1, 0 }, LP_GRID_RANGE }, { { 0, 0, 1 }, LP_GRID_RANGE },  { { 0, 0, -1 }, LP_GRID_RANGE },
};

// The box at the grid's range as a cell, the pool emptied for it (its vertices are no base: a compaction may move them)
static void lpXMakeRange( lpXPool* pool, lpXCell* cell )
{
	for ( int f = 0; f < 6; ++f )
	{
		lpXFace* face = cell->faces + f;
		face->plane = lp_rangePlanes[f];
		face->first = (uint16_t)( 4 * f );
		face->count = 4;
		face->material = 0;
		face->tag = LP_TAG_RANGE;
		memcpy( cell->indices + 4 * f, lp_xBoxLoops[f], 4 );
	}
	for ( int i = 0; i < 8; ++i )
	{
		uint8_t* t = cell->triples[i];
		t[0] = ( i & 1 ) ? 0 : 1;
		t[1] = ( i & 2 ) ? 2 : 3;
		t[2] = ( i & 4 ) ? 4 : 5;
		bool met = lpIVertex_FromPlanes( &lp_rangePlanes[t[0]], &lp_rangePlanes[t[1]], &lp_rangePlanes[t[2]],
										 pool->vertices + i );
		LP_ASSERT( met );
		(void)met;
		lpXApprox( pool->vertices + i, pool->approx[i] );
		cell->refs[i] = (uint16_t)i;
	}
	cell->vertexCount = 8;
	cell->faceCount = 6;
	cell->indexCount = 24;
	pool->count = 8;
	pool->base = 0;
	pool->compactions = 0;
}

lpXBuild lpXPoly_FromPlanes( const lpIPlane* planes, const uint8_t* materials, const int32_t* tags, int count, lpXPoly* out,
							 lpXWork* work )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( lpIPlane_IsValid( planes + i ) == false )
		{
			return lp_xBadPlane;
		}
	}
	lpXPool* pool = &work->pool;
	lpXCell* current = work->cells;
	lpXCell* next = work->cells + 1;
	lpXMakeRange( pool, current );
	for ( int i = 0; i < count; ++i )
	{
		uint8_t material = materials != NULL ? materials[i] : 0;
		int32_t tag = tags != NULL ? tags[i] : LP_TAG_EXTERIOR;
		// A plane on a face of the range box leaves the box unchanged: that face becomes the plane's
		for ( int f = 0; f < current->faceCount; ++f )
		{
			lpXFace* face = current->faces + f;
			if ( face->tag == LP_TAG_RANGE && lpIPlane_Equal( &face->plane, planes + i ) )
			{
				face->material = material;
				face->tag = tag;
			}
		}
		lpXPool_Reserve( pool, current );
		lpClipResult result = lpXCell_Clip( current, pool, planes + i, material, tag, next, NULL );
		if ( result == lp_clipCut )
		{
			lpXCell* t = current;
			current = next;
			next = t;
		}
		else if ( result == lp_clipEmpty )
		{
			return lp_xEmpty;
		}
		else if ( result != lp_clipUnchanged )
		{
			return lp_xOverflow; // lp_clipFailed cannot happen on the box and its cuts
		}
	}
	for ( int f = 0; f < current->faceCount; ++f )
	{
		if ( current->faces[f].tag == LP_TAG_RANGE )
		{
			return lp_xUnbounded;
		}
	}
	lpXCell_ToPoly( current, pool, out );
	return lp_xBuilt;
}

lpXBuild lpXPoly_MakeBox( lpVec3 h, lpTransform transform, uint8_t material, lpXPoly* out, lpXWork* work )
{
	static const lpVec3 axes[6] = {
		{ 1.0f, 0.0f, 0.0f }, { -1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f },
		{ 0.0f, -1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f, -1.0f },
	};
	lpIPlane planes[6];
	uint8_t materials[6];
	for ( int f = 0; f < 6; ++f )
	{
		lpVec3 e = axes[f];
		lpVec3 centre = lpTransformPoint( transform, (lpVec3){ e.x * h.x, e.y * h.y, e.z * h.z } );
		int32_t p[3];
		if ( lpGeom_GridPoint( centre.x, centre.y, centre.z, p ) == false ||
			 lpIPlane_MakeSnapped( lpRotateVector( transform.q, e ), LP_XPOLY_SNAP_BITS, p, planes + f, NULL ) == false )
		{
			return lp_xBadPlane;
		}
		materials[f] = material;
	}
	return lpXPoly_FromPlanes( planes, materials, NULL, 6, out, work );
}

lpXBuild lpXPoly_FromPoly( const lpPoly* poly, lpVec3 origin, lpXPoly* out, lpXWork* work )
{
	lpIPlane planes[LP_POLY_MAX_FACES];
	uint8_t materials[LP_POLY_MAX_FACES];
	int32_t tags[LP_POLY_MAX_FACES];
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpFace* face = poly->faces + f;
		double m[3] = { 0.0, 0.0, 0.0 };
		for ( int k = 0; k < face->count; ++k )
		{
			lpVec3 v = poly->vertices[poly->indices[face->first + k]];
			m[0] += (double)v.x;
			m[1] += (double)v.y;
			m[2] += (double)v.z;
		}
		double inv = 1.0 / (double)face->count;
		int32_t p[3];
		if ( lpGeom_GridPoint( m[0] * inv + (double)origin.x, m[1] * inv + (double)origin.y, m[2] * inv + (double)origin.z, p ) ==
				 false ||
			 lpIPlane_MakeSnapped( face->plane.normal, LP_XPOLY_SNAP_BITS, p, planes + f, NULL ) == false )
		{
			return lp_xBadPlane;
		}
		materials[f] = face->material;
		tags[f] = face->tag;
	}
	return lpXPoly_FromPlanes( planes, materials, tags, poly->faceCount, out, work );
}

// ---- floats and masses ----

void lpXPoly_Round( const lpXPoly* poly, lpVec3* rounded )
{
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		rounded[i] = lpIVertex_RoundToFloatFrom( poly->vertices + i, poly->approx[i] );
	}
}

// Volume and centroid of loops over points in doubles, tetrahedra from the points' mean (as lpPoly_ComputeMass)
static void lpXMass( const lpXPoly* poly, const double ( *p )[3], double* volume, double centroid[3] )
{
	double r[3] = { 0.0, 0.0, 0.0 };
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		r[0] += p[i][0];
		r[1] += p[i][1];
		r[2] += p[i][2];
	}
	double inv = 1.0 / (double)poly->vertexCount;
	r[0] *= inv;
	r[1] *= inv;
	r[2] *= inv;
	double v6 = 0.0;
	double c[3] = { 0.0, 0.0, 0.0 };
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpXFace* face = poly->faces + f;
		const uint8_t* loop = poly->indices + face->first;
		double a[3] = { p[loop[0]][0] - r[0], p[loop[0]][1] - r[1], p[loop[0]][2] - r[2] };
		for ( int k = 1; k + 1 < face->count; ++k )
		{
			double b[3] = { p[loop[k]][0] - r[0], p[loop[k]][1] - r[1], p[loop[k]][2] - r[2] };
			double d[3] = { p[loop[k + 1]][0] - r[0], p[loop[k + 1]][1] - r[1], p[loop[k + 1]][2] - r[2] };
			double t = a[0] * ( b[1] * d[2] - b[2] * d[1] ) + a[1] * ( b[2] * d[0] - b[0] * d[2] ) +
					   a[2] * ( b[0] * d[1] - b[1] * d[0] );
			v6 += t;
			for ( int i = 0; i < 3; ++i )
			{
				c[i] += t * ( a[i] + b[i] + d[i] );
			}
		}
	}
	*volume = v6 / 6.0;
	for ( int i = 0; i < 3; ++i )
	{
		centroid[i] = v6 > 0.0 ? r[i] + c[i] / ( 4.0 * v6 ) : r[i];
	}
}

void lpXPoly_ComputeMass( const lpXPoly* poly, const lpVec3* rounded, double* volume, double centroid[3] )
{
	double p[LP_XPOLY_MAX_VERTICES][3];
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		p[i][0] = (double)rounded[i].x;
		p[i][1] = (double)rounded[i].y;
		p[i][2] = (double)rounded[i].z;
	}
	lpXMass( poly, (const double( * )[3])p, volume, centroid );
}

void lpXPoly_ComputeMassPrecise( const lpXPoly* poly, double* volume, double centroid[3] )
{
	// Offsets from the grid point g nearest the first vertex: x - g w is exact (|g w| < 2^98), one rounding to double
	int64_t g[3];
	for ( int i = 0; i < 3; ++i )
	{
		g[i] = (int64_t)floor( poly->approx[0][i] + 0.5 ); // any grid point near the polyhedron
	}
	double p[LP_XPOLY_MAX_VERTICES][3];
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		const lpIVertex* v = poly->vertices + i;
		double w = lpI128_ToDouble( v->w );
		p[i][0] = lpI128_ToDouble( lpI128_Sub( v->x, lpI128_Mul( v->w, g[0] ) ) ) / w;
		p[i][1] = lpI128_ToDouble( lpI128_Sub( v->y, lpI128_Mul( v->w, g[1] ) ) ) / w;
		p[i][2] = lpI128_ToDouble( lpI128_Sub( v->z, lpI128_Mul( v->w, g[2] ) ) ) / w;
	}
	double grid[3];
	lpXMass( poly, (const double( * )[3])p, volume, grid );
	const double u = 1.0 / 65536.0;
	*volume *= u * u * u;
	for ( int i = 0; i < 3; ++i )
	{
		centroid[i] = ( (double)g[i] + grid[i] ) * u;
	}
}

void lpXPoly_ToPoly( const lpXPoly* poly, const lpVec3* rounded, lpPoly* out )
{
	out->vertexCount = poly->vertexCount;
	out->faceCount = poly->faceCount;
	out->indexCount = poly->indexCount;
	memcpy( out->vertices, rounded, sizeof( lpVec3 ) * (size_t)poly->vertexCount );
	memcpy( out->indices, poly->indices, (size_t)poly->indexCount );
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpXFace* x = poly->faces + f;
		lpFace* face = out->faces + f;
		double n[3] = { (double)x->plane.n[0], (double)x->plane.n[1], (double)x->plane.n[2] };
		double length = sqrt( n[0] * n[0] + n[1] * n[1] + n[2] * n[2] ); // n.n < 2^50: exact before the root
		face->plane.normal = (lpVec3){ (float)( n[0] / length ), (float)( n[1] / length ), (float)( n[2] / length ) };
		face->plane.offset = (float)( (double)x->plane.d / length / 65536.0 );
		face->first = x->first;
		face->count = x->count;
		face->material = x->material;
		face->tag = x->tag;
	}
}

// ---- the exact form on a shape ----

lpShape* lpShape_CreateExactFrom( const lpXPoly* poly, const lpPoly* rounded )
{
	lpIPlane planes[LP_XPOLY_MAX_FACES];
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		planes[f] = poly->faces[f].plane;
	}
	return lpShape_CreateWithPlanes( rounded, planes, poly->triples );
}

lpShape* lpShape_CreateExact( const lpXPoly* poly )
{
	lpPoly rounded; // about 4 KB
	lpXPoly_Round( poly, rounded.vertices );
	lpXPoly_ToPoly( poly, rounded.vertices, &rounded );
	return lpShape_CreateExactFrom( poly, &rounded );
}

void lpXPoly_FromForm( const lpFace* faces, int faceCount, const uint8_t* indices, int indexCount, int vertexCount,
					   const lpIPlane* planes, const uint8_t ( *triples )[3], lpXPoly* out )
{
	out->vertexCount = vertexCount;
	out->faceCount = faceCount;
	out->indexCount = indexCount;
	for ( int f = 0; f < faceCount; ++f )
	{
		const lpFace* face = faces + f;
		lpXFace* x = out->faces + f;
		x->plane = planes[f];
		x->first = face->first;
		x->count = face->count;
		x->material = face->material;
		x->tag = face->tag;
	}
	memcpy( out->indices, indices, (size_t)indexCount );
	memcpy( out->triples, triples, 3 * (size_t)vertexCount );
	for ( int v = 0; v < vertexCount; ++v )
	{
		const uint8_t* t = triples[v];
		bool met = lpIVertex_FromPlanes( planes + t[0], planes + t[1], planes + t[2], out->vertices + v );
		LP_ASSERT( met ); // a triple's planes meet in one point: the form was made from a valid polyhedron
		(void)met;
		lpXApprox( out->vertices + v, out->approx[v] );
	}
}

bool lpShape_ToXPoly( const lpShape* shape, lpXPoly* out )
{
	if ( shape->planes == NULL || shape->triples == NULL )
	{
		return false;
	}
	lpXPoly_FromForm( shape->faces, shape->faceCount, shape->indices, shape->indexCount, shape->vertexCount, shape->planes,
					  (const uint8_t( * )[3])shape->triples, out );
	return true;
}

// ---- checks ----

uint64_t lpXPoly_Digest( const lpXPoly* poly )
{
	int counts[3] = { poly->vertexCount, poly->faceCount, poly->indexCount };
	uint64_t h = lpHashWords( LP_HASH_INIT, counts, sizeof( counts ) );
	h = lpHashWords( h, poly->vertices, sizeof( lpIVertex ) * (size_t)poly->vertexCount ); // four words each, no padding
	h = lpHashWords( h, poly->triples, sizeof( poly->triples[0] ) * (size_t)poly->vertexCount );
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpXFace* face = poly->faces + f;
		int64_t fields[7] = { face->plane.n[0], face->plane.n[1], face->plane.n[2], face->plane.d, face->first, face->count,
							  (int64_t)face->material << 32 | (uint32_t)face->tag };
		h = lpHashWords( h, fields, sizeof( fields ) );
	}
	h = lpHashWords( h, poly->indices, (size_t)poly->indexCount );
	return lpMix64( h );
}

// ---- welds: the grown-plane test ----

int64_t lpXPoly_Growth( const lpIPlane* plane, int64_t margin )
{
	LP_ASSERT( margin >= 0 && margin <= ( 1 << 20 ) );
	// t^2 > margin^2 n.n: n.n < 3 2^48, margin^2 <= 2^40, so the target is below 2^91.6 and t below 2^45.8
	int64_t nn = (int64_t)plane->n[0] * plane->n[0] + (int64_t)plane->n[1] * plane->n[1] + (int64_t)plane->n[2] * plane->n[2];
	if ( nn == 1 )
	{
		return margin + 1; // an axis plane, as most authored faces are
	}
	lpI128 target = lpI128_Mul64( margin * margin, nn );
	int64_t t = (int64_t)( (double)margin * sqrt( (double)nn ) ); // within a few units; settled exactly below
	while ( lpI128_Compare( lpI128_Mul64( t, t ), target ) <= 0 )
	{
		t += 1;
	}
	while ( t > 0 && lpI128_Compare( lpI128_Mul64( t - 1, t - 1 ), target ) > 0 )
	{
		t -= 1;
	}
	return t;
}

// The plane pushed out by its growth; false when the whole grid's range is then inside it (and d stays in the
// predicates' budget otherwise)
static bool lpXGrow( lpIPlane* plane, int64_t margin )
{
	int64_t reach = ( (int64_t)( plane->n[0] < 0 ? -plane->n[0] : plane->n[0] ) + ( plane->n[1] < 0 ? -plane->n[1] : plane->n[1] ) +
					  ( plane->n[2] < 0 ? -plane->n[2] : plane->n[2] ) ) *
					LP_GRID_RANGE;
	plane->d += lpXPoly_Growth( plane, margin );
	return plane->d <= reach;
}

// The cell clipped by each plane in turn: true while a volume is left. A clip out of room is skipped (and counted)
static bool lpXClipByAll( lpXWork* work, const lpIPlane* planes, int count, int* overflows )
{
	lpXPool* pool = &work->pool;
	lpXCell* current = work->cells;
	lpXCell* next = work->cells + 1;
	for ( int f = 0; f < count; ++f )
	{
		lpXPool_Reserve( pool, current );
		lpClipResult result = lpXCell_Clip( current, pool, planes + f, 0, 0, next, NULL );
		if ( result == lp_clipEmpty )
		{
			return false;
		}
		if ( result == lp_clipCut )
		{
			lpXCell* t = current;
			current = next;
			next = t;
		}
		*overflows += result == lp_clipOverflow ? 1 : 0;
	}
	return true;
}

bool lpXPoly_GrownInside( const lpXPoly* a, const lpXPoly* b, int64_t margin, lpXWork* work )
{
	lpIPlane grown[LP_XPOLY_MAX_FACES];
	int count = 0, overflows = 0;
	for ( int f = 0; f < b->faceCount; ++f )
	{
		grown[count] = b->faces[f].plane;
		count += lpXGrow( grown + count, margin ) ? 1 : 0;
	}
	lpXPool_Load( &work->pool, a, work->cells );
	return lpXClipByAll( work, grown, count, &overflows );
}

bool lpXPoly_NearlyOverlap( const lpXPoly* a, const lpXPoly* b, int64_t margin, lpXWork* work )
{
	return lpXPoly_GrownInside( a, b, margin, work ) && lpXPoly_GrownInside( b, a, margin, work );
}

// lpXPool_Load for a shape whose exact vertices the caller has
static void lpXPool_LoadShape( lpXPool* pool, const lpShape* shape, const lpIVertex* vertices, const double ( *approx )[3],
							   lpXCell* cell )
{
	size_t vertexCount = (size_t)shape->vertexCount;
	memcpy( pool->vertices, vertices, sizeof( lpIVertex ) * vertexCount );
	memcpy( pool->approx, approx, sizeof( approx[0] ) * vertexCount );
	pool->count = shape->vertexCount;
	pool->base = shape->vertexCount;
	pool->compactions = 0;
	cell->vertexCount = shape->vertexCount;
	cell->faceCount = shape->faceCount;
	cell->indexCount = shape->indexCount;
	for ( int i = 0; i < shape->vertexCount; ++i )
	{
		cell->refs[i] = (uint16_t)i;
	}
	memcpy( cell->triples, shape->triples, sizeof( cell->triples[0] ) * vertexCount );
	for ( int f = 0; f < shape->faceCount; ++f )
	{
		const lpFace* face = shape->faces + f;
		lpXFace* x = cell->faces + f;
		x->plane = shape->planes[f];
		x->first = face->first;
		x->count = face->count;
		x->material = face->material;
		x->tag = face->tag;
	}
	memcpy( cell->indices, shape->indices, (size_t)shape->indexCount );
}

// Whether a reaches b: the check on a's exact vertices (each made when first needed: its triple's meeting point, as
// lpXPoly_FromForm makes it), then the clip if it must
static lpWeldHow lpShapeReaches( const lpShape* a, const lpShape* b, int64_t margin, lpWeldWork* work, lpWeldStats* stats )
{
	typedef char lpMaskHoldsFaces[LP_XPOLY_MAX_FACES <= 64 ? 1 : -1]; // a vertex's passed planes are a 64-bit mask
	(void)sizeof( lpMaskHoldsFaces );
	lpIVertex* vertices = work->vertices;
	double( *approx )[3] = work->approx;
	lpIPlane* grown = work->grown;
	lpDPlane* doubles = work->doubles;
	int vertexCount = a->vertexCount;
	int count = 0;
	for ( int f = 0; f < b->faceCount; ++f )
	{
		grown[count] = b->planes[f];
		if ( lpXGrow( grown + count, margin ) )
		{
			doubles[count] = lpIPlane_ToDouble( grown + count );
			count += 1;
		}
	}

	// A vertex strictly inside every grown plane? Each vertex is asked first of the plane the one before it failed at:
	// when the two are apart, most of a is beyond one plane of b
	uint64_t passed[LP_XPOLY_MAX_VERTICES]; // the planes each vertex is known strictly inside
	int8_t failed[LP_XPOLY_MAX_VERTICES];	// the plane it was found on or beyond
	int failCount[LP_XPOLY_MAX_FACES] = { 0 };
	int hint = 0;
	lpWeldHow how = count == 0 ? lp_weldCheckedYes : lp_weldClippedNo;
	for ( int v = 0; v < vertexCount && how == lp_weldClippedNo; ++v )
	{
		const uint8_t* t = a->triples[v];
		bool met = lpIVertex_FromPlanes( a->planes + t[0], a->planes + t[1], a->planes + t[2], vertices + v );
		LP_ASSERT( met );
		(void)met;
		lpXApprox( vertices + v, approx[v] );
		uint64_t mask = 0;
		int fail = -1;
		for ( int k = 0; k < count; ++k )
		{
			int f = k == 0 ? hint : ( k <= hint ? k - 1 : k );
			if ( lpIVertex_ClassifyFrom( vertices + v, approx[v], grown + f, doubles + f ) >= 0 )
			{
				fail = f;
				break;
			}
			mask |= 1ull << f;
		}
		if ( fail < 0 )
		{
			how = lp_weldCheckedYes;
			break;
		}
		passed[v] = mask;
		failed[v] = (int8_t)fail;
		failCount[fail] += 1;
		hint = fail;
	}

	// None: a grown plane with every vertex on it or beyond? And the planes that cut a, for the clip
	lpIPlane* cutting = work->cutting;
	int cuttingCount = 0;
	for ( int f = 0; f < count && how == lp_weldClippedNo; ++f )
	{
		bool within = false;
		bool beyond = failCount[f] > 0;
		for ( int v = 0; v < vertexCount && ( within && beyond ) == false; ++v )
		{
			if ( ( passed[v] >> f & 1 ) != 0 )
			{
				within = true;
			}
			else if ( failed[v] != f )
			{
				bool inside = lpIVertex_ClassifyFrom( vertices + v, approx[v], grown + f, doubles + f ) < 0;
				within = within || inside;
				beyond = beyond || inside == false;
				passed[v] |= inside ? 1ull << f : 0;
			}
		}
		if ( within == false )
		{
			how = lp_weldCheckedNo;
		}
		else if ( beyond )
		{
			cutting[cuttingCount++] = grown[f];
		}
	}

	bool clip = how == lp_weldClippedNo;
#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
	// The clip behind every checked answer, by all the planes and from all the vertices
	if ( clip == false )
	{
		clip = true;
		cutting = grown;
		cuttingCount = count;
		for ( int v = 0; v < vertexCount; ++v )
		{
			const uint8_t* t = a->triples[v];
			lpIVertex_FromPlanes( a->planes + t[0], a->planes + t[1], a->planes + t[2], vertices + v );
			lpXApprox( vertices + v, approx[v] );
		}
	}
#endif
	if ( clip )
	{
		uint64_t ticks = stats != NULL && how == lp_weldClippedNo ? lpGetTicks() : 0;
		int overflows = 0;
		lpXPool_LoadShape( &work->x.pool, a, vertices, (const double( * )[3])approx, work->x.cells );
		bool left = lpXClipByAll( &work->x, cutting, cuttingCount, &overflows );
		if ( how == lp_weldClippedNo )
		{
			how = left ? lp_weldClippedYes : lp_weldClippedNo;
			if ( stats != NULL )
			{
				stats->clips += cuttingCount;
				stats->overflows += overflows;
				stats->clipTicks += lpGetTicks() - ticks;
			}
		}
		// A clip out of room keeps more than is there, so only a clip that had room is held to the check
		LP_ASSERT( overflows > 0 || left == ( how == lp_weldCheckedYes || how == lp_weldClippedYes ) );
	}
	return how;
}

bool lpShape_NearlyOverlapExact( const lpShape* a, const lpShape* b, int64_t margin, lpWeldWork* work, lpWeldStats* stats,
								 lpWeldHow how[2] )
{
	LP_ASSERT( a->planes != NULL && b->planes != NULL );
	lpWeldHow did[2] = { lp_weldNotAsked, lp_weldNotAsked };
	did[0] = lpShapeReaches( a, b, margin, work, stats );
	bool taken = did[0] == lp_weldCheckedYes || did[0] == lp_weldClippedYes;
	if ( taken )
	{
		did[1] = lpShapeReaches( b, a, margin, work, stats );
		taken = did[1] == lp_weldCheckedYes || did[1] == lp_weldClippedYes;
	}
	if ( stats != NULL )
	{
		stats->pairs += 1;
		stats->taken += taken ? 1 : 0;
		stats->directions[did[0]] += 1;
		stats->directions[did[1]] += 1;
	}
	if ( how != NULL )
	{
		how[0] = did[0];
		how[1] = did[1];
	}
	return taken;
}

bool lpXPoly_SamePoint( const lpXPoly* a, int va, const lpXPoly* b, int vb )
{
	const uint8_t* t = b->triples[vb];
	for ( int i = 0; i < 3; ++i )
	{
		if ( lpIVertex_Classify( a->vertices + va, &b->faces[t[i]].plane ) != 0 )
		{
			return false;
		}
	}
	return true;
}

const char* lpXPoly_Validate( const lpXPoly* poly )
{
	int vertexCount = poly->vertexCount;
	int faceCount = poly->faceCount;
	if ( vertexCount < 4 || vertexCount > LP_XPOLY_MAX_VERTICES || faceCount < 4 || faceCount > LP_XPOLY_MAX_FACES ||
		 poly->indexCount < 12 || poly->indexCount > LP_XPOLY_MAX_INDICES )
	{
		return "counts out of range";
	}
	for ( int f = 0; f < faceCount; ++f )
	{
		if ( lpIPlane_IsValid( &poly->faces[f].plane ) == false )
		{
			return "a face's plane is out of range or not canonical";
		}
		for ( int g = 0; g < f; ++g )
		{
			if ( lpIPlane_Equal( &poly->faces[f].plane, &poly->faces[g].plane ) )
			{
				return "two faces on one plane";
			}
		}
	}

	// Loops: three vertices or more, in range, none twice; which faces hold each vertex
	uint64_t holds[LP_XPOLY_MAX_VERTICES] = { 0 };
	int edgeCount = 0;
	for ( int f = 0; f < faceCount; ++f )
	{
		const lpXFace* face = poly->faces + f;
		if ( face->count < 3 )
		{
			return "a face with fewer than three vertices";
		}
		if ( face->first + face->count > poly->indexCount )
		{
			return "a loop past the indices";
		}
		const uint8_t* loop = poly->indices + face->first;
		for ( int k = 0; k < face->count; ++k )
		{
			if ( loop[k] >= vertexCount )
			{
				return "an index past the vertices";
			}
			if ( holds[loop[k]] >> f & 1u )
			{
				return "a vertex twice in one loop";
			}
			holds[loop[k]] |= 1ull << f;
		}
		edgeCount += face->count;
	}

	// Incidence: each vertex exactly on the faces holding it, strictly inside every other face's plane; its triple three
	// of those faces whose planes meet in one point (then the cached point, on all three, is that point)
	for ( int v = 0; v < vertexCount; ++v )
	{
		if ( lpI128_Sign( poly->vertices[v].w ) <= 0 )
		{
			return "a vertex with w <= 0";
		}
		for ( int f = 0; f < faceCount; ++f )
		{
			int side = lpIVertex_Classify( poly->vertices + v, &poly->faces[f].plane );
			if ( ( holds[v] >> f & 1u ) != 0 && side != 0 )
			{
				return "a vertex off the plane of a face holding it";
			}
			if ( ( holds[v] >> f & 1u ) == 0 && side >= 0 )
			{
				return "a vertex not strictly inside the plane of a face not holding it";
			}
		}
		const uint8_t* t = poly->triples[v];
		if ( t[0] >= faceCount || t[1] >= faceCount || t[2] >= faceCount || t[0] == t[1] || t[1] == t[2] || t[0] == t[2] )
		{
			return "a triple out of range or repeating a face";
		}
		if ( ( holds[v] >> t[0] & 1u ) == 0 || ( holds[v] >> t[1] & 1u ) == 0 || ( holds[v] >> t[2] & 1u ) == 0 )
		{
			return "a triple naming a face that does not hold its vertex";
		}
		lpIVertex check;
		if ( lpIVertex_FromPlanes( &poly->faces[t[0]].plane, &poly->faces[t[1]].plane, &poly->faces[t[2]].plane, &check ) ==
			 false )
		{
			return "a triple whose planes do not meet in one point";
		}
	}

	// A closed 2-manifold: every directed edge once, its reverse once in another face
	for ( int f = 0; f < faceCount; ++f )
	{
		const lpXFace* face = poly->faces + f;
		const uint8_t* loop = poly->indices + face->first;
		for ( int k = 0; k < face->count; ++k )
		{
			int a = loop[k];
			int b = loop[k + 1 < face->count ? k + 1 : 0];
			int forward = 0;
			int reverse = 0;
			for ( int g = 0; g < faceCount; ++g )
			{
				const lpXFace* other = poly->faces + g;
				const uint8_t* otherLoop = poly->indices + other->first;
				for ( int j = 0; j < other->count; ++j )
				{
					int c = otherLoop[j];
					int e = otherLoop[j + 1 < other->count ? j + 1 : 0];
					forward += c == a && e == b ? 1 : 0;
					reverse += c == b && e == a ? ( g != f ? 1 : 2 ) : 0;
				}
			}
			if ( forward != 1 || reverse != 1 )
			{
				return "not a closed 2-manifold with consistent loops";
			}
		}
	}
	if ( vertexCount - edgeCount / 2 + faceCount != 2 )
	{
		return "Euler characteristic not 2";
	}

	// Consistent loops are all counter clockwise from outside, or all clockwise: the volume's sign says which
	double volume, centroid[3];
	lpXPoly_ComputeMassPrecise( poly, &volume, centroid );
	if ( ( volume > 0.0 ) == false )
	{
		return "loops clockwise from outside (volume not positive)";
	}
	return NULL;
}
