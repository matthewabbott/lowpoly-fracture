// SPDX-License-Identifier: MIT

#include "xmerge.h"

#include <math.h>

bool lpXPoly_Contains( const lpXPoly* outer, const lpXPoly* inner )
{
	for ( int v = 0; v < inner->vertexCount; ++v )
	{
		for ( int f = 0; f < outer->faceCount; ++f )
		{
			if ( lpIVertex_Classify( inner->vertices + v, &outer->faces[f].plane ) > 0 )
			{
				return false;
			}
		}
	}
	return true;
}

// True when every vertex of `other` is inside or on the plane
static bool lpXHolds( const lpIPlane* plane, const lpXPoly* other )
{
	lpDPlane doubles = lpIPlane_ToDouble( plane );
	for ( int v = 0; v < other->vertexCount; ++v )
	{
		if ( lpIVertex_ClassifyFrom( other->vertices + v, other->approx[v], plane, &doubles ) > 0 )
		{
			return false;
		}
	}
	return true;
}

static int lpXComparePoints( const int32_t a[3], const int32_t b[3] )
{
	for ( int i = 0; i < 3; ++i )
	{
		if ( a[i] != b[i] )
		{
			return a[i] < b[i] ? -1 : 1;
		}
	}
	return 0;
}

// The hull vertex at grid point p (the hull's vertices are sorted), or -1
static int lpXHullVertexAt( const lpGeomHull* hull, const int32_t p[3] )
{
	int lo = 0, hi = hull->vertexCount - 1;
	while ( lo <= hi )
	{
		int mid = ( lo + hi ) / 2;
		int c = lpXComparePoints( hull->points[mid], p );
		if ( c == 0 )
		{
			return mid;
		}
		lo = c < 0 ? mid + 1 : lo;
		hi = c > 0 ? mid - 1 : hi;
	}
	return -1;
}

static double lpXElapsed( const lpXMergeStats* stats, uint64_t* ticks )
{
	return stats->profile ? (double)lpGetMillisecondsAndReset( ticks ) : 0.0;
}

bool lpXMerge_Pair( const lpXPoly* a, const int32_t ( *gridA )[3], const lpXPoly* b, const int32_t ( *gridB )[3],
					double allowedVolume, const int32_t ( *keepOut )[3], int keepOutCount, uint8_t interiorMaterial,
					lpXMergeWork* work, lpXMergeStats* stats )
{
	return lpXMerge_PairSorted( a, gridA, NULL, b, gridB, NULL, allowedVolume, keepOut, keepOutCount, interiorMaterial, work,
								stats );
}

bool lpXMerge_PairSorted( const lpXPoly* a, const int32_t ( *gridA )[3], const uint8_t* orderA, const lpXPoly* b,
						  const int32_t ( *gridB )[3], const uint8_t* orderB, double allowedVolume,
						  const int32_t ( *keepOut )[3], int keepOutCount, uint8_t interiorMaterial, lpXMergeWork* work,
						  lpXMergeStats* stats )
{
	int na = a->vertexCount, nb = b->vertexCount, n = na + nb;
	if ( n > LP_HULL_MAX_POINTS )
	{
		stats->tooBig += 1;
		return false;
	}
	uint64_t ticks = stats->profile ? lpGetTicks() : 0;

	// The decision: the exact hull of the vertices' grid points, its volume and the keep-out points, on its triangulation
	// (the same values as on its faces: C2b), whose faces are made only for a pair taken
	memcpy( work->points, gridA, sizeof( work->points[0] ) * (size_t)na );
	memcpy( work->points + na, gridB, sizeof( work->points[0] ) * (size_t)nb );
	stats->hulls += 1;
	const lpHullTriangulation* triangulation = &work->triangulation;
	const lpGeomHull* hull = &work->hull;
	// The points' order for the hull: each cell's own, merged (a's point first where two are one: it has the lower
	// index), which is the order a sort of them all gives and a tenth of its work
	uint8_t order[LP_HULL_MAX_POINTS];
	if ( orderA != NULL && orderB != NULL )
	{
		int i = 0, j = 0, k = 0;
		while ( i < na && j < nb )
		{
			if ( lpXComparePoints( gridA[orderA[i]], gridB[orderB[j]] ) <= 0 )
			{
				order[k++] = orderA[i++];
			}
			else
			{
				order[k++] = (uint8_t)( na + orderB[j++] );
			}
		}
		while ( i < na )
		{
			order[k++] = orderA[i++];
		}
		while ( j < nb )
		{
			order[k++] = (uint8_t)( na + orderB[j++] );
		}
	}
	else
	{
		lpGeom_SortPoints( (const int32_t( * )[3])work->points, n, order );
	}
	if ( lpGeom_HullTriangulateSorted( (const int32_t( * )[3])work->points, n, order, &work->triangulation ) != lp_hullSolid )
	{
		stats->flat += 1;
		stats->hullMs += lpXElapsed( stats, &ticks );
		return false;
	}
	double hullVolume = lpI128_ToDouble( lpHullTriangulation_Volume6( triangulation ) ) / 6.0 / 281474976710656.0; // u^3 = 2^-48 m^3
	bool keptOut = false;
	for ( int k = 0; k < keepOutCount && keptOut == false; ++k )
	{
		keptOut = lpHullTriangulation_HoldsStrictly( triangulation, keepOut[k] );
	}
	if ( ( hullVolume <= allowedVolume ) == false )
	{
		stats->hullMs += lpXElapsed( stats, &ticks );
		stats->tooFull += 1;
		return false;
	}
	if ( keptOut )
	{
		stats->hullMs += lpXElapsed( stats, &ticks );
		stats->keptOut += 1;
		return false;
	}
	if ( lpGeom_HullFaces( triangulation, &work->hull ) != lp_hullSolid )
	{
		stats->flat += 1; // never: the triangulation was solid
		stats->hullMs += lpXElapsed( stats, &ticks );
		return false;
	}
	stats->hullMs += lpXElapsed( stats, &ticks );

	// The cells' faces whose planes hold the other cell, each plane once (both cells keep the parent's faces); which of
	// them hold each vertex, from the face loops
	enum
	{
		lp_maxPlanes = 2 * LP_XPOLY_MAX_FACES + LP_HULL_MAX_FACES
	};
	lpIPlane planes[lp_maxPlanes];
	uint8_t materials[lp_maxPlanes];
	int32_t tags[lp_maxPlanes];
	uint64_t on[LP_HULL_MAX_POINTS][2];
	memset( on, 0, sizeof( on[0] ) * (size_t)n );
	int count = 0;
	for ( int side = 0; side < 2; ++side )
	{
		const lpXPoly* cell = side == 0 ? a : b;
		const lpXPoly* other = side == 0 ? b : a;
		int base = side == 0 ? 0 : na;
		for ( int f = 0; f < cell->faceCount; ++f )
		{
			const lpXFace* face = cell->faces + f;
			if ( lpXHolds( &face->plane, other ) == false )
			{
				continue;
			}
			int k = 0;
			while ( k < count && lpIPlane_Equal( planes + k, &face->plane ) == false )
			{
				k += 1;
			}
			if ( k == count )
			{
				planes[count] = face->plane;
				materials[count] = face->material;
				tags[count] = face->tag;
				count += 1;
			}
			for ( int j = 0; j < face->count; ++j )
			{
				int v = base + cell->indices[face->first + j];
				on[v][k >> 6] |= 1ull << ( k & 63 );
			}
		}
	}
	int kept = count;

	// Each hull vertex: the planes holding a cell vertex nearest it (vertices on one grid point pool theirs). A facet whose
	// corners share a kept plane is that plane's; any other gets a bridge, which holds every vertex of both cells.
	uint64_t at[LP_HULL_MAX_POINTS][2];
	memset( at, 0, sizeof( at[0] ) * (size_t)hull->vertexCount );
	for ( int i = 0; i < n; ++i )
	{
		int h = lpXHullVertexAt( hull, work->points[i] );
		if ( h >= 0 )
		{
			at[h][0] |= on[i][0];
			at[h][1] |= on[i][1];
		}
		work->vertices[i] = i < na ? a->vertices[i] : b->vertices[i - na];
	}
	bool open[LP_HULL_MAX_FACES];
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		uint64_t common[2] = { ~0ull, ~0ull };
		for ( int j = 0; j < face->count; ++j )
		{
			const uint64_t* m = at[hull->indices[face->first + j]];
			common[0] &= m[0];
			common[1] &= m[1];
		}
		open[f] = ( common[0] | common[1] ) == 0;

		// A sliver rounding made along a kept face's edge: every corner within the flat of that face's plane (n.g - d in
		// int64: below 2^50 for planes and grid points in range; the distance in double, a design tolerance)
		for ( int k = 0; k < kept && open[f]; ++k )
		{
			const lpIPlane* plane = planes + k;
			const int32_t* normal = plane->n;
			double length2 = (double)normal[0] * normal[0] + (double)normal[1] * normal[1] + (double)normal[2] * normal[2];
			bool near = true;
			for ( int j = 0; j < face->count && near; ++j )
			{
				const int32_t* g = hull->points[hull->indices[face->first + j]];
				double s = (double)( (int64_t)normal[0] * g[0] + (int64_t)normal[1] * g[1] + (int64_t)normal[2] * g[2] - plane->d );
				near = s * s <= LP_XPART_FLAT * LP_XPART_FLAT * length2;
			}
			open[f] = near == false;
		}
	}
	// The facets left join where near-coplanar (as authored faces do): rounding splits a gap's face into slivers, and
	// one bridge for them all makes fewer faces and fewer vertices where planes meet
	lpGeomHull_MergeFlat( hull, LP_XPART_FLAT, open, &work->flat );
	int made = 0;
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		if ( open[f] == false || work->flat.group[f] != f )
		{
			continue;
		}
		lpIPlane bridge;
		if ( lpIPlane_MakeSupport( work->flat.normal[f], LP_XPOLY_SNAP_BITS, work->vertices, n, &bridge, NULL ) == false )
		{
			continue; // never for cells in range; leaving a bridge out keeps the piece holding both
		}
		int k = 0;
		while ( k < count && lpIPlane_Equal( planes + k, &bridge ) == false )
		{
			k += 1;
		}
		if ( k < count )
		{
			continue;
		}
		planes[count] = bridge;
		materials[count] = interiorMaterial;
		tags[count] = LP_TAG_CUT;
		count += 1;
		made += 1;
	}

	lpXBuild built = lpXPoly_FromPlanes( planes, materials, tags, count, &work->piece, &work->clip );
	stats->buildMs += lpXElapsed( stats, &ticks );
	if ( built != lp_xBuilt )
	{
		stats->overflows += built == lp_xOverflow ? 1 : 0;
		stats->unbounded += built == lp_xOverflow ? 0 : 1;
		return false;
	}
	if ( work->piece.vertexCount + work->piece.faceCount - 2 > LP_MERGE_MAX_EDGES )
	{
		stats->tooManyEdges += 1;
		return false;
	}
	const lpXPoly* piece = &work->piece;
	stats->accepted += 1;
	stats->bridgesMade += made;
	for ( int g = 0; g < piece->faceCount; ++g )
	{
		int k = 0;
		while ( k < kept && lpIPlane_Equal( planes + k, &piece->faces[g].plane ) == false )
		{
			k += 1;
		}
		stats->planesKept += k < kept ? 1 : 0;
		stats->bridges += k < kept ? 0 : 1;
	}
	stats->faces += piece->faceCount;
	stats->vertices += piece->vertexCount;
	stats->maxFaces = piece->faceCount > stats->maxFaces ? piece->faceCount : stats->maxFaces;
	stats->maxVertices = piece->vertexCount > stats->maxVertices ? piece->vertexCount : stats->maxVertices;
	if ( stats->measure )
	{
		double volume, centroid[3];
		lpXPoly_ComputeMassPrecise( piece, &volume, centroid );
		double excess = volume / hullVolume - 1.0;
		stats->maxExcess = excess > stats->maxExcess ? excess : stats->maxExcess;
	}
	return true;
}

static void lpXGrid( const lpXPoly* cell, int32_t ( *grid )[3] )
{
	for ( int v = 0; v < cell->vertexCount; ++v )
	{
		int64_t g[3];
		lpIVertex_RoundToGridFrom( cell->vertices + v, cell->approx[v], g );
		grid[v][0] = (int32_t)g[0]; // a vertex of planes in range is within the grid's range
		grid[v][1] = (int32_t)g[1];
		grid[v][2] = (int32_t)g[2];
	}
}

// A lower bound on the volume of the hull of a and b: a's volume plus, for b's vertex farthest out, the pyramids it
// raises on the faces of a it lies in front of (a float sum: a filter, the exact hull decides). a's face areas are
// given (lpShape_FaceArea of each, kept while the cell does not change). Each vertex of b sums over a's faces in
// face order, with the loops turned inside out, a face at a time across b's vertices, which a compiler can take
// several at once (no sum crosses lanes)
static float lpXLowerBound( const lpShape* a, const float* area, const lpShape* b )
{
	float x[LP_POLY_MAX_VERTICES], y[LP_POLY_MAX_VERTICES], z[LP_POLY_MAX_VERTICES], sum[LP_POLY_MAX_VERTICES];
	int count = b->vertexCount;
	for ( int k = 0; k < count; ++k )
	{
		x[k] = b->vertices[k].x;
		y[k] = b->vertices[k].y;
		z[k] = b->vertices[k].z;
		sum[k] = 0.0f;
	}
	for ( int f = 0; f < a->faceCount; ++f )
	{
		lpPlane plane = a->faces[f].plane;
		float faceArea = area[f];
		for ( int k = 0; k < count; ++k )
		{
			float d = plane.normal.x * x[k] + plane.normal.y * y[k] + plane.normal.z * z[k] - plane.offset;
			float pyramid = faceArea * d; // made whether or not it is added, so that nothing here is conditional
			sum[k] += d > 0.0f ? pyramid : 0.0f;
		}
	}
	float added = 0.0f;
	for ( int k = 0; k < count; ++k )
	{
		added = sum[k] > added ? sum[k] : added;
	}
	return a->volume + added / 3.0f;
}

static const float* lpXAreas( const lpShape* shape, int cell, lpXMergeWork* work )
{
	float* area = work->area[cell];
	if ( work->areaValid[cell] == false )
	{
		for ( int f = 0; f < shape->faceCount; ++f )
		{
			area[f] = lpShape_FaceArea( shape, f, NULL );
		}
		work->areaValid[cell] = true;
	}
	return area;
}

static lpShape* lpXShape( const lpXPoly* cell, lpXMergeWork* work )
{
	lpXPoly_Round( cell, work->rounded );
	lpXPoly_ToPoly( cell, work->rounded, &work->poly );
	return lpShape_CreateExactFrom( cell, &work->poly );
}

int lpXMerge_Cells( lpXPoly* cells, lpShape** shapes, int* cellSites, uint8_t* classes, int count, uint8_t mergeClass,
					float slack, uint8_t interiorMaterial, lpVec3 impact, lpXMergeWork* work, int* groupOf,
					lpXMergeStats* stats )
{
	stats->jobs += 1;
	int into[LP_MAX_SITES];
	for ( int i = 0; i < count && i < LP_MAX_SITES; ++i )
	{
		into[i] = i;
		if ( groupOf != NULL )
		{
			groupOf[i] = i;
		}
	}
	if ( ( slack > 0.0f ) == false || cellSites == NULL || count < 2 || count > LP_MAX_SITES )
	{
		return count;
	}

	int siteToCell[LP_MAX_SITES];
	float trueVolume[LP_MAX_SITES];
	int32_t keepOut[LP_MAX_SITES + 1][3]; // the impact point and the centroids of the cells that do not merge, on the grid
	int keepOutCount = 0;
	keepOutCount += lpGeom_GridPoint( impact.x, impact.y, impact.z, keepOut[keepOutCount] ) ? 1 : 0;
	for ( int i = 0; i < LP_MAX_SITES; ++i )
	{
		siteToCell[i] = -1;
	}
	for ( int i = 0; i < count; ++i )
	{
		if ( cellSites[i] >= 0 && cellSites[i] < LP_MAX_SITES )
		{
			siteToCell[cellSites[i]] = i;
		}
		trueVolume[i] = shapes[i]->volume;
		lpVec3 c = shapes[i]->centroid;
		if ( classes[i] != mergeClass && lpGeom_GridPoint( c.x, c.y, c.z, keepOut[keepOutCount] ) )
		{
			keepOutCount += 1;
		}
		work->gridValid[i] = false;
		work->areaValid[i] = false;
	}

	// A pair the hull refuses stays refused while neither cell changes: the pre-reject, the hull's volume against the
	// allowance and the keep-out points depend on the two cells alone and not on their order (the hull is of one set
	// of grid points, sorted before it is built). A cell changes only when another merges into it, so each cell has a
	// state number, new at every merge, and a refusal is kept with the two states it was made on: the same pair asked
	// again from the other cell's side (every pair that never merges is) costs neither a bound nor a hull. A piece
	// that passes the hull and overflows xpoly's limits, or has too many edges, is not kept (its planes come in the
	// cells' order).
	uint16_t state[LP_MAX_SITES];
	uint16_t nextState = 1;
	for ( int i = 0; i < count; ++i )
	{
		state[i] = nextState++;
		memset( work->refused[i], 0, sizeof( work->refused[i][0] ) * (size_t)count );
	}
	int tried[LP_MAX_SITES];
	int version = 0;
	for ( int i = 0; i < LP_MAX_SITES; ++i )
	{
		tried[i] = -1;
	}
	int merged = 0;
	for ( int a = 0; a < count; ++a )
	{
		if ( shapes[a] == NULL || classes[a] != mergeClass || cellSites[a] < 0 )
		{
			continue;
		}
		bool grew = true;
		while ( grew )
		{
			grew = false;
			version += 1;
			const lpShape* shape = shapes[a];
			for ( int f = 0; grew == false && f < shape->faceCount; ++f )
			{
				int tag = shape->faces[f].tag;
				int b = tag >= 0 && tag < LP_MAX_SITES ? siteToCell[tag] : -1;
				if ( b < 0 || b == a || shapes[b] == NULL || classes[b] != mergeClass )
				{
					continue;
				}
				float allowed = ( 1.0f + slack ) * ( trueVolume[a] + trueVolume[b] );
				if ( tried[b] == version )
				{
					continue;
				}
				tried[b] = version;
				stats->tried += 1;
				if ( cells[a].vertexCount + cells[b].vertexCount > LP_HULL_MAX_POINTS )
				{
					stats->tooBig += 1;
					continue;
				}
				uint16_t* refused = a < b ? work->refused[a][b] : work->refused[b][a];
				uint16_t stateLow = a < b ? state[a] : state[b], stateHigh = a < b ? state[b] : state[a];
				float margin = 1.0f + 1e-3f;
				if ( refused[0] == stateLow && refused[1] == stateHigh )
				{
#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
					// Asked again all the same where asserts are on: it is refused
					// (by the bound, or by the hull: then both cells' grids are still the ones it was built on)
					lpXMergeStats again = { 0 };
					LP_ASSERT( lpXLowerBound( shapes[a], lpXAreas( shapes[a], a, work ), shapes[b] ) > margin * allowed ||
							   lpXLowerBound( shapes[b], lpXAreas( shapes[b], b, work ), shapes[a] ) > margin * allowed ||
							   ( work->gridValid[a] && work->gridValid[b] &&
								 lpXMerge_PairSorted( cells + a, (const int32_t( * )[3])work->grid[a], work->order[a], cells + b,
													  (const int32_t( * )[3])work->grid[b], work->order[b], (double)allowed,
													  (const int32_t( * )[3])keepOut, keepOutCount, interiorMaterial, work,
													  &again ) == false ) );
#endif
					stats->repeated += 1;
					continue;
				}
				// Today's cheap reject, on the float shapes (fracture.c)
				if ( lpXLowerBound( shapes[a], lpXAreas( shapes[a], a, work ), shapes[b] ) > margin * allowed ||
					 lpXLowerBound( shapes[b], lpXAreas( shapes[b], b, work ), shapes[a] ) > margin * allowed )
				{
					stats->prerejected += 1;
					refused[0] = stateLow;
					refused[1] = stateHigh;
					continue;
				}
				for ( int k = 0; k < 2; ++k )
				{
					int c = k == 0 ? a : b;
					if ( work->gridValid[c] == false )
					{
						lpXGrid( cells + c, work->grid[c] );
						lpGeom_SortPoints( (const int32_t( * )[3])work->grid[c], cells[c].vertexCount, work->order[c] );
						work->gridValid[c] = true;
					}
				}
				int refusals = stats->flat + stats->tooFull + stats->keptOut;
				if ( lpXMerge_PairSorted( cells + a, (const int32_t( * )[3])work->grid[a], work->order[a], cells + b,
										  (const int32_t( * )[3])work->grid[b], work->order[b], (double)allowed,
										  (const int32_t( * )[3])keepOut, keepOutCount, interiorMaterial, work,
										  stats ) == false )
				{
					if ( stats->flat + stats->tooFull + stats->keptOut != refusals )
					{
						refused[0] = stateLow; // the hull's refusal, not the piece's limits
						refused[1] = stateHigh;
					}
					continue;
				}
				lpShape* joined = lpXShape( &work->piece, work );
				if ( joined == NULL )
				{
					continue; // never: an exact piece has a volume
				}
				int siteA = cellSites[a];
				int siteB = cellSites[b];
				lpXPoly_Copy( cells + a, &work->piece );
				work->gridValid[a] = false;
				work->areaValid[a] = false;
				state[a] = nextState++;
				lpShape_Destroy( shapes[a] );
				lpShape_Destroy( shapes[b] );
				shapes[a] = joined;
				shapes[b] = NULL;
				trueVolume[a] += trueVolume[b];
				siteToCell[siteB] = a;
				into[b] = a;
				for ( int c = 0; c < count; ++c )
				{
					for ( int g = 0; shapes[c] != NULL && g < shapes[c]->faceCount; ++g )
					{
						if ( shapes[c]->faces[g].tag == siteB )
						{
							shapes[c]->faces[g].tag = siteA;
							cells[c].faces[g].tag = siteA; // the shape's faces are the cell's, in order
						}
					}
				}
				merged += 1;
				grew = true;
			}
		}
	}

	int newIndex[LP_MAX_SITES];
	int kept = 0;
	for ( int i = 0; i < count; ++i )
	{
		newIndex[i] = -1;
		if ( shapes[i] == NULL )
		{
			continue;
		}
		if ( kept != i )
		{
			lpXPoly_Copy( cells + kept, cells + i );
			shapes[kept] = shapes[i];
			cellSites[kept] = cellSites[i];
			classes[kept] = classes[i];
		}
		newIndex[i] = kept;
		kept += 1;
	}
	for ( int i = 0; i < count && groupOf != NULL; ++i )
	{
		int r = i;
		while ( into[r] != r )
		{
			r = into[r];
		}
		groupOf[i] = newIndex[r];
	}
	(void)merged;
	return kept;
}
