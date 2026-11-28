// SPDX-License-Identifier: MIT

#include "xvoronoi.h"

#include "fcheck.h"

#include <math.h>

// Keys are unique (the site index is in the low bits), so any correct sort gives the same order (as fracture.c's)
static void lpSortKeys64( uint64_t* keys, int count )
{
	for ( int i = 1; i < count; ++i )
	{
		uint64_t key = keys[i];
		int j = i - 1;
		while ( j >= 0 && keys[j] > key )
		{
			keys[j + 1] = keys[j];
			j -= 1;
		}
		keys[j + 1] = key;
	}
}

// 4 R^2 for R the largest distance from the site to a vertex plus one grid unit, in grid units: a bisector of a site
// at d2 >= 4 R^2 lies beyond the cell (a vertex at most touches it), so the clip would leave the cell unchanged. The
// doubles are within 2^-50 of the exact points (2^-26 u at the grid's edge); the unit of margin covers them and every
// rounding below for any R up to 2^50.
static double lpXReach( const lpXCell* cell, const lpXPool* pool, const int32_t site[3] )
{
	double m = 0.0;
	for ( int i = 0; i < cell->vertexCount; ++i )
	{
		const double* p = pool->approx[cell->refs[i]];
		double dx = p[0] - (double)site[0];
		double dy = p[1] - (double)site[1];
		double dz = p[2] - (double)site[2];
		double d = dx * dx + dy * dy + dz * dz;
		m = d > m ? d : m;
	}
	double r = sqrt( m ) + 1.0;
	return 4.0 * r * r;
}

// The same under the grain's metric, in lattice steps: 4 R^2 for R the largest metric length from the site to a vertex
// plus a grid unit's worth. The metric's length is a norm (K = s I - t g g^T is positive definite: s > t |g|^2), so a
// site b with |b - a|_K >= 2 R has every point of the cell on a's side of their bisector, as above. A grid unit is at
// most sqrt(s) long in it (|x|_K <= sqrt(s) |x|, and a lattice step is a unit or more), which covers the doubles (the
// two terms are within 2^-50 of themselves and their difference is at least a 64th of the first: c <= 63/64).
static double lpXMetricReach( const lpXCell* cell, const lpXPool* pool, const int32_t site[3], const lpIMetric* metric )
{
	double inv = 1.0 / (double)metric->lattice;
	double m = 0.0;
	for ( int i = 0; i < cell->vertexCount; ++i )
	{
		const double* p = pool->approx[cell->refs[i]];
		double dx = ( p[0] - (double)site[0] ) * inv;
		double dy = ( p[1] - (double)site[1] ) * inv;
		double dz = ( p[2] - (double)site[2] ) * inv;
		double along = (double)metric->g[0] * dx + (double)metric->g[1] * dy + (double)metric->g[2] * dz;
		double d = (double)metric->s * ( dx * dx + dy * dy + dz * dz ) - (double)metric->t * along * along;
		m = d > m ? d : m;
	}
	double r = sqrt( m ) + sqrt( (double)metric->s );
	return 4.0 * r * r;
}

// The exact cell of site `index`, clipped from the parent cell in the pool (the pool restarted for it) and made a
// polyhedron in out: false when it comes out empty (never for a site strictly inside the parent). With a metric (the
// grain's; NULL: none) the sites are on its lattice, the bisectors are its own and "nearest" is by its length.
static bool lpXVoronoiCell( const lpXCell* parent, const int32_t ( *sites )[3], int siteCount, int index, uint8_t material,
							const lpIMetric* metric, lpXWork* work, lpXPoly* out, lpXVoronoiStats* stats )
{
	const int32_t* site = sites[index];
	uint64_t keys[LP_MAX_SITES];
	int keyCount = 0;
	for ( int j = 0; j < siteCount; ++j )
	{
		if ( j == index )
		{
			continue;
		}
		// |d_i| <= 2^24 on the grid: d2 < 3 2^48, and the key below 2^57
		int64_t dx = (int64_t)sites[j][0] - site[0];
		int64_t dy = (int64_t)sites[j][1] - site[1];
		int64_t dz = (int64_t)sites[j][2] - site[2];
		uint64_t d2 = (uint64_t)( dx * dx + dy * dy + dz * dz );
		if ( metric != NULL )
		{
			// In lattice steps, at most `span` on an axis (the lattice was sized for the parent), and s span < 2^23 (two
			// thirds of s is below the metric's largest row sum, which span was made from): below 3 2^23 2^17 < 2^42
			dx /= metric->lattice;
			dy /= metric->lattice;
			dz /= metric->lattice;
			int64_t along = metric->g[0] * dx + metric->g[1] * dy + metric->g[2] * dz;
			d2 = (uint64_t)( metric->s * ( dx * dx + dy * dy + dz * dz ) - metric->t * along * along );
		}
		keys[keyCount++] = d2 << 7 | (uint64_t)j;
	}
	lpSortKeys64( keys, keyCount );

	// The first clip reads the parent itself; the cuts then alternate between the work's two cells
	lpXPool* pool = &work->pool;
	lpXPool_Restart( pool );
	lpXCell* cells = work->cells;
	const lpXCell* current = parent;
	int next = 0;
	double reach = metric != NULL ? lpXMetricReach( current, pool, site, metric ) : lpXReach( current, pool, site );
	for ( int k = 0; k < keyCount; ++k )
	{
		uint64_t d2 = keys[k] >> 7; // below 2^53: exact in double
		if ( (double)d2 >= reach )
		{
			break;
		}
		int j = (int)( keys[k] & 127u );
		lpIPlane plane;
		bool made = metric != NULL ? lpIPlane_MakeMetricBisector( metric, site, sites[j], &plane, NULL )
								   : lpIPlane_MakeBisector( site, sites[j], &plane, NULL );
		if ( made == false )
		{
			stats->planeRejects += 1;
			continue;
		}
		if ( current != parent )
		{
			lpXPool_Reserve( pool, cells + ( next ^ 1 ) ); // the current cell (the parent's vertices never move)
		}
		lpClipResult result = lpXCell_Clip( current, pool, &plane, material, j, cells + next, &stats->clip );
		if ( result == lp_clipCut )
		{
			current = cells + next;
			next ^= 1;
			reach = metric != NULL ? lpXMetricReach( current, pool, site, metric ) : lpXReach( current, pool, site );
		}
		else if ( result == lp_clipEmpty )
		{
			return false;
		}
		// overflow (counted): the plane is skipped, as the float loop skips a failed clip
	}
	lpXCell_ToPoly( current, pool, out );
	return true;
}

int lpXVoronoi_Run( const lpXPoly* parent, const lpFractureInput* input, lpVec3 origin, const int8_t* grain,
					lpXVoronoiWork* work, lpShape** cells, int* cellSites, int capacity, lpXVoronoiStats* stats )
{
	uint64_t ticks = stats->profile ? lpGetTicks() : 0;
	stats->jobs += 1;

	// The grain's metric, its lattice sized for the parent: every two sites inside it get a bisector
	lpIMetric metricRoom;
	const lpIMetric* metric = NULL;
	if ( grain != NULL && input->pattern == lp_breakGrain && input->stretch > 1.0f )
	{
		double extent = 0.0;
		for ( int i = 0; i < 3; ++i )
		{
			double lo = parent->approx[0][i], hi = lo;
			for ( int v = 1; v < parent->vertexCount; ++v )
			{
				double x = parent->approx[v][i];
				lo = x < lo ? x : lo;
				hi = x > hi ? x : hi;
			}
			extent = hi - lo > extent ? hi - lo : extent;
		}
		int32_t g[3] = { grain[0], grain[1], grain[2] };
		if ( lpIMetric_MakeAxis( g, input->stretch, (int32_t)ceil( extent ) + 2, &metricRoom, NULL ) )
		{
			metric = &metricRoom;
		}
		else
		{
			stats->metricRejects += 1; // a stretch past the metric's range: plain bisectors
		}
	}

	// Today's draws, to the grid: duplicates and sites not strictly inside dropped
	lpVec3 drawn[LP_MAX_SITES];
	int tally[2] = { 0, 0 };
	int drawnCount = lpFracture_VoronoiSites( input, drawn, tally );
	stats->sitesDrawn += drawnCount;
	stats->siteDraws += tally[0];
	stats->siteGiveUps += tally[1];
	int siteCount = 0;
	for ( int i = 0; i < drawnCount; ++i )
	{
		int32_t* p = work->sites[siteCount];
		if ( lpGeom_GridPoint( (double)drawn[i].x + (double)origin.x, (double)drawn[i].y + (double)origin.y,
							   (double)drawn[i].z + (double)origin.z, p ) == false )
		{
			stats->sitesOutside += 1;
			continue;
		}
		for ( int k = 0; k < 3 && metric != NULL; ++k )
		{
			// To the lattice's nearest point (half up): one out of range is not inside the parent, below
			int32_t q = p[k] + metric->lattice / 2;
			int32_t r = q % metric->lattice;
			p[k] = q - ( r < 0 ? r + metric->lattice : r );
		}
		bool duplicate = false;
		for ( int j = 0; j < siteCount && duplicate == false; ++j )
		{
			duplicate = work->sites[j][0] == p[0] && work->sites[j][1] == p[1] && work->sites[j][2] == p[2];
		}
		if ( duplicate )
		{
			stats->siteDuplicates += 1;
			continue;
		}
		bool inside = true;
		for ( int f = 0; f < parent->faceCount && inside; ++f )
		{
			inside = lpIPlane_ClassifyPoint( &parent->faces[f].plane, p ) < 0;
		}
		if ( inside == false )
		{
			stats->sitesOutside += 1;
			continue;
		}
		siteCount += 1;
	}
	if ( stats->profile )
	{
		stats->sitesMs += lpGetMillisecondsAndReset( &ticks );
	}

	double impact[3] = { (double)input->impact.x + (double)origin.x, (double)input->impact.y + (double)origin.y,
						 (double)input->impact.z + (double)origin.z };
	double r2 = (double)input->radius * (double)input->radius;
	double volumes[LP_MAX_SITES];
	double centroids[LP_MAX_SITES][3];
	int count = 0;
	// The parent's vertices, the pool's base for every cell: loaded only once two sites are known (a fifth to a third of
	// the jobs draw fewer: C2b)
	bool loaded = siteCount >= 2;
	if ( loaded )
	{
		lpXPool_Load( &work->clip.pool, parent, &work->parent );
	}
	for ( int pass = 0; pass < 3 && siteCount >= 2; ++pass )
	{
		count = 0;
		for ( int i = 0; i < siteCount && count < capacity; ++i )
		{
			lpXPoly* cell = work->cells + count;
			bool made = lpXVoronoiCell( &work->parent, (const int32_t( * )[3])work->sites, siteCount, i, input->interiorMaterial,
										metric, &work->clip, cell, stats );
			if ( stats->profile )
			{
				stats->clipMs += lpGetMillisecondsAndReset( &ticks );
			}
			if ( made == false )
			{
				stats->cellsEmpty += 1;
				continue;
			}
			lpXPoly_Round( cell, work->rounded );
			if ( stats->profile )
			{
				stats->roundMs += lpGetMillisecondsAndReset( &ticks );
			}
			lpXPoly_ComputeMass( cell, work->rounded, volumes + count, centroids[count] );
			lpXPoly_ToPoly( cell, work->rounded, &work->poly );
			lpShape* shape = lpShape_CreateExactFrom( cell, &work->poly );
			if ( stats->profile )
			{
				stats->shapeMs += lpGetMillisecondsAndReset( &ticks );
			}
			if ( shape == NULL )
			{
				stats->cellsDropped += 1;
				continue;
			}
			cellSites[count] = i;
			cells[count++] = shape;
		}

		if ( pass == 2 || input->absorbVolume <= 0.0f )
		{
			break;
		}
		// Slivers outside the damage radius: their sites go, and the cells are made again (as the float pattern)
		bool drop[LP_MAX_SITES] = { false };
		int dropCount = 0;
		for ( int c = 0; c < count; ++c )
		{
			double dx = centroids[c][0] - impact[0];
			double dy = centroids[c][1] - impact[1];
			double dz = centroids[c][2] - impact[2];
			if ( volumes[c] < (double)input->absorbVolume && dx * dx + dy * dy + dz * dz > r2 )
			{
				drop[cellSites[c]] = true;
				dropCount += 1;
			}
		}
		if ( dropCount == 0 || siteCount - dropCount < 2 )
		{
			break;
		}
		stats->sliversAbsorbed += dropCount;
		for ( int c = 0; c < count; ++c )
		{
			lpShape_Destroy( cells[c] );
		}
		int kept = 0;
		for ( int i = 0; i < siteCount; ++i )
		{
			if ( drop[i] == false )
			{
				memmove( work->sites[kept], work->sites[i], sizeof( work->sites[i] ) );
				kept += 1;
			}
		}
		siteCount = kept;
		count = 0;
	}
	work->siteCount = siteCount;
	stats->poolMoves += loaded ? work->clip.pool.compactions : 0;

	for ( int c = 0; c < count; ++c )
	{
		const lpXPoly* cell = work->cells + c;
		stats->maxFaces = cell->faceCount > stats->maxFaces ? cell->faceCount : stats->maxFaces;
		stats->maxVertices = cell->vertexCount > stats->maxVertices ? cell->vertexCount : stats->maxVertices;
		stats->faceBins[lpCellBin( true, cell->faceCount )] += 1;
		stats->vertexBins[lpCellBin( false, cell->vertexCount )] += 1;
	}
	stats->cells += count;
	return count;
}

void lpXVoronoi_Check( const lpXPoly* parent, const lpXVoronoiWork* work, int count, const int* cellSites,
					   lpXVoronoiCheck* check )
{
	check->jobs += 1;
	check->cells += count;
	int siteToCell[LP_MAX_SITES];
	for ( int i = 0; i < LP_MAX_SITES; ++i )
	{
		siteToCell[i] = -1;
	}
	for ( int c = 0; c < count; ++c )
	{
		siteToCell[cellSites[c]] = c;
	}

	// Validity, and the tiling from the exact points (precise doubles)
	double total = 0.0;
	double centroid[3];
	for ( int c = 0; c < count; ++c )
	{
		const char* why = lpXPoly_Validate( work->cells + c );
		if ( why != NULL )
		{
			check->invalid += 1;
			check->firstInvalid = check->firstInvalid != NULL ? check->firstInvalid : why;
		}
		double volume;
		lpXPoly_ComputeMassPrecise( work->cells + c, &volume, centroid );
		total += volume;
	}
	if ( count >= 2 )
	{
		double whole;
		lpXPoly_ComputeMassPrecise( parent, &whole, centroid );
		double error = fabs( total - whole ) / whole;
		check->tilingMaxError = error > check->tilingMaxError ? error : check->tilingMaxError;
		check->tilingViolations += error > LP_CHECK_TILING ? 1 : 0;
	}

	// Twins: every face on a bisector against its neighbour's face on the exactly negated plane, point by point
	for ( int c = 0; c < count; ++c )
	{
		const lpXPoly* cell = work->cells + c;
		for ( int f = 0; f < cell->faceCount; ++f )
		{
			const lpXFace* face = cell->faces + f;
			if ( face->tag < 0 )
			{
				continue;
			}
			check->cutFaces += 1;
			int d = face->tag < LP_MAX_SITES ? siteToCell[face->tag] : -1;
			const lpXPoly* other = d >= 0 ? work->cells + d : NULL;
			lpIPlane negated = lpIPlane_Negate( face->plane );
			int g = 0;
			while ( other != NULL && g < other->faceCount &&
					( other->faces[g].tag != cellSites[c] || lpIPlane_Equal( &other->faces[g].plane, &negated ) == false ) )
			{
				g += 1;
			}
			if ( other == NULL || g == other->faceCount || other->faces[g].count != face->count )
			{
				check->unmatched += 1;
				continue;
			}
			const lpXFace* twin = other->faces + g;
			bool all = true;
			for ( int k = 0; k < face->count && all; ++k )
			{
				int u = cell->indices[face->first + k];
				int found = -1;
				for ( int j = 0; j < twin->count && found < 0; ++j )
				{
					int w = other->indices[twin->first + j];
					found = lpXPoly_SamePoint( cell, u, other, w ) ? w : -1;
				}
				all = found >= 0;
				if ( all )
				{
					lpVec3 a = lpIVertex_RoundToFloat( cell->vertices + u );
					lpVec3 b = lpIVertex_RoundToFloat( other->vertices + found );
					check->floatMismatches += memcmp( &a, &b, sizeof( a ) ) != 0 ? 1 : 0;
				}
			}
			check->twins += all ? 1 : 0;
			check->unmatched += all ? 0 : 1;
		}
	}
}
