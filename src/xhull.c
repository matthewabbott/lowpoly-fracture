// SPDX-License-Identifier: MIT

#include "xhull.h"

#include <math.h>

// ---- orientation (the budget is in xhull.h) ----

// (b - a) x (c - a): each component below 2^49 for any grid points (and below S^2 for a span S)
static void lpHullNormal( const int32_t a[3], const int32_t b[3], const int32_t c[3], int64_t n[3] )
{
	int64_t u[3] = { (int64_t)b[0] - a[0], (int64_t)b[1] - a[1], (int64_t)b[2] - a[2] };
	int64_t v[3] = { (int64_t)c[0] - a[0], (int64_t)c[1] - a[1], (int64_t)c[2] - a[2] };
	n[0] = u[1] * v[2] - u[2] * v[1];
	n[1] = u[2] * v[0] - u[0] * v[2];
	n[2] = u[0] * v[1] - u[1] * v[0];
}

// The sign of n.(d - a), for n a normal of three points of the set and a, d points of it
static int lpHullSide( const int64_t n[3], const int32_t a[3], const int32_t d[3], bool wide )
{
	int64_t e[3] = { (int64_t)d[0] - a[0], (int64_t)d[1] - a[1], (int64_t)d[2] - a[2] };
	if ( wide == false )
	{
		// Within LP_HULL_SPAN64: each term at most S^3, the first two's sum at most 2 S^3, the determinant too
		int64_t s = n[0] * e[0] + n[1] * e[1];
		s += n[2] * e[2];
		return s < 0 ? -1 : ( s > 0 ? 1 : 0 );
	}
	lpI128 s = lpI128_Add( lpI128_Mul64( n[0], e[0] ), lpI128_Mul64( n[1], e[1] ) );
	return lpI128_Sign( lpI128_Add( s, lpI128_Mul64( n[2], e[2] ) ) );
}

int lpGeom_Orient( const int32_t a[3], const int32_t b[3], const int32_t c[3], const int32_t d[3], bool wide )
{
	int64_t n[3];
	lpHullNormal( a, b, c, n );
	return lpHullSide( n, a, d, wide );
}

static int lpComparePoints( const int32_t a[3], const int32_t b[3] )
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

static uint64_t lpHullGcd( uint64_t a, uint64_t b )
{
	while ( b != 0 )
	{
		uint64_t r = a % b;
		a = b;
		b = r;
	}
	return a;
}

static uint64_t lpHullAbs( int64_t x )
{
	return x < 0 ? 0u - (uint64_t)x : (uint64_t)x;
}

// ---- the hull ----

enum
{
	lp_hullMaxTris = LP_HULL_MAX_TRIS,
};

typedef lpHullTriangulation lpHullBuild;

static int lpHullAddTri( lpHullBuild* b, int v0, int v1, int v2 )
{
	int t = b->freeCount > 0 ? b->free[--b->freeCount] : b->triCount++;
	LP_ASSERT( t < lp_hullMaxTris );
	lpHullTri* tri = b->tris + t;
	tri->v[0] = (uint8_t)v0;
	tri->v[1] = (uint8_t)v1;
	tri->v[2] = (uint8_t)v2;
	tri->nb[0] = tri->nb[1] = tri->nb[2] = -1;
	tri->alive = true;
	tri->visible = false;
	b->mark[t] = 0;
	lpHullNormal( b->p[v0], b->p[v1], b->p[v2], tri->n );
	return t;
}

// True when q is strictly beyond triangle t's plane (t alive)
static bool lpHullSees( const lpHullBuild* b, int t, int q )
{
	const lpHullTri* tri = b->tris + t;
	return tri->alive && lpHullSide( tri->n, b->p[tri->v[0]], b->p[q], b->wide ) > 0;
}

// The edge of t that runs a -> b, or -1
static int lpHullEdge( const lpHullTri* t, int a, int b )
{
	for ( int k = 0; k < 3; ++k )
	{
		if ( t->v[k] == a && t->v[k < 2 ? k + 1 : 0] == b )
		{
			return k;
		}
	}
	return -1;
}

// Adds point q beyond the triangles it sees strictly; false on an inconsistency (never: every test is exact)
static bool lpHullInsert( lpHullBuild* b, int q )
{
	// The triangles q sees strictly (milestone 11a, C2b; testing every slot was a third of the hull's time). They are one
	// disc of the surface (the horizon below is one cycle), so a walk across edges from one of them finds them all, testing
	// only them and their neighbours. The first: among the triangles the last point made, which q, the next point in
	// sorted order, most often sees; else the first slot that sees it. Then in slot order, so that everything below runs
	// as it did when every slot was tested: the same triangles in the same slots. Outside an insertion no triangle is
	// marked visible.
	int start = -1;
	for ( int r = 0; r < b->recentCount && start < 0; ++r )
	{
		start = lpHullSees( b, b->recent[r], q ) ? b->recent[r] : -1;
	}
	for ( int t = 0; t < b->triCount && start < 0; ++t )
	{
		start = lpHullSees( b, t, q ) ? t : -1;
	}
	if ( start < 0 )
	{
		return true; // inside the hull or on it
	}
	b->stamp += 1;
	int16_t seen[lp_hullMaxTris];
	int visibleCount = 0;
	seen[visibleCount++] = (int16_t)start;
	b->mark[start] = b->stamp;
	b->tris[start].visible = true;
	for ( int i = 0; i < visibleCount; ++i )
	{
		const lpHullTri* tri = b->tris + seen[i];
		for ( int k = 0; k < 3; ++k )
		{
			int u = tri->nb[k];
			if ( b->mark[u] == b->stamp )
			{
				continue;
			}
			b->mark[u] = b->stamp;
			bool sees = lpHullSees( b, u, q );
			b->tris[u].visible = sees;
			if ( sees )
			{
				seen[visibleCount++] = (int16_t)u;
			}
		}
	}
	for ( int i = 1; i < visibleCount; ++i )
	{
		int16_t t = seen[i];
		int j = i - 1;
		while ( j >= 0 && seen[j] > t )
		{
			seen[j + 1] = seen[j];
			j -= 1;
		}
		seen[j + 1] = t;
	}

	// The horizon: edges of seen triangles whose neighbour is not seen. They form one cycle (q sees a disc of the
	// surface), so each of its points starts one edge and ends one.
	enum
	{
		lp_maxHorizon = LP_HULL_MAX_POINTS
	};
	uint8_t from[lp_maxHorizon], to[lp_maxHorizon];
	int16_t outside[lp_maxHorizon];
	int16_t startOf[LP_HULL_MAX_POINTS], endOf[LP_HULL_MAX_POINTS];
	int count = 0;
	for ( int s = 0; s < visibleCount; ++s )
	{
		const lpHullTri* tri = b->tris + seen[s];
		for ( int k = 0; k < 3; ++k )
		{
			int u = tri->nb[k];
			if ( b->tris[u].visible )
			{
				continue;
			}
			if ( count == lp_maxHorizon )
			{
				return false;
			}
			from[count] = tri->v[k];
			to[count] = tri->v[k < 2 ? k + 1 : 0];
			outside[count] = (int16_t)u;
			count += 1;
		}
	}
	for ( int h = 0; h < count; ++h )
	{
		startOf[from[h]] = startOf[to[h]] = -1;
		endOf[from[h]] = endOf[to[h]] = -1;
	}
	for ( int h = 0; h < count; ++h )
	{
		if ( startOf[from[h]] >= 0 || endOf[to[h]] >= 0 )
		{
			return false;
		}
		startOf[from[h]] = (int16_t)h;
		endOf[to[h]] = (int16_t)h;
	}
	if ( count < 3 )
	{
		return false;
	}

	// The seen triangles go; a cone from q to the horizon replaces them
	for ( int s = 0; s < visibleCount; ++s )
	{
		int t = seen[s];
		b->tris[t].alive = false;
		b->tris[t].visible = false;
		b->free[b->freeCount++] = (int16_t)t;
	}
	int16_t made[lp_maxHorizon];
	for ( int h = 0; h < count; ++h )
	{
		int t = lpHullAddTri( b, from[h], to[h], q );
		made[h] = (int16_t)t;
		lpHullTri* out = b->tris + outside[h];
		int j = lpHullEdge( out, to[h], from[h] );
		if ( j < 0 )
		{
			return false;
		}
		out->nb[j] = (int16_t)t;
		b->tris[t].nb[0] = outside[h];
	}
	for ( int h = 0; h < count; ++h )
	{
		lpHullTri* tri = b->tris + made[h];
		int next = startOf[to[h]]; // the cone triangle on edge to -> q
		int prev = endOf[from[h]]; // and on q -> from
		if ( next < 0 || prev < 0 )
		{
			return false;
		}
		tri->nb[1] = made[next];
		tri->nb[2] = made[prev];
	}
	memcpy( b->recent, made, sizeof( made[0] ) * (size_t)count );
	b->recentCount = count;
	return true;
}

static int lpHullFind( int16_t* parent, int t )
{
	while ( parent[t] != t )
	{
		parent[t] = parent[parent[t]];
		t = parent[t];
	}
	return t;
}

static lpHullKind lpHullDone( lpGeomHull* hull, lpHullKind kind )
{
	hull->kind = kind;
	return kind;
}

static lpHullKind lpHullTriangulationDone( lpHullTriangulation* t, lpHullKind kind )
{
	t->kind = kind;
	return kind;
}

void lpGeom_SortPoints( const int32_t ( *points )[3], int count, uint8_t* order )
{
	for ( int i = 0; i < count; ++i )
	{
		int j = i - 1;
		while ( j >= 0 && lpComparePoints( points[order[j]], points[i] ) > 0 )
		{
			order[j + 1] = order[j];
			j -= 1;
		}
		order[j + 1] = (uint8_t)i;
	}
}

lpHullKind lpGeom_HullTriangulate( const int32_t ( *points )[3], int count, lpHullTriangulation* t )
{
	uint8_t order[LP_HULL_MAX_POINTS];
	if ( count > 0 && count <= LP_HULL_MAX_POINTS )
	{
		lpGeom_SortPoints( points, count, order );
	}
	return lpGeom_HullTriangulateSorted( points, count, order, t );
}

lpHullKind lpGeom_HullTriangulateSorted( const int32_t ( *points )[3], int count, const uint8_t* order, lpHullTriangulation* t )
{
	t->wide = false;
	t->count = 0;
	t->triCount = 0;
	t->freeCount = 0;
	if ( count > LP_HULL_MAX_POINTS )
	{
		return lpHullTriangulationDone( t, lp_hullTooMany );
	}
	if ( count <= 0 )
	{
		return lpHullTriangulationDone( t, lp_hullEmpty );
	}
	for ( int i = 0; i < count; ++i )
	{
		if ( lpGrid_Contains( points[i] ) == false )
		{
			return lpHullTriangulationDone( t, lp_hullOffGrid );
		}
	}

	// Sorted (x, y, z, then input index), repeats dropped: the lowest index of each point kept
#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
	for ( int k = 1; k < count; ++k )
	{
		int c = lpComparePoints( points[order[k - 1]], points[order[k]] );
		LP_ASSERT( c < 0 || ( c == 0 && order[k - 1] < order[k] ) );
	}
#endif
	int32_t( *p )[3] = t->p;
	int* source = t->source;
	int m = 0;
	for ( int k = 0; k < count; ++k )
	{
		const int32_t* q = points[order[k]];
		if ( m > 0 && lpComparePoints( p[m - 1], q ) == 0 )
		{
			continue;
		}
		memcpy( p[m], q, sizeof( p[m] ) );
		source[m] = order[k];
		m += 1;
	}
	bool wide = false;
	for ( int i = 0; i < 3; ++i )
	{
		int32_t lo = p[0][i], hi = p[0][i];
		for ( int k = 1; k < m; ++k )
		{
			lo = p[k][i] < lo ? p[k][i] : lo;
			hi = p[k][i] > hi ? p[k][i] : hi;
		}
		wide = wide || (int64_t)hi - lo > LP_HULL_SPAN64;
	}
	t->wide = wide;
	t->count = m;
	if ( m == 1 )
	{
		return lpHullTriangulationDone( t, lp_hullPoint );
	}

	// The first tetrahedron: points 0 and 1, the first point off their line, the first point off their plane
	int c = -1;
	for ( int k = 2; k < m && c < 0; ++k )
	{
		int64_t n[3];
		lpHullNormal( p[0], p[1], p[k], n );
		c = n[0] != 0 || n[1] != 0 || n[2] != 0 ? k : -1;
	}
	if ( c < 0 )
	{
		return lpHullTriangulationDone( t, lp_hullLine );
	}
	int d = -1;
	int64_t base[3];
	lpHullNormal( p[0], p[1], p[c], base );
	for ( int k = c + 1; k < m && d < 0; ++k )
	{
		d = lpHullSide( base, p[0], p[k], wide ) != 0 ? k : -1; // points before c lie on the line of 0 and 1
	}
	if ( d < 0 )
	{
		return lpHullTriangulationDone( t, lp_hullFlat );
	}

	lpHullBuild* b = t;
	b->stamp = 0;
	int corners[4] = { 0, 1, c, d };
	// The four faces (three corners) and the corner opposite each
	static const uint8_t lp_tetra[4][4] = { { 0, 1, 2, 3 }, { 0, 1, 3, 2 }, { 0, 2, 3, 1 }, { 1, 2, 3, 0 } };
	for ( int f = 0; f < 4; ++f )
	{
		int x = corners[lp_tetra[f][0]], y = corners[lp_tetra[f][1]], z = corners[lp_tetra[f][2]];
		int w = corners[lp_tetra[f][3]];
		if ( lpGeom_Orient( p[x], p[y], p[z], p[w], wide ) > 0 )
		{
			int swap = y; // the opposite corner must be inside: turn the face over
			y = z;
			z = swap;
		}
		b->recent[f] = (int16_t)lpHullAddTri( b, x, y, z );
	}
	b->recentCount = 4;
	for ( int f = 0; f < 4; ++f )
	{
		for ( int k = 0; k < 3; ++k )
		{
			for ( int u = 0; u < 4; ++u )
			{
				if ( u != f && lpHullEdge( b->tris + u, b->tris[f].v[k < 2 ? k + 1 : 0], b->tris[f].v[k] ) >= 0 )
				{
					b->tris[f].nb[k] = (int16_t)u;
				}
			}
		}
	}
	bool ok = true;
	for ( int k = 2; k < m && ok; ++k )
	{
		if ( k != c && k != d )
		{
			ok = lpHullInsert( b, k );
		}
	}
	if ( ok == false )
	{
		LP_ASSERT( false );
		return lpHullTriangulationDone( t, lp_hullFailed );
	}
	return lpHullTriangulationDone( t, lp_hullSolid );
}

lpHullKind lpGeom_HullFaces( const lpHullTriangulation* triangulation, lpGeomHull* hull )
{
	hull->vertexCount = 0;
	hull->faceCount = 0;
	hull->indexCount = 0;
	hull->wide = triangulation->wide;
	if ( triangulation->kind != lp_hullSolid )
	{
		return lpHullDone( hull, triangulation->kind );
	}
	const lpHullBuild* b = triangulation;
	const int32_t( *p )[3] = (const int32_t( * )[3])triangulation->p;
	const int* source = triangulation->source;
	int m = triangulation->count;
	bool wide = triangulation->wide;
	bool ok = true;

	// Faces: triangles exactly coplanar across an edge are one face (union-find, the lowest triangle the root)
	int16_t parent[lp_hullMaxTris];
	for ( int t = 0; t < b->triCount; ++t )
	{
		parent[t] = (int16_t)t;
	}
	for ( int t = 0; t < b->triCount; ++t )
	{
		const lpHullTri* tri = b->tris + t;
		for ( int k = 0; tri->alive && k < 3; ++k )
		{
			int u = tri->nb[k];
			if ( u < t )
			{
				continue;
			}
			const lpHullTri* other = b->tris + u;
			int apex = other->v[0] + other->v[1] + other->v[2] - tri->v[k] - tri->v[k < 2 ? k + 1 : 0];
			if ( lpHullSide( tri->n, p[tri->v[0]], p[apex], wide ) == 0 )
			{
				int ra = lpHullFind( parent, t ), rb = lpHullFind( parent, u );
				parent[ra > rb ? ra : rb] = (int16_t)( ra < rb ? ra : rb );
			}
		}
	}

	// Each face's boundary loop, then its corners (where the boundary turns)
	typedef struct lpHullLoop
	{
		int first, count;
	} lpHullLoop;
	lpHullLoop loops[LP_HULL_MAX_FACES];
	uint8_t loopPoints[LP_HULL_MAX_INDICES];
	int loopCount = 0, loopIndices = 0;
	int16_t next[LP_HULL_MAX_POINTS];
	bool corner[LP_HULL_MAX_POINTS] = { false };
	for ( int i = 0; i < m; ++i )
	{
		next[i] = -1;
	}
	// Each face's triangles in a list from its root, in triangle order
	int16_t head[lp_hullMaxTris], link[lp_hullMaxTris];
	for ( int t = 0; t < b->triCount; ++t )
	{
		head[t] = -1;
		parent[t] = b->tris[t].alive ? (int16_t)lpHullFind( parent, t ) : -1;
	}
	for ( int t = b->triCount - 1; t >= 0; --t )
	{
		if ( parent[t] >= 0 )
		{
			link[t] = head[parent[t]];
			head[parent[t]] = (int16_t)t;
		}
	}
	for ( int r = 0; r < b->triCount && ok; ++r )
	{
		if ( parent[r] != r )
		{
			continue;
		}
		int edges = 0, start = m;
		for ( int t = r; t >= 0; t = link[t] )
		{
			const lpHullTri* tri = b->tris + t;
			for ( int k = 0; k < 3; ++k )
			{
				if ( parent[tri->nb[k]] != r )
				{
					ok = ok && next[tri->v[k]] < 0;
					next[tri->v[k]] = tri->v[k < 2 ? k + 1 : 0];
					start = tri->v[k] < start ? tri->v[k] : start;
					edges += 1;
				}
			}
		}
		uint8_t ring[LP_HULL_MAX_POINTS];
		int n = 0;
		ok = ok && edges <= m;
		for ( int v = start; ok && n < edges; v = next[v] )
		{
			ring[n++] = (uint8_t)v;
			ok = next[v] >= 0 && ( next[v] == start ) == ( n == edges ); // one cycle through every boundary edge
		}
		for ( int k = 0; k < n; ++k )
		{
			next[ring[k]] = -1;
		}
		if ( ok == false || loopCount == LP_HULL_MAX_FACES )
		{
			ok = false;
			break;
		}
		lpHullLoop* loop = loops + loopCount++;
		loop->first = loopIndices;
		for ( int k = 0; k < n; ++k )
		{
			const int32_t* a = p[ring[k > 0 ? k - 1 : n - 1]];
			const int32_t* v = p[ring[k]];
			const int32_t* w = p[ring[k + 1 < n ? k + 1 : 0]];
			int64_t turn[3];
			lpHullNormal( v, w, a, turn ); // (w - v) x (a - v): zero where the boundary goes straight on
			if ( turn[0] != 0 || turn[1] != 0 || turn[2] != 0 )
			{
				loopPoints[loopIndices++] = ring[k];
				corner[ring[k]] = true;
			}
		}
		loop->count = loopIndices - loop->first;
		ok = loop->count >= 3;
	}
	if ( ok == false )
	{
		LP_ASSERT( false );
		return lpHullDone( hull, lp_hullFailed );
	}

	// The vertices: the corners, in sorted order
	int rank[LP_HULL_MAX_POINTS];
	int vertexCount = 0;
	for ( int i = 0; i < m; ++i )
	{
		rank[i] = corner[i] ? vertexCount : -1;
		if ( corner[i] )
		{
			memcpy( hull->points[vertexCount], p[i], sizeof( p[i] ) );
			hull->source[vertexCount] = source[i];
			vertexCount += 1;
		}
	}
	hull->vertexCount = vertexCount;

	// The faces: each loop from its lowest vertex, sorted by that vertex and the next (an edge is in one face only); the
	// normal from its first three corners
	int low[LP_HULL_MAX_FACES], key[LP_HULL_MAX_FACES], sorted[LP_HULL_MAX_FACES];
	for ( int f = 0; f < loopCount; ++f )
	{
		const uint8_t* loop = loopPoints + loops[f].first;
		int size = loops[f].count;
		int j = 0;
		for ( int k = 1; k < size; ++k )
		{
			j = rank[loop[k]] < rank[loop[j]] ? k : j;
		}
		low[f] = j;
		key[f] = rank[loop[j]] * LP_HULL_MAX_POINTS + rank[loop[j + 1 < size ? j + 1 : 0]];
		int i = f - 1;
		while ( i >= 0 && key[sorted[i]] > key[f] )
		{
			sorted[i + 1] = sorted[i];
			i -= 1;
		}
		sorted[i + 1] = f;
	}
	int indexCount = 0;
	for ( int k = 0; k < loopCount; ++k )
	{
		int f = sorted[k];
		const lpHullLoop* loop = loops + f;
		lpHullFace* face = hull->faces + k;
		face->first = (uint16_t)indexCount;
		face->count = (uint8_t)loop->count;
		for ( int j = 0; j < loop->count; ++j )
		{
			int at = low[f] + j < loop->count ? low[f] + j : low[f] + j - loop->count;
			hull->indices[indexCount++] = (uint8_t)rank[loopPoints[loop->first + at]];
		}
		const uint8_t* first = hull->indices + face->first;
		const int32_t* q = hull->points[first[0]];
		lpHullNormal( q, hull->points[first[1]], hull->points[first[2]], face->n );
		face->d = lpI128_Add( lpI128_Add( lpI128_Mul64( face->n[0], q[0] ), lpI128_Mul64( face->n[1], q[1] ) ),
							  lpI128_Mul64( face->n[2], q[2] ) );
	}
	hull->faceCount = loopCount;
	hull->indexCount = indexCount;
	return lpHullDone( hull, lp_hullSolid );
}

lpHullKind lpGeom_Hull( const int32_t ( *points )[3], int count, lpGeomHull* hull )
{
	lpHullTriangulation t; // about 15 KB of stack
	lpGeom_HullTriangulate( points, count, &t );
	return lpGeom_HullFaces( &t, hull );
}

lpI128 lpHullTriangulation_Volume6( const lpHullTriangulation* t )
{
	lpI128 sum = lpI128_FromI64( 0 );
	if ( t->kind != lp_hullSolid )
	{
		return sum;
	}
	// Tetrahedra from the first point (any reference point gives the same exact sum over a closed surface)
	const int32_t* r = t->p[0];
	for ( int k = 0; k < t->triCount; ++k )
	{
		const lpHullTri* tri = t->tris + k;
		if ( tri->alive == false )
		{
			continue;
		}
		// det[a - r; b - r; c - r] = (a - r).((b - r) x (c - r)): below 3 2^73
		int64_t n[3];
		const int32_t* a = t->p[tri->v[0]];
		lpHullNormal( r, t->p[tri->v[1]], t->p[tri->v[2]], n );
		for ( int i = 0; i < 3; ++i )
		{
			sum = lpI128_Add( sum, lpI128_Mul64( n[i], (int64_t)a[i] - r[i] ) );
		}
	}
	return sum;
}

bool lpHullTriangulation_HoldsStrictly( const lpHullTriangulation* t, const int32_t p[3] )
{
	if ( t->kind != lp_hullSolid )
	{
		return false;
	}
	for ( int k = 0; k < t->triCount; ++k )
	{
		const lpHullTri* tri = t->tris + k;
		if ( tri->alive == false )
		{
			continue;
		}
		// n.(p - a), n below 2^49 and p - a below 2^25: int128
		const int32_t* a = t->p[tri->v[0]];
		lpI128 s = lpI128_Add( lpI128_Mul64( tri->n[0], (int64_t)p[0] - a[0] ), lpI128_Mul64( tri->n[1], (int64_t)p[1] - a[1] ) );
		s = lpI128_Add( s, lpI128_Mul64( tri->n[2], (int64_t)p[2] - a[2] ) );
		if ( lpI128_Sign( s ) >= 0 )
		{
			return false;
		}
	}
	return true;
}

lpI128 lpGeomHull_Volume6( const lpGeomHull* hull )
{
	lpI128 sum = lpI128_FromI64( 0 );
	if ( hull->kind != lp_hullSolid )
	{
		return sum;
	}
	const int32_t* r = hull->points[0];
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		const uint8_t* loop = hull->indices + face->first;
		const int32_t* a = hull->points[loop[0]];
		for ( int k = 1; k + 1 < face->count; ++k )
		{
			// det[a - r; b - r; c - r] = (a - r).((b - r) x (c - r)): below 3 2^73
			int64_t n[3];
			lpHullNormal( r, hull->points[loop[k]], hull->points[loop[k + 1]], n );
			for ( int i = 0; i < 3; ++i )
			{
				sum = lpI128_Add( sum, lpI128_Mul64( n[i], (int64_t)a[i] - r[i] ) );
			}
		}
	}
	return sum;
}

lpXBuild lpXPoly_FromHull( const lpGeomHull* hull, lpXPoly* out, lpXWork* work )
{
	if ( hull->kind != lp_hullSolid )
	{
		return lp_xEmpty;
	}
	if ( hull->faceCount > LP_XPOLY_MAX_FACES )
	{
		return lp_xOverflow;
	}
	lpIPlane planes[LP_XPOLY_MAX_FACES];
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		if ( lpGeomHull_FacePlane( hull, f, planes + f ) == false )
		{
			return lp_xBadPlane;
		}
	}
	return lpXPoly_FromPlanes( planes, NULL, NULL, hull->faceCount, out, work );
}

bool lpGeomHull_FacePlane( const lpGeomHull* hull, int f, lpIPlane* plane )
{
	const lpHullFace* face = hull->faces + f;
	uint64_t g = lpHullGcd( lpHullGcd( lpHullAbs( face->n[0] ), lpHullAbs( face->n[1] ) ), lpHullAbs( face->n[2] ) );
	int64_t n[3];
	for ( int i = 0; i < 3; ++i )
	{
		n[i] = face->n[i] / (int64_t)g;
		if ( n[i] > LP_PLANE_NORMAL_MAX || n[i] < -LP_PLANE_NORMAL_MAX )
		{
			return false;
		}
		plane->n[i] = (int32_t)n[i];
	}
	// Through the face's first corner: |n_i| <= A and |p_i| <= P, so d < 2^49; n is primitive, so the plane canonical
	const int32_t* p = hull->points[hull->indices[face->first]];
	plane->d = n[0] * p[0] + n[1] * p[1] + n[2] * p[2];
	return lpIPlane_IsValid( plane );
}

// ---- vertex masks ----

static int lpBitCount( uint64_t x )
{
	int n = 0;
	for ( ; x != 0; x &= x - 1 )
	{
		n += 1;
	}
	return n;
}

static int lpLowBit( uint64_t x )
{
	int n = 0;
	for ( ; ( x & 1u ) == 0; x >>= 1 )
	{
		n += 1;
	}
	return n;
}

static bool lpMaskHas( const uint64_t mask[2], int v )
{
	return ( mask[v >> 6] >> ( v & 63 ) & 1u ) != 0;
}

// ---- near-coplanar faces ----

static int lpFlatFind( int16_t* parent, int f )
{
	while ( parent[f] != f )
	{
		parent[f] = parent[parent[f]];
		f = parent[f];
	}
	return f;
}

// The largest distance of g's vertices from f's plane (grid units; differences from a vertex of f, exact in double)
static double lpFlatDeviation( const lpGeomHull* hull, const lpHullFlat* flat, int f, int g )
{
	const int32_t* origin = hull->points[hull->indices[hull->faces[f].first]];
	const lpHullFace* face = hull->faces + g;
	const double* u = flat->unit[f];
	double worst = 0.0;
	for ( int k = 0; k < face->count; ++k )
	{
		const int32_t* q = hull->points[hull->indices[face->first + k]];
		double s = u[0] * (double)( (int64_t)q[0] - origin[0] ) + u[1] * (double)( (int64_t)q[1] - origin[1] ) +
				   u[2] * (double)( (int64_t)q[2] - origin[2] );
		s = s < 0.0 ? -s : s;
		worst = s > worst ? s : worst;
	}
	return worst;
}

// The slab the faces of groups ra and rb make together: its thickness normal to the area-weighted mean of their unit
// normals (grid units); that sum (not unit) goes to `normal`, their vertices to `mask`
static double lpFlatSlab( const lpGeomHull* hull, lpHullFlat* flat, int ra, int rb, double normal[3], uint64_t mask[2] )
{
	normal[0] = normal[1] = normal[2] = 0.0;
	mask[0] = mask[1] = 0;
	for ( int h = 0; h < hull->faceCount; ++h )
	{
		int r = lpFlatFind( flat->group, h );
		if ( r != ra && r != rb )
		{
			continue;
		}
		for ( int i = 0; i < 3; ++i )
		{
			normal[i] += flat->area[h] * flat->unit[h][i];
		}
		mask[0] |= flat->faceMask[h][0];
		mask[1] |= flat->faceMask[h][1];
	}
	double length = sqrt( normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2] );
	double u[3] = { normal[0] / length, normal[1] / length, normal[2] / length };
	int first = mask[0] != 0 ? lpLowBit( mask[0] ) : 64 + lpLowBit( mask[1] );
	const int32_t* origin = hull->points[first];
	double lo = 0.0, hi = 0.0;
	for ( int v = 0; v < hull->vertexCount; ++v )
	{
		if ( lpMaskHas( mask, v ) )
		{
			const int32_t* q = hull->points[v];
			double s = u[0] * (double)( (int64_t)q[0] - origin[0] ) + u[1] * (double)( (int64_t)q[1] - origin[1] ) +
					   u[2] * (double)( (int64_t)q[2] - origin[2] );
			lo = s < lo ? s : lo;
			hi = s > hi ? s : hi;
		}
	}
	return hi - lo;
}

void lpGeomHull_MergeFlat( const lpGeomHull* hull, double thickness, const bool* eligible, lpHullFlat* flat )
{
	int faceCount = hull->faceCount;
	int vertexCount = hull->vertexCount;
	flat->joins = 0;
	flat->widest = 0.0;

	// Each face's neighbours, unit normal, area and vertices
	for ( int f = 0; f < faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		const uint8_t* loop = hull->indices + face->first;
		flat->faceMask[f][0] = flat->faceMask[f][1] = 0;
		int64_t sum[3] = { 0, 0, 0 }; // twice the area vector: each term below 2^49, at most 126 of them
		const int32_t* origin = hull->points[loop[0]];
		for ( int k = 0; k < face->count; ++k )
		{
			int a = loop[k], b = loop[k + 1 < face->count ? k + 1 : 0];
			flat->owner[a * vertexCount + b] = (int16_t)f;
			flat->faceMask[f][a >> 6] |= 1ull << ( a & 63 );
			if ( k >= 1 && k + 1 < face->count )
			{
				int64_t n[3];
				lpHullNormal( origin, hull->points[a], hull->points[b], n );
				sum[0] += n[0];
				sum[1] += n[1];
				sum[2] += n[2];
			}
		}
		double n[3] = { (double)face->n[0], (double)face->n[1], (double)face->n[2] }; // below 2^48: exact
		double length = sqrt( n[0] * n[0] + n[1] * n[1] + n[2] * n[2] );
		for ( int i = 0; i < 3; ++i )
		{
			flat->unit[f][i] = n[i] / length;
		}
		double s[3] = { (double)sum[0], (double)sum[1], (double)sum[2] };
		flat->area[f] = 0.5 * sqrt( s[0] * s[0] + s[1] * s[1] + s[2] * s[2] );
		flat->group[f] = (int16_t)f;
	}

	// Neighbours within the slab of each other, least deviation first (faces on ties), joined while the joined slab is
	int candidateCount = 0;
	for ( int f = 0; f < faceCount; ++f )
	{
		const lpHullFace* face = hull->faces + f;
		const uint8_t* loop = hull->indices + face->first;
		for ( int k = 0; k < face->count && ( eligible == NULL || eligible[f] ); ++k )
		{
			int g = flat->owner[loop[k + 1 < face->count ? k + 1 : 0] * vertexCount + loop[k]];
			if ( g <= f || ( eligible != NULL && eligible[g] == false ) )
			{
				continue;
			}
			double fg = lpFlatDeviation( hull, flat, f, g ), gf = lpFlatDeviation( hull, flat, g, f );
			double deviation = fg > gf ? fg : gf;
			if ( deviation <= thickness )
			{
				flat->candidates[candidateCount++] = (lpFlatCandidate){ deviation, (int16_t)f, (int16_t)g };
			}
		}
	}
	for ( int i = 1; i < candidateCount; ++i )
	{
		lpFlatCandidate c = flat->candidates[i];
		int j = i - 1;
		while ( j >= 0 && ( flat->candidates[j].deviation > c.deviation ||
							( flat->candidates[j].deviation == c.deviation &&
							  ( flat->candidates[j].f > c.f || ( flat->candidates[j].f == c.f && flat->candidates[j].g > c.g ) ) ) ) )
		{
			flat->candidates[j + 1] = flat->candidates[j];
			j -= 1;
		}
		flat->candidates[j + 1] = c;
	}
	for ( int i = 0; i < candidateCount; ++i )
	{
		int ra = lpFlatFind( flat->group, flat->candidates[i].f );
		int rb = lpFlatFind( flat->group, flat->candidates[i].g );
		if ( ra == rb )
		{
			continue;
		}
		double normal[3];
		uint64_t mask[2];
		double slab = lpFlatSlab( hull, flat, ra, rb, normal, mask );
		if ( slab <= thickness )
		{
			flat->group[ra > rb ? ra : rb] = (int16_t)( ra < rb ? ra : rb );
			flat->joins += 1;
			flat->widest = slab > flat->widest ? slab : flat->widest;
		}
	}

	// Each group, at its lowest face: its members, normal and vertices
	for ( int f = 0; f < faceCount; ++f )
	{
		flat->group[f] = (int16_t)lpFlatFind( flat->group, f );
		flat->members[f] = 0;
	}
	for ( int f = 0; f < faceCount; ++f )
	{
		flat->members[flat->group[f]] += 1;
	}
	for ( int f = 0; f < faceCount; ++f )
	{
		if ( flat->group[f] != f )
		{
			continue;
		}
		if ( flat->members[f] == 1 )
		{
			for ( int i = 0; i < 3; ++i )
			{
				flat->normal[f][i] = (double)hull->faces[f].n[i]; // the face's own: exact
			}
			memcpy( flat->mask[f], flat->faceMask[f], sizeof( flat->mask[f] ) );
		}
		else
		{
			lpFlatSlab( hull, flat, f, f, flat->normal[f], flat->mask[f] );
		}
	}
}

// ---- authored parts made exact ----

typedef struct lpPartFace
{
	uint64_t mask[2]; // the hull vertices on it
	double normal[3]; // to snap: the hull face's exact normal, or the area-weighted mean of the merged faces'
	bool exact;		  // one hull face whose primitive normal fits an lpIPlane
	int anchor;		  // the hull vertex its snapped plane goes through (-1: exact)
	lpIPlane plane;
} lpPartFace;

typedef struct lpPartWork
{
	int32_t grid[LP_HULL_MAX_POINTS][3];
	lpGeomHull hull;
	lpHullFlat flat;
	lpPartFace faces[LP_HULL_MAX_FACES];
	int degree[LP_HULL_MAX_POINTS];
	lpIPlane planes[LP_HULL_MAX_FACES];
	uint8_t materials[LP_HULL_MAX_FACES];
	int32_t tags[LP_HULL_MAX_FACES];
} lpPartWork;

static lpXBuild lpPartFail( lpXPartStats* stats, lpPartWork* w, lpXBuild result )
{
	stats->failures += 1;
	lpFree( w );
	return result;
}

lpXBuild lpXPoly_FromPoints( const lpVec3* points, int count, uint8_t material, lpXPoly* out, lpXWork* work,
							 lpXPartStats* stats )
{
	lpXPartStats ignored;
	if ( stats == NULL )
	{
		memset( &ignored, 0, sizeof( ignored ) );
		stats = &ignored;
	}
	stats->parts += 1;
	if ( count > LP_HULL_MAX_POINTS )
	{
		stats->failures += 1;
		return lp_xOverflow;
	}
	lpPartWork* w = lpAlloc( sizeof( lpPartWork ) );
	for ( int i = 0; i < count; ++i )
	{
		if ( lpGeom_GridPoint( (double)points[i].x, (double)points[i].y, (double)points[i].z, w->grid[i] ) == false )
		{
			return lpPartFail( stats, w, lp_xBadPlane );
		}
	}
	lpHullKind kind = lpGeom_Hull( (const int32_t( * )[3])w->grid, count, &w->hull );
	if ( kind != lp_hullSolid )
	{
		return lpPartFail( stats, w, kind == lp_hullOffGrid ? lp_xBadPlane : lp_xEmpty );
	}
	const lpGeomHull* hull = &w->hull;
	int faceCount = hull->faceCount;
	int vertexCount = hull->vertexCount;
	stats->hullFaces += faceCount;
	stats->hullVertices += vertexCount;

	// Near-coplanar faces merged; one face a group, in the order of its lowest hull face
	lpGeomHull_MergeFlat( hull, LP_XPART_FLAT, NULL, &w->flat );
	stats->merged += w->flat.joins;
	stats->widestSlab = w->flat.widest > stats->widestSlab ? w->flat.widest : stats->widestSlab;
	int count2 = 0;
	for ( int f = 0; f < faceCount; ++f )
	{
		if ( w->flat.group[f] != f )
		{
			continue;
		}
		lpPartFace* face = w->faces + count2++;
		face->exact = w->flat.members[f] == 1 && lpGeomHull_FacePlane( hull, f, &face->plane );
		memcpy( face->normal, w->flat.normal[f], sizeof( face->normal ) );
		memcpy( face->mask, w->flat.mask[f], sizeof( face->mask ) );
		face->anchor = -1;
	}
	if ( count2 > LP_XPOLY_MAX_FACES )
	{
		return lpPartFail( stats, w, lp_xOverflow );
	}

	// Anchors: vertices of four faces or more take every snapped face through them, where all of those are free (below);
	// a face left over goes through its vertex of most faces (the lowest on ties)
	for ( int v = 0; v < vertexCount; ++v )
	{
		w->degree[v] = 0;
		for ( int f = 0; f < count2; ++f )
		{
			w->degree[v] += lpMaskHas( w->faces[f].mask, v ) ? 1 : 0;
		}
	}
	// Keeping a vertex of d faces saves d - 3 vertices (d planes near a point make d - 2) and blocks every vertex that
	// shares a snapped face with it: a weighted independent set, greedily, the most saved per vertex blocked first (the
	// lowest index on ties)
	bool open[LP_HULL_MAX_POINTS];
	for ( ;; )
	{
		for ( int v = 0; v < vertexCount; ++v )
		{
			bool any = false;
			open[v] = w->degree[v] >= 4;
			for ( int f = 0; f < count2 && open[v]; ++f )
			{
				const lpPartFace* face = w->faces + f;
				bool on = face->exact == false && lpMaskHas( face->mask, v );
				any = any || on;
				open[v] = on == false || face->anchor < 0;
			}
			open[v] = open[v] && any;
		}
		int best = -1, bestSaved = 0, bestBlocked = 1;
		for ( int v = 0; v < vertexCount; ++v )
		{
			int blocked = 1;
			for ( int u = 0; u < vertexCount && open[v]; ++u )
			{
				bool share = false;
				for ( int f = 0; f < count2 && share == false && u != v && open[u]; ++f )
				{
					const lpPartFace* face = w->faces + f;
					share = face->exact == false && lpMaskHas( face->mask, v ) && lpMaskHas( face->mask, u );
				}
				blocked += share ? 1 : 0;
			}
			int saved = w->degree[v] - 3;
			if ( open[v] && ( best < 0 || saved * bestBlocked > bestSaved * blocked ) )
			{
				best = v;
				bestSaved = saved;
				bestBlocked = blocked;
			}
		}
		if ( best < 0 )
		{
			break;
		}
		for ( int f = 0; f < count2; ++f )
		{
			lpPartFace* face = w->faces + f;
			face->anchor = face->exact == false && lpMaskHas( face->mask, best ) ? best : face->anchor;
		}
	}
	for ( int f = 0; f < count2; ++f )
	{
		lpPartFace* face = w->faces + f;
		int best = -1;
		for ( int v = 0; v < vertexCount && face->exact == false && face->anchor < 0; ++v )
		{
			best = lpMaskHas( face->mask, v ) && ( best < 0 || w->degree[v] > w->degree[best] ) ? v : best;
		}
		face->anchor = best >= 0 ? best : face->anchor;
	}

	// The planes, and the polyhedron
	for ( int f = 0; f < count2; ++f )
	{
		lpPartFace* face = w->faces + f;
		if ( face->exact == false &&
			 lpIPlane_MakeSnappedD( face->normal, LP_XPOLY_SNAP_BITS, hull->points[face->anchor], &face->plane, NULL ) == false )
		{
			return lpPartFail( stats, w, lp_xBadPlane );
		}
		w->planes[f] = face->plane;
		w->materials[f] = material;
		w->tags[f] = LP_TAG_EXTERIOR;
		stats->exactPlanes += face->exact ? 1 : 0;
		stats->snappedPlanes += face->exact ? 0 : 1;
	}
	lpXBuild built = lpXPoly_FromPlanes( w->planes, w->materials, w->tags, count2, out, work );
	if ( built != lp_xBuilt )
	{
		return lpPartFail( stats, w, built );
	}

	// What became of the hull's vertices: each vertex of the polyhedron lies at the one hull vertex its three faces
	// share (or at none: a stray)
	int faceOf[LP_XPOLY_MAX_FACES];
	bool present[LP_XPOLY_MAX_FACES] = { false };
	for ( int g = 0; g < out->faceCount; ++g )
	{
		faceOf[g] = -1;
		for ( int f = 0; f < count2 && faceOf[g] < 0; ++f )
		{
			faceOf[g] = lpIPlane_Equal( &out->faces[g].plane, &w->faces[f].plane ) ? f : -1;
		}
		if ( faceOf[g] >= 0 )
		{
			present[faceOf[g]] = true;
		}
	}
	for ( int f = 0; f < count2; ++f )
	{
		stats->lostFaces += present[f] ? 0 : 1;
	}
	int at[LP_XPOLY_MAX_VERTICES];
	int hits[LP_HULL_MAX_POINTS] = { 0 };
	for ( int v = 0; v < out->vertexCount; ++v )
	{
		uint64_t common[2] = { ~0ull, ~0ull };
		for ( int i = 0; i < 3; ++i )
		{
			int f = faceOf[out->triples[v][i]];
			common[0] &= f >= 0 ? w->faces[f].mask[0] : 0;
			common[1] &= f >= 0 ? w->faces[f].mask[1] : 0;
		}
		int bits = lpBitCount( common[0] ) + lpBitCount( common[1] );
		at[v] = bits == 1 ? ( common[0] != 0 ? lpLowBit( common[0] ) : 64 + lpLowBit( common[1] ) ) : -1;
		stats->stray += at[v] < 0 ? 1 : 0;
		if ( at[v] >= 0 )
		{
			hits[at[v]] += 1;
		}
	}
	for ( int f = 0; f < out->faceCount; ++f )
	{
		const lpXFace* face = out->faces + f;
		for ( int k = 0; k < face->count; ++k )
		{
			int a = out->indices[face->first + k], b = out->indices[face->first + ( k + 1 < face->count ? k + 1 : 0 )];
			double dx = out->approx[a][0] - out->approx[b][0];
			double dy = out->approx[a][1] - out->approx[b][1];
			double dz = out->approx[a][2] - out->approx[b][2];
			double d = sqrt( dx * dx + dy * dy + dz * dz );
			stats->shortestEdge = stats->shortestEdge == 0.0 || d < stats->shortestEdge ? d : stats->shortestEdge;
			if ( at[a] != at[b] || at[a] < 0 )
			{
				stats->shortestSpan = stats->shortestSpan == 0.0 || d < stats->shortestSpan ? d : stats->shortestSpan;
			}
		}
	}
	for ( int h = 0; h < vertexCount; ++h )
	{
		stats->corners4 += w->degree[h] >= 4 ? 1 : 0;
		stats->kept4 += w->degree[h] >= 4 && hits[h] == 1 ? 1 : 0;
		if ( hits[h] < 2 )
		{
			continue;
		}
		stats->clusters += 1;
		stats->clusterVertices += hits[h];
		for ( int a = 0; a < out->vertexCount; ++a )
		{
			for ( int b = a + 1; b < out->vertexCount && at[a] == h; ++b )
			{
				if ( at[b] == h )
				{
					double dx = out->approx[a][0] - out->approx[b][0];
					double dy = out->approx[a][1] - out->approx[b][1];
					double dz = out->approx[a][2] - out->approx[b][2];
					double d = sqrt( dx * dx + dy * dy + dz * dz );
					stats->widestCluster = d > stats->widestCluster ? d : stats->widestCluster;
				}
			}
		}
	}
	lpFree( w );
	return lp_xBuilt;
}

lpXBuild lpXPoly_FromPart( const lpPartDef* part, lpXPoly* out, lpXWork* work, lpXPartStats* stats )
{
	if ( part->pointCount > 0 )
	{
		return lpXPoly_FromPoints( part->points, part->pointCount, part->material, out, work, stats );
	}
	lpXBuild built = lpXPoly_MakeBox( part->halfExtents, part->transform, part->material, out, work );
	if ( stats != NULL )
	{
		stats->parts += 1;
		stats->boxes += 1;
		stats->failures += built == lp_xBuilt ? 0 : 1;
	}
	return built;
}
