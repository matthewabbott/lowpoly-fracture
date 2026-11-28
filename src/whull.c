// SPDX-License-Identifier: MIT
#include "whull.h"

#include "core.h"
#include "xhull.h"

#include <float.h>
#include <math.h>
#include <string.h>

// ---- loops into a hull ----

// Points and, per face, a plane and a loop of point indices: what lpPhys_CreateHullFromFaces takes. Sized for the
// exact hull of LP_HULL_MAX_POINTS points before its triangles are joined.
typedef struct lpHullLoops
{
	lpVec3 points[LP_HULL_MAX_POINTS];
	lpPlane planes[LP_HULL_MAX_FACES];
	uint8_t sizes[LP_HULL_MAX_FACES];
	uint8_t indices[LP_HULL_MAX_INDICES];
	int pointCount;
	int faceCount;
	int indexCount;
} lpHullLoops;

// One more face: the loop with repeats that follow each other dropped. False (and no face) for a loop that is left
// with fewer than three vertices; *pinched is set when a vertex is in the loop twice.
static bool lpLoops_AddFace( lpHullLoops* l, lpPlane plane, const uint8_t* loop, int count, bool* pinched )
{
	uint8_t* out = l->indices + l->indexCount;
	int n = 0;
	for ( int k = 0; k < count; ++k )
	{
		if ( n == 0 || out[n - 1] != loop[k] )
		{
			out[n++] = loop[k];
		}
	}
	while ( n > 1 && out[n - 1] == out[0] )
	{
		n -= 1;
	}
	if ( n < 3 )
	{
		return false;
	}
	for ( int a = 0; a < n; ++a )
	{
		for ( int b = a + 1; b < n; ++b )
		{
			*pinched = *pinched || out[a] == out[b];
		}
	}
	l->planes[l->faceCount] = plane;
	l->sizes[l->faceCount] = (uint8_t)n;
	l->faceCount += 1;
	l->indexCount += n;
	return true;
}

// The hull of the loops, or NULL. A vertex on two faces only is on their edge, not a corner: it leaves both loops (and
// a face left with fewer than three vertices goes with it), until none is left; points on no face are dropped; then
// the physics engine's limits, and its own checks that the faces close up.
static lpPhysHull* lpLoops_CreateHull( lpHullLoops* l )
{
	uint8_t degree[LP_HULL_MAX_POINTS];
	for ( ;; )
	{
		memset( degree, 0, sizeof( degree ) );
		for ( int i = 0; i < l->indexCount; ++i )
		{
			degree[l->indices[i]] += 1;
		}
		bool any = false;
		for ( int v = 0; v < l->pointCount; ++v )
		{
			any = any || degree[v] == 2;
		}
		if ( any == false )
		{
			break;
		}
		int read = 0, write = 0, faces = 0;
		for ( int f = 0; f < l->faceCount; ++f )
		{
			int size = l->sizes[f];
			int n = 0;
			for ( int k = 0; k < size; ++k )
			{
				uint8_t v = l->indices[read + k];
				if ( degree[v] != 2 && ( n == 0 || l->indices[write + n - 1] != v ) )
				{
					l->indices[write + n] = v; // write + n <= read + k: in place
					n += 1;
				}
			}
			read += size;
			while ( n > 1 && l->indices[write + n - 1] == l->indices[write] )
			{
				n -= 1;
			}
			if ( n >= 3 )
			{
				l->planes[faces] = l->planes[f];
				l->sizes[faces] = (uint8_t)n;
				faces += 1;
				write += n;
			}
		}
		l->faceCount = faces;
		l->indexCount = write;
	}

	uint8_t map[LP_HULL_MAX_POINTS];
	int pointCount = 0;
	for ( int v = 0; v < l->pointCount; ++v )
	{
		if ( degree[v] > 0 )
		{
			map[v] = (uint8_t)pointCount;
			l->points[pointCount] = l->points[v];
			pointCount += 1;
		}
	}
	for ( int i = 0; i < l->indexCount; ++i )
	{
		l->indices[i] = map[l->indices[i]];
	}
	l->pointCount = pointCount;
	if ( pointCount < 4 || l->faceCount < 4 || l->faceCount > LP_PHYS_MAX_HULL_FACES || l->indexCount % 2 != 0 ||
		 l->indexCount > 2 * LP_PHYS_MAX_HULL_EDGES || pointCount > LP_PHYS_MAX_POINTS )
	{
		return NULL;
	}
	return lpPhys_CreateHullFromFaces( l->points, pointCount, l->planes, l->sizes, l->faceCount, l->indices );
}

// ---- step 1: the shape's own faces, welded ----

static int lpWeldFind( const uint8_t* parent, int v )
{
	while ( parent[v] != v )
	{
		v = parent[v];
	}
	return v;
}

// Vertices joined along loop edges shorter than weld, in the order of the faces and their loops, each class standing
// at its lowest vertex (parent[v] == v). A join is made only between vertices that are one corner of the shape: the
// vertex that would stand for the class must be within LP_HULL_WELD_PLANE of the plane of every face any member is on
// (so no face's plane ends up farther than that from its own vertices, and an edge that is short because the shape is
// thin there is left alone), and within the reach of every member. True when any were joined.
static bool lpWeldVertices( const lpShape* s, float weld, uint8_t* parent )
{
	float weld2 = weld * weld;
	float reach2 = ( LP_HULL_WELD_REACH * weld ) * ( LP_HULL_WELD_REACH * weld );
	uint64_t faces[LP_POLY_MAX_VERTICES]; // of a class, at its lowest vertex: the faces its members are on
	for ( int v = 0; v < s->vertexCount; ++v )
	{
		parent[v] = (uint8_t)v;
	}
	bool any = false;
	bool haveFaces = false;
	for ( int f = 0; f < s->faceCount; ++f )
	{
		const lpFace* face = s->faces + f;
		const uint8_t* loop = s->indices + face->first;
		for ( int k = 0; k < face->count; ++k )
		{
			int a = loop[k], b = loop[k + 1 < face->count ? k + 1 : 0];
			if ( a >= b || lpDistanceSquared( s->vertices[a], s->vertices[b] ) >= weld2 )
			{
				continue; // an edge is taken once, from its lower vertex
			}
			int ra = lpWeldFind( parent, a ), rb = lpWeldFind( parent, b );
			if ( ra == rb )
			{
				continue;
			}
			if ( haveFaces == false )
			{
				haveFaces = true;
				memset( faces, 0, sizeof( faces[0] ) * (size_t)s->vertexCount );
				for ( int g = 0; g < s->faceCount; ++g )
				{
					for ( int i = 0; i < s->faces[g].count; ++i )
					{
						faces[s->indices[s->faces[g].first + i]] |= 1ull << g;
					}
				}
			}
			int low = ra < rb ? ra : rb, high = ra < rb ? rb : ra;
			bool within = true;
			for ( int v = high; v < s->vertexCount && within; ++v )
			{
				within = lpWeldFind( parent, v ) != high || lpDistanceSquared( s->vertices[v], s->vertices[low] ) <= reach2;
			}
			lpVec3 stand = s->vertices[low];
			for ( int g = 0; g < s->faceCount && within; ++g )
			{
				if ( ( faces[high] >> g ) & 1ull )
				{
					lpPlane plane = s->faces[g].plane;
					within = fabsf( lpDot( plane.normal, stand ) - plane.offset ) <= LP_HULL_WELD_PLANE;
				}
			}
			if ( within )
			{
				faces[low] |= faces[high];
				parent[high] = (uint8_t)low;
				any = true;
			}
		}
	}
	return any;
}

// The shape's faces with every vertex standing as its class's (parent: lpWeldVertices'), or NULL
static lpPhysHull* lpWeldedFaces( const lpShape* shape, const uint8_t* parent )
{
	lpHullLoops l;
	l.pointCount = shape->vertexCount;
	l.faceCount = 0;
	l.indexCount = 0;
	memcpy( l.points, shape->vertices, sizeof( lpVec3 ) * (size_t)shape->vertexCount );
	bool pinched = false;
	for ( int f = 0; f < shape->faceCount; ++f )
	{
		const lpFace* face = shape->faces + f;
		uint8_t loop[256];
		for ( int k = 0; k < face->count; ++k )
		{
			loop[k] = (uint8_t)lpWeldFind( parent, shape->indices[face->first + k] );
		}
		lpLoops_AddFace( &l, face->plane, loop, face->count, &pinched );
	}
	return pinched ? NULL : lpLoops_CreateHull( &l );
}

lpPhysHull* lpShape_CreateHullFaces( const lpShape* shape, float weld, bool* welded )
{
	if ( welded != NULL )
	{
		*welded = false;
	}
	if ( shape->vertexCount > LP_POLY_MAX_VERTICES || shape->faceCount > LP_POLY_MAX_FACES )
	{
		return NULL;
	}
	uint8_t parent[LP_POLY_MAX_VERTICES];
	if ( weld <= 0.0f || lpWeldVertices( shape, weld, parent ) == false )
	{
		return lpShape_CreateHullFromFaces( shape ); // nothing to weld: the faces as they are
	}
	lpPhysHull* hull = lpWeldedFaces( shape, parent );
	if ( hull != NULL && fabsf( lpPhys_GetHullVolume( hull, NULL ) - shape->volume ) <= LP_HULL_WELD_LOSS * shape->volume )
	{
		if ( welded != NULL )
		{
			*welded = true;
		}
		return hull;
	}
	// The weld took a real edge for a cluster (a shape not much thicker than the weld), or left no closed surface: the
	// faces as they are, clusters and all
	if ( hull != NULL )
	{
		lpPhys_DestroyHull( hull );
	}
	return lpShape_CreateHullFromFaces( shape );
}

// ---- hulls of grid points, as faces ----

// The widest a shape is made on a grid finer than the fracture grid's (grid units): under LP_HULL_SPAN64, so the exact
// hull's orientations stay in int64
#define LP_HULL_GRID_SPAN 1048576.0

// About 90 KB: allocated by the steps that need it, which are rare
typedef struct lpHullScratch
{
	lpGeomHull hull;
	lpHullFlat flat;
	lpHullTriangulation triangulation;
	// The shape's own grid: grid point g is the point origin + g / scale (metres). The fracture grid's 15 um would be a
	// sixth of the width of the thinnest shape that gets a hull, so the reduced hull is made on a finer one about the
	// shape, as fine as keeps its span on the exact hull's int64 path
	double origin[3];
	double scale;
} lpHullScratch;

// The exact hull in s->hull with its near-coplanar faces joined (in a slab that thick, grid units) as a physics hull:
// its vertices are grid points, exactly; a face that joined nothing has its exact plane, a joined one the
// area-weighted mean normal through its highest vertex. A group whose outline is not one simple loop is left as the
// hull's own faces.
static lpPhysHull* lpGridHullJoined( lpHullScratch* s, double slab )
{
	double scale = s->scale;
	const lpGeomHull* h = &s->hull;
	const lpHullFlat* flat = &s->flat;
	lpGeomHull_MergeFlat( h, slab, NULL, &s->flat );

	lpHullLoops l;
	l.pointCount = h->vertexCount;
	l.faceCount = 0;
	l.indexCount = 0;
	for ( int v = 0; v < h->vertexCount; ++v )
	{
		l.points[v] = (lpVec3){ (float)( s->origin[0] + (double)h->points[v][0] / scale ),
								(float)( s->origin[1] + (double)h->points[v][1] / scale ),
								(float)( s->origin[2] + (double)h->points[v][2] / scale ) };
	}
	bool pinched = false;
	for ( int g = 0; g < h->faceCount; ++g )
	{
		if ( flat->group[g] != g )
		{
			continue; // with its group, at the group's lowest face
		}
		uint8_t loop[LP_HULL_MAX_POINTS];
		int loopCount = 0;
		if ( flat->members[g] > 1 )
		{
			// The group's outline: the edges whose other side is not in the group, each from its start
			int16_t next[LP_HULL_MAX_POINTS];
			memset( next, -1, sizeof( next ) );
			int outline = 0;
			bool simple = true;
			for ( int m = g; m < h->faceCount; ++m )
			{
				if ( flat->group[m] != g )
				{
					continue;
				}
				const lpHullFace* face = h->faces + m;
				const uint8_t* own = h->indices + face->first;
				for ( int k = 0; k < face->count; ++k )
				{
					int a = own[k], b = own[k + 1 < face->count ? k + 1 : 0];
					if ( flat->group[flat->owner[b * h->vertexCount + a]] != g )
					{
						simple = simple && next[a] < 0;
						next[a] = (int16_t)b;
						outline += 1;
					}
				}
			}
			int start = 0;
			while ( start < h->vertexCount && next[start] < 0 )
			{
				start += 1;
			}
			if ( simple && start < h->vertexCount )
			{
				int v = start;
				do
				{
					loop[loopCount++] = (uint8_t)v;
					v = next[v];
				}
				while ( v >= 0 && v != start && loopCount < outline );
				simple = v == start && loopCount == outline;
			}
			if ( simple == false )
			{
				loopCount = 0;
			}
		}
		if ( loopCount >= 3 )
		{
			double n[3] = { flat->normal[g][0], flat->normal[g][1], flat->normal[g][2] };
			double length = sqrt( n[0] * n[0] + n[1] * n[1] + n[2] * n[2] );
			double top = 0.0;
			for ( int k = 0; k < loopCount; ++k )
			{
				const int32_t* p = h->points[loop[k]];
				double d = ( n[0] * (double)p[0] + n[1] * (double)p[1] + n[2] * (double)p[2] ) / length;
				top = k == 0 || d > top ? d : top;
			}
			double unit[3] = { n[0] / length, n[1] / length, n[2] / length };
			double offset = top / scale + unit[0] * s->origin[0] + unit[1] * s->origin[1] + unit[2] * s->origin[2];
			lpPlane plane = { { (float)unit[0], (float)unit[1], (float)unit[2] }, (float)offset };
			lpLoops_AddFace( &l, plane, loop, loopCount, &pinched );
			continue;
		}
		for ( int m = g; m < h->faceCount; ++m )
		{
			if ( flat->group[m] != g )
			{
				continue;
			}
			const lpHullFace* face = h->faces + m;
			double n[3] = { (double)face->n[0], (double)face->n[1], (double)face->n[2] }; // below 2^48: exact
			double length = sqrt( n[0] * n[0] + n[1] * n[1] + n[2] * n[2] );
			double unit[3] = { n[0] / length, n[1] / length, n[2] / length };
			double offset = lpI128_ToDouble( face->d ) / length / scale + unit[0] * s->origin[0] + unit[1] * s->origin[1] +
							unit[2] * s->origin[2];
			lpPlane plane = { { (float)unit[0], (float)unit[1], (float)unit[2] }, (float)offset };
			lpLoops_AddFace( &l, plane, h->indices + face->first, face->count, &pinched );
		}
	}
	return pinched ? NULL : lpLoops_CreateHull( &l );
}

static lpPhysHull* lpGridHull( const int32_t ( *points )[3], int count, lpHullScratch* s )
{
	if ( count < 4 || count > LP_HULL_MAX_POINTS || lpGeom_Hull( points, count, &s->hull ) != lp_hullSolid )
	{
		return NULL;
	}
	// On a shape little thicker than the slab a face can join one round the corner from it, which costs the corner or
	// leaves no solid at all: a hull whose volume is not the exact hull's (to LP_HULL_WELD_LOSS) is made again of the
	// exact hull's own faces, which always close up
	double exact = lpI128_ToDouble( lpGeomHull_Volume6( &s->hull ) ) / ( 6.0 * s->scale * s->scale * s->scale );
	lpPhysHull* hull = lpGridHullJoined( s, (double)LP_HULL_WELD * s->scale );
	if ( hull != NULL && fabs( (double)lpPhys_GetHullVolume( hull, NULL ) - exact ) > (double)LP_HULL_WELD_LOSS * exact )
	{
		lpPhys_DestroyHull( hull );
		hull = NULL;
	}
	return hull != NULL ? hull : lpGridHullJoined( s, 0.0 );
}

// The shape's vertices on its own grid (s->origin, s->scale): the fracture grid about the shape's lowest corner, made
// finer by a power of two while the shape's span stays under LP_HULL_GRID_SPAN grid units, 256 times at most (59 nm).
// A shape wider than that (16 m) stays on the fracture grid's 15 um, where the exact hull takes its int128 path.
static bool lpGridPoints( const lpVec3* vertices, int count, lpHullScratch* s, int32_t ( *points )[3] )
{
	if ( count > LP_HULL_MAX_POINTS || count < 4 )
	{
		return false;
	}
	lpVec3 low = vertices[0], high = vertices[0];
	for ( int v = 1; v < count; ++v )
	{
		low = lpMin( low, vertices[v] );
		high = lpMax( high, vertices[v] );
	}
	double span = (double)lpMaxFloat( high.x - low.x, lpMaxFloat( high.y - low.y, high.z - low.z ) );
	if ( ( span > 0.0 && span <= 1e6 ) == false )
	{
		return false; // not finite, or no extent
	}
	double finer = 1.0;
	while ( finer < 256.0 && span * (double)LP_GRID_SCALE * finer * 2.0 <= LP_HULL_GRID_SPAN )
	{
		finer *= 2.0;
	}
	while ( span * (double)LP_GRID_SCALE * finer > (double)( LP_GRID_RANGE - 1 ) )
	{
		finer *= 0.5; // wider than the fracture grid's range (the ground): a coarser grid, then
	}
	s->origin[0] = (double)low.x;
	s->origin[1] = (double)low.y;
	s->origin[2] = (double)low.z;
	s->scale = (double)LP_GRID_SCALE * finer;
	for ( int v = 0; v < count; ++v )
	{
		lpVec3 p = vertices[v];
		// lpGeom_GridPoint rounds metres to the fracture grid: metres times finer, then, land on the finer one
		if ( lpGeom_GridPoint( ( (double)p.x - s->origin[0] ) * finer, ( (double)p.y - s->origin[1] ) * finer,
							   ( (double)p.z - s->origin[2] ) * finer, points[v] ) == false )
		{
			return false;
		}
	}
	return true;
}

// ---- step 2: fewer of the shape's vertices ----

// How far outside counts as outside when every vertex is wanted (the shape's grid units): a vertex on the hull scores
// a rounding error, not zero
#define LP_HULL_REDUCED_OUTSIDE 1e-3

// Up to maxPoints of the count grid points into out, in the order the header gives (the simplex, the support points,
// then the farthest outside while one is more than `outside` grid units outside); ties go to the lowest index. 0 when
// the points are on one plane (to the doubles' precision: the exact hull has the last word).
static int lpReducePoints( const int32_t ( *p )[3], int count, int maxPoints, double outside, int32_t ( *out )[3],
						   lpHullTriangulation* t )
{
	bool chosen[LP_HULL_MAX_POINTS] = { false };
	int taken = 0;
	if ( count < 4 )
	{
		return 0;
	}

	// The simplex
	int a = 0;
	for ( int i = 1; i < count; ++i )
	{
		bool lower = p[i][0] != p[a][0] ? p[i][0] < p[a][0] : p[i][1] != p[a][1] ? p[i][1] < p[a][1] : p[i][2] < p[a][2];
		a = lower ? i : a;
	}
	int b = a;
	int64_t farB = 0;
	for ( int i = 0; i < count; ++i )
	{
		int64_t d[3] = { (int64_t)p[i][0] - p[a][0], (int64_t)p[i][1] - p[a][1], (int64_t)p[i][2] - p[a][2] };
		int64_t d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2]; // below 3 2^50
		if ( d2 > farB )
		{
			farB = d2;
			b = i;
		}
	}
	double ab[3] = { (double)( (int64_t)p[b][0] - p[a][0] ), (double)( (int64_t)p[b][1] - p[a][1] ),
					 (double)( (int64_t)p[b][2] - p[a][2] ) };
	int c = a;
	double farC = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		double d[3] = { (double)( (int64_t)p[i][0] - p[a][0] ), (double)( (int64_t)p[i][1] - p[a][1] ),
						(double)( (int64_t)p[i][2] - p[a][2] ) };
		double x[3] = { ab[1] * d[2] - ab[2] * d[1], ab[2] * d[0] - ab[0] * d[2], ab[0] * d[1] - ab[1] * d[0] };
		double area2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
		if ( area2 > farC )
		{
			farC = area2;
			c = i;
		}
	}
	double ac[3] = { (double)( (int64_t)p[c][0] - p[a][0] ), (double)( (int64_t)p[c][1] - p[a][1] ),
					 (double)( (int64_t)p[c][2] - p[a][2] ) };
	double normal[3] = { ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0] };
	int d = a;
	double farD = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		double height = fabs( normal[0] * (double)( (int64_t)p[i][0] - p[a][0] ) + normal[1] * (double)( (int64_t)p[i][1] - p[a][1] ) +
							  normal[2] * (double)( (int64_t)p[i][2] - p[a][2] ) );
		if ( height > farD )
		{
			farD = height;
			d = i;
		}
	}
	if ( farB == 0 || farC == 0.0 || farD == 0.0 )
	{
		return 0;
	}
	int simplex[4] = { a, b, c, d };
	for ( int k = 0; k < 4; ++k )
	{
		chosen[simplex[k]] = true;
		memcpy( out[taken], p[simplex[k]], sizeof( out[taken] ) );
		taken += 1;
	}

	// The support points along a cube's 26 directions
	for ( int direction = 0; direction < 27 && taken < maxPoints; ++direction )
	{
		int64_t x = direction % 3 - 1, y = direction / 3 % 3 - 1, z = direction / 9 - 1;
		if ( x == 0 && y == 0 && z == 0 )
		{
			continue;
		}
		int best = 0;
		int64_t most = x * p[0][0] + y * p[0][1] + z * p[0][2];
		for ( int i = 1; i < count; ++i )
		{
			int64_t reach = x * p[i][0] + y * p[i][1] + z * p[i][2];
			if ( reach > most )
			{
				most = reach;
				best = i;
			}
		}
		if ( chosen[best] == false )
		{
			chosen[best] = true;
			memcpy( out[taken], p[best], sizeof( out[taken] ) );
			taken += 1;
		}
	}

	// Then the vertex farthest outside the hull so far, while there is one
	double inverse[LP_HULL_MAX_TRIS];
	while ( taken < maxPoints )
	{
		if ( lpGeom_HullTriangulate( (const int32_t( * )[3])out, taken, t ) != lp_hullSolid )
		{
			return 0;
		}
		for ( int k = 0; k < t->triCount; ++k )
		{
			const lpHullTri* tri = t->tris + k;
			double n[3] = { (double)tri->n[0], (double)tri->n[1], (double)tri->n[2] };
			inverse[k] = tri->alive ? 1.0 / sqrt( n[0] * n[0] + n[1] * n[1] + n[2] * n[2] ) : 0.0;
		}
		int best = -1;
		double most = outside;
		for ( int i = 0; i < count; ++i )
		{
			if ( chosen[i] )
			{
				continue;
			}
			double height = 0.0;
			for ( int k = 0; k < t->triCount; ++k )
			{
				const lpHullTri* tri = t->tris + k;
				if ( tri->alive == false )
				{
					continue;
				}
				const int32_t* origin = t->p[tri->v[0]];
				double above = ( (double)tri->n[0] * (double)( (int64_t)p[i][0] - origin[0] ) +
								 (double)tri->n[1] * (double)( (int64_t)p[i][1] - origin[1] ) +
								 (double)tri->n[2] * (double)( (int64_t)p[i][2] - origin[2] ) ) * inverse[k];
				height = above > height ? above : height;
			}
			if ( height > most )
			{
				most = height;
				best = i;
			}
		}
		if ( best < 0 )
		{
			break;
		}
		chosen[best] = true;
		memcpy( out[taken], p[best], sizeof( out[taken] ) );
		taken += 1;
	}
	return taken;
}

// The hull of the points taken in lpReducePoints' order: the first LP_HULL_REDUCED_POINTS always fit, then as many more
// as the physics engine takes
static lpPhysHull* lpReducedHull( const int32_t ( *all )[3], int count, int maxPoints, double outside, lpHullScratch* scratch )
{
	int32_t points[LP_HULL_MAX_POINTS][3];
	int chosen = lpReducePoints( all, count, maxPoints, outside, points, &scratch->triangulation );
	int taken = chosen < LP_HULL_REDUCED_POINTS ? chosen : LP_HULL_REDUCED_POINTS;
	lpPhysHull* hull = taken >= 4 ? lpGridHull( (const int32_t( * )[3])points, taken, scratch ) : NULL;
	int step = LP_HULL_REDUCED_STEP;
	while ( hull != NULL && taken < chosen && step > 0 )
	{
		int more = taken + step < chosen ? taken + step : chosen;
		lpPhysHull* larger = lpGridHull( (const int32_t( * )[3])points, more, scratch );
		if ( larger == NULL )
		{
			step /= 2; // refused (its edges): half as many more, down to one
			continue;
		}
		lpPhys_DestroyHull( hull );
		hull = larger;
		taken = more;
	}
	return hull;
}

lpPhysHull* lpShape_CreateHullReduced( const lpShape* shape, int maxPoints )
{
	int32_t all[LP_HULL_MAX_POINTS][3];
	lpHullScratch* scratch = lpAlloc( sizeof( lpHullScratch ) );
	if ( lpGridPoints( shape->vertices, shape->vertexCount, scratch, all ) == false )
	{
		lpFree( scratch );
		return NULL;
	}
	maxPoints = maxPoints < 4 ? 4 : maxPoints > LP_HULL_MAX_POINTS ? LP_HULL_MAX_POINTS : maxPoints;
	const int32_t( *points )[3] = (const int32_t( * )[3])all;
	lpPhysHull* hull = lpReducedHull( points, shape->vertexCount, maxPoints, (double)LP_HULL_WELD * scratch->scale, scratch );
	if ( hull != NULL && lpPhys_GetHullVolume( hull, NULL ) < ( 1.0f - LP_HULL_REDUCED_LOSS ) * shape->volume )
	{
		// A shape not much thicker than the weld: leaving out what is within the weld's width of the rest leaves out
		// much of it. Every vertex that is outside at all, then, and whichever hull holds more
		lpPhysHull* whole = lpReducedHull( points, shape->vertexCount, maxPoints, LP_HULL_REDUCED_OUTSIDE, scratch );
		if ( whole != NULL && lpPhys_GetHullVolume( whole, NULL ) > lpPhys_GetHullVolume( hull, NULL ) )
		{
			lpPhysHull* less = hull;
			hull = whole;
			whole = less;
		}
		if ( whole != NULL )
		{
			lpPhys_DestroyHull( whole );
		}
	}
	lpFree( scratch );
	return hull;
}

lpPhysHull* lpPhys_CreateHullOfPoints( const lpVec3* points, int count )
{
	int32_t all[LP_HULL_MAX_POINTS][3];
	lpHullScratch* scratch = lpAlloc( sizeof( lpHullScratch ) );
	lpPhysHull* hull = NULL;
	if ( lpGridPoints( points, count, scratch, all ) )
	{
		hull = lpGridHull( (const int32_t( * )[3])all, count, scratch );
	}
	lpFree( scratch );
	return hull;
}

// ---- the hull, measured ----

void lpPhysHull_Measure( const lpPhysHull* hull, const lpShape* shape, lpHullReport* report )
{
	int vertexCount = lpPhys_GetHullVertexCount( hull );
	int faceCount = lpPhys_GetHullFaceCount( hull );
	double offPlane = 0.0, outside = 0.0, cut = 0.0;
	int indexCount = 0;
	for ( int f = 0; f < faceCount; ++f )
	{
		lpPlane plane = lpPhys_GetHullPlane( hull, f );
		double n[3] = { (double)plane.normal.x, (double)plane.normal.y, (double)plane.normal.z };
		uint8_t loop[LP_PHYS_MAX_POINTS];
		int count = lpPhys_GetHullFace( hull, f, loop, LP_PHYS_MAX_POINTS );
		indexCount += count > 0 ? count : 0;
		for ( int k = 0; k < count; ++k )
		{
			lpVec3 p = lpPhys_GetHullPoint( hull, loop[k] );
			double d = fabs( n[0] * (double)p.x + n[1] * (double)p.y + n[2] * (double)p.z - (double)plane.offset );
			offPlane = d > offPlane ? d : offPlane;
		}
		for ( int v = 0; v < vertexCount; ++v )
		{
			lpVec3 p = lpPhys_GetHullPoint( hull, v );
			double d = n[0] * (double)p.x + n[1] * (double)p.y + n[2] * (double)p.z - (double)plane.offset;
			outside = d > outside ? d : outside;
		}
		for ( int v = 0; shape != NULL && v < shape->vertexCount; ++v )
		{
			lpVec3 p = shape->vertices[v];
			double d = n[0] * (double)p.x + n[1] * (double)p.y + n[2] * (double)p.z - (double)plane.offset;
			cut = d > cut ? d : cut;
		}
	}
	report->vertexCount = vertexCount;
	report->faceCount = faceCount;
	report->edgeCount = indexCount / 2;
	report->volume = lpPhys_GetHullVolume( hull, NULL );
	report->offPlane = (float)offPlane;
	report->outside = (float)outside;
	report->cut = (float)cut;
}

// The two steps, and which of them made the hull
static lpPhysHull* lpHullBySteps( const lpShape* shape, lpHullPath* path, bool* welded )
{
	*path = lp_hullPathNone;
	*welded = false;
	if ( lpShape_IsThin( shape ) )
	{
		return NULL;
	}
	lpPhysHull* hull = lpShape_CreateHullFaces( shape, LP_HULL_WELD, welded );
	*path = lp_hullPathFaces;
	if ( hull == NULL )
	{
		hull = lpShape_CreateHullReduced( shape, LP_HULL_MAX_POINTS );
		*path = hull != NULL ? lp_hullPathReduced : lp_hullPathNone;
		*welded = false;
	}
	return hull;
}

lpPhysHull* lpShape_CreateHull( const lpShape* shape, lpHullPath* path, bool* welded )
{
	lpHullPath localPath = lp_hullPathNone;
	bool localWelded = false;
	lpPhysHull* hull;
	if ( shape->planes != NULL )
	{
#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
		lpHullReport report; // measured, and its planes asserted
		hull = lpShape_CreateHullWelded( shape, &report );
		localPath = report.path;
		localWelded = report.welded;
#else
		hull = lpHullBySteps( shape, &localPath, &localWelded );
#endif
	}
	else
	{
		hull = lpShape_CreateHullQuick( shape );
		localPath = hull != NULL ? lp_hullPathQuick : lp_hullPathNone;
	}
	if ( path != NULL )
	{
		*path = localPath;
	}
	if ( welded != NULL )
	{
		*welded = localWelded;
	}
	return hull;
}

lpPhysHull* lpShape_CreateHullWelded( const lpShape* shape, lpHullReport* report )
{
	lpHullReport local;
	memset( &local, 0, sizeof( local ) );
	lpPhysHull* hull = lpHullBySteps( shape, &local.path, &local.welded );
#if !defined( NDEBUG ) || defined( LP_FORCE_ASSERT )
	bool measure = hull != NULL;
#else
	bool measure = hull != NULL && report != NULL;
#endif
	if ( measure )
	{
		lpPhysHull_Measure( hull, shape, &local );
		// Of an exact shape (a float one's vertices lie as far off its planes as whatever made it left them): a face's
		// plane within the weld's plane tolerance of its own vertices (the slab, for a reduced hull), and no vertex
		// outside a plane, to the floats' precision that far from the frame's origin
		float far = lpMaxFloat( lpLength( shape->bounds.lowerBound ), lpLength( shape->bounds.upperBound ) );
		float room = 1e-6f + 4.0f * FLT_EPSILON * far; // a few of the floats' steps out there
		float flat = ( local.path == lp_hullPathFaces ? LP_HULL_WELD_PLANE : LP_HULL_WELD ) + room;
		LP_ASSERT( shape->planes == NULL || local.offPlane <= flat );
		LP_ASSERT( shape->planes == NULL || local.outside <= room );
		(void)flat;
	}
	if ( report != NULL )
	{
		*report = local;
	}
	return hull;
}
