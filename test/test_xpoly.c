// SPDX-License-Identifier: MIT
// The exact working polyhedron (src/xpoly.h, milestone 11a's C2): the clip fuzzed through vertices, edges and faces,
// half-space intersections against brute force, boxes and conversions, and the clip's cost. Part of suite `geom`.

#include "test_macros.h"
#include "xpoly.h"

#include <stdlib.h>

#define A_MAX LP_PLANE_NORMAL_MAX
#define P_MAX LP_GRID_RANGE

static uint64_t Gcd64( uint64_t a, uint64_t b )
{
	while ( b != 0 )
	{
		uint64_t r = a % b;
		a = b;
		b = r;
	}
	return a;
}

static uint64_t Abs64( int64_t x )
{
	return x < 0 ? 0u - (uint64_t)x : (uint64_t)x;
}

// The canonical plane c_0 p_0 + ... (planes as (n, d) 4-vectors): it holds every point on all of the p_i. False when
// it is no plane or out of range.
static bool CombinePlanes( const lpIPlane* const* planes, const int* c, int count, lpIPlane* out )
{
	int64_t n[3] = { 0, 0, 0 };
	int64_t d = 0;
	for ( int i = 0; i < count; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			n[k] += (int64_t)c[i] * planes[i]->n[k];
		}
		d += (int64_t)c[i] * planes[i]->d; // |d| < 2^49, |c| <= 3: far inside int64
	}
	uint64_t g = Gcd64( Gcd64( Gcd64( Abs64( n[0] ), Abs64( n[1] ) ), Abs64( n[2] ) ), Abs64( d ) );
	if ( n[0] == 0 && n[1] == 0 && n[2] == 0 )
	{
		return false;
	}
	for ( int k = 0; k < 3; ++k )
	{
		n[k] /= (int64_t)g;
		if ( n[k] > A_MAX || n[k] < -A_MAX )
		{
			return false;
		}
	}
	*out = (lpIPlane){ { (int32_t)n[0], (int32_t)n[1], (int32_t)n[2] }, d / (int64_t)g };
	return lpIPlane_IsValid( out );
}

// A float polyhedron converted (authored parts take lpXPoly_FromPart, xhull.h):
// each face's plane snapped through the grid point nearest the mean of its vertices, which are offset by `origin` first
// (metres: the poly's frame in the grid's), then lpXPoly_FromPlanes. Faces keep their material and tag; a face whose
// snapped plane does not bound the result (redundant, or repeated) is lost.
static lpXBuild PolyFromFloat( const lpPoly* poly, lpVec3 origin, lpXPoly* out, lpXWork* work )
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

static lpVec3 RandomDirection( lpRandom* rng )
{
	for ( ;; )
	{
		lpVec3 v;
		v.x = lpRandom_Range( rng, -1.0f, 1.0f );
		v.y = lpRandom_Range( rng, -1.0f, 1.0f );
		v.z = lpRandom_Range( rng, -1.0f, 1.0f );
		float l2 = lpLengthSquared( v );
		if ( l2 > 0.01f && l2 <= 1.0f )
		{
			return lpMulSV( 1.0f / sqrtf( l2 ), v );
		}
	}
}

static int32_t RandomInt( lpRandom* rng, int32_t m )
{
	return (int32_t)( lpRandom_Next( rng ) % (uint32_t)( 2 * m + 1 ) ) - m;
}

// A plane with a normal snapped to k bits through grid point p (k small: small normals, many coincidences)
static bool SnappedPlane( lpRandom* rng, const int32_t p[3], int k, lpIPlane* plane )
{
	return lpIPlane_MakeSnapped( RandomDirection( rng ), k, p, plane, NULL );
}

// A random exact polyhedron: an axis-aligned box cut a few times, or half-spaces with small normals tangent around a
// centre; anywhere in the grid's range, from a millimetre to metres
static bool RandomPoly( lpRandom* rng, lpXPoly* out, lpXWork* work )
{
	lpIPlane planes[24];
	int count = 0;
	int32_t reach = 1 << ( 6 + (int)( lpRandom_Next( rng ) % 14u ) );
	int32_t centre[3];
	for ( int k = 0; k < 3; ++k )
	{
		centre[k] = RandomInt( rng, P_MAX - 2 * reach );
	}
	if ( lpRandom_Next( rng ) % 3u == 0 )
	{
		for ( int k = 0; k < 3; ++k )
		{
			int32_t h = 1 + (int32_t)( lpRandom_Next( rng ) % (uint32_t)reach );
			lpIPlane up = { { 0, 0, 0 }, (int64_t)centre[k] + h };
			lpIPlane down = { { 0, 0, 0 }, -(int64_t)centre[k] + h };
			up.n[k] = 1;
			down.n[k] = -1;
			planes[count++] = up;
			planes[count++] = down;
		}
		int cuts = (int)( lpRandom_Next( rng ) % 5u );
		for ( int i = 0; i < cuts; ++i )
		{
			int32_t p[3];
			for ( int k = 0; k < 3; ++k )
			{
				p[k] = centre[k] + RandomInt( rng, reach / 2 );
			}
			lpIPlane plane;
			if ( SnappedPlane( rng, p, 1 + (int)( lpRandom_Next( rng ) % 6u ), &plane ) &&
				 lpIPlane_ClassifyPoint( &plane, centre ) < 0 )
			{
				planes[count++] = plane;
			}
		}
	}
	else
	{
		int n = 6 + (int)( lpRandom_Next( rng ) % 14u );
		int k = 1 + (int)( lpRandom_Next( rng ) % 8u );
		for ( int i = 0; i < n; ++i )
		{
			lpVec3 dir = RandomDirection( rng );
			float r = (float)reach * lpRandom_Range( rng, 0.5f, 1.0f );
			int32_t p[3] = { centre[0] + (int32_t)( r * dir.x ), centre[1] + (int32_t)( r * dir.y ),
							 centre[2] + (int32_t)( r * dir.z ) };
			lpIPlane plane;
			if ( lpIPlane_MakeSnapped( dir, k, p, &plane, NULL ) && lpIPlane_ClassifyPoint( &plane, centre ) < 0 )
			{
				planes[count++] = plane;
			}
		}
	}
	return lpXPoly_FromPlanes( planes, NULL, NULL, count, out, work ) == lp_xBuilt;
}

// The other face holding edge a -> b (as b -> a), or -1
static int FaceAcross( const lpXPoly* poly, int a, int b )
{
	for ( int g = 0; g < poly->faceCount; ++g )
	{
		const lpXFace* face = poly->faces + g;
		for ( int j = 0; j < face->count; ++j )
		{
			int c = poly->indices[face->first + j];
			int e = poly->indices[face->first + ( j + 1 ) % face->count];
			if ( c == b && e == a )
			{
				return g;
			}
		}
	}
	return -1;
}

static int RandomCoefficient( lpRandom* rng )
{
	int c = (int)( lpRandom_Next( rng ) % 7u ) - 3;
	return c == 0 ? 1 : c;
}

// A plane for the fuzz: through the interior at a random small-normal direction (four in ten), through a vertex (a
// combination of its triple's planes), along an edge (of its two faces' planes), in a face (its plane or the negation),
// or through a line in a face (its plane and a random one)
static void FuzzPlane( lpRandom* rng, const lpXPoly* poly, lpIPlane* plane )
{
	int kind = (int)( lpRandom_Next( rng ) % 10u );
	if ( kind >= 4 && kind <= 5 )
	{
		int v = (int)( lpRandom_Next( rng ) % (uint32_t)poly->vertexCount );
		const uint8_t* t = poly->triples[v];
		const lpIPlane* p[3] = { &poly->faces[t[0]].plane, &poly->faces[t[1]].plane, &poly->faces[t[2]].plane };
		int c[3];
		for ( int i = 0; i < 3; ++i )
		{
			c[i] = RandomCoefficient( rng ); // one draw per statement: C leaves the order inside an initializer open
		}
		if ( CombinePlanes( p, c, 3, plane ) )
		{
			return;
		}
	}
	else if ( kind >= 6 && kind <= 7 )
	{
		int f = (int)( lpRandom_Next( rng ) % (uint32_t)poly->faceCount );
		const lpXFace* face = poly->faces + f;
		int k = (int)( lpRandom_Next( rng ) % face->count );
		int g = FaceAcross( poly, poly->indices[face->first + k], poly->indices[face->first + ( k + 1 ) % face->count] );
		const lpIPlane* p[2] = { &face->plane, &poly->faces[g].plane };
		int c[2];
		c[0] = RandomCoefficient( rng );
		c[1] = RandomCoefficient( rng );
		if ( g >= 0 && CombinePlanes( p, c, 2, plane ) )
		{
			return;
		}
	}
	else if ( kind == 8 )
	{
		const lpXFace* face = poly->faces + lpRandom_Next( rng ) % (uint32_t)poly->faceCount;
		*plane = ( lpRandom_Next( rng ) & 1u ) ? face->plane : lpIPlane_Negate( face->plane );
		return;
	}
	// Through a point between two vertices (rounded to the grid), at a small-normal direction
	int a = (int)( lpRandom_Next( rng ) % (uint32_t)poly->vertexCount );
	int b = (int)( lpRandom_Next( rng ) % (uint32_t)poly->vertexCount );
	float s = lpRandom_Float( rng );
	int32_t p[3];
	for ( int k = 0; k < 3; ++k )
	{
		double x = poly->approx[a][k] + (double)s * ( poly->approx[b][k] - poly->approx[a][k] );
		p[k] = (int32_t)floor( x + 0.5 );
	}
	lpIPlane random;
	while ( SnappedPlane( rng, p, 1 + (int)( lpRandom_Next( rng ) % 10u ), &random ) == false )
	{
	}
	if ( kind == 9 )
	{
		const lpXFace* face = poly->faces + lpRandom_Next( rng ) % (uint32_t)poly->faceCount;
		const lpIPlane* q[2] = { &face->plane, &random };
		int c[2];
		c[0] = RandomCoefficient( rng );
		c[1] = RandomCoefficient( rng );
		if ( CombinePlanes( q, c, 2, plane ) )
		{
			return;
		}
	}
	*plane = random;
}

static bool SameValue( const lpIVertex* a, const lpIVertex* b )
{
	return lpI128_Equal( a->x, b->x ) && lpI128_Equal( a->y, b->y ) && lpI128_Equal( a->z, b->z ) && lpI128_Equal( a->w, b->w );
}

// The two caps hold the same vertices, value for value, in opposite orders
static int CheckCaps( const lpXPoly* a, const lpXPoly* b )
{
	const lpXFace* ca = a->faces + a->faceCount - 1;
	const lpXFace* cb = b->faces + b->faceCount - 1;
	ENSURE( ca->count == cb->count );
	int n = ca->count;
	const uint8_t* la = a->indices + ca->first;
	const uint8_t* lb = b->indices + cb->first;
	int j = 0;
	while ( j < n && SameValue( a->vertices + la[0], b->vertices + lb[j] ) == false )
	{
		j += 1;
	}
	ENSURE( j < n );
	for ( int k = 0; k < n; ++k )
	{
		ENSURE( SameValue( a->vertices + la[k], b->vertices + lb[( j - k + n ) % n] ) );
	}
	return 0;
}

static bool CapHolds( const lpXPoly* poly, const lpIVertex* v )
{
	const lpXFace* cap = poly->faces + poly->faceCount - 1;
	for ( int k = 0; k < cap->count; ++k )
	{
		if ( SameValue( poly->vertices + poly->indices[cap->first + k], v ) )
		{
			return true;
		}
	}
	return false;
}

static int EnsureValid( const lpXPoly* poly )
{
	const char* why = lpXPoly_Validate( poly );
	if ( why != NULL )
	{
		printf( "  invalid: %s (%d vertices, %d faces)\n", why, poly->vertexCount, poly->faceCount );
	}
	ENSURE( why == NULL );
	return 0;
}

// C2's exact clip as it was written (src/xpoly.c at milestone 11a's C4), kept as the reference C2b's clip is checked
// against: one face loop with a branch a vertex, every vertex copied into the output. C2b's clip must make the same
// polyhedra, value for value.
static void ReferenceApprox( const lpIVertex* v, double out[3] )
{
	double w = lpI128_ToDouble( v->w ); // as lpGeom_Ratio, bit for bit
	out[0] = lpI128_ToDouble( v->x ) / w;
	out[1] = lpI128_ToDouble( v->y ) / w;
	out[2] = lpI128_ToDouble( v->z ) / w;
}

static lpClipResult ReferenceClip( const lpXPoly* in, const lpIPlane* plane, uint8_t material, int32_t tag, lpXPoly* out,
								   lpXClipStats* stats )
{
	LP_ASSERT( in != out );

	// Every vertex classified exactly: -1 inside, 0 on the plane, 1 outside
	int vertexCount = in->vertexCount;
	int8_t side[LP_XPOLY_MAX_VERTICES];
	int insideCount = 0;
	int outsideCount = 0;
	for ( int i = 0; i < vertexCount; ++i )
	{
		int s = lpIVertex_Classify( in->vertices + i, plane );
		side[i] = (int8_t)s;
		insideCount += s < 0 ? 1 : 0;
		outsideCount += s > 0 ? 1 : 0;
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
	int map[LP_XPOLY_MAX_VERTICES];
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
		out->vertices[v] = in->vertices[i];
		memcpy( out->approx[v], in->approx[i], sizeof( out->approx[v] ) );
		memcpy( out->triples[v], in->triples[i], sizeof( out->triples[v] ) ); // input faces, remapped below
		onCap[v] = side[i] == 0;
		capNext[v] = -1;
		capFaces[v][0] = -1;
		capFaces[v][1] = -1;
	}
	int keptCount = outVertexCount;

	// Edges crossing the plane strictly (one end inside, one outside), keyed by their sorted vertex pair: the new vertex
	// is made once, from the edge's two faces and the plane, after both faces have named themselves
	enum
	{
		lp_maxCrossings = LP_XPOLY_MAX_VERTICES
	};
	uint8_t crossA[lp_maxCrossings];
	uint8_t crossB[lp_maxCrossings];
	int8_t crossFaces[lp_maxCrossings][2];
	int crossCount = 0;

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
		// nothing left with area
		bool inside = false;
		for ( int k = 0; k < count && inside == false; ++k )
		{
			inside = side[loop[k]] < 0;
		}
		if ( inside == false )
		{
			faceMap[f] = -1;
			continue;
		}
		if ( outFaceCount + 1 >= LP_XPOLY_MAX_FACES ) // and the cap
		{
			goto done;
		}

		int first = outIndexCount;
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
				uint8_t a = (uint8_t)( cur < next ? cur : next );
				uint8_t b = (uint8_t)( cur < next ? next : cur );
				int c = 0;
				while ( c < crossCount && ( crossA[c] != a || crossB[c] != b ) )
				{
					c += 1;
				}
				if ( c == crossCount )
				{
					if ( outVertexCount >= LP_XPOLY_MAX_VERTICES )
					{
						goto done;
					}
					crossA[c] = a;
					crossB[c] = b;
					crossFaces[c][0] = (int8_t)f;
					crossFaces[c][1] = -1;
					crossCount += 1;
					int v = outVertexCount++;
					onCap[v] = true;
					capNext[v] = -1;
					capFaces[v][0] = -1;
					capFaces[v][1] = -1;
				}
				else
				{
					LP_ASSERT( crossFaces[c][1] < 0 );
					crossFaces[c][1] = (int8_t)f;
				}
				if ( outIndexCount >= LP_XPOLY_MAX_INDICES )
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

	// The new vertices: each from its edge's two faces and the plane, which Cramer's rule gives the same from either
	// face's side and from the negated plane (geom.h)
	for ( int c = 0; c < crossCount; ++c )
	{
		int v = keptCount + c;
		const lpIPlane* p0 = &in->faces[crossFaces[c][0]].plane;
		LP_ASSERT( crossFaces[c][1] >= 0 );
		if ( crossFaces[c][1] < 0 )
		{
			result = lp_clipFailed; // an edge in one face only: the input is not closed
			goto done;
		}
		const lpIPlane* p1 = &in->faces[crossFaces[c][1]].plane;
		bool met = lpIVertex_FromPlanes( p0, p1, plane, out->vertices + v );
		LP_ASSERT( met ); // the edge crosses the plane strictly, so its line and the plane meet in one point
		(void)met;
		ReferenceApprox( out->vertices + v, out->approx[v] );
		out->triples[v][0] = (uint8_t)faceMap[crossFaces[c][0]];
		out->triples[v][1] = (uint8_t)faceMap[crossFaces[c][1]];
		out->triples[v][2] = (uint8_t)cap;
	}

	// Kept vertices' triples in the new face indices; one that lost a face lay on the plane, and takes the cap and the
	// faces of its two cap edges, whose planes meet only there
	int repicked = 0;
	for ( int v = 0; v < keptCount; ++v )
	{
		uint8_t* t = out->triples[v];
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
	result = lp_clipCut;
	if ( stats != NULL )
	{
		stats->cut += 1;
		stats->touching += insideCount + outsideCount < vertexCount ? 1 : 0;
		stats->vertices += crossCount;
		stats->repicked += repicked;
	}

done:
	if ( stats != NULL && result == lp_clipOverflow )
	{
		stats->overflows += 1;
	}
	return result;
}

// The polyhedron as a cell whose vertices sit spread out near the top of a pool that is all but full, so that the next
// lpXPool_Reserve moves them (to the bottom: the base is 0)
static void SpreadCell( const lpXPoly* poly, lpXPool* pool, lpXCell* cell )
{
	lpXPool_Load( pool, poly, cell );
	pool->base = 0;
	int top = LP_XPOOL_CAPACITY - 2 * poly->vertexCount - 1;
	for ( int i = poly->vertexCount - 1; i >= 0; --i )
	{
		int p = top + 2 * i; // above every vertex not yet moved
		pool->vertices[p] = pool->vertices[i];
		memcpy( pool->approx[p], pool->approx[i], sizeof( pool->approx[p] ) );
		cell->refs[i] = (uint16_t)p;
	}
	pool->count = LP_XPOOL_CAPACITY - 1;
}

// True when two polyhedra are the same value for value, their doubles too
static bool SamePoly( const lpXPoly* a, const lpXPoly* b )
{
	return lpXPoly_Digest( a ) == lpXPoly_Digest( b ) &&
		   memcmp( a->approx, b->approx, sizeof( a->approx[0] ) * (size_t)a->vertexCount ) == 0;
}

// Seeded random exact polyhedra clipped by a plane and by its exact negation, a third of the planes or more through
// existing vertices, along edges or in faces: both halves valid, their caps the same vertices, on-plane vertices in
// both caps, the volumes summing to the whole; a plane with nothing outside leaves it unchanged and its negation
// empties it. The halves are clipped again, so the polyhedra grow faces and coincidences. Both halves are C2's reference
// clip's, value for value, and the cell clip in a pool (C2b) gives the same every time, every other time from a pool
// that lpXPool_Reserve has to move.
static int TestXClipFuzz( void )
{
	lpXPoly* work = malloc( 5 * sizeof( lpXPoly ) );
	lpXPoly* poly = work;
	lpXPoly* halfA = work + 1;
	lpXPoly* halfB = work + 2;
	lpXPoly* fromCell = work + 3;
	lpXPoly* reference = work + 4;
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	int cellCuts = 0, moves = 0;
	lpRandom rng;
	lpRandom_Seed( &rng, 0xF022ull, 1 );
	int planes = 0, touching = 0, cuts = 0, unchanged = 0, faceIn = 0, onPlane = 0;
	double worstVolume = 0.0;
	lpXClipStats stats = { 0 };
	for ( int round = 0; round < 3000; ++round )
	{
		while ( RandomPoly( &rng, poly, scratch ) == false )
		{
		}
		ENSURE( EnsureValid( poly ) == 0 );
		for ( int step = 0; step < 8; ++step )
		{
			lpIPlane plane;
			FuzzPlane( &rng, poly, &plane );
			lpIPlane negated = lpIPlane_Negate( plane );
			int on = 0, out = 0;
			for ( int i = 0; i < poly->vertexCount; ++i )
			{
				int s = lpIVertex_Classify( poly->vertices + i, &plane );
				on += s == 0 ? 1 : 0;
				out += s > 0 ? 1 : 0;
			}
			planes += 1;
			touching += on > 0 ? 1 : 0;
			uint8_t material = (uint8_t)( 1 + step );
			lpClipResult ra = lpXPoly_ClipCounted( poly, &plane, material, 1000 + step, halfA, &stats );
			lpClipResult rb = lpXPoly_ClipCounted( poly, &negated, material, 2000 + step, halfB, &stats );
			ENSURE( ra != lp_clipOverflow && ra != lp_clipFailed && rb != lp_clipOverflow && rb != lp_clipFailed );
			ENSURE( ReferenceClip( poly, &plane, material, 1000 + step, reference, NULL ) == ra );
			ENSURE( ra != lp_clipCut || SamePoly( reference, halfA ) );
			ENSURE( ReferenceClip( poly, &negated, material, 2000 + step, reference, NULL ) == rb );
			ENSURE( rb != lp_clipCut || SamePoly( reference, halfB ) );
			lpXCell* cell = scratch->cells;
			if ( step % 2 == 0 )
			{
				lpXPool_Load( &scratch->pool, poly, cell );
			}
			else
			{
				SpreadCell( poly, &scratch->pool, cell );
			}
			lpXPool_Reserve( &scratch->pool, cell );
			ENSURE( scratch->pool.compactions == step % 2 );
			moves += scratch->pool.compactions;
			ENSURE( lpXCell_Clip( cell, &scratch->pool, &plane, material, 1000 + step, scratch->cells + 1, NULL ) == ra );
			if ( ra == lp_clipCut )
			{
				lpXCell_ToPoly( scratch->cells + 1, &scratch->pool, fromCell );
				ENSURE( SamePoly( fromCell, halfA ) );
				cellCuts += 1;
			}
			if ( out == 0 || out + on == poly->vertexCount )
			{
				// Nothing outside one side: that side unchanged, the other empty
				ENSURE( ( ra == lp_clipUnchanged && rb == lp_clipEmpty ) || ( ra == lp_clipEmpty && rb == lp_clipUnchanged ) );
				ENSURE( ( ra == lp_clipUnchanged ) == ( out == 0 ) );
				unchanged += 1;
				// A face in the plane: on the unchanged side, the face's plane is the cut's
				for ( int f = 0; f < poly->faceCount; ++f )
				{
					faceIn += lpIPlane_Equal( &poly->faces[f].plane, ra == lp_clipUnchanged ? &plane : &negated ) ? 1 : 0;
				}
				continue;
			}
			ENSURE( ra == lp_clipCut && rb == lp_clipCut );
			cuts += 1;
			ENSURE( EnsureValid( halfA ) == 0 );
			ENSURE( EnsureValid( halfB ) == 0 );
			const lpXFace* capA = halfA->faces + halfA->faceCount - 1;
			const lpXFace* capB = halfB->faces + halfB->faceCount - 1;
			ENSURE( lpIPlane_Equal( &capA->plane, &plane ) && lpIPlane_Equal( &capB->plane, &negated ) );
			ENSURE( capA->tag == 1000 + step && capB->tag == 2000 + step && capA->material == material );
			ENSURE( CheckCaps( halfA, halfB ) == 0 );
			for ( int i = 0; i < poly->vertexCount; ++i )
			{
				if ( lpIVertex_Classify( poly->vertices + i, &plane ) == 0 )
				{
					ENSURE( CapHolds( halfA, poly->vertices + i ) && CapHolds( halfB, poly->vertices + i ) );
					onPlane += 1;
				}
			}
			double whole, a, b, centroid[3];
			lpXPoly_ComputeMassPrecise( poly, &whole, centroid );
			lpXPoly_ComputeMassPrecise( halfA, &a, centroid );
			lpXPoly_ComputeMassPrecise( halfB, &b, centroid );
			double error = fabs( a + b - whole ) / whole;
			worstVolume = error > worstVolume ? error : worstVolume;
			ENSURE( error < 1e-12 );

			// Go on with a half, the one with more faces
			lpXPoly_Copy( poly, halfA->faceCount >= halfB->faceCount ? halfA : halfB );
		}
	}
	printf( "  %d planes: %d through vertices, edges or faces (%.0f%%); %d cuts (%lld touching, %d on-plane vertices kept, "
			"%lld triples re-picked), %d unchanged or empty (%d with a face in the plane); worst volume error %.2g; %d cell "
			"cuts the same (%d after a pool move)\n",
			planes, touching, 100.0 * touching / planes, cuts, (long long)stats.touching, onPlane, (long long)stats.repicked,
			unchanged, faceIn, worstVolume, cellCuts, moves );
	ENSURE( touching * 10 >= planes * 3 );
	ENSURE( stats.repicked > 0 && faceIn > 0 && onPlane > 0 );
	free( scratch );
	free( work );
	return 0;
}

// The brute-force vertices of half-spaces: every triple's meeting point inside (or on) every plane
typedef struct BruteVertex
{
	lpIVertex point;
	int planes[3];
} BruteVertex;

static int BruteForce( const lpIPlane* planes, int count, BruteVertex* out, int capacity )
{
	int n = 0;
	for ( int i = 0; i < count; ++i )
	{
		for ( int j = i + 1; j < count; ++j )
		{
			for ( int k = j + 1; k < count; ++k )
			{
				lpIVertex v;
				if ( lpIVertex_FromPlanes( planes + i, planes + j, planes + k, &v ) == false )
				{
					continue;
				}
				bool inside = true;
				for ( int m = 0; m < count && inside; ++m )
				{
					inside = lpIVertex_Classify( &v, planes + m ) <= 0;
				}
				// One entry per point: an earlier triple through it already named it
				bool seen = false;
				for ( int m = 0; m < n && seen == false && inside; ++m )
				{
					seen = lpIVertex_Classify( &v, planes + out[m].planes[0] ) == 0 &&
						   lpIVertex_Classify( &v, planes + out[m].planes[1] ) == 0 &&
						   lpIVertex_Classify( &v, planes + out[m].planes[2] ) == 0;
				}
				if ( inside && seen == false && n < capacity )
				{
					out[n].point = v;
					out[n].planes[0] = i;
					out[n].planes[1] = j;
					out[n].planes[2] = k;
					n += 1;
				}
			}
		}
	}
	return n;
}

static const lpIPlane lp_testRange[6] = {
	{ { 1, 0, 0 }, P_MAX }, { { -1, 0, 0 }, P_MAX }, { { 0, 1, 0 }, P_MAX },
	{ { 0, -1, 0 }, P_MAX }, { { 0, 0, 1 }, P_MAX }, { { 0, 0, -1 }, P_MAX },
};

// lpXPoly_FromPlanes against brute force on random half-space sets (tangent planes with small normals around a centre,
// with repeats, pencils through one point, and planes through the centre's neighbours): built when bounded, every
// vertex on its triple's planes and inside every input plane, every face on an input plane, every brute-force vertex
// found and no other; unbounded exactly when the brute-force vertices with the range box put three on a range plane;
// sets with no interior empty
static int TestXHalfSpaces( void )
{
	lpXPoly* poly = malloc( sizeof( lpXPoly ) );
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	BruteVertex* brute = malloc( 2048 * sizeof( BruteVertex ) );
	lpRandom rng;
	lpRandom_Seed( &rng, 0x4A1Full, 2 );
	int built = 0, unbounded = 0, empty = 0, vertices = 0;
	for ( int round = 0; round < 1500; ++round )
	{
		lpIPlane planes[32];
		int count = 0;
		int32_t reach = 1 << ( 4 + (int)( lpRandom_Next( &rng ) % 16u ) );
		int32_t centre[3];
		for ( int k = 0; k < 3; ++k )
		{
			centre[k] = RandomInt( &rng, P_MAX - 2 * reach );
		}
		int kind = round % 5; // 0-2 tangent sets, 3 a half-open set (unbounded), 4 a set with no interior
		int n = 4 + (int)( lpRandom_Next( &rng ) % 12u );
		int k = 1 + (int)( lpRandom_Next( &rng ) % 6u );
		for ( int i = 0; i < n; ++i )
		{
			lpVec3 dir = RandomDirection( &rng );
			if ( kind == 3 && dir.z < 0.2f )
			{
				dir.z = 0.2f + lpRandom_Float( &rng ); // every normal up: nothing bounds it downward
			}
			float r = (float)reach * lpRandom_Range( &rng, 0.3f, 1.0f );
			int32_t p[3] = { centre[0] + (int32_t)( r * dir.x ), centre[1] + (int32_t)( r * dir.y ),
							 centre[2] + (int32_t)( r * dir.z ) };
			lpIPlane plane;
			if ( lpIPlane_MakeSnapped( dir, k, p, &plane, NULL ) == false || lpIPlane_ClassifyPoint( &plane, centre ) >= 0 )
			{
				continue;
			}
			planes[count++] = plane;
			uint32_t extra = lpRandom_Next( &rng ) % 8u;
			if ( extra == 0 )
			{
				planes[count++] = plane; // a repeat
			}
			else if ( extra == 1 && kind != 3 )
			{
				// A pencil: two more planes through p, still holding the centre inside
				for ( int j = 0; j < 2; ++j )
				{
					lpIPlane other;
					if ( SnappedPlane( &rng, p, k, &other ) && lpIPlane_ClassifyPoint( &other, centre ) < 0 )
					{
						planes[count++] = other;
					}
				}
			}
		}
		if ( kind == 4 && count > 0 )
		{
			planes[count++] = lpIPlane_Negate( planes[0] ); // with the first: a plane, no interior
		}
		lpXBuild result = lpXPoly_FromPlanes( planes, NULL, NULL, count, poly, scratch );

		// Brute force with the range box: unbounded (or past the range) when a range plane holds three of its vertices
		lpIPlane all[40];
		memcpy( all, planes, sizeof( lpIPlane ) * (size_t)count );
		memcpy( all + count, lp_testRange, sizeof( lp_testRange ) );
		int bruteCount = BruteForce( all, count + 6, brute, 2048 );
		bool onRange = false;
		for ( int r = 0; r < 6; ++r )
		{
			int held = 0;
			for ( int b = 0; b < bruteCount; ++b )
			{
				held += lpIVertex_Classify( &brute[b].point, lp_testRange + r ) == 0 ? 1 : 0;
			}
			onRange = onRange || held >= 3;
		}
		if ( kind == 4 && count > 0 )
		{
			ENSURE( result == lp_xEmpty );
			empty += 1;
			continue;
		}
		if ( count < 4 || onRange )
		{
			ENSURE( result == lp_xUnbounded );
			unbounded += 1;
			continue;
		}
		ENSURE( kind != 3 );
		ENSURE( result == lp_xBuilt );
		built += 1;
		ENSURE( EnsureValid( poly ) == 0 );
		ENSURE( lpIPlane_ClassifyPoint( &poly->faces[0].plane, centre ) < 0 );
		for ( int f = 0; f < poly->faceCount; ++f )
		{
			bool input = false;
			for ( int i = 0; i < count && input == false; ++i )
			{
				input = lpIPlane_Equal( &poly->faces[f].plane, planes + i );
			}
			ENSURE( input );
		}
		for ( int v = 0; v < poly->vertexCount; ++v )
		{
			for ( int i = 0; i < count; ++i )
			{
				ENSURE( lpIVertex_Classify( poly->vertices + v, planes + i ) <= 0 );
			}
			bool found = false;
			for ( int b = 0; b < bruteCount && found == false; ++b )
			{
				found = lpIVertex_Classify( &brute[b].point, &poly->faces[poly->triples[v][0]].plane ) == 0 &&
						lpIVertex_Classify( &brute[b].point, &poly->faces[poly->triples[v][1]].plane ) == 0 &&
						lpIVertex_Classify( &brute[b].point, &poly->faces[poly->triples[v][2]].plane ) == 0;
			}
			ENSURE( found );
		}
		for ( int b = 0; b < bruteCount; ++b )
		{
			bool found = false;
			for ( int v = 0; v < poly->vertexCount && found == false; ++v )
			{
				found = lpIVertex_Classify( poly->vertices + v, all + brute[b].planes[0] ) == 0 &&
						lpIVertex_Classify( poly->vertices + v, all + brute[b].planes[1] ) == 0 &&
						lpIVertex_Classify( poly->vertices + v, all + brute[b].planes[2] ) == 0;
			}
			ENSURE( found );
		}
		ENSURE( bruteCount == poly->vertexCount );
		vertices += poly->vertexCount;
	}
	printf( "  %d sets built (%d vertices against brute force), %d unbounded, %d empty\n", built, vertices, unbounded, empty );
	ENSURE( built > 500 && unbounded > 200 && empty > 200 );
	free( brute );
	free( scratch );
	free( poly );
	return 0;
}

// Boxes from snapped planes, and float polyhedra converted: valid, with the float's volume to the snap's precision;
// the canonical floats of a box with grid-point corners are the corners
static int TestXBuild( void )
{
	lpXPoly* work = malloc( sizeof( lpXPoly ) );
	lpXWork* scratch = malloc( sizeof( lpXWork ) );
	lpPoly* box = malloc( sizeof( lpPoly ) );
	lpVec3* rounded = malloc( LP_XPOLY_MAX_VERTICES * sizeof( lpVec3 ) );
	lpRandom rng;
	lpRandom_Seed( &rng, 0xB0Bull, 4 );
	for ( int i = 0; i < 500; ++i )
	{
		lpVec3 h;
		h.x = lpRandom_Range( &rng, 0.01f, 3.0f ); // one draw per statement: C leaves the order inside an initializer open
		h.y = lpRandom_Range( &rng, 0.01f, 3.0f );
		h.z = lpRandom_Range( &rng, 0.01f, 3.0f );
		lpVec3 axis = RandomDirection( &rng );
		float angle = lpRandom_Range( &rng, -3.0f, 3.0f );
		lpCosSin cs = lpComputeCosSin( 0.5f * angle );
		lpTransform t = { lpVec3_zero, { lpMulSV( cs.sine, axis ), cs.cosine } };
		t.p.x = lpRandom_Range( &rng, -60.0f, 60.0f );
		t.p.y = lpRandom_Range( &rng, -60.0f, 60.0f );
		t.p.z = lpRandom_Range( &rng, -60.0f, 60.0f );
		if ( i % 4 == 0 )
		{
			t.q = lpQuat_identity;
		}
		ENSURE( lpXPoly_MakeBox( h, t, 7, work, scratch ) == lp_xBuilt );
		ENSURE( EnsureValid( work ) == 0 );
		ENSURE( work->vertexCount == 8 && work->faceCount == 6 && work->faces[0].material == 7 );
		double volume, centroid[3];
		lpXPoly_ComputeMassPrecise( work, &volume, centroid );
		double expected = 8.0 * (double)h.x * (double)h.y * (double)h.z;
		// Each face within its grid point's rounding (0.87 u), the float vertices' (0.25 u at 60 m) and the snapped normal's
		// (1e-7 rad) of the float's: 1.5 u over the area
		double area = 8.0 * ( (double)h.x * h.y + (double)h.y * h.z + (double)h.z * h.x );
		double slack = area * 1.5 / 65536.0;
		ENSURE_NEAR( volume, expected, slack + 1e-6 * expected );
		ENSURE_NEAR( centroid[0], t.p.x, 1e-4 );

		// The float box converted: the same, through its faces' means
		lpPoly_MakeBox( box, h, t, 3 );
		lpVec3 origin = { 1.5f, -2.0f, 0.25f };
		ENSURE( PolyFromFloat( box, origin, work, scratch ) == lp_xBuilt );
		ENSURE( EnsureValid( work ) == 0 && work->faceCount == 6 && work->faces[2].material == 3 );
		lpXPoly_ComputeMassPrecise( work, &volume, centroid );
		ENSURE_NEAR( volume, expected, slack + 1e-5 * expected );
		ENSURE_NEAR( centroid[1], t.p.y + origin.y, 1e-4 );
		if ( i % 4 == 0 )
		{
			// Axis-aligned at grid points: the corners are grid points, and their floats exact
			lpXPoly_Round( work, rounded );
			lpPoly_Translate( box, origin );
			for ( int v = 0; v < 8; ++v )
			{
				float best = 1e30f;
				for ( int u = 0; u < 8; ++u )
				{
					float d = lpDistanceSquared( rounded[v], box->vertices[u] );
					best = d < best ? d : best;
				}
				ENSURE( best < 1e-9f );
				ENSURE( rounded[v].x * 65536.0f == floorf( rounded[v].x * 65536.0f ) );
			}
		}
	}
	free( rounded );
	free( box );
	free( scratch );
	free( work );
	return 0;
}

// The exact clip's cost on Voronoi work (a 1 m box, 64 sites, each cell clipped by every other site's bisector), on
// this build's path (the portable build prints the portable path's): the polyhedron's clip, and the cell's in a pool
// as the Voronoi stage clips (C2b), which makes the same cells. (Until milestone 11a's C8 it was
// measured beside the float clip, which went with the float fracture path: the ratios are in
// docs/research/m11a-exact-fracture.md, C2.)
static int TestXClipCost( void )
{
	enum
	{
		lp_sites = 64
	};
	lpXPoly* work = malloc( 4 * sizeof( lpXPoly ) );
	lpXPoly* parent = work;
	lpXWork* clip = malloc( sizeof( lpXWork ) );
	lpXCell* parentCell = malloc( sizeof( lpXCell ) );
	lpRandom rng;
	lpRandom_Seed( &rng, 0xC0575ull, 6 );
	lpTransform t = { { 3.0f, 1.0f, -2.0f }, { { 0.0f, 0.38268343f, 0.0f }, 0.92387953f } };
	lpVec3 h = { 0.5f, 0.5f, 0.5f };
	ENSURE( lpXPoly_MakeBox( h, t, 1, parent, clip ) == lp_xBuilt );
	int32_t sites[lp_sites][3];
	for ( int i = 0; i < lp_sites; ++i )
	{
		lpVec3 local;
		local.x = lpRandom_Range( &rng, -0.45f, 0.45f ); // one draw per statement
		local.y = lpRandom_Range( &rng, -0.45f, 0.45f );
		local.z = lpRandom_Range( &rng, -0.45f, 0.45f );
		lpVec3 site = lpTransformPoint( t, local );
		ENSURE( lpGeom_GridPoint( site.x, site.y, site.z, sites[i] ) );
	}
	lpXClipStats stats = { 0 };
	int64_t faces = 0;
	uint64_t ticks = lpGetTicks();
	for ( int i = 0; i < lp_sites; ++i )
	{
		lpXPoly_Copy( work + 1, parent );
		lpXPoly* current = work + 1;
		lpXPoly* next = work + 2;
		for ( int j = 0; j < lp_sites; ++j )
		{
			lpIPlane plane;
			if ( j == i || lpIPlane_MakeBisector( sites[i], sites[j], &plane, NULL ) == false )
			{
				continue;
			}
			if ( lpXPoly_ClipCounted( current, &plane, 1, j, next, &stats ) == lp_clipCut )
			{
				lpXPoly* swap = current;
				current = next;
				next = swap;
			}
		}
		faces += current->faceCount;
	}
	float exactMs = lpGetMilliseconds( ticks );

	// The same cells clipped in a pool, each made a polyhedron (the last one checked against the polyhedron clip's)
	lpXClipStats cellStats = { 0 };
	int64_t cellFaces = 0;
	ticks = lpGetTicks();
	lpXPool_Load( &clip->pool, parent, parentCell );
	for ( int i = 0; i < lp_sites; ++i )
	{
		lpXPool_Restart( &clip->pool );
		const lpXCell* current = parentCell;
		int next = 0;
		for ( int j = 0; j < lp_sites; ++j )
		{
			lpIPlane plane;
			if ( j == i || lpIPlane_MakeBisector( sites[i], sites[j], &plane, NULL ) == false )
			{
				continue;
			}
			if ( current != parentCell )
			{
				lpXPool_Reserve( &clip->pool, clip->cells + ( next ^ 1 ) );
			}
			if ( lpXCell_Clip( current, &clip->pool, &plane, 1, j, clip->cells + next, &cellStats ) == lp_clipCut )
			{
				current = clip->cells + next;
				next ^= 1;
			}
		}
		lpXCell_ToPoly( current, &clip->pool, work + 3 );
		cellFaces += work[3].faceCount;
	}
	float cellMs = lpGetMilliseconds( ticks );
	ENSURE( cellFaces == faces && cellStats.clips == stats.clips && SamePoly( work + 3, work + 1 ) );

	// The cells' vertices rounded to floats
	lpVec3* rounded = malloc( LP_XPOLY_MAX_VERTICES * sizeof( lpVec3 ) );
	int64_t roundedCount = 0;
	ticks = lpGetTicks();
	for ( int r = 0; r < 64; ++r )
	{
		lpXPoly_Round( work + 1, rounded );
		roundedCount += 3 * work[1].vertexCount;
	}
	float roundMs = lpGetMilliseconds( ticks );
	free( rounded );

	printf( "  exact clip (%s): %.0f ns a clip (%lld clips, %lld cut, %.1f vertices classified and %.2f made a clip), %.1f "
			"faces a cell; in a pool %.0f ns a clip (with each cell made a polyhedron); rounding %.1f ns a coordinate\n",
			lpI128_Path(), 1e6 * exactMs / (double)stats.clips, (long long)stats.clips, (long long)stats.cut,
			(double)stats.classifications / (double)stats.clips, (double)stats.vertices / (double)stats.clips,
			(double)faces / lp_sites, 1e6 * cellMs / (double)cellStats.clips, 1e6 * roundMs / (double)roundedCount );
	free( parentCell );
	free( clip );
	free( work );
	return 0;
}

int XPolyTest( void )
{
	RUN_TEST( TestXClipFuzz, MECHANISM );
	RUN_TEST( TestXHalfSpaces, MECHANISM );
	RUN_TEST( TestXBuild, MECHANISM );
	RUN_TEST( TestXClipCost, TIMING );
	return 0;
}
