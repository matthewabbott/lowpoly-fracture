// SPDX-License-Identifier: MIT
// iworld.c: the integer core's host side (iworld.h). A tick: bodies (world inertia), bounds and pairs (sort and
// sweep), the narrowphase (last tick's contacts recycled), rows by pair key with last tick's impulses carried by
// feature id and the birth allowance, the colouring (§5), the solve (Box3D's stages and soft step, colour by colour,
// the remainder last), spheres swept against statics, poses, still counters and islands.
#include "iworld_int.h"

#include "core.h"
#include "tasks.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

lpIwDef lpIw_DefaultDef( void )
{
	lpIwDef d;
	memset( &d, 0, sizeof( d ) );
	d.hz = 60;
	d.substeps = 4;
	d.gravity = 10.0;
	d.pushSpeed = 1.0;
	d.allowance = true;
	d.carry = true;
	d.recycle = true;
	d.grown = true;
	d.sweep = true;
	d.ghosts = true;
	d.sleep = true;
	d.colours = 16;
	d.rounds = 24;
	d.deferRatio = 100;
	for ( int k = 0; k < LP_IW_CLASSES; ++k )
	{
		d.meets[k] = ~0u;
	}
	return d;
}

lpIwBodyDef lpIw_DefaultBodyDef( void )
{
	lpIwBodyDef d;
	memset( &d, 0, sizeof( d ) );
	d.shape = LPK_SHAPE_BOX;
	d.half[0] = d.half[1] = d.half[2] = 0.5;
	d.q[3] = 1.0;
	d.density = 1000.0;
	d.friction = 0.6;
	return d;
}

// The exponent e with x 2^e in [2^(bits-1), 2^bits) (the toy's exp_for)
static int ExpFor( double x, int bits )
{
	int k = 0;
	if ( !( x > 0.0 ) )
	{
		return 0;
	}
	frexp( x, &k );
	return bits - k;
}

static void SoftConstants( double hz, double zeta, double h, int32_t* biasRate, int32_t* massScale,
						   int32_t* impulseScale )
{
	double omega = 2.0 * 3.14159265358979323846 * hz;
	double a1 = 2.0 * zeta + h * omega;
	double a2 = h * omega * a1;
	double a3 = 1.0 / ( 1.0 + a2 );
	*biasRate = Q32( a2 * a3 * ( omega / a1 ), LPK_S_BR );
	*massScale = Q32( a2 * a3, LPK_S_MS );
	*impulseScale = Q32( a3, LPK_S_MS );
}

// A joint's bias rate (b3MakeSoft's omega / a1: the joints scale the bias with the mass, the contacts' constants above
// hold massScale x biasRate), Q8.24
static int32_t JointBias( double hz, double zeta, double h )
{
	double omega = 2.0 * 3.14159265358979323846 * hz;
	return Q32( omega / ( 2.0 * zeta + h * omega ), LPK_S_BR );
}

lpIWorld* lpIw_Create( const lpIwDef* def )
{
	lpIWorld* w = (lpIWorld*)calloc( 1, sizeof( lpIWorld ) );
	LP_ASSERT( def->substeps >= 1 && def->substeps <= 16 && (int64_t)def->hz * def->substeps >= 240 ); // h <= 1/240 s
	LP_ASSERT( def->colours >= 1 && def->colours <= LP_IW_MAX_COLOURS && def->rounds >= 1 );
	LP_ASSERT( def->deferRatio >= 0 && def->deferRatio <= 4096 );
	w->def = *def;
	double h = 1.0 / ( def->hz * def->substeps );
	lpkSolveParams* p = &w->params;
	p->invH = Q32( (double)( def->hz * def->substeps ), LPK_S_IH );
	double contactHertz = fmin( 30.0, 0.125 * def->hz * def->substeps );
	SoftConstants( contactHertz, 10.0, h, &p->dynBiasRate, &p->dynMassScale, &p->dynImpulseScale );
	SoftConstants( 2.0 * contactHertz, 5.0, h, &p->staBiasRate, &p->staMassScale, &p->staImpulseScale );
	p->negContactSpeed = Q32( -def->pushSpeed, LPK_S_V );
	p->negRestitutionThreshold = Q32( -1.0, LPK_S_V );
	p->invSpeculative = Q32( 1.0 / 0.02, LPK_S_BR );
	p->minFrictionWeight = Q32( ldexp( 1.0, -20 ), LPK_S_S );
	p->h = (int32_t)Q( h, LPK_S_H ); // below 2^31 for h < 1/2
	p->invMaxLinearSpeed = Q32( 1.0 / 400.0, LPK_S_MS );
	p->invMaxAngularSpeed = Q32( 1.0 / ( 0.25 * 3.14159265358979323846 * def->hz ), LPK_S_MS );
	p->gravityDelta = lpkV3Make( 0, Q32( -def->gravity * h, LPK_S_V ), 0 );
	lpkJointParams* jp = &w->jointParams;
	jp->invH = p->invH;
	jp->h = p->h;
	SoftConstants( fmin( 60.0, 0.25 * def->hz * def->substeps ), 2.0, h, &jp->biasRate, &jp->massScale,
				   &jp->impulseScale );
	jp->biasRate = JointBias( fmin( 60.0, 0.25 * def->hz * def->substeps ), 2.0, h );
	jp->share = Q32( 1.0 / def->substeps, LPK_S_Q );
	return w;
}

void lpIw_Destroy( lpIWorld* w )
{
	void* arrays[] = { w->shapes,	w->poses,	 w->states,	  w->masses,   w->rotations, w->flags,
					   w->still,	w->born,	 w->extent,	  w->island,   w->bounds,	w->awake,	  w->pairs,
					   w->pairKeys, w->pairList, w->contacts, w->rows,	   w->rowKeys,	w->rowBirth,  w->rowList,
					   w->prev,		w->prevKeys, w->prevBirth, w->parent, w->inner, w->lastContacts, w->lastKeys,
					   w->order,	w->colour,	 w->hubSide,  w->hubs,	   w->entries,	w->items,	  w->copies,
					   w->gathers,	w->degree,	 w->best,	  w->used,	   w->hullVertices, w->hullFaces, w->hullEdges,
					   w->sweepItems, w->patches, w->cposes, w->owner, w->material, w->roll, w->first, w->center,
					   w->joints,	w->jointDefs, w->jointOn,	 w->jointList, w->jointOrder, w->joined, w->wheels, w->sliding,
					   w->key,		w->filter,	 w->qbounds,  w->found,  w->force,	 w->pushes, w->sleepSpeed,
					   w->classed,	w->pairClass };
	for ( size_t i = 0; i < sizeof( arrays ) / sizeof( arrays[0] ); ++i )
	{
		free( arrays[i] );
	}
	free( w );
}

#define GROW( ptr, n ) ptr = realloc( ptr, (size_t)( n ) * sizeof( *( ptr ) ) )

// A box as Box3D's hull of its faces (check/ictwin.c's loops through b3CreateHullFromFaces): corner k has +x for bit 0,
// +y for bit 1, +z for bit 2; face f lies on axis f / 2, negative when f is odd. The half-edges (next | twin << 8 |
// origin << 16 | face << 24), each corner's last outgoing half-edge and each face's first, as Box3D numbers them
static const uint32_t boxEdges[24] = {
	0x00010102, 0x05030015, 0x00030304, 0x02070212, 0x00070506, 0x04050411, 0x00050700, 0x03010616,
	0x0100090a, 0x03040814, 0x01040b0c, 0x04060a17, 0x01060d0e, 0x02020c10, 0x01020f08, 0x05000e13,
	0x02061103, 0x0407100b, 0x0203130d, 0x05021201, 0x03001507, 0x0501140f, 0x03051709, 0x04041605 };
static const uint32_t boxVertexEdges[8] = { 20, 21, 19, 18, 23, 22, 16, 17 };
static const uint32_t boxFaceEdges[6] = { 0, 8, 13, 20, 23, 15 };

static void BoxEdges( lpIWorld* w )
{
	if ( w->hullEdgeCount == 0 )
	{
		w->hullEdges = (uint32_t*)malloc( sizeof( boxEdges ) );
		memcpy( w->hullEdges, boxEdges, sizeof( boxEdges ) );
		w->hullEdgeCount = 24;
	}
}

static void BoxHull( lpIWorld* w, lpkShape* s )
{
	BoxEdges( w );
	s->radius = lpkMin( s->ext.x, lpkMin( s->ext.y, s->ext.z ) ); // the inner radius
	s->vertexStart = (uint32_t)w->hullVertexCount;
	s->vertexCount = 8u;
	s->faceStart = (uint32_t)w->hullFaceCount;
	s->faceCount = 6u;
	s->edgeStart = 0u;
	s->edgeCount = 24u;
	for ( int k = 0; k < 8; ++k )
	{
		lpkHullVertex* v = w->hullVertices + w->hullVertexCount++;
		v->p = lpkV3Make( k & 1 ? s->ext.x : -s->ext.x, k & 2 ? s->ext.y : -s->ext.y, k & 4 ? s->ext.z : -s->ext.z );
		v->edge = boxVertexEdges[k];
	}
	for ( int f = 0; f < 6; ++f )
	{
		lpkHullFace* h = w->hullFaces + w->hullFaceCount++;
		int32_t one = f & 1 ? -( 1 << LPK_S_Q ) : 1 << LPK_S_Q;
		h->normal = lpkV3Make( f / 2 == 0 ? one : 0, f / 2 == 1 ? one : 0, f / 2 == 2 ? one : 0 );
		h->offset = f / 2 == 0 ? s->ext.x : ( f / 2 == 1 ? s->ext.y : s->ext.z );
		h->edge = boxFaceEdges[f];
	}
}

// A compound's child (lpIwShapeDef) as a hull in the definition's frame, its pose applied: a box's corners and faces
// as the twin gives Box3D them, or its own points and faces; Box3D's half-edges for its loops (b3CreateHullFromFaces:
// slots in loop order, each one's twin the one slot running back along its edge, numbered in twin pairs in slot order,
// a point's edge the last half-edge leaving it), its volume, centroid, second moment about the origin and inner radius
typedef struct Child
{
	double p[3 * LPK_HULL_VERTICES], n[4 * LPK_HULL_FACES], volume, centroid[3], second[3][3], inner;
	uint32_t edges[LPK_HULL_EDGES], vertexEdge[LPK_HULL_VERTICES], faceEdge[LPK_HULL_FACES];
	int points, faces, edgeCount;
} Child;

static const uint8_t boxLoops[24] = { 1, 3, 7, 5, 0, 4, 6, 2, 2, 6, 7, 3, 0, 1, 5, 4, 4, 5, 7, 6, 0, 2, 3, 1 };
static const uint8_t boxSizes[6] = { 4, 4, 4, 4, 4, 4 };

// false when the faces do not close up round a solid as lpPhys_CreateHullFromFaces's contract asks (a size or an
// index out of range, open, an edge used twice the same way, Euler's formula, a point on no face or two cones meeting
// at it, no volume, the centroid not behind every face)
static bool ChildHull( const lpIwShapeDef* b, Child* h )
{
	bool box = b->pointCount == 0;
	const uint8_t* sizes = box ? boxSizes : b->faceSizes;
	const uint8_t* loops = box ? boxLoops : b->indices;
	double len = sqrt( b->q[0] * b->q[0] + b->q[1] * b->q[1] + b->q[2] * b->q[2] + b->q[3] * b->q[3] );
	double q[4] = { b->q[0] / len, b->q[1] / len, b->q[2] / len, b->q[3] / len };
	h->points = box ? 8 : b->pointCount, h->faces = box ? 6 : b->faceCount;
	if ( h->points < 4 || h->points > LPK_HULL_VERTICES || h->faces < 4 || h->faces > LPK_HULL_FACES )
	{
		return false;
	}
	for ( int v = 0; v < h->points; ++v )
	{
		const double* hb = b->half;
		double x[3] = { v & 1 ? hb[0] : -hb[0], v & 2 ? hb[1] : -hb[1], v & 4 ? hb[2] : -hb[2] }, *y = h->p + 3 * v;
		Turn3( q, box ? x : b->points + 3 * v, y );
		y[0] += b->p[0], y[1] += b->p[1], y[2] += b->p[2];
	}
	int slots = 0, first[LPK_HULL_FACES], next[LPK_HULL_EDGES], face[LPK_HULL_EDGES], twin[LPK_HULL_EDGES];
	int number[LPK_HULL_EDGES], degree[LPK_HULL_VERTICES] = { 0 };
	for ( int f = 0; f < h->faces; ++f )
	{
		double e[3] = { 0.0, 0.0, 0.0 }, *m = h->n + 4 * f;
		e[f / 2 % 3] = f & 1 ? -1.0 : 1.0;
		Turn3( q, box ? e : b->planes + 4 * f, m );
		m[3] = ( box ? b->half[f / 2 % 3] : b->planes[4 * f + 3] ) + m[0] * b->p[0] + m[1] * b->p[1] + m[2] * b->p[2];
		if ( sizes[f] < 3 || slots + sizes[f] > LPK_HULL_EDGES )
		{
			return false;
		}
		first[f] = slots;
		for ( int k = 0; k < sizes[f]; ++k, ++slots )
		{
			next[slots] = k + 1 < sizes[f] ? slots + 1 : first[f], face[slots] = f;
			if ( loops[slots] >= h->points )
			{
				return false;
			}
			degree[loops[slots]] += 1;
		}
	}
	h->edgeCount = slots;
	if ( slots % 2 != 0 || h->points - slots / 2 + h->faces != 2 )
	{
		return false;
	}
	for ( int k = 0; k < slots; ++k )
	{
		int matches = 0;
		for ( int j = 0; j < slots; ++j )
		{
			bool back = loops[j] == loops[next[k]] && loops[next[j]] == loops[k];
			twin[k] = back ? j : twin[k], matches += back ? 1 : 0;
		}
		if ( matches != 1 || face[twin[k]] == face[k] || loops[k] == loops[next[k]] )
		{
			return false;
		}
		number[k] = -1;
	}
	for ( int k = 0, e = 0; k < slots; ++k )
	{
		e += number[k] < 0 ? 2 : 0;
		number[twin[k]] = number[k] < 0 ? e - 1 : number[twin[k]];
		number[k] = number[k] < 0 ? e - 2 : number[k];
	}
	for ( int k = 0; k < slots; ++k )
	{
		h->edges[number[k]] = (uint32_t)( number[next[k]] | number[twin[k]] << 8 | loops[k] << 16 | face[k] << 24 );
	}
	memset( h->vertexEdge, 0, sizeof( h->vertexEdge ) );
	for ( int k = 0; k < slots; ++k ) // the last half-edge leaving each point, then its fan
	{
		h->vertexEdge[loops[k]] = (uint32_t)lpkMax( (int32_t)h->vertexEdge[loops[k]], number[k] );
	}
	for ( int v = 0; v < h->points; ++v )
	{
		uint32_t e = h->vertexEdge[v];
		int count = 0;
		do
		{
			e = h->edges[h->edges[e] >> 8 & 255u] & 255u, count += 1;
		} while ( e != h->vertexEdge[v] && count < degree[v] );
		if ( degree[v] == 0 || e != h->vertexEdge[v] || count != degree[v] )
		{
			return false;
		}
	}
	// volume, centroid and second moment: tetrahedra from the origin over each face's fan (V / 20 ( sum v v^T + s s^T ))
	memset( h->centroid, 0, sizeof( h->centroid ) ), memset( h->second, 0, sizeof( h->second ) ), h->volume = 0.0;
	for ( int f = 0; f < h->faces; ++f )
	{
		h->faceEdge[f] = (uint32_t)number[first[f]];
		for ( int k = first[f] + 1; k + 1 < first[f] + sizes[f]; ++k )
		{
			const double *a = h->p + 3 * loops[first[f]], *b1 = h->p + 3 * loops[k], *c = h->p + 3 * loops[k + 1];
			double v = ( a[0] * ( b1[1] * c[2] - b1[2] * c[1] ) + a[1] * ( b1[2] * c[0] - b1[0] * c[2] ) +
						 a[2] * ( b1[0] * c[1] - b1[1] * c[0] ) ) / 6.0;
			h->volume += v;
			for ( int x = 0; x < 3; ++x )
			{
				double sx = a[x] + b1[x] + c[x];
				h->centroid[x] += v * sx / 4.0;
				for ( int y = 0; y < 3; ++y )
				{
					h->second[x][y] += v / 20.0 * ( a[x] * a[y] + b1[x] * b1[y] + c[x] * c[y] + sx * ( a[y] + b1[y] + c[y] ) );
				}
			}
		}
	}
	h->inner = h->volume > 0.0 ? 1e300 : -1.0;
	for ( int f = 0; f < h->faces && h->volume > 0.0; ++f )
	{
		const double* m = h->n + 4 * f;
		h->inner = fmin( h->inner, m[3] - ( m[0] * h->centroid[0] + m[1] * h->centroid[1] + m[2] * h->centroid[2] ) /
											  h->volume );
	}
	for ( int x = 0; x < 3; ++x )
	{
		h->centroid[x] /= h->volume;
	}
	return h->inner > 0.0;
}

// A compound (lpIwBodyDef.shapes), in doubles once: its mass, centre and inertia summed over its children's hulls (the
// second moments about the definition's origin, then about the centre of mass), each a hull in the body's frame about
// that centre, the body posed at its centre
// The inertia's padding m r^2 (lpObjectDef.inertiaRadius as lpPhys_UpdateMass adds it), at both places a body's
// inertia is finished: a lone box or ball (lpIw_AddBody) and every compound (hulls, rocks, boxes with shapes)
static double Padding( const lpIwBodyDef* d, double mass )
{
	return d->inertiaRadius > 0.0 ? mass * d->inertiaRadius * d->inertiaRadius : 0.0;
}

// A body's centre at c in the frame (d->p, d->q), the origin's: its pose and velocity the centre's, c kept to give the
// origin back (a compound's centre of mass, a sphere's centre)
static void CentreAt( lpIWorld* w, int i, const lpIwBodyDef* d, const double c[3], int eR )
{
	double len = sqrt( d->q[0] * d->q[0] + d->q[1] * d->q[1] + d->q[2] * d->q[2] + d->q[3] * d->q[3] ), t[3];
	double qb[4] = { d->q[0] / len, d->q[1] / len, d->q[2] / len, d->q[3] / len };
	Turn3( qb, c, t );
	double turn[3] = { d->w[1] * t[2] - d->w[2] * t[1], d->w[2] * t[0] - d->w[0] * t[2], d->w[0] * t[1] - d->w[1] * t[0] };
	w->states[i].v = lpkV3Make( Q32( d->v[0] + turn[0], LPK_S_V ), Q32( d->v[1] + turn[1], LPK_S_V ),
								Q32( d->v[2] + turn[2], LPK_S_V ) ); // v is the origin's (Box3D's), the centre's
	w->poses[i].p = ( lpkPos3 ){ Q( d->p[0] + t[0], LPK_S_P ), Q( d->p[1] + t[1], LPK_S_P ),
								 Q( d->p[2] + t[2], LPK_S_P ) };
	w->center[i] = lpkV3Make( Q32( c[0], LPK_S_R - eR ), Q32( c[1], LPK_S_R - eR ), Q32( c[2], LPK_S_R - eR ) );
}

static void Compound( lpIWorld* w, int i, const lpIwBodyDef* d, const Child* kids )
{
	double mass = 0.0, c[3] = { 0.0, 0.0, 0.0 }, in[3][3] = { { 0.0 } }, reach = 0.0, inner = 1e300, cc = 0.0;
	for ( int k = 0; k < d->shapeCount; ++k )
	{
		double m = d->shapes[k].density * kids[k].volume, tr = 0.0;
		mass += m;
		for ( int x = 0; x < 3; ++x )
		{
			c[x] += m * kids[k].centroid[x], tr += kids[k].second[x][x];
		}
		for ( int x = 0; x < 3; ++x )
		{
			for ( int y = 0; y < 3; ++y )
			{
				in[x][y] += d->shapes[k].density * ( ( x == y ) * tr - kids[k].second[x][y] );
			}
		}
	}
	for ( int x = 0; x < 3 && mass > 0.0; ++x )
	{
		c[x] /= mass, cc += c[x] * c[x];
	}
	for ( int x = 0; x < 3; ++x ) // the parallel axes back to the centre: less m ( |c|^2 1 - c c^T )
	{
		for ( int y = 0; y < 3; ++y )
		{
			in[x][y] -= mass * ( ( x == y ) * cc - c[x] * c[y] );
		}
		in[x][x] += Padding( d, mass );
	}
	for ( int k = 0; k < d->shapeCount; ++k )
	{
		for ( int v = 0; v < kids[k].points; ++v )
		{
			const double* y = kids[k].p + 3 * v;
			double r[3] = { y[0] - c[0], y[1] - c[1], y[2] - c[2] };
			reach = fmax( reach, sqrt( r[0] * r[0] + r[1] * r[1] + r[2] * r[2] ) );
		}
		inner = fmin( inner, kids[k].inner );
	}
	int eR = 0;
	while ( reach >= ldexp( 32.0, eR ) && eR < 4 )
	{
		eR += 1;
	}
	BoxEdges( w ); // a single box's half-edges stay the first 24
	for ( int k = 0; k < d->shapeCount; ++k )
	{
		const Child* h = kids + k;
		lpkShape* s = w->shapes + w->first[i] + k;
		memset( s, 0, sizeof( *s ) );
		s->type = LPK_SHAPE_HULL;
		s->eR = eR;
		s->fixed = d->dynamic ? 0 : 1;
		s->center = lpkV3Make( Q32( h->centroid[0] - c[0], LPK_S_R - eR ), Q32( h->centroid[1] - c[1], LPK_S_R - eR ),
							   Q32( h->centroid[2] - c[2], LPK_S_R - eR ) );
		s->radius = Q32( h->inner, LPK_S_R - eR );
		s->vertexStart = (uint32_t)w->hullVertexCount, s->vertexCount = (uint32_t)h->points;
		s->faceStart = (uint32_t)w->hullFaceCount, s->faceCount = (uint32_t)h->faces;
		s->edgeStart = (uint32_t)w->hullEdgeCount, s->edgeCount = (uint32_t)h->edgeCount;
		GROW( w->hullEdges, w->hullEdgeCount + h->edgeCount );
		memcpy( w->hullEdges + w->hullEdgeCount, h->edges, (size_t)h->edgeCount * sizeof( uint32_t ) );
		w->hullEdgeCount += h->edgeCount;
		int32_t lo[3] = { LPK_MAX32, LPK_MAX32, LPK_MAX32 }, hi[3] = { -LPK_MAX32, -LPK_MAX32, -LPK_MAX32 };
		for ( int v = 0; v < h->points; ++v )
		{
			int32_t z[3];
			for ( int j = 0; j < 3; ++j )
			{
				z[j] = Q32( h->p[3 * v + j] - c[j], LPK_S_R - eR );
				lo[j] = z[j] < lo[j] ? z[j] : lo[j], hi[j] = z[j] > hi[j] ? z[j] : hi[j];
			}
			w->hullVertices[w->hullVertexCount].p = lpkV3Make( z[0], z[1], z[2] );
			w->hullVertices[w->hullVertexCount++].edge = h->vertexEdge[v];
		}
		for ( int f = 0; f < h->faces; ++f )
		{
			const double* n = h->n + 4 * f;
			lpkHullFace* hf = w->hullFaces + w->hullFaceCount++;
			hf->normal = lpkV3Make( Q32( n[0], LPK_S_Q ), Q32( n[1], LPK_S_Q ), Q32( n[2], LPK_S_Q ) );
			hf->offset = Q32( n[3] - ( n[0] * c[0] + n[1] * c[1] + n[2] * c[2] ), LPK_S_R - eR );
			hf->edge = h->faceEdge[f];
		}
		s->mid = lpkV3Make( lo[0] + ( hi[0] - lo[0] ) / 2, lo[1] + ( hi[1] - lo[1] ) / 2, lo[2] + ( hi[2] - lo[2] ) / 2 );
		s->ext = lpkV3Make( ( hi[0] - lo[0] ) / 2 + 1, ( hi[1] - lo[1] ) / 2 + 1, ( hi[2] - lo[2] ) / 2 + 1 );
	}
	w->extent[i] = Q32( reach, LPK_S_S );
	w->inner[i] = Q32( inner, LPK_S_S );
	CentreAt( w, i, d, c, eR );
	lpkBodyMass* m = w->masses + i;
	m->eR = eR;
	if ( d->dynamic )
	{
		double a = in[0][0], b = in[0][1], e = in[0][2], f = in[1][1], g = in[1][2], k = in[2][2];
		double inv[6] = { f * k - g * g, e * g - b * k, b * g - e * f, a * k - e * e, b * e - a * g, a * f - b * b };
		double det = a * inv[0] + b * inv[1] + e * inv[2], most = 0.0, invMass = 1.0 / mass; // inv: xx xy xz yy yz zz
		for ( int j = 0; j < 6; ++j )
		{
			inv[j] /= det;
		}
		for ( int j = 0; j < 3; ++j ) // eI from the largest row sum (lpkLeverMass's contract; a diagonal's entry)
		{
			const int row[3][3] = { { 0, 1, 2 }, { 1, 3, 4 }, { 2, 4, 5 } };
			most = fmax( most, fabs( inv[row[j][0]] ) + fabs( inv[row[j][1]] ) + fabs( inv[row[j][2]] ) );
		}
		m->eM = ExpFor( invMass, 31 );
		m->eM -= Q( invMass, m->eM ) > LPK_MAX32 ? 1 : 0;
		m->invMass = Q32( invMass, m->eM );
		m->eI = ExpFor( most, 30 );
		m->invIl = ( lpkSym3 ){ Q32( inv[0], m->eI ), Q32( inv[1], m->eI ), Q32( inv[2], m->eI ),
								Q32( inv[3], m->eI ), Q32( inv[4], m->eI ), Q32( inv[5], m->eI ) };
		double n = fmax( a, fmax( f, k ) ); // the gyroscopic term's inertia: its largest diagonal entry 1
		m->inertia = ( lpkSym3 ){ Q32( a / n, LPK_S_Q ), Q32( b / n, LPK_S_Q ), Q32( e / n, LPK_S_Q ),
								  Q32( f / n, LPK_S_Q ), Q32( g / n, LPK_S_Q ), Q32( k / n, LPK_S_Q ) };
		// the lever bits (§2): a lever mass r x n . invI r x n is at most, over its vertices v, the trace of the rank-2
		// [v]x^T invI [v]x, |v|^2 tr invI - v . invI v (a box's 9 inverse masses; a ball's 5); past 2^7 eK goes down
		double lever = 0.0;
		const lpkHullVertex* hv = w->hullVertices + w->shapes[w->first[i]].vertexStart;
		for ( int v = 0; v < w->hullVertexCount - (int)w->shapes[w->first[i]].vertexStart; ++v )
		{
			double x[3] = { ldexp( hv[v].p.x, eR - LPK_S_R ), ldexp( hv[v].p.y, eR - LPK_S_R ),
							ldexp( hv[v].p.z, eR - LPK_S_R ) };
			double vv = inv[0] * x[0] * x[0] + inv[3] * x[1] * x[1] + inv[5] * x[2] * x[2] +
						2.0 * ( inv[1] * x[0] * x[1] + inv[2] * x[0] * x[2] + inv[4] * x[1] * x[2] );
			lever = fmax( lever, ( x[0] * x[0] + x[1] * x[1] + x[2] * x[2] ) * ( inv[0] + inv[3] + inv[5] ) - vv );
		}
		while ( lever * mass > ldexp( 128.0, m->eL ) )
		{
			m->eL += 1;
		}
	}
}

int lpIw_AddBody( lpIWorld* w, const lpIwBodyDef* d )
{
	Child* kids = d->shapeCount > 0 ? (Child*)malloc( (size_t)d->shapeCount * sizeof( Child ) ) : NULL;
	int points = 0, faces = 0;
	for ( int k = 0; k < d->shapeCount; ++k )
	{
		if ( d->shape != LPK_SHAPE_BOX || d->shapeCount > LP_IW_MAX_SHAPES || !ChildHull( d->shapes + k, kids + k ) )
		{
			free( kids );
			return -1; // a sphere with anything, or a child that is not a solid
		}
		points += kids[k].points, faces += kids[k].faces;
	}
	if ( w->count == w->capacity )
	{
		int c = w->capacity = w->capacity ? 2 * w->capacity : 64;
		GROW( w->first, c );
		GROW( w->poses, c );
		GROW( w->states, c );
		GROW( w->masses, c );
		GROW( w->force, 6 * c );
		GROW( w->pushes, c );
		GROW( w->rotations, c );
		GROW( w->flags, c );
		GROW( w->still, c );
		GROW( w->sleepSpeed, c );
		GROW( w->born, c );
		GROW( w->extent, c );
		GROW( w->inner, c );
		GROW( w->island, c );
		GROW( w->pairClass, c );
		GROW( w->awake, c );
		GROW( w->parent, c );
		GROW( w->center, c );
		GROW( w->copies, c );
		GROW( w->degree, c );
		GROW( w->best, c );
		GROW( w->used, c );
	}
	LP_ASSERT( !d->empty || ( !d->dynamic && d->shapeCount == 0 ) );
	int i = w->count++, n = d->empty ? 0 : d->shapeCount > 0 ? d->shapeCount : 1;
	bool box = d->shape == LPK_SHAPE_BOX && !d->empty;
	if ( w->colliders + n > w->colliderCapacity )
	{
		int c = w->colliderCapacity = 2 * ( w->colliders + n ) > 64 ? 2 * ( w->colliders + n ) : 64;
		GROW( w->shapes, c );
		GROW( w->cposes, c );
		GROW( w->owner, c );
		GROW( w->material, 2 * c );
		GROW( w->roll, 2 * c );
		GROW( w->bounds, 6 * c );
		GROW( w->key, c );
		GROW( w->filter, 2 * c );
		GROW( w->classed, c );
	}
	w->first[i] = w->colliders;
	for ( int k = 0; k < n; ++k )
	{
		const lpIwShapeDef* c = d->shapeCount > 0 ? d->shapes + k : NULL;
		w->owner[w->colliders + k] = (uint32_t)i;
		w->material[2 * ( w->colliders + k )] = Q32( c ? c->friction : d->friction, LPK_S_MS );
		w->material[2 * ( w->colliders + k ) + 1] = Q32( c ? c->restitution : d->restitution, LPK_S_MS );
		w->roll[2 * ( w->colliders + k )] = Q32( c ? c->rolling : d->rolling, LPK_S_MS );
		double least = fmin( fmin( d->half[0], d->half[1] ), d->half[2] ); // a box's inner radius (Box3D's)
		double radius = c ? 0.25 * kids[k].inner : box ? 0.25 * least : d->radius;
		w->roll[2 * ( w->colliders + k ) + 1] = Q32( radius, LPK_S_R );
		w->key[w->colliders + k] = c ? c->key : d->key;
		uint64_t category = c ? c->category : d->category, mask = c ? c->mask : d->mask;
		w->filter[2 * ( w->colliders + k )] = category ? category : 1u;
		w->filter[2 * ( w->colliders + k ) + 1] = mask ? mask : ~(uint64_t)0;
		w->classed[w->colliders + k] = c ? c->classed : d->classed;
	}
	w->queryStale = true;
	w->colliders += n;
	if ( box )
	{
		GROW( w->hullVertices, w->hullVertexCount + ( kids ? points : 8 ) );
		GROW( w->hullFaces, w->hullFaceCount + ( kids ? faces : 6 ) );
	}
	double reach = box ? sqrt( d->half[0] * d->half[0] + d->half[1] * d->half[1] + d->half[2] * d->half[2] ) : d->radius;
	int eR = 0;
	while ( reach >= ldexp( 32.0, eR ) && eR < 4 )
	{
		eR += 1; // anchors below 32 m x 2^e_r: room for the margin and the pair's sums
	}
	lpkShape none, *s = n > 0 ? w->shapes + w->first[i] : &none;
	memset( s, 0, sizeof( *s ) );
	s->type = box ? LPK_SHAPE_HULL : LPK_SHAPE_SPHERE;
	s->eR = eR;
	s->ext = lpkV3Make( Q32( d->half[0], LPK_S_R - eR ), Q32( d->half[1], LPK_S_R - eR ),
						Q32( d->half[2], LPK_S_R - eR ) );
	s->radius = Q32( d->radius, LPK_S_R - eR );
	s->fixed = d->dynamic ? 0 : 1;
	if ( box && d->shapeCount == 0 )
	{
		BoxHull( w, s );
	}
	w->center[i] = lpkV3Make( 0, 0, 0 );
	w->extent[i] = Q32( reach, LPK_S_S );
	w->inner[i] = Q32( box ? fmin( d->half[0], fmin( d->half[1], d->half[2] ) ) : d->radius, LPK_S_S );

	lpkPose* pose = w->poses + i;
	pose->p.x = Q( d->p[0], LPK_S_P );
	pose->p.y = Q( d->p[1], LPK_S_P );
	pose->p.z = Q( d->p[2], LPK_S_P );
	pose->q = lpkQuatNormalize( lpkQ4Make( Q32( d->q[0], LPK_S_Q ), Q32( d->q[1], LPK_S_Q ), Q32( d->q[2], LPK_S_Q ),
										   Q32( d->q[3], LPK_S_Q ) ) );
	lpkBodyState* st = w->states + i;
	st->v = lpkV3Make( Q32( d->v[0], LPK_S_V ), Q32( d->v[1], LPK_S_V ), Q32( d->v[2], LPK_S_V ) );
	st->w = lpkV3Make( Q32( d->w[0], LPK_S_W ), Q32( d->w[1], LPK_S_W ), Q32( d->w[2], LPK_S_W ) );
	st->dp = lpkV3Make( 0, 0, 0 );
	st->dq = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );

	// mass and inertia about the centre, in doubles once, then mantissas (the toy's quant.c)
	lpkBodyMass* m = w->masses + i;
	memset( m, 0, sizeof( *m ) );
	m->eR = eR;
	m->friction = Q32( d->friction, LPK_S_MS );
	m->restitution = Q32( d->restitution, LPK_S_MS );
	if ( d->dynamic )
	{
		double x = d->half[0], y = d->half[1], z = d->half[2], r = d->radius;
		double mass = box ? d->density * 8.0 * x * y * z : d->density * 4.0 / 3.0 * 3.14159265358979323846 * r * r * r;
		double ix = box ? mass / 3.0 * ( y * y + z * z ) : 0.4 * mass * r * r;
		double iy = box ? mass / 3.0 * ( x * x + z * z ) : ix;
		double iz = box ? mass / 3.0 * ( x * x + y * y ) : ix, pad = Padding( d, mass );
		ix += pad, iy += pad, iz += pad;
		double invMass = 1.0 / mass;
		m->eM = ExpFor( invMass, 31 );
		if ( Q( invMass, m->eM ) > LPK_MAX32 )
		{
			m->eM -= 1;
		}
		m->invMass = Q32( invMass, m->eM );
		double rowMax = fmax( 1.0 / ix, fmax( 1.0 / iy, 1.0 / iz ) );
		m->eI = ExpFor( rowMax, 30 );
		m->invIl.xx = Q32( 1.0 / ix, m->eI );
		m->invIl.yy = Q32( 1.0 / iy, m->eI );
		m->invIl.zz = Q32( 1.0 / iz, m->eI );
		double n = fmax( ix, fmax( iy, iz ) ); // the gyroscopic term's inertia (lpkBodyMass)
		m->inertia.xx = Q32( ix / n, LPK_S_Q ), m->inertia.yy = Q32( iy / n, LPK_S_Q );
		m->inertia.zz = Q32( iz / n, LPK_S_Q );
	}
	if ( d->shapeCount > 0 )
	{
		Compound( w, i, d, kids );
	}
	if ( !box && !d->empty && ( d->c[0] != 0.0 || d->c[1] != 0.0 || d->c[2] != 0.0 ) )
	{
		CentreAt( w, i, d, d->c, eR ); // a sphere off its body's origin
	}
	free( kids );
	w->masses[i].gravity = w->params.gravityDelta.y; // scale 1
	memset( w->force + 6 * i, 0, 6 * sizeof( double ) ), memset( w->pushes + i, 0, sizeof( lpkBodyPush ) );
	w->flags[i] = d->dynamic ? LP_IW_DYNAMIC | LP_IW_AWAKE : 0u;
	w->ghostsStale = w->ghostsStale || !d->dynamic;
	w->still[i] = 0, w->sleepSpeed[i] = LP_IW_SLEEP_SPEED;
	w->born[i] = w->tick;
	w->island[i] = -1, w->pairClass[i] = 0;
	return i;
}

void lpIw_SetRolling( lpIWorld* w, int body, int shape, double rolling )
{
	LP_ASSERT( shape >= 0 && w->first[body] + shape < w->colliders && rolling >= 0.0 && rolling < 2.0 );
	w->roll[2 * ( w->first[body] + shape )] = Q32( rolling, LPK_S_MS );
}

void lpIw_SetGravityScale( lpIWorld* w, int body, double scale )
{
	double h = 1.0 / ( w->def.hz * w->def.substeps ); // lpIw_Create's
	w->masses[body].gravity = Q32( -w->def.gravity * h * scale, LPK_S_V ); // gravityDelta's bits at scale 1
}

// Box3D's b3DestroyBody: its rows and pairs go at once, kept ones too (b3DestroyBodyContacts, body.c:393), a row's
// other body woken (b3DestroyContact, contact.c:475: every row touches)
void lpIw_RemoveBody( lpIWorld* w, int body )
{
	w->ghostsStale = w->ghostsStale || !( w->flags[body] & LP_IW_DYNAMIC );
	w->flags[body] = LP_IW_REMOVED;
	w->queryStale = true;
	int n = 0;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		int a = (int)w->prev[k].bodyA, b = (int)w->prev[k].bodyB;
		if ( a == body || b == body )
		{
			lpIw_Wake( w, a == body ? b : a );
			continue;
		}
		w->prev[n] = w->prev[k], w->prevKeys[n] = w->prevKeys[k];
		w->prevBirth[2 * n] = w->prevBirth[2 * k], w->prevBirth[2 * n + 1] = w->prevBirth[2 * k + 1], n += 1;
	}
	w->prevCount = n, n = 0;
	for ( int k = 0; k < w->lastCount; ++k )
	{
		if ( (int)w->owner[w->lastKeys[k] >> 32] != body && (int)w->owner[(uint32_t)w->lastKeys[k]] != body )
		{
			w->lastContacts[n] = w->lastContacts[k], w->lastKeys[n++] = w->lastKeys[k];
		}
	}
	w->lastCount = n;
}

// ---------------------------------------------------------------------------------------------------------------------
// Joints (step 3b): made in doubles once, as bodies are; the joined pairs never collide (collideConnected false)
// ---------------------------------------------------------------------------------------------------------------------

lpIwJointDef lpIw_DefaultJointDef( void )
{
	lpIwJointDef d;
	memset( &d, 0, sizeof( d ) );
	d.type = (int)LPK_JOINT_WELD;
	d.bodyB = 1;
	d.qA[3] = d.qB[3] = 1.0;
	return d;
}

static int CompareItems( const void* a, const void* b );

static void Joined( lpIWorld* w )
{
	GROW( w->joined, w->jointCount > 0 ? w->jointCount : 1 );
	w->joinedCount = 0;
	for ( int k = 0; k < w->jointCount; ++k )
	{
		uint64_t a = w->joints[k].bodyA, b = w->joints[k].bodyB;
		w->joined[w->joinedCount] = a < b ? a << 32 | b : b << 32 | a;
		w->joinedCount += w->jointOn[k] && w->joints[k].type != LPK_JOINT_WHEEL && !w->jointDefs[k].collide;
	}
	if ( w->joinedCount > 1 )
	{
		qsort( w->joined, (size_t)w->joinedCount, sizeof( uint64_t ), CompareItems );
	}
}

static bool IsJoined( const lpIWorld* w, uint32_t a, uint32_t b )
{
	uint64_t key = a < b ? (uint64_t)a << 32 | b : (uint64_t)b << 32 | a;
	return bsearch( &key, w->joined, (size_t)w->joinedCount, sizeof( uint64_t ), CompareItems ) != NULL;
}

// A frame in a body's frame (from its origin) as the joint's: its rotation, its origin from the centre at e_r
static void JointFrame( const lpIWorld* w, int body, const double* p, const double* q, lpkQ4* lq, lpkV3* lp )
{
	int eR = w->masses[body].eR;
	*lq = lpkQuatNormalize( lpkQ4Make( Q32( q[0], LPK_S_Q ), Q32( q[1], LPK_S_Q ), Q32( q[2], LPK_S_Q ),
									   Q32( q[3], LPK_S_Q ) ) );
	lpkV3 c = w->center[body];
	*lp = lpkV3Make( Q32( p[0], LPK_S_R - eR ) - c.x, Q32( p[1], LPK_S_R - eR ) - c.y, Q32( p[2], LPK_S_R - eR ) - c.z );
}

int lpIw_AddJoint( lpIWorld* w, const lpIwJointDef* d )
{
	LP_ASSERT( d->bodyA >= 0 && d->bodyA < w->count && d->bodyB >= 0 && d->bodyB < w->count && d->bodyA != d->bodyB );
	LP_ASSERT( d->type >= (int)LPK_JOINT_WELD && d->type <= (int)LPK_JOINT_WHEEL );
	if ( w->jointCount == w->jointCapacity )
	{
		w->jointCapacity = w->jointCapacity ? 2 * w->jointCapacity : 16;
		GROW( w->joints, w->jointCapacity );
		GROW( w->jointDefs, w->jointCapacity );
		GROW( w->jointOn, w->jointCapacity );
		GROW( w->jointList, w->jointCapacity );
		GROW( w->wheels, w->jointCapacity );
		GROW( w->sliding, w->jointCapacity );
	}
	int k = w->jointCount++;
	lpkJoint* j = w->joints + k;
	memset( j, 0, sizeof( *j ) );
	w->jointDefs[k] = *d;
	j->type = (uint32_t)d->type;
	j->bodyA = (uint32_t)d->bodyA;
	j->bodyB = (uint32_t)d->bodyB;
	JointFrame( w, d->bodyA, d->pA, d->qA, &j->localQA, &j->localA );
	JointFrame( w, d->bodyB, d->pB, d->qB, &j->localQB, &j->localB );
	if ( d->type == (int)LPK_JOINT_WELD && d->hertz > 0.0 )
	{
		j->flags |= LPK_JOINT_SPRING;
		double h = 1.0 / ( w->def.hz * w->def.substeps );
		SoftConstants( d->hertz, d->dampingRatio, h, &j->springBiasRate, &j->springMassScale, &j->springImpulseScale );
		j->springBiasRate = JointBias( d->hertz, d->dampingRatio, h );
	}
	bool hinge = d->type == (int)LPK_JOINT_HINGE, ball = d->type == (int)LPK_JOINT_BALL;
	j->flags |= ( hinge && d->lower < d->upper ) || ( ball && d->cone > 0 ) ? LPK_JOINT_LIMIT : 0u;
	j->flags |= ( hinge || ball ) && d->motor ? LPK_JOINT_MOTOR : 0u;
	j->lower = Q32( d->lower, LPK_S_A );
	j->upper = ball ? Q32( d->cone, LPK_S_A ) : Q32( d->type == (int)LPK_JOINT_ROPE ? d->length : d->upper,
														 d->type == (int)LPK_JOINT_ROPE ? LPK_S_R : LPK_S_A );
	w->jointOn[k] = 1;
	Joined( w );
	uint8_t fa = w->flags[d->bodyA], fb = w->flags[d->bodyB]; // b3LinkJoint (island.c:289-296): an awake body's joint
	int s = fa & LP_IW_AWAKE ? d->bodyB : ( fb & LP_IW_AWAKE ? d->bodyA : -1 ); // wakes the other's island
	int root = s >= 0 && !( w->flags[s] & LP_IW_AWAKE ) ? w->island[s] : -1;
	for ( int i = 0; root >= 0 && i < w->count; ++i )
	{
		if ( w->island[i] == root )
		{
			lpIw_Wake( w, i );
		}
	}
	return k;
}

void lpIw_SetServo( lpIWorld* w, int joint, double target, double gain, double feed, double top, double maxTorque )
{
	lpkJoint* j = w->joints + joint;
	j->target = Q32( target, LPK_S_A );
	j->gain = Q32( gain, LPK_S_BR );
	j->feed = Q32( feed, LPK_S_W );
	j->top = Q32( top, LPK_S_W );
	j->torqueE = ExpFor( maxTorque, 30 );
	j->torque = Q32( maxTorque, j->torqueE );
}

void lpIw_SetBallMotor( lpIWorld* w, int joint, const double omega[3], double maxTorque )
{
	lpkJoint* j = w->joints + joint;
	j->motorW = lpkV3Make( Q32( omega[0], LPK_S_W ), Q32( omega[1], LPK_S_W ), Q32( omega[2], LPK_S_W ) );
	j->torqueE = ExpFor( maxTorque, 30 );
	j->torque = Q32( maxTorque, j->torqueE );
}

void lpIw_GetJointLoad( const lpIWorld* w, int joint, double force[3], double torque[3] )
{
	const lpkJoint* j = w->joints + joint;
	double s = ldexp( w->def.hz * w->def.substeps, -j->eP ), q = ldexp( 1.0, -LPK_S_Q );
	double axial = j->motorImpulse + j->lowerImpulse - j->upperImpulse;
	bool hinge = j->type == LPK_JOINT_HINGE, ball = j->type == LPK_JOINT_BALL, rope = j->type == LPK_JOINT_ROPE;
	const int32_t* l = &j->linearImpulse.x;
	const int32_t* a = &j->angularImpulse.x;
	for ( int k = 0; k < 3; ++k )
	{
		const int32_t *x = &j->perpAxisX.x, *y = &j->perpAxisY.x, *z = &j->axisZ.x;
		double up = j->upperImpulse;
		force[k] = s * ( rope ? -up * y[k] * q : l[k] );
		double t = ( (double)j->perpX * x[k] + (double)j->perpY * y[k] + axial * z[k] ) * q;
		torque[k] = s * ( hinge ? t : rope ? 0 : a[k] );
		torque[k] -= ball ? s * up * x[k] * q : 0.0;
	}
}

double lpIw_GetMotorTorque( const lpIWorld* w, int joint )
{
	const lpkJoint* j = w->joints + joint;
	return ldexp( j->motorImpulse, -j->eP ) * w->def.hz * w->def.substeps;
}

void lpIw_GetBallMotorTorque( const lpIWorld* w, int joint, double torque[3] ) // b3SphericalJoint_GetMotorTorque
{
	const lpkJoint* j = w->joints + joint;
	const int32_t a[3] = { j->angularImpulse.x, j->angularImpulse.y, j->angularImpulse.z };
	for ( int k = 0; k < 3; ++k )
	{
		torque[k] = ldexp( a[k], -j->eP ) * w->def.hz * w->def.substeps;
	}
}

double lpIw_GetHingeAngle( const lpIWorld* w, int joint ) // the solve's twist (lpkSolveHinge) at the poses
{
	const lpkJoint* j = w->joints + joint;
	lpkQ4 a = lpkQuatMul( w->poses[j->bodyA].q, j->localQA ), b = lpkQuatMul( w->poses[j->bodyB].q, j->localQB );
	int64_t dot = lpkMulWide( a.x, b.x ) + lpkMulWide( a.y, b.y ) + lpkMulWide( a.z, b.z ) + lpkMulWide( a.s, b.s );
	b = dot < 0 ? lpkQ4Make( -b.x, -b.y, -b.z, -b.s ) : b; // lpkRelative's (joint.c): b on a's hemisphere
	return ldexp( lpkTwist( lpkQuatMul( lpkQ4Make( -a.x, -a.y, -a.z, a.s ), b ) ), -LPK_S_A );
}

void lpIw_SetRopeLength( lpIWorld* w, int joint, double length )
{
	lpkJoint* j = w->joints + joint;
	j->upper = Q32( fmax( length, 0.005 ), LPK_S_R );
	j->linearImpulse = lpkV3Make( 0, 0, 0 );
	j->lowerImpulse = j->upperImpulse = 0;
	w->jointDefs[joint].length = length;
}

int lpIw_GetJointWords( const lpIWorld* w, int joint, int32_t words[12] )
{
	const lpkJoint* j = w->joints + joint;
	const int32_t v[12] = { j->eP,			   j->linearImpulse.x,  j->linearImpulse.y,	 j->linearImpulse.z,
							j->angularImpulse.x, j->angularImpulse.y, j->angularImpulse.z, j->perpX,
							j->perpY,			 j->motorImpulse,	  j->lowerImpulse,	 j->upperImpulse };
	memcpy( words, v, sizeof( v ) );
	return 12;
}

// ---------------------------------------------------------------------------------------------------------------------
// Wheels (step 3c): wheel.c's tyre solve as a joint, its cast and controls given each tick (lpSolveTyres' choices)
// ---------------------------------------------------------------------------------------------------------------------

int lpIw_AddWheel( lpIWorld* w, const lpIwWheelDef* d )
{
	lpIwJointDef jd = lpIw_DefaultJointDef();
	jd.type = (int)LPK_JOINT_WHEEL, jd.bodyA = d->chassis, jd.bodyB = d->chassis == 0 ? 1 : 0;
	int k = lpIw_AddJoint( w, &jd );
	lpkJoint* j = w->joints + k;
	double h = 1.0 / ( w->def.hz * w->def.substeps ), hk = d->stiffness / ( w->def.hz * w->def.substeps ); // no fma
	double g = h * ( d->damping + hk );
	j->springBiasRate = Q32( d->stiffness / ( d->damping + hk ), LPK_S_BR );
	j->motorW = lpkV3Make( Q32( g, ExpFor( g, 30 ) ), ExpFor( g, 30 ), Q32( d->rollFactor, LPK_S_Q ) );
	j->lower = Q32( d->restLength, LPK_S_R );
	w->wheels[k] = *d;
	w->sliding[k] = w->jointOn[k] = 0;
	Joined( w );
	return k;
}

// The tick's controls (the frames lpIw_CastWheel's): lpSolveTyres' with this wheel's sliding of the last tick; an
// awake chassis wakes its dynamic ground for this step (wheel.c:569's force, b3Body_ApplyForce's wake)
void lpIw_SetWheel( lpIWorld* w, int wheel, const lpIwWheelTick* t )
{
	lpkJoint* j = w->joints + wheel;
	const lpIwWheelDef* d = w->wheels + wheel;
	int g = t->ground;
	if ( g >= 0 && ( w->flags[d->chassis] & LP_IW_AWAKE ) )
	{
		lpIw_Wake( w, g );
	}
	w->sliding[wheel] = g >= 0 && lpIw_GetWheel( w, wheel ).sliding;
	w->jointOn[wheel] = g >= 0;
	j->linearImpulse.y = j->linearImpulse.z = 0; // the tyre from zero each tick (wheel.c:440-442): an axle is null
	if ( g < 0 ) // in the air: nothing carried
	{
		j->linearImpulse = lpkV3Make( 0, 0, 0 );
		j->lowerImpulse = 0;
		return;
	}
	bool locked = t->handbrake && d->handbrake;
	double grip = d->grip * t->friction * ( w->sliding[wheel] ? d->slidingGrip : 1.0 );
	double brake = t->brake * d->brakeForce, drive = fabs( t->throttle ) * d->driveForce * t->supply;
	double cap = locked ? 0.0 : brake > 0.0 ? brake : drive; // N (0: unpowered, feed)
	j->gain = Q32( grip, LPK_S_BR );
	j->top = Q32( locked ? d->handbrakeGrip : 1.0, LPK_S_Q );
	j->feed = Q32( locked ? grip : d->rollingResistance, LPK_S_BR );
	j->target = Q32( !locked && brake <= 0.0 && drive > 0.0 ? copysign( d->maxSpeed, t->throttle ) : 0.0, LPK_S_V );
	j->flags = cap > 0.0 ? j->flags | LPK_JOINT_MOTOR : j->flags & ~LPK_JOINT_MOTOR;
	j->torqueE = ExpFor( cap, 30 );
	j->torque = Q32( cap, j->torqueE );
}

lpIwWheelState lpIw_GetWheel( const lpIWorld* w, int wheel )
{
	const lpkJoint* j = w->joints + wheel;
	double s = ldexp( w->def.hz * w->def.substeps, -j->eP ), a = s * j->linearImpulse.y, c = s * j->linearImpulse.z;
	double load = s * ( (double)j->linearImpulse.x + j->lowerImpulse );
	int64_t y = j->linearImpulse.y, z = j->linearImpulse.z; // the circle's test with no sum of products (no fma)
	bool on = w->jointOn[wheel] != 0;
	double m = sqrt( (double)( (uint64_t)( y * y ) + (uint64_t)( z * z ) ) ); // in uint64: both -2^31 fit
	bool edge = s * m >= 0.999 * ldexp( j->gain, -LPK_S_BR ) * load;
	const int32_t* g = &j->angularImpulse.x; // a dynamic ground's: a substep capped (lpkWheelReact), its tick's sum
	bool dyn = ( j->flags & LPK_SOLVE_B ) != 0u;
	bool bound = dyn && ( j->invISum.yy > 0 || g[0] != j->perpX || g[1] != j->perpY || g[2] != j->upperImpulse );
	double e = dyn ? ldexp( 1.0, -j->eP ) : 0.0, react[3] = { e * ( (double)j->invISum.xx + j->perpX ),
															  e * ( (double)j->invISum.xy + j->perpY ),
															  e * ( (double)j->invISum.xz + j->upperImpulse ) };
	lpIwWheelState r = { load, a, c, on, on && load > 0.0 && edge, { react[0], react[1], react[2] }, bound };
	return r;
}

void lpIw_RemoveJoint( lpIWorld* w, int joint )
{
	w->jointOn[joint] = 0;
	Joined( w );
}

// ---------------------------------------------------------------------------------------------------------------------
// Kernels over index ranges, each in LP_IW_CHUNKS fixed ranges (on the pool when there is one and the range is long):
// the body kernels, the narrowphase, a colour's rows and its hubs
// ---------------------------------------------------------------------------------------------------------------------

typedef struct lpIwRun
{
	uint32_t ( *solve )( const lpkSolveArgs*, uint32_t, uint32_t );
	const lpkSolveArgs* solveArgs;
	const lpkCollideArgs* collideArgs;
	uint32_t count;
	uint32_t saturations[LP_IW_CHUNKS];
	uint32_t ( *joint )( const lpkJointArgs*, uint32_t, uint32_t ); // a joint kernel (solve NULL)
	const lpkJointArgs* jointArgs;
} lpIwRun;

static void RunChunk( int c, void* context )
{
	lpIwRun* r = (lpIwRun*)context;
	uint32_t begin = (uint32_t)( (uint64_t)r->count * (uint32_t)c / LP_IW_CHUNKS );
	uint32_t end = (uint32_t)( (uint64_t)r->count * (uint32_t)( c + 1 ) / LP_IW_CHUNKS );
	r->saturations[c] = r->solve   ? r->solve( r->solveArgs, begin, end )
						: r->joint ? r->joint( r->jointArgs, begin, end )
								   : lpkCollide( r->collideArgs, begin, end );
}

lpIwLabHook lpIw_labHook = NULL;

static void RunChunks( lpIWorld* w, lpIwRun* r )
{
	if ( r->count == 0 )
	{
		return;
	}
	lpIw_labHook ? lpIw_labHook( w, r, NULL, false ) : (void)0;
	if ( w->def.pool && r->count >= LP_IW_POOLED )
	{
		lpTaskPool_ParallelFor( w->def.pool, LP_IW_CHUNKS, RunChunk, r );
	}
	else
	{
		for ( int c = 0; c < LP_IW_CHUNKS; ++c )
		{
			RunChunk( c, r );
		}
	}
	for ( int c = 0; c < LP_IW_CHUNKS; ++c )
	{
		w->stats.saturations += r->saturations[c];
	}
	lpIw_labHook ? lpIw_labHook( w, r, NULL, true ) : (void)0;
}

static lpkSolveArgs SolveArgs( lpIWorld* w, const lpkSolveParams* params, const uint32_t* list, int count )
{
	lpkSolveArgs a;
	memset( &a, 0, sizeof( a ) );
	a.start = 0;
	a.count = (uint32_t)count;
	a.params = params;
	a.list = list;
	a.manifolds = w->rows;
	a.bodies = w->states;
	a.masses = w->masses;
	a.rotations = w->rotations;
	a.copies = w->copies;
	a.gathers = w->gathers;
	a.hubs = w->hubs;
	a.entries = w->entries;
	a.pushes = w->pushes;
	return a;
}

static void Bodies( lpIWorld* w, uint32_t ( *kernel )( const lpkSolveArgs*, uint32_t, uint32_t ) )
{
	lpkSolveArgs a = SolveArgs( w, &w->params, w->awake, w->awakeCount );
	lpIwRun r = { kernel, &a, NULL, (uint32_t)w->awakeCount, { 0 } };
	RunChunks( w, &r );
}

// Every row at once (prepare, store: no row writes a body)
static void AllRows( lpIWorld* w, uint32_t ( *kernel )( const lpkSolveArgs*, uint32_t, uint32_t ) )
{
	lpkSolveArgs a = SolveArgs( w, &w->params, w->rowList, w->rowCount );
	lpIwRun r = { kernel, &a, NULL, (uint32_t)w->rowCount, { 0 } };
	RunChunks( w, &r );
}

static lpkJointArgs JointArgs( lpIWorld* w, const uint32_t* list, int count )
{
	return ( lpkJointArgs ){ 0,			 (uint32_t)count, &w->jointParams, list,	   w->joints,
							 w->states, w->masses,		  w->poses,		   w->copies, w->gathers };
}

// Every joint of the tick at once (prepare: no joint writes a body)
static void AllJoints( lpIWorld* w, uint32_t ( *kernel )( const lpkJointArgs*, uint32_t, uint32_t ) )
{
	lpkJointArgs a = JointArgs( w, w->jointList, w->jointRows );
	lpIwRun r = { NULL, NULL, NULL, (uint32_t)w->jointRows, { 0 }, kernel, &a };
	RunChunks( w, &r );
}

// The rows colour by colour, the remainder last: a colour's copied bodies copied, its manifolds and its joints (none
// shares a written body, §5), their shares gathered. A stage without a joint kernel (restitution) leaves the joints
static void Rows( lpIWorld* w, uint32_t ( *kernel )( const lpkSolveArgs*, uint32_t, uint32_t ),
				  uint32_t ( *joint )( const lpkJointArgs*, uint32_t, uint32_t ) )
{
	for ( int c = 0; c <= w->def.colours; ++c )
	{
		int hubs = w->hubStart[c + 1] - w->hubStart[c], rows = w->colourJoint[c] - w->colourStart[c];
		int joints = joint ? w->colourStart[c + 1] - w->colourJoint[c] : 0;
		lpkSolveArgs h = SolveArgs( w, &w->params, NULL, hubs );
		h.start = (uint32_t)w->hubStart[c];
		lpIwRun copy = { lpkCopyHubs, &h, NULL, (uint32_t)hubs, { 0 } };
		lpIwRun gather = { lpkGatherHubs, &h, NULL, (uint32_t)hubs, { 0 } };
		lpkSolveArgs a = SolveArgs( w, &w->params, w->order + w->colourStart[c], rows );
		lpIwRun run = { kernel, &a, NULL, (uint32_t)rows, { 0 } };
		lpkJointArgs ja = JointArgs( w, w->jointOrder + w->colourJoint[c], joints );
		lpIwRun jrun = { NULL, NULL, NULL, (uint32_t)joints, { 0 }, joint, &ja };
		if ( rows + joints > 0 )
		{
			RunChunks( w, &copy );
			RunChunks( w, &run );
			RunChunks( w, &jrun );
			RunChunks( w, &gather );
		}
	}
}

// ---------------------------------------------------------------------------------------------------------------------
// Bounds and pairs
// ---------------------------------------------------------------------------------------------------------------------

static int64_t Abs64( int64_t x )
{
	return x < 0 ? -x : x;
}

// A collider's bounds (a hull's local box turned, as Box3D's) grown by the speculative distance and, moving (the
// step's; not the queries'), by a tick's travel (linear and turning)
static void Bound( lpIWorld* w, int c, int64_t* bounds, bool moving )
{
	const lpkShape* s = w->shapes + c;
	int i = (int)w->owner[c];
	lpkV3 e = lpkV3Make( s->radius, s->radius, s->radius ); // at e_r
	lpkV3 mid = lpkRotate( w->poses[i].q, s->mid );			// a box's and a sphere's: 0
	if ( s->type == LPK_SHAPE_HULL ) // its bounding box
	{
		lpkQ4 q = w->poses[i].q;
		lpkV3 ax = lpkRotate( q, lpkV3Make( 1 << LPK_S_Q, 0, 0 ) );
		lpkV3 ay = lpkRotate( q, lpkV3Make( 0, 1 << LPK_S_Q, 0 ) );
		lpkV3 az = lpkRotate( q, lpkV3Make( 0, 0, 1 << LPK_S_Q ) );
		e = lpkV3Make( lpkSum3( lpkAbs( ax.x ), s->ext.x, lpkAbs( ay.x ), s->ext.y, lpkAbs( az.x ), s->ext.z, LPK_S_Q ),
					   lpkSum3( lpkAbs( ax.y ), s->ext.x, lpkAbs( ay.y ), s->ext.y, lpkAbs( az.y ), s->ext.z, LPK_S_Q ),
					   lpkSum3( lpkAbs( ax.z ), s->ext.x, lpkAbs( ay.z ), s->ext.y, lpkAbs( az.z ), s->ext.z, LPK_S_Q ) );
	}
	int sh = LPK_S_P - LPK_S_R + s->eR;
	int64_t grow = (int64_t)LP_IW_SPECULATIVE << ( LPK_S_P - LPK_S_S );
	int64_t travel[3] = { 0, 0, 0 };
	if ( moving && ( w->flags[i] & LP_IW_AWAKE ) )
	{
		const lpkBodyState* st = w->states + i;
		int64_t turn = (int64_t)lpkLen3( st->w ) * w->extent[i] >> LPK_S_W; // Q9.22
		int32_t v[3] = { st->v.x, st->v.y, st->v.z };
		for ( int k = 0; k < 3; ++k )
		{
			travel[k] = ( ( Abs64( v[k] ) + turn ) << ( LPK_S_P - LPK_S_V ) ) / w->def.hz;
		}
	}
	int64_t unit = (int64_t)1 << sh;
	const int64_t p[3] = { w->poses[i].p.x + mid.x * unit, w->poses[i].p.y + mid.y * unit,
						   w->poses[i].p.z + mid.z * unit };
	const int32_t ext[3] = { e.x, e.y, e.z };
	for ( int k = 0; k < 3; ++k )
	{
		int64_t r = ( (int64_t)ext[k] << sh ) + grow + travel[k];
		bounds[k] = p[k] - r;
		bounds[3 + k] = p[k] + r;
	}
}

// A static collider's seam neighbours (2e, §4: Patch's flat sides), from the one after `after`: the next, else -1
static int SeamNext( const lpIWorld* w, uint32_t s, int after )
{
	const lpkShape* sh = w->shapes + s;
	int next = -1;
	for ( uint32_t at = sh->patchStart; at < sh->patchStart + sh->patchCount; at += ( w->patches[at].edge & 255u ) + 1u )
	{
		for ( uint32_t k = 1u; k <= ( w->patches[at].edge & 255u ); ++k )
		{
			int j = (int)w->patches[at + k].edge - 1;
			next = j > after && ( next < 0 || j < next ) ? j : next;
		}
	}
	return next;
}

static int CompareKeys( const void* a, const void* b )
{
	uint64_t x = *(const uint64_t*)a, y = *(const uint64_t*)b;
	return x < y ? -1 : ( x > y ? 1 : 0 );
}

// The margin of a pair: the speculative distance, grown by its approach over the tick (§4: |vB - vA| and each body's
// turn at its farthest point, over the tick) when that is more than half the smaller inner radius of the two (Box3D's
// isFast, a static's counted infinite); a slower pair keeps the speculative distance, as Box3D's does
// Whether the time of impact sweeps collider c against collider o (Sweep, SweepHulls): c a dynamic body's, o a
// static's, with sweeps on; a sphere (its body's one collider) against anything, a hull against a hull
static bool Swept( const lpIWorld* w, int c, int o )
{
	const lpkShape* sc = w->shapes + c;
	bool shapes = sc->type == LPK_SHAPE_SPHERE ? c == w->first[w->owner[c]] :
												 sc->type == LPK_SHAPE_HULL && w->shapes[o].type == LPK_SHAPE_HULL;
	return w->def.sweep && ( w->flags[w->owner[c]] & LP_IW_DYNAMIC ) && !( w->flags[w->owner[o]] & LP_IW_DYNAMIC ) &&
		   shapes;
}

static int32_t Margin( lpIWorld* w, int ca, int cb )
{
	int32_t m = LP_IW_SPECULATIVE;
	int a = (int)w->owner[ca], b = (int)w->owner[cb];
	if ( w->def.grown && !Swept( w, ca, cb ) && !Swept( w, cb, ca ) ) // a swept pair keeps Box3D's distance
	{
		const lpkBodyState* sa = w->states + a;
		const lpkBodyState* sb = w->states + b;
		bool awakeA = ( w->flags[a] & LP_IW_AWAKE ) != 0, awakeB = ( w->flags[b] & LP_IW_AWAKE ) != 0;
		lpkV3 va = awakeA ? sa->v : lpkV3Make( 0, 0, 0 );
		lpkV3 vb = awakeB ? sb->v : lpkV3Make( 0, 0, 0 );
		int64_t speed = lpkLen3( lpkSubSat3( vb, va ) );
		speed += awakeA ? (int64_t)lpkLen3( sa->w ) * w->extent[a] >> LPK_S_W : 0;
		speed += awakeB ? (int64_t)lpkLen3( sb->w ) * w->extent[b] >> LPK_S_W : 0;
		int32_t ia = w->flags[a] & LP_IW_DYNAMIC ? w->inner[a] : LPK_MAX32;
		int32_t ib = w->flags[b] & LP_IW_DYNAMIC ? w->inner[b] : LPK_MAX32;
		int64_t grown = m + speed / w->def.hz;
		grown = speed / w->def.hz > ( ia < ib ? ia : ib ) / 2 ? grown : m;
		m = (int32_t)( grown > LPK_MAX32 / 2 ? LPK_MAX32 / 2 : grown );
	}
	return m;
}

// A body in the sweep: its min x, ties by index (a total order)
typedef struct Entry
{
	int64_t x;
	int32_t i;
} Entry;

static int CompareEntry( const void* a, const void* b )
{
	const Entry* x = (const Entry*)a;
	const Entry* y = (const Entry*)b;
	return x->x < y->x ? -1 : ( x->x > y->x ? 1 : ( x->i < y->i ? -1 : ( x->i > y->i ? 1 : 0 ) ) );
}

// The class-pair table (§3) refuses colliders a and b: one asks it (Box3D's custom filter) and their bodies' classes
// do not meet. Looked up each tick, not kept from the pair's birth: Box3D asks again whenever a proxy is made again
// (a shape recreated, a type changed), and a remade body's pairs are carried here by piece (lpIw_Remake)
static bool Refused( const lpIWorld* w, uint32_t a, uint32_t b )
{
	uint32_t ca = w->pairClass[w->owner[a]], cb = w->pairClass[w->owner[b]];
	return ( w->classed[a] | w->classed[b] ) && !( w->def.meets[ca] >> cb & 1u );
}

// Last tick's pairs and rows the table now refuses dropped, their warm starts with them (a remade body's carried, a
// sleeper's kept: Box3D destroyed them with the proxy)
static void DropRefused( lpIWorld* w )
{
	int n = 0;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		if ( !Refused( w, (uint32_t)( w->prevKeys[k] >> 32 ), (uint32_t)w->prevKeys[k] ) )
		{
			w->prev[n] = w->prev[k], w->prevKeys[n] = w->prevKeys[k];
			w->prevBirth[2 * n] = w->prevBirth[2 * k], w->prevBirth[2 * n + 1] = w->prevBirth[2 * k + 1], n += 1;
		}
	}
	w->prevCount = n, n = 0;
	for ( int k = 0; k < w->lastCount; ++k )
	{
		if ( !Refused( w, (uint32_t)( w->lastKeys[k] >> 32 ), (uint32_t)w->lastKeys[k] ) )
		{
			w->lastContacts[n] = w->lastContacts[k], w->lastKeys[n++] = w->lastKeys[k];
		}
	}
	w->lastCount = n;
}

// Sort and sweep on x over every collider in play; a pair needs an awake dynamic body, and two bodies
static void FindPairs( lpIWorld* w )
{
	DropRefused( w );
	uint64_t* order = (uint64_t*)malloc( (size_t)( w->colliders > 0 ? w->colliders : 1 ) * sizeof( uint64_t ) );
	int64_t* minx = (int64_t*)malloc( (size_t)( w->colliders > 0 ? w->colliders : 1 ) * sizeof( int64_t ) );
	int n = 0;
	for ( int i = 0; i < w->colliders; ++i )
	{
		if ( !( w->flags[w->owner[i]] & LP_IW_REMOVED ) )
		{
			Bound( w, i, w->bounds + 6 * i, true );
			minx[n] = w->bounds[6 * i];
			order[n++] = (uint64_t)i;
		}
	}
	Entry* e = (Entry*)malloc( (size_t)( n > 0 ? n : 1 ) * sizeof( Entry ) );
	for ( int k = 0; k < n; ++k )
	{
		e[k].x = minx[k];
		e[k].i = (int32_t)order[k];
	}
	qsort( e, (size_t)n, sizeof( Entry ), CompareEntry );
	w->pairCount = 0;
	for ( int k = 0; k < n; ++k )
	{
		int a = e[k].i;
		const int64_t* ba = w->bounds + 6 * a;
		for ( int j = k + 1; j < n && e[j].x <= ba[3]; ++j )
		{
			int b = e[j].i;
			const int64_t* bb = w->bounds + 6 * b;
			if ( !( ( w->flags[w->owner[a]] | w->flags[w->owner[b]] ) & LP_IW_AWAKE ) || w->owner[a] == w->owner[b] ||
				 ba[1] > bb[4] || bb[1] > ba[4] || ba[2] > bb[5] || bb[2] > ba[5] ||
				 ( w->joinedCount > 0 && IsJoined( w, w->owner[a], w->owner[b] ) ) ||
				 !( w->filter[2 * a + 1] & w->filter[2 * b] ) || !( w->filter[2 * a] & w->filter[2 * b + 1] ) || // Box3D's
				 Refused( w, (uint32_t)a, (uint32_t)b ) )
			{
				continue;
			}
			if ( w->pairCount == w->pairCapacity )
			{
				w->pairCapacity = w->pairCapacity ? 2 * w->pairCapacity : 256;
				GROW( w->pairs, w->pairCapacity );
				GROW( w->pairKeys, w->pairCapacity );
				GROW( w->pairList, w->pairCapacity );
				GROW( w->contacts, w->pairCapacity );
			}
			int lo = a < b ? a : b, hi = a < b ? b : a;
			w->pairKeys[w->pairCount++] = (uint64_t)lo << 32 | (uint64_t)hi;
		}
	}
	if ( w->pairCount > 1 )
	{
		qsort( w->pairKeys, (size_t)w->pairCount, sizeof( uint64_t ), CompareKeys );
	}
	int last = 0;
	for ( int k = 0; k < w->pairCount; ++k )
	{
		lpkPairIn* p = w->pairs + k;
		p->bodyA = (uint32_t)( w->pairKeys[k] >> 32 );
		p->bodyB = (uint32_t)w->pairKeys[k];
		p->margin = Margin( w, (int)p->bodyA, (int)p->bodyB );
		p->prev = 0u;
		p->recycle = 0u;
		w->pairList[k] = (uint32_t)k;
		while ( last < w->lastCount && w->lastKeys[last] < w->pairKeys[k] )
		{
			last += 1;
		}
		bool fast = ( ( w->flags[w->owner[p->bodyA]] | w->flags[w->owner[p->bodyB]] ) & ( LP_IW_FAST | LP_IW_REMADE ) ) != 0;
		if ( last < w->lastCount && w->lastKeys[last] == w->pairKeys[k] )
		{
			p->prev = (uint32_t)last + 1u;
			p->recycle = w->def.recycle && !fast && SeamNext( w, p->bodyA, -1 ) < 0 && SeamNext( w, p->bodyB, -1 ) < 0;
		}
	}
	free( e );
	free( order );
	free( minx );
}

typedef struct lpIwMerge
{
	int loser, winner, pair; // the static colliders, the loser's pair
} lpIwMerge;

static int CompareMerge( const void* a, const void* b ) // the latest loser first, then by pair
{
	const lpIwMerge *x = (const lpIwMerge*)a, *y = (const lpIwMerge*)b;
	return x->loser != y->loser ? ( x->loser < y->loser ? 1 : -1 ) : ( x->pair > y->pair ) - ( x->pair < y->pair );
}

// 2e (§4): a dynamic collider's manifolds with statics that meet flat on one plane (a seam) are one, the earliest
// static's (colliders in body order): each merged into its earliest neighbour touched on the same normal (within
// 2^-16), the latest first, so a row of statics ends in its first
static void Seams( lpIWorld* w )
{
	lpIwMerge* m = (lpIwMerge*)malloc( (size_t)( w->pairCount + 1 ) * sizeof( lpIwMerge ) );
	int n = 0;
	for ( int k = 0; k < w->pairCount; ++k )
	{
		uint32_t a = w->pairs[k].bodyA, b = w->pairs[k].bodyB, dB = w->flags[w->owner[b]] & LP_IW_DYNAMIC ? 1u : 0u;
		uint32_t s = dB ? a : b, d = dB ? b : a;
		for ( int j = SeamNext( w, s, -1 ); j >= 0 && j < (int)s && w->contacts[k].pointCount > 0u; )
		{
			uint64_t key = (uint64_t)( d < (uint32_t)j ? d : (uint32_t)j ) << 32 | ( d < (uint32_t)j ? (uint32_t)j : d );
			const uint64_t* at = (const uint64_t*)bsearch( &key, w->pairKeys, (size_t)w->pairCount, sizeof( uint64_t ),
														  CompareKeys );
			const lpkContactOut *c = w->contacts + k, *o = at ? w->contacts + ( at - w->pairKeys ) : NULL;
			int64_t dot = 0;
			for ( int i = 0; o && i < 3; ++i )
			{
				dot += (int64_t)( &c->normal.x )[i] * ( &o->normal.x )[i];
			}
			bool same = ( dB == ( ( (uint32_t)j < d ) ? 1u : 0u ) ) == ( dot > 0 ); // either orientation, same way out
			if ( o && o->pointCount > 0u && ( dot < 0 ? -dot : dot ) >= ( (int64_t)1 << 60 ) - ( (int64_t)1 << 44 ) && same )
			{
				m[n++] = ( lpIwMerge ){ (int)s, j, k };
				break;
			}
			j = SeamNext( w, s, j );
		}
	}
	qsort( m, (size_t)n, sizeof( lpIwMerge ), CompareMerge );
	for ( int i = 0; i < n; ++i )
	{
		uint32_t a = w->pairs[m[i].pair].bodyA, d = (int)a == m[i].loser ? w->pairs[m[i].pair].bodyB : a;
		uint32_t j = (uint32_t)m[i].winner;
		uint64_t key = (uint64_t)( d < j ? d : j ) << 32 | ( d < j ? j : d );
		int win = (int)( (const uint64_t*)bsearch( &key, w->pairKeys, (size_t)w->pairCount, sizeof( uint64_t ),
												   CompareKeys ) - w->pairKeys );
		lpkContactOut* l = w->contacts + m[i].pair;
		w->contacts[win] = lpkSeam( w->contacts[win], *l, d > j ? 1u : 0u, d > (uint32_t)m[i].loser ? 1u : 0u,
									w->cposes[j], w->cposes[m[i].loser], w->shapes[d].eR, w->shapes[j].eR,
									w->shapes[m[i].loser].eR );
		l->pointCount = 0u;
	}
	free( m );
}

// ---------------------------------------------------------------------------------------------------------------------
// Rows: this tick's points, last tick's impulses by pair key and feature id, the birth allowance
// ---------------------------------------------------------------------------------------------------------------------

// A pair's rolling resistance at a fresh narrowphase (Box3D's b3UpdateContact, contact.c:654-692): the larger of the
// colliders' resistances times the larger of their radii, a length (Q8.24); 0 when neither resists
static int32_t Rolling( const lpIWorld* w, uint32_t a, uint32_t b )
{
	int32_t most = lpkMax( w->roll[2 * a], w->roll[2 * b] );
	return most > 0 ? lpkMul( most, lpkMax( w->roll[2 * a + 1], w->roll[2 * b + 1] ), LPK_S_MS ) : 0;
}

static void MakeRows( lpIWorld* w )
{
	w->rowCount = 0;
	int old = 0;
	int32_t half = Q32( 0.5, LPK_S_S ) / w->def.hz; // the allowance's release a tick
	for ( int k = 0; k < w->pairCount; ++k )
	{
		const lpkContactOut* c = w->contacts + k;
		if ( c->pointCount == 0u )
		{
			continue;
		}
		if ( w->rowCount == w->rowCapacity )
		{
			w->rowCapacity = w->rowCapacity ? 2 * w->rowCapacity : 256;
			GROW( w->rows, w->rowCapacity );
			GROW( w->rowKeys, w->rowCapacity );
			GROW( w->rowBirth, 2 * w->rowCapacity );
			GROW( w->rowList, w->rowCapacity );
		}
		int r = w->rowCount++;
		uint64_t key = w->pairKeys[k];
		lpkManifold* m = w->rows + r;
		memset( m, 0, sizeof( *m ) );
		uint32_t ca = w->pairs[k].bodyA, cb = w->pairs[k].bodyB, a = w->owner[ca], b = w->owner[cb];
		m->bodyA = a;
		m->bodyB = b;
		// the colliders' materials, Box3D's default mixing (friction sqrt( fA fB ), restitution the larger)
		m->friction = lpkSqrt( lpkMul( w->material[2 * ca], w->material[2 * cb], LPK_S_MS ), LPK_S_MS );
		m->restitution = lpkMax( w->material[2 * ca + 1], w->material[2 * cb + 1] );
		m->normal = c->normal;
		m->pointCount = c->pointCount;
		m->flags = ( w->flags[a] & LP_IW_AWAKE ? LPK_SOLVE_A : 0u ) | ( w->flags[b] & LP_IW_AWAKE ? LPK_SOLVE_B : 0u );
		int32_t deepest = 0;
		for ( uint32_t j = 0; j < c->pointCount; ++j )
		{
			m->points[j].anchorA = c->points[j].anchorA;
			m->points[j].anchorB = c->points[j].anchorB;
			m->points[j].separation = c->points[j].separation;
			m->points[j].id = c->points[j].id;
			deepest = c->points[j].separation < deepest ? c->points[j].separation : deepest;
		}
		w->stats.points += (int)c->pointCount;
		w->stats.recycled += (int)c->recycled;
		w->stats.ties += c->recycled ? 0 : (int)c->tie;
		w->stats.reference[c->satType & 7u] += 1;
		w->stats.grownRows += w->pairs[k].margin > LP_IW_SPECULATIVE ? 1 : 0;
		w->rowKeys[r] = key;
		w->rowList[r] = (uint32_t)r;

		while ( old < w->prevCount && w->prevKeys[old] < key )
		{
			old += 1;
		}
		bool carried = old < w->prevCount && w->prevKeys[old] == key;
		const lpkManifold* p = carried ? w->prev + old : NULL;
		// the rolling resistance from a fresh narrowphase; a recycled contact keeps its row's (physics_world.c:732 skips
		// b3UpdateContact: "skips updating ... material parameters"), so a resistance set reaches it when collided again
		m->rolling = c->recycled && p ? p->rolling : Rolling( w, ca, cb );
		if ( p && w->def.carry )
		{
			m->eP = p->eP;
			m->frictionImpulse = p->frictionImpulse;
			m->twistImpulse = p->twistImpulse;
			m->rollingImpulse = m->rolling > 0 ? p->rollingImpulse : m->rollingImpulse; // none without resistance
			for ( uint32_t j = 0; j < m->pointCount; ++j )
			{
				for ( uint32_t i = 0; i < p->pointCount; ++i )
				{
					if ( p->points[i].id == m->points[j].id )
					{
						m->points[j].normalImpulse = p->points[i].normalImpulse;
					}
				}
			}
		}
		// the birth allowance (§4): a row of a body born this tick keeps its deepest overlap, released at 0.5 m/s
		bool born = ( w->born[a] == w->tick && w->tick > 0 ) || ( w->born[b] == w->tick && w->tick > 0 );
		w->rowBirth[2 * r] = p ? w->prevBirth[2 * old] : ( born ? deepest : 0 );
		w->rowBirth[2 * r + 1] = p ? w->prevBirth[2 * old + 1] : w->tick;
		if ( w->def.allowance )
		{
			int64_t a0 = (int64_t)w->rowBirth[2 * r] + (int64_t)half * ( w->tick - w->rowBirth[2 * r + 1] );
			m->allowance = (int32_t)( a0 < 0 ? a0 : 0 );
		}
		w->stats.deepest = fmax( w->stats.deepest, -ldexp( (double)deepest, -LPK_S_S ) );

		// a sleeper in a row with an awake body wakes when the tick ends (solved as static until then)
		if ( ( w->flags[a] & LP_IW_AWAKE ) && ( w->flags[b] & LP_IW_DYNAMIC ) && !( w->flags[b] & LP_IW_AWAKE ) )
		{
			w->flags[b] |= LP_IW_WAKE;
		}
		if ( ( w->flags[b] & LP_IW_AWAKE ) && ( w->flags[a] & LP_IW_DYNAMIC ) && !( w->flags[a] & LP_IW_AWAKE ) )
		{
			w->flags[a] |= LP_IW_WAKE;
		}
	}
}

// A sleeper touched by an awake body wakes this tick with its whole island, after the narrow phase and before the solve
// (Box3D's b3LinkContact, physics_world.c:985, waking the set: island.c:207, b3WakeSolverSet at solver_set.c:36): at
// rest, its rows kept while it slept (both bodies asleep or static last tick) back as they were kept, warm and not
// collided again (solver_set.c:146, "Transfer touching contacts"), merged into the tick's by key
static void Restore( lpIWorld* w )
{
	uint8_t* island = (uint8_t*)calloc( (size_t)( w->count > 0 ? w->count : 1 ), 1 );
	int from = w->awakeCount, n = 0;
	for ( int i = 0; i < w->count; ++i ) // a sleeper's island is its root's (lpIw_Wake's, or a new body's: its own)
	{
		uint8_t woken = ( w->flags[i] & ( LP_IW_WAKE | LP_IW_AWAKE ) ) == LP_IW_WAKE ? 1u : 0u;
		island[w->island[i] >= 0 ? w->island[i] : i] |= woken;
	}
	for ( int i = 0; i < w->count; ++i )
	{
		uint8_t f = w->flags[i];
		int root = w->island[i] >= 0 ? w->island[i] : i;
		if ( ( f & LP_IW_DYNAMIC ) && !( f & ( LP_IW_AWAKE | LP_IW_REMOVED ) ) && island[root] )
		{
			w->flags[i] = (uint8_t)( ( f | LP_IW_AWAKE ) & ~LP_IW_WAKE );
			w->still[i] = 0, w->island[i] = -1, w->rotations[i] = w->poses[i].q;
			w->states[i].v = lpkV3Make( 0, 0, 0 ), w->states[i].w = lpkV3Make( 0, 0, 0 );
			memset( w->pushes + i, 0, sizeof( lpkBodyPush ) );
			w->awake[w->awakeCount++] = (uint32_t)i;
		}
	}
	memset( island, 0, (size_t)( w->count > 0 ? w->count : 1 ) );
	for ( int k = 0; k < w->awakeCount; ++k )
	{
		island[w->awake[k]] = (uint8_t)( k < from ? 1 : 2 ); // awake when the tick began, or woken now
	}
	int* back = (int*)malloc( (size_t)( w->prevCount > 0 ? w->prevCount : 1 ) * sizeof( int ) );
	for ( int k = 0; k < w->prevCount && w->awakeCount > from; ++k )
	{
		uint8_t a = island[w->prev[k].bodyA], b = island[w->prev[k].bodyB];
		bool gone = ( w->flags[w->prev[k].bodyA] | w->flags[w->prev[k].bodyB] ) & LP_IW_REMOVED;
		back[n] = k;
		n += !gone && ( ( a | b ) & 1u ) == 0u && ( ( a | b ) & 2u ) != 0u ? 1 : 0;
	}
	if ( w->awakeCount > from )
	{
		lpkSolveArgs args = SolveArgs( w, &w->params, w->awake + from, w->awakeCount - from );
		lpIwRun run = { lpkPrepareBodies, &args, NULL, (uint32_t)( w->awakeCount - from ), { 0 } };
		RunChunks( w, &run );
	}
	while ( w->rowCount + n > w->rowCapacity )
	{
		w->rowCapacity = w->rowCapacity ? 2 * w->rowCapacity : 256;
		GROW( w->rows, w->rowCapacity );
		GROW( w->rowKeys, w->rowCapacity );
		GROW( w->rowBirth, 2 * w->rowCapacity );
		GROW( w->rowList, w->rowCapacity );
	}
	int32_t half = Q32( 0.5, LPK_S_S ) / w->def.hz;
	for ( int r = w->rowCount - 1, j = n - 1, out = w->rowCount + n - 1; out >= 0; --out ) // merged from the back
	{
		bool kept = j >= 0 && ( r < 0 || w->prevKeys[back[j]] > w->rowKeys[r] );
		if ( !kept )
		{
			w->rows[out] = w->rows[r], w->rowKeys[out] = w->rowKeys[r];
			w->rowBirth[2 * out] = w->rowBirth[2 * r], w->rowBirth[2 * out + 1] = w->rowBirth[2 * r + 1], r -= 1;
			continue;
		}
		const lpkManifold* p = w->prev + back[j];
		lpkManifold* m = w->rows + out;
		memset( m, 0, sizeof( *m ) ); // as MakeRows makes a carried row, from the kept points
		m->bodyA = p->bodyA, m->bodyB = p->bodyB, m->friction = p->friction, m->restitution = p->restitution;
		m->normal = p->normal, m->pointCount = p->pointCount;
		m->rolling = p->rolling; // kept as the row was (Box3D's woken contacts are not collided again)
		for ( uint32_t i = 0; i < p->pointCount; ++i )
		{
			m->points[i].anchorA = p->points[i].anchorA, m->points[i].anchorB = p->points[i].anchorB;
			m->points[i].separation = p->points[i].separation, m->points[i].id = p->points[i].id;
			m->points[i].normalImpulse = w->def.carry ? p->points[i].normalImpulse : 0;
		}
		if ( w->def.carry )
		{
			m->eP = p->eP, m->frictionImpulse = p->frictionImpulse, m->twistImpulse = p->twistImpulse;
			m->rollingImpulse = m->rolling > 0 ? p->rollingImpulse : m->rollingImpulse;
		}
		w->rowKeys[out] = w->prevKeys[back[j]];
		w->rowBirth[2 * out] = w->prevBirth[2 * back[j]], w->rowBirth[2 * out + 1] = w->prevBirth[2 * back[j] + 1];
		if ( w->def.allowance )
		{
			int64_t a0 = (int64_t)w->rowBirth[2 * out] + (int64_t)half * ( w->tick - w->rowBirth[2 * out + 1] );
			m->allowance = (int32_t)( a0 < 0 ? a0 : 0 );
		}
		j -= 1;
	}
	w->rowCount += n;
	for ( int r = 0; r < w->rowCount; ++r ) // the woken bodies solved from now on
	{
		lpkManifold* m = w->rows + r;
		m->flags = ( w->flags[m->bodyA] & LP_IW_AWAKE ? LPK_SOLVE_A : 0u ) |
				   ( w->flags[m->bodyB] & LP_IW_AWAKE ? LPK_SOLVE_B : 0u );
		w->rowList[r] = (uint32_t)r;
	}
	free( back );
	free( island );
}

// The tick's joints: those with a body awake (a sleeper joined to an awake body wakes when the tick ends, solved as
// static until then), in index order; the colouring's arrays for the rows and the joints
static void ListJoints( lpIWorld* w )
{
	w->jointRows = 0;
	for ( int k = 0; k < w->jointCount; ++k )
	{
		lpkJoint* j = w->joints + k;
		uint8_t fa = w->flags[j->bodyA], fb = w->flags[j->bodyB];
		if ( !w->jointOn[k] || ( ( fa | fb ) & LP_IW_REMOVED ) || !( ( fa | fb ) & LP_IW_AWAKE ) )
		{
			continue;
		}
		w->flags[j->bodyA] |= ( fb & LP_IW_AWAKE ) && ( fa & LP_IW_DYNAMIC ) && !( fa & LP_IW_AWAKE ) ? LP_IW_WAKE : 0u;
		w->flags[j->bodyB] |= ( fa & LP_IW_AWAKE ) && ( fb & LP_IW_DYNAMIC ) && !( fb & LP_IW_AWAKE ) ? LP_IW_WAKE : 0u;
		uint32_t kept = j->flags & ( LPK_JOINT_SPRING | LPK_JOINT_LIMIT | LPK_JOINT_MOTOR );
		j->flags = kept | ( fa & LP_IW_AWAKE ? LPK_SOLVE_A : 0u ) | ( fb & LP_IW_AWAKE ? LPK_SOLVE_B : 0u );
		j->gather = (uint32_t)( w->rowCount + w->jointRows );
		w->jointList[w->jointRows++] = (uint32_t)k;
	}
	w->stats.joints = w->jointRows;
	int n = w->rowCount + w->jointRows;
	if ( n > w->colourCapacity )
	{
		w->colourCapacity = 2 * n;
		GROW( w->order, w->colourCapacity );
		GROW( w->colour, w->colourCapacity );
		GROW( w->hubSide, w->colourCapacity );
		GROW( w->gathers, w->colourCapacity );
		GROW( w->jointOrder, w->colourCapacity );
	}
}

// ---------------------------------------------------------------------------------------------------------------------
// The colouring (§5): Jones-Plassmann over the rows that share a written body, priority lpMix64( key ) with ties by
// key, first fit, at most C colours in R rounds; the rest are the remainder (Jacobi with mass splitting). A row is
// deferred when its heavier body H has more than C rows and R_c times the other's mass: coloured on the lighter body
// alone, it reads H's copy of its colour and H takes the rows' gathered shares once the colour ends
// ---------------------------------------------------------------------------------------------------------------------

// m_h >= R_c m_l, from the mantissas (each in [2^30, 2^31)): invMass_l 2^(eM_h - eM_l) >= R_c invMass_h
static bool Heavier( const lpIWorld* w, uint32_t h, uint32_t l )
{
	int d = w->masses[h].eM - w->masses[l].eM;
	uint64_t a = (uint64_t)w->masses[l].invMass, b = (uint64_t)w->def.deferRatio * (uint64_t)w->masses[h].invMass;
	return d > 20 ? true : d < -20 ? false : ( d >= 0 ? a << d >= b : a >= b << -d );
}

// A row of the colouring: a manifold (r below rowCount) or the tick's joint r - rowCount
typedef struct Row
{
	uint32_t* flags;
	uint32_t* split;
	uint32_t a, b;
} Row;

static Row RowAt( lpIWorld* w, int r )
{
	if ( r < w->rowCount )
	{
		lpkManifold* m = w->rows + r;
		return ( Row ){ &m->flags, &m->split, m->bodyA, m->bodyB };
	}
	lpkJoint* j = w->joints + w->jointList[r - w->rowCount];
	return ( Row ){ &j->flags, &j->split, j->bodyA, j->bodyB };
}

// The bodies a row is coloured on: written and not its deferred hub
static int Nodes( lpIWorld* w, int r, uint32_t node[2] )
{
	Row m = RowAt( w, r );
	int n = 0;
	if ( ( *m.flags & LPK_SOLVE_A ) && w->hubSide[r] != 1 )
	{
		node[n++] = m.a;
	}
	if ( ( *m.flags & LPK_SOLVE_B ) && w->hubSide[r] != 2 )
	{
		node[n++] = m.b;
	}
	return n;
}

// Joints first, wheels first of them by falling index (on the static ground they take colours from the top down, so
// they are solved in index order, wheel.c's: an axle's split between its wheels follows it, §14), then by priority
// lpMix64( key ), ties by key (a joint's key is its index)
static bool Before( const lpIWorld* w, int r, int s )
{
	bool jr = r >= w->rowCount, js = s >= w->rowCount;
	uint64_t kr = jr ? w->jointList[r - w->rowCount] : w->rowKeys[r];
	uint64_t ks = js ? w->jointList[s - w->rowCount] : w->rowKeys[s];
	uint64_t a = lpMix64( kr ), b = lpMix64( ks );
	bool wr = jr && w->joints[kr].type == LPK_JOINT_WHEEL, ws = js && w->joints[ks].type == LPK_JOINT_WHEEL;
	return jr != js ? jr : wr != ws ? wr : wr ? kr > ks : a != b ? a > b : kr < ks;
}

static void JonesPlassmann( lpIWorld* w )
{
	int C = w->def.colours, open = w->rowCount + w->jointRows;
	uint32_t* list = w->order; // the uncoloured rows
	for ( int r = 0; r < open; ++r )
	{
		list[r] = (uint32_t)r;
		w->colour[r] = -1;
	}
	for ( int round = 0; round < w->def.rounds && open > 0; ++round )
	{
		uint32_t node[2];
		for ( int k = 0; k < open; ++k )
		{
			for ( int n = Nodes( w, (int)list[k], node ), i = 0; i < n; ++i )
			{
				w->best[node[i]] = -1;
			}
		}
		for ( int k = 0; k < open; ++k )
		{
			int r = (int)list[k];
			for ( int n = Nodes( w, r, node ), i = 0; i < n; ++i )
			{
				w->best[node[i]] = w->best[node[i]] < 0 || Before( w, r, w->best[node[i]] ) ? r : w->best[node[i]];
			}
		}
		int left = 0;
		for ( int k = 0; k < open; ++k )
		{
			int r = (int)list[k], n = Nodes( w, r, node );
			bool local = true;
			uint32_t taken = 0;
			for ( int i = 0; i < n; ++i )
			{
				local = local && w->best[node[i]] == r;
				taken |= w->used[node[i]];
			}
			if ( !local )
			{
				list[left++] = (uint32_t)r;
				continue;
			}
			int c = 0;
			while ( c < C && ( taken >> c & 1u ) )
			{
				c += 1;
			}
			// a row with a static body takes the highest colour free for its body, so a body's static rows are solved
			// after its dynamic ones as a rule (Box3D's constraint_graph.c:115, §5); never colour 0, none free in
			// 1..C-1: the remainder (Box3D's overflow)
			Row sm = RowAt( w, r );
			if ( !( w->flags[sm.a] & LP_IW_DYNAMIC ) || !( w->flags[sm.b] & LP_IW_DYNAMIC ) )
			{
				c = C - 1;
				while ( c >= 1 && ( taken >> c & 1u ) )
				{
					c -= 1;
				}
				c = c < 1 ? C : c;
			}
			w->colour[r] = c; // c == C: the remainder
			for ( int i = 0; i < n && c < C; ++i )
			{
				w->used[node[i]] |= 1u << c;
			}
		}
		open = left;
		w->stats.rounds = round + 1;
	}
	for ( int k = 0; k < open; ++k )
	{
		w->colour[list[k]] = C;
	}
}

static int CompareItems( const void* a, const void* b )
{
	uint64_t x = *(const uint64_t*)a, y = *(const uint64_t*)b;
	return x < y ? -1 : x > y;
}

static void AddItem( lpIWorld* w, int* count, uint64_t c, uint32_t body, int r, int side )
{
	if ( *count == w->itemCapacity )
	{
		w->itemCapacity = w->itemCapacity ? 2 * w->itemCapacity : 1024;
		GROW( w->items, w->itemCapacity );
		GROW( w->entries, w->itemCapacity );
		GROW( w->hubs, w->itemCapacity );
	}
	w->items[( *count )++] = c << 59 | (uint64_t)body << 32 | (uint64_t)( 2 * r + side );
}

// The copied bodies by colour: a deferred row's hub; in the remainder, every written body with two or more rows there.
// Returns false when a hub has more than LPK_GATHER_MAX rows in a colour (the rest moved to the remainder: again)
static bool Gathers( lpIWorld* w )
{
	int C = w->def.colours, count = 0;
	for ( int r = 0; r < w->rowCount + w->jointRows; ++r )
	{
		Row m = RowAt( w, r );
		bool rest = w->colour[r] == C;
		if ( ( *m.flags & LPK_SOLVE_A ) && ( rest || w->hubSide[r] == 1 ) )
		{
			AddItem( w, &count, (uint64_t)w->colour[r], m.a, r, 0 );
		}
		if ( ( *m.flags & LPK_SOLVE_B ) && ( rest || w->hubSide[r] == 2 ) )
		{
			AddItem( w, &count, (uint64_t)w->colour[r], m.b, r, 1 );
		}
		*m.flags &= ~( LPK_COPY_A | LPK_COPY_B );
		*m.split = 0;
	}
	if ( count > 0 )
	{
		qsort( w->items, (size_t)count, sizeof( uint64_t ), CompareItems );
	}
	int hubs = 0, entries = 0, c = 0;
	bool again = false;
	w->hubStart[0] = 0;
	for ( int k = 0; k < count; )
	{
		int end = k + 1;
		while ( end < count && w->items[end] >> 32 == w->items[k] >> 32 )
		{
			end += 1;
		}
		int colour = (int)( w->items[k] >> 59 ), n = end - k;
		uint32_t body = (uint32_t)( w->items[k] >> 32 ) & 0x7ffffffu;
		for ( int i = k + LPK_GATHER_MAX; colour < C && i < end; ++i )
		{
			w->colour[(uint32_t)w->items[i] >> 1] = C;
			again = true;
		}
		while ( c < colour )
		{
			w->hubStart[++c] = hubs;
		}
		if ( n >= 2 || colour < C ) // a body with one row in the remainder is written live
		{
			w->hubs[hubs++] = (lpkHub){ body, (uint32_t)entries, (uint32_t)n, 0u };
			w->stats.splitBodies += colour == C;
		}
		for ( int i = k; i < end; ++i )
		{
			uint32_t e = (uint32_t)w->items[i];
			Row m = RowAt( w, (int)( e >> 1 ) );
			if ( n >= 2 || colour < C )
			{
				w->entries[entries++] = e;
				*m.flags |= e & 1u ? LPK_COPY_B : LPK_COPY_A;
				*m.split |= (uint32_t)( n < 65535 ? n : 65535 ) << ( e & 1u ? 16 : 0 );
			}
		}
		k = end;
	}
	while ( c <= C )
	{
		w->hubStart[++c] = hubs;
	}
	return !again;
}

static void Colour( lpIWorld* w )
{
	int C = w->def.colours, N = w->rowCount + w->jointRows;
	memset( w->degree, 0, (size_t)w->count * sizeof( int32_t ) );
	memset( w->used, 0, (size_t)w->count * sizeof( uint32_t ) );
	for ( int r = 0; r < N; ++r )
	{
		Row m = RowAt( w, r );
		w->degree[m.a] += ( *m.flags & LPK_SOLVE_A ) ? 1 : 0;
		w->degree[m.b] += ( *m.flags & LPK_SOLVE_B ) ? 1 : 0;
	}
	for ( int r = w->rowCount; r < N; ++r )
	{
		w->hubSide[r] = 0; // a joint is never deferred
	}
	for ( int r = 0; r < w->rowCount; ++r )
	{
		const lpkManifold* m = w->rows + r;
		uint32_t a = m->bodyA, b = m->bodyB;
		bool both = ( m->flags & LPK_SOLVE_A ) && ( m->flags & LPK_SOLVE_B ) && w->def.deferRatio > 0;
		bool deferA = both && w->degree[a] > C && Heavier( w, a, b );
		w->hubSide[r] = deferA ? 1 : both && w->degree[b] > C && Heavier( w, b, a ) ? 2 : 0;
		w->stats.deferred += w->hubSide[r] != 0;
	}
	JonesPlassmann( w );
	while ( !Gathers( w ) )
	{
		w->stats.splitBodies = 0;
	}
	// the rows by colour, in key order within one (a colour's joints after its manifolds)
	memset( w->colourStart, 0, sizeof( w->colourStart ) );
	for ( int r = 0; r < N; ++r )
	{
		w->colourStart[w->colour[r] + 1] += 1;
	}
	for ( int c = 0; c <= C; ++c )
	{
		w->colourStart[c + 1] += w->colourStart[c];
		w->stats.colours += c < C && w->colourStart[c + 1] > w->colourStart[c];
	}
	int at[LP_IW_MAX_COLOURS + 1];
	memcpy( at, w->colourStart, sizeof( at ) );
	for ( int r = 0; r < N; ++r )
	{
		w->order[at[w->colour[r]]++] = (uint32_t)r;
	}
	for ( int c = 0; c <= C; ++c )
	{
		w->colourJoint[c] = w->colourStart[c + 1];
		for ( int k = w->colourStart[c + 1] - 1; k >= w->colourStart[c] && (int)w->order[k] >= w->rowCount; --k )
		{
			w->colourJoint[c] = k;
			w->jointOrder[k] = w->jointList[(int)w->order[k] - w->rowCount];
		}
	}
	w->stats.remainder = w->colourStart[C + 1] - w->colourStart[C];
	for ( int c = 0; c < C; ++c )
	{
		w->stats.hubs += w->hubStart[c + 1] - w->hubStart[c];
	}
}

// ---------------------------------------------------------------------------------------------------------------------
// A body moved back to its time of impact t (Q1.30) by dp, its velocity less the gravity of the tick's part it lost
// (Box3D's time loss, solver.c:568-575: gravity only)
static void TimeOfImpact( lpIWorld* w, int i, int32_t t, lpkV3 dp )
{
	lpkBodyState* st = w->states + i;
	w->stats.sweepHits += 1;
	st->dp = dp;
	lpkV3 g = lpkV3Make( 0, w->masses[i].gravity * w->def.substeps, 0 ); // its g over a substep, n of them a tick
	st->v = lpkSubSat3( st->v, lpkMulSV( ( 1 << 30 ) - t, g, 30 ) );
}

// Spheres swept against statics (§4, R1): conservative advancement from the step's start to its end, stopped one
// linear slop short of the surface; the body moved back to its time of impact (TimeOfImpact)
// ---------------------------------------------------------------------------------------------------------------------

// The gap between a sphere's centre c (in the static's frame, P units at e_p) and a static shape, less the radius
static int32_t Gap( const lpkShape* s, const lpkHullFace* faces, lpkV3 c, int32_t radius, int ep, lpkV3* axis, int32_t* sep )
{
	lpkV3 e = lpkV3Make( lpkRescale( s->ext.x, ep - s->eR ), lpkRescale( s->ext.y, ep - s->eR ),
						 lpkRescale( s->ext.z, ep - s->eR ) );
	lpkV3 d = c;
	int32_t plane = -LPK_MAX32;
	for ( uint32_t f = 0; f < s->faceCount && s->type == LPK_SHAPE_HULL; ++f ) // the farthest face plane: the other
	{																			// bound, a box's no larger than its own
		const lpkHullFace* h = faces + s->faceStart + f;
		int32_t at = lpkSubSat( lpkDot3( h->normal, c, LPK_S_Q ), lpkRescale( h->offset, ep - s->eR ) );
		*axis = at > plane ? h->normal : *axis, plane = lpkMax( plane, at );
	}
	if ( s->type == LPK_SHAPE_HULL ) // its bounding box and its face planes: lower bounds on the gap
	{
		lpkV3 m = lpkV3Make( lpkRescale( s->mid.x, ep - s->eR ), lpkRescale( s->mid.y, ep - s->eR ),
							 lpkRescale( s->mid.z, ep - s->eR ) );
		d = lpkSubSat3( c, lpkV3Make( lpkClamp( c.x, m.x - e.x, m.x + e.x ), lpkClamp( c.y, m.y - e.y, m.y + e.y ),
									  lpkClamp( c.z, m.z - e.z, m.z + e.z ) ) );
	}
	else
	{
		radius = lpkAddSat( radius, lpkRescale( s->radius, ep - s->eR ) );
	}
	*sep = s->type == LPK_SHAPE_HULL ? lpkSubSat( plane, radius ) : -1;
	return lpkMax( lpkSubSat( lpkLen3( d ), radius ), lpkSubSat( plane, radius ) );
}

static void Sweep( lpIWorld* w, int i )
{
	const lpkShape* s = w->shapes + w->first[i]; // a sphere: its body's one collider
	lpkBodyState* st = w->states + i;
	int32_t moved = lpkLen3( st->dp ); // Q5.26
	if ( s->type != LPK_SHAPE_SPHERE || moved <= lpkRescale( s->radius, LPK_S_R - s->eR - LPK_S_DP + 1 ) )
	{
		return; // Box3D's isFast: more than half its smallest extent in the step
	}
	w->stats.sweeps += 1;
	int64_t best = (int64_t)1 << 30; // the earliest time of impact, Q0.30
	for ( int k = 0; k < w->pairCount; ++k )
	{
		int a = (int)w->pairs[k].bodyA, b = (int)w->pairs[k].bodyB, c = w->first[i];
		int o = a == c ? b : ( b == c ? a : -1 );
		if ( o < 0 || !Swept( w, c, o ) )
		{
			continue;
		}
		const lpkShape* so = w->shapes + o;
		int ep = ( s->eR > so->eR ? s->eR : so->eR ) + 2;
		int sh = LPK_S_P - LPK_S_R + ep;
		lpkPose po = w->cposes[o];
		int64_t dw[3] = { w->poses[i].p.x - po.p.x, w->poses[i].p.y - po.p.y, w->poses[i].p.z - po.p.z };
		int64_t lim = (int64_t)1 << ( 29 + sh ); // as narrow.c: past it the pair has no contact
		if ( Abs64( dw[0] ) >= lim || Abs64( dw[1] ) >= lim || Abs64( dw[2] ) >= lim )
		{
			continue; // farther than the pair's range: its bounds cannot overlap the sweep
		}
		lpkV3 c0 =
			lpkInvRotate( po.q, lpkV3Make( (int32_t)( dw[0] >> sh ), (int32_t)( dw[1] >> sh ), (int32_t)( dw[2] >> sh ) ) );
		lpkV3 d = lpkInvRotate( po.q, lpkV3Make( lpkRescale( st->dp.x, LPK_S_DP - LPK_S_R + ep ),
												 lpkRescale( st->dp.y, LPK_S_DP - LPK_S_R + ep ),
												 lpkRescale( st->dp.z, LPK_S_DP - LPK_S_R + ep ) ) );
		int32_t len = lpkLen3( d );
		int32_t radius = lpkRescale( s->radius, ep - s->eR );
		int32_t slop = lpkRescale( LP_IW_SLOP, LPK_S_S - LPK_S_R + ep );
		lpkV3 n = lpkV3Make( 0, 0, 0 );
		int32_t sep = -1;
		if ( len <= 0 || Gap( so, w->hullFaces, c0, radius, ep, &n, &sep ) <= slop )
		{
			continue; // touching at the start: the rows hold it
		}
		int64_t t = 0;
		for ( int iter = 0; iter < 32 && t < best; ++iter )
		{
			lpkV3 c = lpkAddSat3( c0, lpkMulSV( (int32_t)t, d, 30 ) );
			int32_t gap = Gap( so, w->hullFaces, c, radius, ep, &n, &sep );
			if ( gap <= slop )
			{
				best = t;
				break;
			}
			// Box3D's separating axis (distance.c:1764-1830): the farthest face plane bounds the gap all the sweep long,
			// its separation linear in t, so the time it falls to the target is safe and found at once
			int32_t rate = -lpkDot3( n, d, LPK_S_Q );
			if ( sep > slop && rate <= 0 )
			{
				break; // moving off the plane: no impact
			}
			int64_t ahead = sep > slop ? ( (int64_t)( sep - slop / 2 ) << 30 ) / rate : 0;
			int64_t step = ( (int64_t)( gap - slop / 2 ) << 30 ) / len;
			t += ahead > step ? ahead : step;
		}
	}
	if ( best < ( (int64_t)1 << 30 ) )
	{
		TimeOfImpact( w, i, (int32_t)best, lpkMulSV( (int32_t)best, st->dp, 30 ) );
	}
}

// Hulls swept against static hulls (§4, 2c): a fast hull (Box3D's isFast, solver.c:727-780: the larger of the step's
// motion, its move and twice its turn at the farthest point, and its speed over a tick, past half its inner extent)
// against each static hull it has a pair with, through lpkSweep; the body moved to the least time of impact, its
// velocity less the gravity of the tick it lost, as the sphere's
// Box3D's maxMotion (solver.c:775-780): the tick's move, its turn at the farthest point twice, or its speed's, Q9.22
static int64_t Motion( const lpIWorld* w, int i )
{
	const lpkBodyState* st = w->states + i;
	int64_t turn = (int64_t)lpkLen3( lpkV3Make( st->dq.x, st->dq.y, st->dq.z ) ) * w->extent[i] >> ( LPK_S_Q - 1 );
	int64_t moved = ( lpkLen3( st->dp ) >> ( LPK_S_DP - LPK_S_S ) ) + turn;
	int64_t speed = ( lpkLen3( st->v ) + ( (int64_t)lpkLen3( st->w ) * w->extent[i] >> LPK_S_W ) ) / w->def.hz;
	return moved > speed ? moved : speed;
}

static void SweepHulls( lpIWorld* w )
{
	int n = 0;
	for ( int k = 0; k < w->awakeCount; ++k )
	{
		int i = (int)w->awake[k];
		const lpkBodyState* st = w->states + i;
		if ( w->shapes[w->first[i]].type != LPK_SHAPE_HULL || Motion( w, i ) <= w->inner[i] / 2 )
		{
			continue;
		}
		w->stats.sweeps += 1;
		for ( int p = 0; p < w->pairCount; ++p ) // each of its colliders against each static hull it has a pair with
		{
			int a = (int)w->pairs[p].bodyA, b = (int)w->pairs[p].bodyB;
			int f = (int)w->owner[a] == i ? a : ( (int)w->owner[b] == i ? b : -1 ), o = f == a ? b : a;
			if ( f >= 0 && Swept( w, f, o ) )
			{
				if ( n == w->sweepCapacity )
				{
					w->sweepCapacity = w->sweepCapacity ? 2 * w->sweepCapacity : 64;
					GROW( w->sweepItems, w->sweepCapacity );
				}
				lpkSweepItem* it = w->sweepItems + n++;
				memset( it, 0, sizeof( *it ) );
				it->fast = (uint32_t)f;
				it->other = (uint32_t)o;
				it->dp = st->dp;
				it->q1 = lpkQuatNormalize( lpkQuatMul( st->dq, w->poses[i].q ) ); // as Finalize
			}
		}
	}
	lpkCollideArgs ca = { 0, (uint32_t)n, w->shapes, w->cposes, NULL, NULL, NULL, NULL, w->hullVertices, w->hullFaces,
						  w->hullEdges, w->sweepItems };
	lpIw_labHook ? lpIw_labHook( w, NULL, &ca, false ) : (void)0;
	w->stats.saturations += lpkSweep( &ca, 0, (uint32_t)n );
	lpIw_labHook ? lpIw_labHook( w, NULL, &ca, true ) : (void)0;
	for ( int k = 0; k < n; )
	{
		int end = k, best = k, i = (int)w->owner[w->sweepItems[k].fast];
		for ( ; end < n && (int)w->owner[w->sweepItems[end].fast] == i; ++end )
		{
			const lpkSweepItem* it = w->sweepItems + end;
			best = it->fraction < w->sweepItems[best].fraction ? end : best;
			w->stats.sweepIterations += (int)it->iterations;
			w->stats.sweepIterationsMax = lpkMax( w->stats.sweepIterationsMax, (int32_t)it->iterations );
			w->stats.sweepCapped += (int)it->capped;
		}
		if ( w->sweepItems[best].fraction < 1 << LPK_S_Q )
		{
			TimeOfImpact( w, i, w->sweepItems[best].fraction, w->sweepItems[best].dp );
			w->states[i].dq = w->sweepItems[best].dq;
		}
		k = end;
	}
}

// ---------------------------------------------------------------------------------------------------------------------
// The step
// ---------------------------------------------------------------------------------------------------------------------

static int Find( int32_t* parent, int i )
{
	while ( parent[i] != i )
	{
		parent[i] = parent[parent[i]];
		i = parent[i];
	}
	return i;
}

// Poses from the deltas, still counters (|v|^2 + |extent w|^2 under the sleep speed's square), islands over rows
// between dynamic bodies, and sleep for an island whose bodies were all still for 30 ticks
static void Finalize( lpIWorld* w )
{
	for ( int k = 0; k < w->awakeCount; ++k )
	{
		int i = (int)w->awake[k];
		lpkBodyState* s = w->states + i;
		lpkPose* p = w->poses + i;
		p->p = lpkPosAdd( p->p, s->dp );
		p->q = lpkQuatNormalize( lpkQuatMul( s->dq, p->q ) );
		s->dp = lpkV3Make( 0, 0, 0 );
		s->dq = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );
		int64_t speed = lpIw_Speed( w, i );
		w->still[i] = speed <= w->sleepSpeed[i] ? w->still[i] + 1 : 0;
	}
	for ( int i = 0; i < w->count; ++i )
	{
		w->parent[i] = i;
	}
	for ( int r = 0; r < w->rowCount; ++r )
	{
		int a = (int)w->rows[r].bodyA, b = (int)w->rows[r].bodyB;
		if ( ( w->flags[a] & LP_IW_DYNAMIC ) && ( w->flags[b] & LP_IW_DYNAMIC ) )
		{
			int ra = Find( w->parent, a ), rb = Find( w->parent, b );
			w->parent[ra > rb ? ra : rb] = ra < rb ? ra : rb;
		}
	}
	for ( int k = 0; k < w->jointCount; ++k ) // joints join islands too (through dynamic bodies)
	{
		int a = (int)w->joints[k].bodyA, b = (int)w->joints[k].bodyB;
		if ( w->jointOn[k] && ( w->flags[a] & LP_IW_DYNAMIC ) && ( w->flags[b] & LP_IW_DYNAMIC ) )
		{
			int ra = Find( w->parent, a ), rb = Find( w->parent, b );
			w->parent[ra > rb ? ra : rb] = ra < rb ? ra : rb;
		}
	}
	// an island stays awake while a body in it is not still or a sleeper it touches is to wake (Box3D's island merge:
	// a sleeper touched by an awake body always wakes, so an island never falls asleep holding one)
	uint8_t* busy = (uint8_t*)calloc( (size_t)( w->count > 0 ? w->count : 1 ), 1 );
	uint8_t* wakeIsland = (uint8_t*)calloc( (size_t)( w->count > 0 ? w->count : 1 ), 1 );
	for ( int i = 0; i < w->count; ++i )
	{
		uint8_t f = w->flags[i];
		if ( f & LP_IW_AWAKE )
		{
			busy[Find( w->parent, i )] |= !w->def.sleep || w->still[i] < LP_IW_SLEEP_TICKS ? 1u : 0u;
		}
		else if ( f & LP_IW_WAKE )
		{
			busy[Find( w->parent, i )] = 1u;
			wakeIsland[w->island[i]] = 1u;
		}
	}
	for ( int i = 0; i < w->count; ++i )
	{
		uint8_t f = w->flags[i];
		if ( ( f & LP_IW_DYNAMIC ) && !( f & LP_IW_AWAKE ) && wakeIsland[w->island[i]] )
		{
			f = (uint8_t)( f | LP_IW_AWAKE );
			w->still[i] = 0;
			w->island[i] = -1;
			w->states[i].v = lpkV3Make( 0, 0, 0 ); // Box3D's woken state: at rest
			w->states[i].w = lpkV3Make( 0, 0, 0 );
		}
		else if ( ( f & LP_IW_AWAKE ) && !busy[Find( w->parent, i )] )
		{
			f = (uint8_t)( f & ~LP_IW_AWAKE );
			w->island[i] = Find( w->parent, i );
		}
		w->flags[i] = (uint8_t)( f & ~( LP_IW_WAKE | LP_IW_REMADE ) );
	}
	free( busy );
	free( wakeIsland );
}

// ---------------------------------------------------------------------------------------------------------------------
// Ghost edges (§4): where a static hull's face lies on another static hull's, facing it on one plane (within 2^-16 m
// and 2^-16 in the normals), the shared polygon is a patch of the face. In doubles from the integers when the statics
// change (as a body is made), then planes at the hull's e_r: the face, then the polygon's sides, out by the linear slop
// where the seam is flat (the side lies on an edge of each face and the faces past those edges are one plane), in by
// it elsewhere (a step, a corner: the face there is a wall)
// ---------------------------------------------------------------------------------------------------------------------

#define LP_IW_GHOST_TOL ( 1.0 / 65536.0 )

typedef struct Face
{
	double n[3], p[LPK_HULL_VERTICES][3]; // world
	int adjacent[LPK_HULL_VERTICES];	  // the face past edge k (from corner k to k + 1)
	int count;
} Face;

static double Dot( const double* a, const double* b )
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// v (metres) turned by body i's rotation (back to its frame when back is set; else its centre added when at is set)
static void ToWorld( const lpIWorld* w, int i, const double* v, bool at, bool back, double* out )
{
	const lpkPose* o = w->cposes + i;
	double sign = back ? -1.0 : 1.0, s = ldexp( o->q.s, -LPK_S_Q );
	double q[3] = { sign * ldexp( o->q.x, -LPK_S_Q ), sign * ldexp( o->q.y, -LPK_S_Q ), sign * ldexp( o->q.z, -LPK_S_Q ) };
	double t[3] = { 2.0 * ( q[1] * v[2] - q[2] * v[1] ), 2.0 * ( q[2] * v[0] - q[0] * v[2] ),
					2.0 * ( q[0] * v[1] - q[1] * v[0] ) }; // v + s t + q x t, t = 2 q x v
	double c[3] = { q[1] * t[2] - q[2] * t[1], q[2] * t[0] - q[0] * t[2], q[0] * t[1] - q[1] * t[0] };
	double p[3] = { ldexp( (double)o->p.x, -32 ), ldexp( (double)o->p.y, -32 ), ldexp( (double)o->p.z, -32 ) };
	for ( int k = 0; k < 3; ++k )
	{
		out[k] = v[k] + s * t[k] + c[k] + ( at ? p[k] : 0.0 );
	}
}

static Face GetFace( const lpIWorld* w, int i, int f )
{
	const lpkShape* s = w->shapes + i;
	const lpkHullFace* h = w->hullFaces + s->faceStart + f;
	Face r;
	double n[3] = { ldexp( h->normal.x, -LPK_S_Q ), ldexp( h->normal.y, -LPK_S_Q ), ldexp( h->normal.z, -LPK_S_Q ) };
	ToWorld( w, i, n, false, false, r.n );
	r.count = 0;
	uint32_t e = h->edge;
	do
	{
		uint32_t word = w->hullEdges[s->edgeStart + e];
		lpkV3 v = w->hullVertices[s->vertexStart + ( word >> 16 & 255u )].p;
		double x[3] = { ldexp( v.x, s->eR - 24 ), ldexp( v.y, s->eR - 24 ), ldexp( v.z, s->eR - 24 ) };
		ToWorld( w, i, x, true, false, r.p[r.count] );
		r.adjacent[r.count++] = (int)( w->hullEdges[s->edgeStart + ( word >> 8 & 255u )] >> 24 );
		e = word & 255u;
	} while ( e != h->edge && r.count < LPK_HULL_VERTICES );
	return r;
}

// a -> b lies on an edge of f (2D, u and v its plane's axes): the face past that edge, else -1
static int OnEdge( const Face* f, const double* u, const double* v, const double* a, const double* b )
{
	for ( int k = 0; k < f->count; ++k )
	{
		const double* p = f->p[k];
		const double* q = f->p[( k + 1 ) % f->count];
		double e[2] = { Dot( q, u ) - Dot( p, u ), Dot( q, v ) - Dot( p, v ) }, len = sqrt( e[0] * e[0] + e[1] * e[1] );
		double da = ( e[0] * ( a[1] - Dot( p, v ) ) - e[1] * ( a[0] - Dot( p, u ) ) ) / len;
		double db = ( e[0] * ( b[1] - Dot( p, v ) ) - e[1] * ( b[0] - Dot( p, u ) ) ) / len;
		if ( fabs( da ) <= LP_IW_GHOST_TOL && fabs( db ) <= LP_IW_GHOST_TOL )
		{
			return f->adjacent[k];
		}
	}
	return -1;
}

// the patch of i's face fi under j's face fj, appended when they face each other on one plane and share an area
static void Patch( lpIWorld* w, int i, int fi, int j, int fj )
{
	Face a = GetFace( w, i, fi ), b = GetFace( w, j, fj );
	if ( Dot( a.n, b.n ) > LP_IW_GHOST_TOL - 1.0 || fabs( Dot( a.n, a.p[0] ) + Dot( b.n, b.p[0] ) ) > LP_IW_GHOST_TOL )
	{
		return;
	}
	double u[3] = { a.p[1][0] - a.p[0][0], a.p[1][1] - a.p[0][1], a.p[1][2] - a.p[0][2] }, len = sqrt( Dot( u, u ) );
	u[0] /= len, u[1] /= len, u[2] /= len;
	double v[3] = { a.n[1] * u[2] - a.n[2] * u[1], a.n[2] * u[0] - a.n[0] * u[2], a.n[0] * u[1] - a.n[1] * u[0] };
	double poly[2][2 * LPK_HULL_VERTICES + 2][2]; // a's polygon (counterclockwise about a.n) clipped by b's edges
	int n = a.count, in = 0;
	for ( int k = 0; k < n; ++k )
	{
		poly[0][k][0] = Dot( a.p[k], u ), poly[0][k][1] = Dot( a.p[k], v );
	}
	for ( int e = 0; e < b.count && n > 0; ++e, in ^= 1 ) // b's edges, clockwise about a.n: kept to their right
	{
		const double* p = b.p[( e + 1 ) % b.count];
		const double* q = b.p[e];
		double o[2] = { Dot( p, u ), Dot( p, v ) }, d[2] = { Dot( q, u ) - o[0], Dot( q, v ) - o[1] };
		int m = 0;
		for ( int k = 0; k < n; ++k )
		{
			const double* x = poly[in][k];
			const double* y = poly[in][( k + 1 ) % n];
			double sx = d[0] * ( x[1] - o[1] ) - d[1] * ( x[0] - o[0] ), sy = d[0] * ( y[1] - o[1] ) - d[1] * ( y[0] - o[0] );
			if ( sx >= 0.0 )
			{
				poly[in ^ 1][m][0] = x[0], poly[in ^ 1][m++][1] = x[1];
			}
			if ( ( sx >= 0.0 ) != ( sy >= 0.0 ) )
			{
				double t = sx / ( sx - sy );
				poly[in ^ 1][m][0] = x[0] + t * ( y[0] - x[0] ), poly[in ^ 1][m++][1] = x[1] + t * ( y[1] - x[1] );
			}
		}
		n = m;
		LP_ASSERT( n <= 2 * LPK_HULL_VERTICES + 2 );
	}
	const double( *c )[2] = poly[in];
	double area = 0.0;
	for ( int k = 0; k < n; ++k )
	{
		area += c[k][0] * c[( k + 1 ) % n][1] - c[k][1] * c[( k + 1 ) % n][0];
	}
	const lpkShape* s = w->shapes + i;
	if ( n < 3 || area <= LP_IW_GHOST_TOL * LP_IW_GHOST_TOL || w->patchCount + n + 1 - (int)s->patchStart > LPK_PATCH_MAX )
	{
		return; // a line or a point (no patch), or past the shape's planes (counted out: the seam keeps its ghost)
	}
	if ( w->patchCount + n + 1 > w->patchCapacity )
	{
		w->patchCapacity = 2 * ( w->patchCount + n + 1 );
		GROW( w->patches, w->patchCapacity );
	}
	lpkHullFace* h = w->patches + w->patchCount;
	*h = w->hullFaces[s->faceStart + fi];
	h->edge = (uint32_t)n | (uint32_t)fi << 8;
	double centre[3], zero[3] = { 0.0, 0.0, 0.0 }, off = Dot( a.n, a.p[0] );
	ToWorld( w, i, zero, true, false, centre );
	for ( int k = 0; k < n; ++k )
	{
		const double* x = c[k];
		const double* y = c[( k + 1 ) % n];
		double ex = y[0] - x[0], ey = y[1] - x[1], el = sqrt( ex * ex + ey * ey ), ow[3], pw[3], ol[3], pl[3];
		for ( int r = 0; r < 3; ++r )
		{
			ow[r] = ( ey * u[r] - ex * v[r] ) / el; // out of the polygon
			pw[r] = x[0] * u[r] + x[1] * v[r] + off * a.n[r] - centre[r];
		}
		ToWorld( w, i, ow, false, true, ol );
		ToWorld( w, i, pw, false, true, pl );
		double xa[2] = { x[0], x[1] }, ya[2] = { y[0], y[1] };
		int fa = OnEdge( &a, u, v, xa, ya ), fb = OnEdge( &b, u, v, xa, ya );
		bool flat = false;
		if ( fa >= 0 && fb >= 0 )
		{
			Face na = GetFace( w, i, fa ), nb = GetFace( w, j, fb );
			flat = Dot( na.n, nb.n ) >= 1.0 - LP_IW_GHOST_TOL;
		}
		double slop = ldexp( LP_IW_SLOP, -LPK_S_S );
		lpkHullFace* side = h + 1 + k;
		side->normal = lpkV3Make( Q32( ol[0], LPK_S_Q ), Q32( ol[1], LPK_S_Q ), Q32( ol[2], LPK_S_Q ) );
		side->offset = Q32( Dot( ol, pl ) + ( flat ? slop : -slop ), LPK_S_R - s->eR );
		side->edge = flat ? (uint32_t)j + 1u : 0u; // a seam's: its neighbour (Seams)
	}
	w->patchCount += n + 1;
	w->ghostPatches += 1;
}

static void Ghosts( lpIWorld* w )
{
	w->ghostsStale = false;
	w->patchCount = w->ghostPatches = 0;
	for ( int i = 0; i < w->colliders; ++i ) // a static body's own colliders among them (one structure's seams)
	{
		lpkShape* s = w->shapes + i;
		s->patchStart = (uint32_t)w->patchCount;
		for ( int j = 0; j < w->colliders && s->type == LPK_SHAPE_HULL &&
						 !( w->flags[w->owner[i]] & ( LP_IW_DYNAMIC | LP_IW_REMOVED ) );
			  ++j )
		{
			const lpkShape* t = w->shapes + j;
			double reach = ldexp( (double)w->extent[w->owner[i]] + w->extent[w->owner[j]], -LPK_S_S ) + LP_IW_GHOST_TOL;
			double d[3], ci[3], cj[3];
			double zero[3] = { 0.0, 0.0, 0.0 };
			ToWorld( w, i, zero, true, false, ci );
			ToWorld( w, j, zero, true, false, cj );
			for ( int k = 0; k < 3; ++k )
			{
				d[k] = ci[k] - cj[k];
			}
			if ( j == i || t->type != LPK_SHAPE_HULL || ( w->flags[w->owner[j]] & ( LP_IW_DYNAMIC | LP_IW_REMOVED ) ) ||
				 Dot( d, d ) > reach * reach || !w->def.ghosts )
			{
				continue;
			}
			for ( int fi = 0; fi < (int)s->faceCount; ++fi )
			{
				for ( int fj = 0; fj < (int)t->faceCount; ++fj )
				{
					Patch( w, i, fi, j, fj );
				}
			}
		}
		s->patchCount = (uint32_t)w->patchCount - s->patchStart;
	}
}

// Last tick's entries (*keys, *items of size bytes, *births: *count) for the next: this tick's (n, sorted) and the last
// tick's whose bodies have no bit of bits in mark (a removed body's left at lpIw_RemoveBody), merged by key (the two
// never share a key)
static void* Keep( const lpIWorld* w, const uint8_t* mark, uint8_t bits, uint64_t** keys, void* items, int32_t** births,
				   int* count, int* capacity, const uint64_t* nk, const void* now, const int32_t* nb, int n, size_t size )
{
	const char *was = (const char*)items, *ni = (const char*)now;
	int total = *count + n, m = 0;
	uint64_t* K = (uint64_t*)malloc( (size_t)( total > 0 ? total : 1 ) * sizeof( uint64_t ) );
	char* I = (char*)malloc( (size_t)( total > 0 ? total : 1 ) * size );
	int32_t* B = (int32_t*)malloc( (size_t)( total > 0 ? total : 1 ) * 2 * sizeof( int32_t ) );
	for ( int k = 0, j = 0; k < *count || j < n; )
	{
		bool old = k < *count && ( j == n || ( *keys )[k] < nk[j] );
		uint64_t key = old ? ( *keys )[k] : nk[j];
		uint32_t a = w->owner[key >> 32], b = w->owner[(uint32_t)key];
		if ( !old || !( ( mark[a] | mark[b] ) & bits ) )
		{
			K[m] = key;
			memcpy( I + (size_t)m * size, old ? was + (size_t)k * size : ni + (size_t)j * size, size );
			B[2 * m] = births ? ( old ? *births + 2 * k : nb + 2 * j )[0] : 0;
			B[2 * m + 1] = births ? ( old ? *births + 2 * k : nb + 2 * j )[1] : 0;
			m += 1;
		}
		k += old ? 1 : 0, j += old ? 0 : 1;
	}
	free( *keys ), free( items ), *keys = K, *count = m, *capacity = total;
	if ( births )
	{
		free( *births ), *births = B;
	}
	else
	{
		free( B );
	}
	return I;
}

void lpIw_Step( lpIWorld* w )
{
	uint64_t total = w->stats.saturationsTotal, queried = w->stats.queryCounted;
	int remade = w->stats.remade;
	memset( &w->stats, 0, sizeof( w->stats ) );
	w->stats.remade = remade;
	w->stats.saturationsTotal = total;
	w->stats.queryCounted = queried;
	w->awakeCount = 0;
	for ( int i = 0; i < w->count; ++i )
	{
		if ( w->flags[i] & LP_IW_AWAKE )
		{
			w->awake[w->awakeCount++] = (uint32_t)i;
			w->rotations[i] = w->poses[i].q;
		}
	}
	for ( int c = 0; c < w->colliders; ++c )
	{
		w->cposes[c] = w->poses[w->owner[c]];
	}
	if ( w->ghostsStale )
	{
		Ghosts( w );
	}
	w->stats.ghostPatches = w->ghostPatches;
	Bodies( w, lpkPrepareBodies );
	double h = 1.0 / ( w->def.hz * w->def.substeps );
	for ( int k = 0; k < w->awakeCount; ++k ) // Box3D's h F / m and h I_w^-1 tau, I_w the step's start's
	{
		int i = (int)w->awake[k];
		const double* f = w->force + 6 * i;
		const lpkBodyMass* m = w->masses + i;
		const lpkSym3 n = m->invIw;
		double inv = ldexp( h * m->invMass, -m->eM ), s = ldexp( h, -m->eI );
		w->pushes[i].dv = lpkV3Make( Q32( inv * f[0], LPK_S_V ), Q32( inv * f[1], LPK_S_V ), Q32( inv * f[2], LPK_S_V ) );
		w->pushes[i].dw = lpkV3Make( Q32( s * ( n.xx * f[3] + n.xy * f[4] + n.xz * f[5] ), LPK_S_W ),
									 Q32( s * ( n.xy * f[3] + n.yy * f[4] + n.yz * f[5] ), LPK_S_W ),
									 Q32( s * ( n.xz * f[3] + n.yz * f[4] + n.zz * f[5] ), LPK_S_W ) );
	}
	FindPairs( w );
	lpkCollideArgs ca = { 0,			  (uint32_t)w->pairCount, w->shapes,	  w->cposes,	w->pairs,
						  w->pairList,	  w->contacts,			  w->lastContacts, w->hullVertices, w->hullFaces,
						  w->hullEdges, NULL,					  w->patches };
	lpIwRun run = { NULL, NULL, &ca, (uint32_t)w->pairCount, { 0 } };
	RunChunks( w, &run );
	Seams( w );
	MakeRows( w );
	int start = w->awakeCount; // the bodies awake when the tick began, the woken after them
	Restore( w );
	ListJoints( w );
	Colour( w );

	AllRows( w, lpkPrepareContacts );
	AllJoints( w, lpkPrepareJoints );
	for ( int sub = 0; sub < w->def.substeps; ++sub )
	{
		Bodies( w, lpkIntegrateVelocities );
		Rows( w, lpkWarmStart, lpkWarmStartJoints );
		Rows( w, lpkPushContacts, lpkPushJoints );
		Bodies( w, lpkIntegratePositions );
		Rows( w, lpkSolveContacts, lpkRelaxJoints );
	}
	if ( w->jointRows > 0 ) // the joints' shares stay zero while restitution leaves them (§5's gathers)
	{
		memset( w->gathers + w->rowCount, 0, (size_t)w->jointRows * sizeof( lpkGather ) );
	}
	for ( int pass = 0; pass < LP_IW_RESTITUTION_PASSES; ++pass )
	{
		Rows( w, lpkRestitution, NULL );
	}
	AllRows( w, lpkStoreImpulses );
	for ( int k = 0; k < w->awakeCount; ++k ) // Box3D's isFast (solver.c:780-783), on the move before any impact
	{
		int i = (int)w->awake[k];
		bool fast = Motion( w, i ) > w->inner[i] / 2;
		w->flags[i] = (uint8_t)( fast ? w->flags[i] | LP_IW_FAST : w->flags[i] & ~LP_IW_FAST );
	}
	if ( w->def.sweep )
	{
		for ( int k = 0; k < w->awakeCount; ++k )
		{
			Sweep( w, (int)w->awake[k] );
		}
		SweepHulls( w );
	}
	Finalize( w );

	// this tick's pairs and rows become last tick's, with those kept of bodies asleep or static through the tick (a
	// woken body's rows are the tick's now)
	uint8_t* mark = (uint8_t*)calloc( (size_t)( w->count > 0 ? w->count : 1 ), 1 );
	for ( int k = 0; k < w->awakeCount; ++k )
	{
		mark[w->awake[k]] = (uint8_t)( k < start ? 1 : 2 );
	}
	w->lastContacts = (lpkContactOut*)Keep( w, mark, 1u, &w->lastKeys, w->lastContacts, NULL, &w->lastCount,
											&w->lastCapacity, w->pairKeys, w->contacts, NULL, w->pairCount,
											sizeof( lpkContactOut ) );
	w->prev = (lpkManifold*)Keep( w, mark, 3u, &w->prevKeys, w->prev, &w->prevBirth, &w->prevCount, &w->prevCapacity,
								  w->rowKeys, w->rows, w->rowBirth, w->rowCount, sizeof( lpkManifold ) );
	free( mark );
	w->stats.kept = w->prevCount - w->rowCount;
	w->stats.bodies = w->count;
	w->stats.awake = w->awakeCount;
	w->stats.pairs = w->pairCount;
	w->stats.rows = w->rowCount;
	w->stats.saturationsTotal += w->stats.saturations;
	memset( w->force, 0, 6 * (size_t)w->count * sizeof( double ) );
	w->tick += 1;
	w->queryStale = true;
}

// ---------------------------------------------------------------------------------------------------------------------
// Reads and the hash
// ---------------------------------------------------------------------------------------------------------------------

void lpIw_GetPosition( const lpIWorld* w, int body, double p[3] )
{
	p[0] = ldexp( (double)w->poses[body].p.x, -LPK_S_P );
	p[1] = ldexp( (double)w->poses[body].p.y, -LPK_S_P );
	p[2] = ldexp( (double)w->poses[body].p.z, -LPK_S_P );
}

void lpIw_GetRotation( const lpIWorld* w, int body, double q[4] )
{
	lpkQ4 r = w->poses[body].q;
	q[0] = ldexp( r.x, -LPK_S_Q );
	q[1] = ldexp( r.y, -LPK_S_Q );
	q[2] = ldexp( r.z, -LPK_S_Q );
	q[3] = ldexp( r.s, -LPK_S_Q );
}

void lpIw_GetVelocity( const lpIWorld* w, int body, double v[3], double omega[3] )
{
	const lpkBodyState* s = w->states + body;
	bool awake = ( w->flags[body] & LP_IW_AWAKE ) != 0;
	v[0] = awake ? ldexp( s->v.x, -LPK_S_V ) : 0.0;
	v[1] = awake ? ldexp( s->v.y, -LPK_S_V ) : 0.0;
	v[2] = awake ? ldexp( s->v.z, -LPK_S_V ) : 0.0;
	if ( omega )
	{
		omega[0] = awake ? ldexp( s->w.x, -LPK_S_W ) : 0.0;
		omega[1] = awake ? ldexp( s->w.y, -LPK_S_W ) : 0.0;
		omega[2] = awake ? ldexp( s->w.z, -LPK_S_W ) : 0.0;
	}
}

double lpIw_GetMass( const lpIWorld* w, int body )
{
	const lpkBodyMass* m = w->masses + body;
	return ( w->flags[body] & LP_IW_DYNAMIC ) && m->invMass > 0 ? ldexp( 1.0 / m->invMass, m->eM ) : 0.0;
}

bool lpIw_IsAwake( const lpIWorld* w, int body )
{
	return ( w->flags[body] & LP_IW_AWAKE ) != 0;
}

int64_t lpIw_Speed( const lpIWorld* w, int body )
{
	const lpkBodyState* s = w->states + body;
	return (int64_t)lpkLen3( s->v ) + ( (int64_t)lpkLen3( s->w ) * w->extent[body] >> LPK_S_W ); // Q9.22
}

void lpIw_Wake( lpIWorld* w, int body )
{
	if ( ( w->flags[body] & LP_IW_DYNAMIC ) && !( w->flags[body] & LP_IW_AWAKE ) )
	{
		w->flags[body] |= LP_IW_AWAKE;
		w->island[body] = -1;
		w->still[body] = 0;
		w->states[body].v = lpkV3Make( 0, 0, 0 ); // at rest: b3WakeSolverSet's identity state (solver_set.c:62)
		w->states[body].w = lpkV3Make( 0, 0, 0 );
	}
}

// Box3D's test of a set velocity, in floats (b3LengthSquared > 0)
static bool lpIwNonzero( const double x[3] )
{
	float a = (float)x[0], b = (float)x[1], c = (float)x[2];
	return a * a + b * b + c * c > 0.0f;
}

// Box3D's b3Body_SetLinearVelocity, then b3Body_SetAngularVelocity (body.c:1213, 1248): a nonzero value wakes the
// body at rest, then is written; a sleeper left asleep keeps no state and takes nothing (rows and timer kept)
void lpIw_SetVelocity( lpIWorld* w, int body, const double v[3], const double omega[3] )
{
	lpkBodyState* s = w->states + body;
	if ( v && lpIwNonzero( v ) )
	{
		lpIw_Wake( w, body );
	}
	if ( v && ( w->flags[body] & LP_IW_AWAKE ) )
	{
		s->v = lpkV3Make( Q32( v[0], LPK_S_V ), Q32( v[1], LPK_S_V ), Q32( v[2], LPK_S_V ) );
	}
	if ( omega && lpIwNonzero( omega ) )
	{
		lpIw_Wake( w, body );
	}
	if ( omega && ( w->flags[body] & LP_IW_AWAKE ) )
	{
		s->w = lpkV3Make( Q32( omega[0], LPK_S_W ), Q32( omega[1], LPK_S_W ), Q32( omega[2], LPK_S_W ) );
	}
}

void lpIw_ApplyForce( lpIWorld* w, int body, const double f[3], const double point[3], bool wake )
{
	if ( wake )
	{
		lpIw_Wake( w, body );
	}
	if ( w->flags[body] & LP_IW_AWAKE ) // Box3D's: a sleeper left asleep takes nothing (body.c:1385)
	{
		double c[3], *a = w->force + 6 * body;
		lpIw_GetPosition( w, body, c );
		double r[3] = { point[0] - c[0], point[1] - c[1], point[2] - c[2] };
		a[0] += f[0], a[1] += f[1], a[2] += f[2];
		a[3] += r[1] * f[2] - r[2] * f[1], a[4] += r[2] * f[0] - r[0] * f[2], a[5] += r[0] * f[1] - r[1] * f[0];
	}
}

// Box3D's b3Body_SetTransform: the centre's pose, without waking (bounds and queries follow at the next step or query)
void lpIw_SetTransform( lpIWorld* w, int body, const double c[3], const double q[4] )
{
	lpkPose* pose = w->poses + body;
	pose->p = ( lpkPos3 ){ Q( c[0], LPK_S_P ), Q( c[1], LPK_S_P ), Q( c[2], LPK_S_P ) };
	pose->q = lpkQuatNormalize( lpkQ4Make( Q32( q[0], LPK_S_Q ), Q32( q[1], LPK_S_Q ), Q32( q[2], LPK_S_Q ),
										   Q32( q[3], LPK_S_Q ) ) );
	w->queryStale = true;
}

// Box3D's b3Body_ApplyLinearImpulse: at once, on an awake body, I_w from the pose now (as the last step left Box3D's)
void lpIw_ApplyImpulse( lpIWorld* w, int body, const double j[3], const double point[3], bool wake )
{
	if ( wake )
	{
		lpIw_Wake( w, body );
	}
	if ( w->flags[body] & LP_IW_AWAKE )
	{
		const lpkBodyMass* m = w->masses + body;
		const lpkSym3 n = m->invIl;
		double c[3], q[4], v[3], o[3], l[3], a[3], t[3], inv = ldexp( m->invMass, -m->eM ), s = ldexp( 1.0, -m->eI );
		lpIw_GetPosition( w, body, c ), lpIw_GetRotation( w, body, q ), lpIw_GetVelocity( w, body, v, o );
		double r[3] = { point[0] - c[0], point[1] - c[1], point[2] - c[2] }, qi[4] = { -q[0], -q[1], -q[2], q[3] };
		t[0] = r[1] * j[2] - r[2] * j[1], t[1] = r[2] * j[0] - r[0] * j[2], t[2] = r[0] * j[1] - r[1] * j[0];
		Turn3( qi, t, l ); // the torque in the body's frame, I_l^-1 there, and back
		a[0] = s * ( n.xx * l[0] + n.xy * l[1] + n.xz * l[2] ), a[1] = s * ( n.xy * l[0] + n.yy * l[1] + n.yz * l[2] );
		a[2] = s * ( n.xz * l[0] + n.yz * l[1] + n.zz * l[2] );
		Turn3( q, a, t );
		for ( int k = 0; k < 3; ++k )
		{
			v[k] += inv * j[k], o[k] += t[k];
		}
		lpIw_SetVelocity( w, body, v, o );
	}
}

// Box3D's b3Body_ComputeAABB: its colliders' boxes at the pose (the core's: no tighter than Box3D's), no margin
void lpIw_GetBounds( lpIWorld* w, int body, double lo[3], double hi[3] )
{
	int64_t b[6], grow = (int64_t)LP_IW_SPECULATIVE << ( LPK_S_P - LPK_S_S );
	for ( int k = 0; k < 3; ++k )
	{
		lo[k] = 1e300, hi[k] = -1e300;
	}
	for ( int c = w->first[body]; c < w->colliders && (int)w->owner[c] == body; ++c )
	{
		Bound( w, c, b, false );
		for ( int k = 0; k < 3; ++k )
		{
			lo[k] = fmin( lo[k], ldexp( (double)( b[k] + grow ), -LPK_S_P ) );
			hi[k] = fmax( hi[k], ldexp( (double)( b[3 + k] - grow ), -LPK_S_P ) );
		}
	}
}

// Last tick's contact of a pair key (lastKeys sorted), -1 none
int lpIw_FindLast( const lpIWorld* w, uint64_t key )
{
	int lo = 0, hi = w->lastCount;
	while ( lo < hi )
	{
		int mid = lo + ( hi - lo ) / 2;
		lo = w->lastKeys[mid] < key ? mid + 1 : lo, hi = w->lastKeys[mid] < key ? hi : mid;
	}
	return lo < w->lastCount && w->lastKeys[lo] == key ? lo : -1;
}

typedef struct KeyAt
{
	uint64_t key;
	int at;
} KeyAt;

static int CompareKeyAt( const void* a, const void* b ) // keys are unique
{
	uint64_t x = ( (const KeyAt*)a )->key, y = ( (const KeyAt*)b )->key;
	return ( x > y ) - ( x < y );
}

// Last tick's pairs (keys, items of size bytes, rows' birth) through a remade body: its colliders [from, from + n) to
// their piece's in [to, to + m), or dropped (all of them cold, or the piece's shape made again or now of another type:
// b3DestroyShape's contacts), a dropped row's bodies woken (a touching contact destroyed, contact.c:475; a row is one,
// MakeRows); a pair whose colliders swap order is
// flipped (a row: b3FlipPair's ids, A and B, the friction negated; a contact: dropped, its SAT cache with it), then all
// sorted again
static void Rekey( lpIWorld* w, uint64_t* keys, int* count, char* items, size_t size, int32_t* birth, int from, int n,
				   int to, int m, bool cold, const lpIwBodyDef* def )
{
	KeyAt* order = (KeyAt*)malloc( (size_t)( *count > 0 ? *count : 1 ) * sizeof( KeyAt ) );
	int kept = 0;
	for ( int k = 0; k < *count; ++k )
	{
		uint32_t c[2] = { (uint32_t)( keys[k] >> 32 ), (uint32_t)keys[k] };
		bool dropped = false;
		for ( int s = 0; s < 2; ++s )
		{
			int j = to;
			while ( (int)c[s] >= from && (int)c[s] < from + n && j < to + m && w->key[j] != w->key[c[s]] )
			{
				j += 1;
			}
			bool mine = (int)c[s] >= from && (int)c[s] < from + n;
			bool fresh = j < to + m && ( def->shapeCount > 0 ? def->shapes[j - to].fresh : def->fresh ); // made again
			dropped = dropped || ( mine && ( cold || j == to + m || w->shapes[j].type != w->shapes[c[s]].type || fresh ) );
			c[s] = (int)c[s] >= from && (int)c[s] < from + n ? (uint32_t)j : c[s];
		}
		lpkManifold* r = birth ? (lpkManifold*)( items + (size_t)k * size ) : NULL;
		if ( r && dropped && !cold )
		{
			lpIw_Wake( w, (int)r->bodyA ), lpIw_Wake( w, (int)r->bodyB );
		}
		if ( dropped || ( c[0] > c[1] && r == NULL ) )
		{
			continue;
		}
		for ( uint32_t j = 0; r && c[0] > c[1] && j < r->pointCount; ++j )
		{
			r->points[j].id = lpkFlipId( r->points[j].id );
		}
		if ( r && c[0] > c[1] )
		{
			uint32_t a = r->bodyA;
			r->bodyA = r->bodyB, r->bodyB = a;
			r->frictionImpulse = lpkV3Make( -r->frictionImpulse.x, -r->frictionImpulse.y, -r->frictionImpulse.z );
			r->rollingImpulse = lpkV3Make( -r->rollingImpulse.x, -r->rollingImpulse.y, -r->rollingImpulse.z );
		}
		order[kept].key = c[0] < c[1] ? (uint64_t)c[0] << 32 | c[1] : (uint64_t)c[1] << 32 | c[0], order[kept++].at = k;
	}
	qsort( order, (size_t)kept, sizeof( KeyAt ), CompareKeyAt );
	char* moved = (char*)malloc( (size_t)( kept > 0 ? kept : 1 ) * ( size + 2 * sizeof( int32_t ) ) );
	int32_t* born = (int32_t*)( moved + (size_t)kept * size );
	for ( int k = 0; k < kept; ++k )
	{
		keys[k] = order[k].key;
		memcpy( moved + (size_t)k * size, items + (size_t)order[k].at * size, size );
		memcpy( born + 2 * k, birth ? birth + 2 * order[k].at : born + 2 * k, birth ? 2 * sizeof( int32_t ) : 0 );
	}
	kept > 0 ? (void)memcpy( items, moved, (size_t)kept * size ) : (void)0; // items NULL while never grown
	kept > 0 && birth ? (void)memcpy( birth, born, (size_t)kept * 2 * sizeof( int32_t ) ) : (void)0;
	*count = kept;
	free( order );
	free( moved );
}

static void Swap( void* data, size_t size, int a, int b )
{
	char t[sizeof( lpkBodyMass )], *x = (char*)data + (size_t)a * size, *y = (char*)data + (size_t)b * size;
	memcpy( t, x, size ), memcpy( x, y, size ), memcpy( y, t, size );
}

// A body whose shapes (or type: cold, its contacts dropped) changed, made again at its index from def's shapes, mass
// and type (its pose and velocity ignored): its origin and the origin's velocity kept and its centre moved with the
// mass (b3UpdateBodyMassData), its gravity scale, sleep threshold, sleep state, force and birth kept. The new colliders
// are appended (the old ones left to a removed body); its pairs follow their pieces (Rekey) and are not recycled this
// tick (LP_IW_REMADE, counted), as Box3D's after b3UpdateBodyMassData (body.c:1043), both keeping the manifold and its
// warm start by feature id; a shape made again (def's fresh) starts its pairs bare, as b3DestroyShape's contacts
// (shape.c:511). Its index, or -1
int lpIw_Remake( lpIWorld* w, int body, const lpIwBodyDef* def, bool cold )
{
	lpIwBodyDef d = *def;
	double c[3], o[3], t[3], l[3];
	int s = LPK_S_R - w->masses[body].eR, from = w->first[body], n = 0;
	lpIw_GetPosition( w, body, c ), lpIw_GetRotation( w, body, d.q ), lpIw_GetVelocity( w, body, d.v, d.w );
	l[0] = ldexp( w->center[body].x, -s ), l[1] = ldexp( w->center[body].y, -s ), l[2] = ldexp( w->center[body].z, -s );
	Turn3( d.q, l, t );
	memcpy( o, d.w, sizeof( o ) );
	for ( int k = 0; k < 3; ++k )
	{
		d.p[k] = c[k] - t[k], d.v[k] -= o[( k + 1 ) % 3] * t[( k + 2 ) % 3] - o[( k + 2 ) % 3] * t[( k + 1 ) % 3];
	}
	while ( from + n < w->colliders && (int)w->owner[from + n] == body )
	{
		n += 1;
	}
	int i = lpIw_AddBody( w, &d );
	if ( i < 0 )
	{
		return -1;
	}
	for ( int k = w->first[i]; k < w->colliders; ++k )
	{
		w->owner[k] = (uint32_t)body;
	}
	for ( int k = from; k < from + n; ++k )
	{
		w->owner[k] = (uint32_t)i;
	}
	int32_t gravity = w->masses[body].gravity;
	uint8_t awake = w->flags[body] & LP_IW_AWAKE, dynamic = w->flags[body] & LP_IW_DYNAMIC;
	Swap( w->first, sizeof( int32_t ), body, i ), Swap( w->poses, sizeof( lpkPose ), body, i );
	Swap( w->states, sizeof( lpkBodyState ), body, i ), Swap( w->masses, sizeof( lpkBodyMass ), body, i );
	Swap( w->extent, sizeof( int32_t ), body, i ), Swap( w->inner, sizeof( int32_t ), body, i );
	Swap( w->center, sizeof( lpkV3 ), body, i );
	w->masses[body].gravity = gravity;
	for ( int k = 0; k < w->jointCount; ++k ) // its joints' frames from its new centre (Box3D's are from the origin)
	{
		const lpIwJointDef* jd = w->jointDefs + k;
		lpkJoint* j = w->joints + k;
		if ( j->type != LPK_JOINT_WHEEL && (int)j->bodyA == body )
		{
			JointFrame( w, body, jd->pA, jd->qA, &j->localQA, &j->localA );
		}
		if ( j->type != LPK_JOINT_WHEEL && (int)j->bodyB == body )
		{
			JointFrame( w, body, jd->pB, jd->qB, &j->localQB, &j->localB );
		}
	}
	w->flags[body] = (uint8_t)( def->dynamic ? LP_IW_DYNAMIC | LP_IW_REMADE | ( cold ? 0u : awake ) : 0u );
	w->flags[i] = LP_IW_REMOVED;
	if ( cold ) // a new type: b3Body_SetType wakes the body (not its partners)
	{
		lpIw_Wake( w, body );
	}
	w->ghostsStale = w->ghostsStale || !dynamic || !def->dynamic;
	w->stats.remade += 1;
	int to = w->first[body], m = w->colliders - to;
	Rekey( w, w->lastKeys, &w->lastCount, (char*)w->lastContacts, sizeof( lpkContactOut ), NULL, from, n, to, m, cold,
		   def );
	Rekey( w, w->prevKeys, &w->prevCount, (char*)w->prev, sizeof( lpkManifold ), w->prevBirth, from, n, to, m, cold, def );
	return body;
}

lpIwStats lpIw_GetStats( const lpIWorld* w )
{
	return w->stats;
}

static uint64_t Fnv( uint64_t h, const void* data, size_t size )
{
	const uint8_t* p = (const uint8_t*)data;
	for ( size_t i = 0; i < size; ++i )
	{
		h = ( h ^ p[i] ) * 0x100000001B3ull;
	}
	return h;
}

uint64_t lpIw_HashGhosts( const lpIWorld* w )
{
	return Fnv( 0xCBF29CE484222325ull, w->patches, (size_t)w->patchCount * sizeof( lpkHullFace ) );
}

uint64_t lpIw_Hash( const lpIWorld* w )
{
	uint64_t h = 0xCBF29CE484222325ull;
	for ( int i = 0; i < w->count; ++i )
	{
		h = Fnv( h, w->flags + i, 1 );
		h = Fnv( h, w->poses + i, sizeof( lpkPose ) );
		h = Fnv( h, &w->states[i].v, sizeof( lpkV3 ) );
		h = Fnv( h, &w->states[i].w, sizeof( lpkV3 ) );
		h = Fnv( h, w->still + i, sizeof( int32_t ) );
	}
	for ( int r = 0; r < w->prevCount; ++r )
	{
		const lpkManifold* m = w->prev + r;
		h = Fnv( h, w->prevKeys + r, sizeof( uint64_t ) );
		h = Fnv( h, w->prevBirth + 2 * r, 2 * sizeof( int32_t ) );
		h = Fnv( h, &m->frictionImpulse, sizeof( lpkV3 ) );
		h = Fnv( h, &m->twistImpulse, sizeof( int32_t ) );
		h = Fnv( h, &m->eP, sizeof( int32_t ) );
		bool rolls = m->rollingImpulse.x != 0 || m->rollingImpulse.y != 0 || m->rollingImpulse.z != 0;
		LP_ASSERT( m->rolling > 0 || !rolls ); // a row without resistance never has a rolling impulse
		h = rolls ? Fnv( h, &m->rollingImpulse, sizeof( lpkV3 ) ) : h; // only when held: older worlds keep their bits
		for ( uint32_t j = 0; j < m->pointCount; ++j )
		{
			h = Fnv( h, &m->points[j].id, sizeof( uint32_t ) );
			h = Fnv( h, &m->points[j].normalImpulse, sizeof( int32_t ) );
		}
	}
	for ( int k = 0; k < w->jointCount; ++k ) // none without joints: a jointless world's hash keeps its bits
	{
		const lpkJoint* j = w->joints + k;
		if ( w->jointOn[k] )
		{
			h = Fnv( h, &k, sizeof( int ) );
			h = Fnv( h, &j->eP, sizeof( int32_t ) );
			h = Fnv( h, &j->linearImpulse, sizeof( lpkV3 ) );
			h = Fnv( h, &j->angularImpulse, sizeof( lpkV3 ) );
			h = Fnv( h, &j->perpX, 5 * sizeof( int32_t ) ); // perpX, perpY, motor, lower and upper impulses
		}
	}
	return h;
}

// ---------------------------------------------------------------------------------------------------------------------
// Queries (step 4, §13 [f]): read only; the shape tests are query.c's, the walk, filter, skips and ties here
// ---------------------------------------------------------------------------------------------------------------------

static bool Queried( lpIWorld* w, int c, lpIwFilter f, const int64_t lo[3], const int64_t hi[3] )
{
	if ( w->queryStale )
	{
		GROW( w->qbounds, 6 * w->colliderCapacity );
		for ( int k = 0; k < w->colliders; ++k )
		{
			Bound( w, k, w->qbounds + 6 * k, false );
		}
		w->queryStale = false;
	}
	const int64_t* b = w->qbounds + 6 * c;
	return !( w->flags[w->owner[c]] & LP_IW_REMOVED ) && ( w->filter[2 * c] & f.mask ) &&
		   ( w->filter[2 * c + 1] & f.category ) && b[0] <= hi[0] && b[1] <= hi[1] && b[2] <= hi[2] &&
		   b[3] >= lo[0] && b[4] >= lo[1] && b[5] >= lo[2];
}

// The query in collider c's body frame at the least e_p >= e_r putting the origin's offset, the translation, a cast's
// radius r and the shape below 2^28 P units (Q32.32 >> 8 + e_p): every query fits (Q32.32 values below 2^63: e_p <= 27)
static void Frame( lpIWorld* w, int c, const int64_t o[3], const int64_t d[3], int64_t r, lpkV3* lo, lpkV3* ld,
				   int32_t* ep )
{
	const lpkShape* s = w->shapes + c;
	lpkPose pose = w->poses[w->owner[c]];
	int64_t rel[3] = { o[0] - pose.p.x, o[1] - pose.p.y, o[2] - pose.p.z }, m = r;
	int64_t shape = (int64_t)( s->type == LPK_SHAPE_SPHERE ? s->radius : lpkMaxAbs3( s->mid ) + lpkMaxAbs3( s->ext ) )
					<< ( 8 + s->eR );
	for ( int k = 0; k < 3; ++k )
	{
		m = Abs64( rel[k] ) > m ? Abs64( rel[k] ) : m;
		m = Abs64( d[k] ) > m ? Abs64( d[k] ) : m;
	}
	m = shape > m ? shape : m;
	*ep = lpkMax( s->eR, lpkMsb64( m ) - 35 );
	*lo = lpkInvRotate( pose.q, lpkV3Make( lpkNarrow64( rel[0], 8 + *ep ), lpkNarrow64( rel[1], 8 + *ep ),
										   lpkNarrow64( rel[2], 8 + *ep ) ) );
	*ld = lpkInvRotate( pose.q, lpkV3Make( lpkNarrow64( d[0], 8 + *ep ), lpkNarrow64( d[1], 8 + *ep ),
										   lpkNarrow64( d[2], 8 + *ep ) ) );
}

// The walk of a ray (rq < 0) or a cast of radius rq (a point, or the tyre's disc: rim, its heading and down, Q32.32):
// each collider's test in its frame, the least counted hit; best and its e_p the integers' (the hit's collider frame)
static lpIwHit Cast( lpIWorld* w, const int64_t o[3], const int64_t d[3], int64_t rq, const int64_t* rim,
					 lpIwFilter filter, const lpIwSkip* skip, lpkQueryHit* raw, int32_t* rawEp )
{
	int64_t lo[3], hi[3], reach = rq < 0 ? 0 : rq;
	for ( int k = 0; k < 6 && rim; ++k )
	{
		reach += Abs64( rim[k] );
	}
	for ( int k = 0; k < 3; ++k )
	{
		lo[k] = ( d[k] < 0 ? o[k] + d[k] : o[k] ) - reach, hi[k] = ( d[k] < 0 ? o[k] : o[k] + d[k] ) + reach;
	}
	lpkCollideArgs a;
	memset( &a, 0, sizeof( a ) );
	a.vertices = w->hullVertices, a.faces = w->hullFaces, a.edges = w->hullEdges;
	lpkQueryHit best = { -1, { 0, 0, 0 } };
	int at = -1, atEp = 0;
	for ( int c = 0; c < w->colliders; ++c )
	{
		lpkV3 ro, rd, rh = { 0, 0, 0 }, rv = { 0, 0, 0 };
		int32_t ep;
		if ( !Queried( w, c, filter, lo, hi ) )
		{
			continue;
		}
		Frame( w, c, o, d, reach, &ro, &rd, &ep );
		if ( rim )
		{
			lpkQ4 q = w->poses[w->owner[c]].q;
			rh = lpkInvRotate( q, lpkV3Make( lpkNarrow64( rim[0], 8 + ep ), lpkNarrow64( rim[1], 8 + ep ),
											 lpkNarrow64( rim[2], 8 + ep ) ) );
			rv = lpkInvRotate( q, lpkV3Make( lpkNarrow64( rim[3], 8 + ep ), lpkNarrow64( rim[4], 8 + ep ),
											 lpkNarrow64( rim[5], 8 + ep ) ) );
		}
		lpk_saturations = 0u;
		lpkQueryHit h = rq >= 0 ? lpkCast( &a, w->shapes[c], ro, rh, rv, rd, lpkNarrow64( rq, 8 + ep ), ep )
					: w->shapes[c].type == LPK_SHAPE_SPHERE ? lpkRaySphere( w->shapes[c], ro, rd, ep )
															: lpkRayHull( &a, w->shapes[c], ro, rd, ep );
		w->stats.queryCounted += lpk_saturations;
		int b = (int)w->owner[c];
		bool skipped = h.fraction < 0 || ( h.fraction == 0 && !skip->startInside ) ||
					   ( skip->only >= 0 && b != skip->only ) || ( skip->staticOnly && ( w->flags[b] & LP_IW_DYNAMIC ) );
		for ( int k = 0; k < skip->bodyCount; ++k )
		{
			skipped = skipped || skip->bodies[k] == b;
		}
		if ( !skipped && ( at < 0 || h.fraction < best.fraction ||
						   ( h.fraction == best.fraction && w->key[c] < w->key[at] ) ) ) // then the lower collider
		{
			best = h, at = c, atEp = ep;
		}
	}
	*raw = best, *rawEp = atEp;
	lpIwHit r;
	memset( &r, 0, sizeof( r ) );
	r.shape.body = r.shape.child = r.shape.key = -1;
	if ( at >= 0 )
	{
		int b = (int)w->owner[at];
		lpkV3 n = lpkRotate( w->poses[b].q, best.normal );
		lpkV3 pt = lpkRotate( w->poses[b].q, best.point );
		const int32_t nn[3] = { n.x, n.y, n.z }, pp[3] = { pt.x, pt.y, pt.z };
		const int64_t pq[3] = { w->poses[b].p.x, w->poses[b].p.y, w->poses[b].p.z };
		r.hit = true, r.fraction = ldexp( best.fraction, -LPK_S_Q ), r.friction = ldexp( w->material[2 * at], -LPK_S_MS );
		r.shape.body = b, r.shape.child = at - w->first[b], r.shape.key = w->key[at];
		for ( int k = 0; k < 3; ++k )
		{
			int64_t along = lpkAsr64( d[k], 30 ) * best.fraction + ( ( d[k] & 0x3FFFFFFF ) * best.fraction >> 30 ); // floor
			r.point[k] = ldexp( (double)( rq < 0 ? o[k] + along : pq[k] + pp[k] * ( (int64_t)1 << ( 8 + atEp ) ) ),
							   -LPK_S_P );
			r.normal[k] = ldexp( nn[k], -LPK_S_Q );
		}
	}
	return r;
}

lpIwHit lpIw_CastRay( lpIWorld* w, const double origin[3], const double translation[3], lpIwFilter filter,
					  const lpIwSkip* skip )
{
	return lpIw_CastShape( w, origin, -1.0, translation, filter, skip );
}

lpIwHit lpIw_CastShape( lpIWorld* w, const double origin[3], double radius, const double translation[3],
						lpIwFilter filter, const lpIwSkip* skip )
{
	int64_t o[3] = { Q( origin[0], LPK_S_P ), Q( origin[1], LPK_S_P ), Q( origin[2], LPK_S_P ) };
	int64_t d[3] = { Q( translation[0], LPK_S_P ), Q( translation[1], LPK_S_P ), Q( translation[2], LPK_S_P ) };
	lpkQueryHit raw;
	int32_t ep;
	return Cast( w, o, d, radius < 0 ? -1 : Q( radius, LPK_S_P ), NULL, filter, skip, &raw, &ep );
}

// wheel.c's lpCastWheel on the core's chassis pose and the tick's frame, all in integers: the disc of radius - width /
// 2 at wheel.c's cosines rounded by width / 2, from the mount down maxLength, the chassis skipped; the hit gives the
// joint's frames (A the tyre's at the mount; B the contact, y on the normal, up the suspension at a start within) and
// t's ground, length, point, normal and friction
void lpIw_CastWheel( lpIWorld* w, int wheel, lpIwFilter filter, lpIwWheelTick* t )
{
	lpkJoint* j = w->joints + wheel;
	const lpIwWheelDef* d = w->wheels + wheel;
	lpkPose pose = w->poses[d->chassis];
	JointFrame( w, d->chassis, d->mount, t->frame, &j->localQA, &j->localA );
	lpkQ4 q = lpkQuatMul( pose.q, j->localQA );
	int32_t rim = Q32( d->radius - 0.5 * d->width, LPK_S_R ), down = Q32( d->maxLength, LPK_S_R );
	lpkV3 m = lpkRotate( pose.q, j->localA ), h = lpkRotate( q, lpkV3Make( 0, 0, rim ) );
	lpkV3 v = lpkRotate( q, lpkV3Make( 0, -rim, 0 ) ), dv = lpkRotate( q, lpkV3Make( 0, -down, 0 ) );
	int64_t s = (int64_t)1 << ( 8 + w->masses[d->chassis].eR ); // to Q32.32
	int64_t o[3] = { pose.p.x + m.x * s, pose.p.y + m.y * s, pose.p.z + m.z * s };
	int64_t dd[3] = { dv.x * 256ll, dv.y * 256ll, dv.z * 256ll };
	int64_t rv[6] = { h.x * 256ll, h.y * 256ll, h.z * 256ll, v.x * 256ll, v.y * 256ll, v.z * 256ll };
	lpIwSkip skip = { &d->chassis, 1, -1, false, true };
	lpkQueryHit raw;
	int32_t ep;
	lpIwHit hit = Cast( w, o, dd, Q( 0.5 * d->width, LPK_S_P ), rv, filter, &skip, &raw, &ep );
	t->ground = hit.hit ? hit.shape.body : -1;
	t->length = hit.hit ? hit.fraction * d->maxLength : d->maxLength;
	t->friction = hit.friction;
	memcpy( t->point, hit.point, sizeof( t->point ) ), memcpy( t->normal, hit.normal, sizeof( t->normal ) );
	if ( hit.hit )
	{
		int g = hit.shape.body, eR = w->masses[g].eR;
		lpkV3 up = lpkInvRotate( w->poses[g].q, lpkRotate( pose.q, lpkV3Make( 0, 1 << LPK_S_Q, 0 ) ) );
		lpkV3 n = raw.fraction > 0 ? raw.normal : up;
		bool under = n.y < 0; // y onto n: (n.z, 0, -n.x, 1 + n.y) / 2, below the other half-turn's (1 - n.y, n.x, 0, n.z)
		int32_t c = ( 1 << ( LPK_S_Q - 1 ) ) + lpkAsr32( under ? -n.y : n.y, 1 );
		j->localQB = lpkQuatNormalize( under ? lpkQ4Make( c, lpkAsr32( n.x, 1 ), 0, lpkAsr32( n.z, 1 ) )
											 : lpkQ4Make( lpkAsr32( n.z, 1 ), 0, -lpkAsr32( n.x, 1 ), c ) );
		j->localB = lpkV3Make( lpkRescale( raw.point.x, eR - ep ), lpkRescale( raw.point.y, eR - ep ),
							   lpkRescale( raw.point.z, eR - ep ) );
		j->bodyB = (uint32_t)g;
		j->upper = lpkMul( raw.fraction, down, LPK_S_Q );
	}
}

static int CompareShapeRef( const void* a, const void* b )
{
	const lpIwShapeRef* x = (const lpIwShapeRef*)a;
	const lpIwShapeRef* y = (const lpIwShapeRef*)b;
	int a1 = x->key != y->key ? x->key : ( x->body != y->body ? x->body : x->child );
	int b1 = x->key != y->key ? y->key : ( x->body != y->body ? y->body : y->child );
	return ( a1 > b1 ) - ( a1 < b1 );
}

int lpIw_OverlapBox( lpIWorld* w, const double lo[3], const double hi[3], lpIwFilter filter,
					 const lpIwShapeRef** shapes )
{
	int64_t a[3] = { Q( lo[0], LPK_S_P ), Q( lo[1], LPK_S_P ), Q( lo[2], LPK_S_P ) };
	int64_t b[3] = { Q( hi[0], LPK_S_P ), Q( hi[1], LPK_S_P ), Q( hi[2], LPK_S_P ) };
	GROW( w->found, w->colliders > 0 ? w->colliders : 1 );
	int n = 0;
	for ( int c = 0; c < w->colliders; ++c )
	{
		if ( Queried( w, c, filter, a, b ) )
		{
			lpIwShapeRef* f = w->found + n++;
			f->body = (int)w->owner[c], f->child = c - w->first[f->body], f->key = w->key[c];
		}
	}
	qsort( w->found, (size_t)n, sizeof( lpIwShapeRef ), CompareShapeRef );
	*shapes = w->found;
	return n;
}
