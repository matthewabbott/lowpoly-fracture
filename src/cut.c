// SPDX-License-Identifier: MIT
// Cuts (lpf.h, lpCutDef): which pieces an edge crosses and in what order, what it can pay for, and the exact planes it
// cuts them by. A cut is a fracture job with given planes (xpattern.c's lpXCutBy), run and integrated by impact.c. The
// choice is in floats, made once per cut in call order; each body's plane is exact, so its pieces' cut faces are
// coplanar. The design: docs/research/m11b-cutting.md.

#include "world.h"

#include <math.h>
#include <string.h>

#define LP_CUT_MAX_PIECES 1024 // candidates a cut looks at, lowest piece index first
#define LP_CUT_MAX_POINTS 512  // a section's points
// An edge stopped at t still cuts what it passed by then, and what ends within this of it along the sweep (m): a log
// resting on the ground that stops the edge, sunk into it by the contact's slop
#define LP_CUT_SLACK 0.01f
// A chop: the face it may take as its floor instead (m, at the patch's middle); and how far above its floor it measures
// what is still whole, past what an earlier blow opened (m)
#define LP_CUT_REUSE 0.02f
#define LP_CUT_LIFT 0.001f

typedef struct lpCutUV
{
	float u, t;
} lpCutUV;

// The stroke in a body's frame, and its planes there
typedef struct lpCutFrame
{
	int body;
	bool ok;					// its planes are on the grid
	lpVec3 start, edge, sweep;	// the patch (a chop's sweep: the part square to the edge)
	lpVec3 normal;				// of the float plane sections are taken on: the cut's, or a chop's floor
	float offset;				// that plane's
	float ee, ew, ww, det;		// the patch's metric
	lpIPlane plane;				// the cut, or a chop's floor
	lpIPlane roof;				// a chop's, through its apex
	bool roofOk;
	float reuse;				// a chop: how far off its floor the face it took instead is (m); LP_CUT_REUSE: none
} lpCutFrame;

typedef struct lpCutHit
{
	uint32_t key; // the t at which the edge reaches it (its bits: non-negative), then the piece
	int piece;
	int frame;
	float tMin, tMax, uMin, uMax; // its section's
	float area;					  // m^2
	lpVec3 center;				  // its section's, body frame
	bool cut;
	int first, count; // a chop: its section in the cut's points
} lpCutHit;

static int lpCompareCutHits( const void* a, const void* b )
{
	const lpCutHit* x = a;
	const lpCutHit* y = b;
	if ( x->key != y->key )
	{
		return x->key < y->key ? -1 : 1;
	}
	return ( x->piece > y->piece ) - ( x->piece < y->piece );
}

// ---- the section in patch coordinates: start + u edge + t sweep ----

static lpCutUV lpCutToUV( const lpCutFrame* f, lpVec3 p )
{
	lpVec3 r = lpSub( p, f->start );
	float a = lpDot( r, f->edge ), b = lpDot( r, f->sweep );
	return (lpCutUV){ ( f->ww * a - f->ew * b ) / f->det, ( f->ee * b - f->ew * a ) / f->det };
}

static float lpCutCross( lpCutUV o, lpCutUV a, lpCutUV b )
{
	return ( a.u - o.u ) * ( b.t - o.t ) - ( a.t - o.t ) * ( b.u - o.u );
}

// The convex hull of the points, counter clockwise, in place (sorted by u then t: a total order on finite floats)
static int lpCutHull( lpCutUV* p, int n, lpCutUV* hull )
{
	for ( int i = 1; i < n; ++i )
	{
		lpCutUV x = p[i];
		int j = i - 1;
		while ( j >= 0 && ( p[j].u > x.u || ( p[j].u == x.u && p[j].t > x.t ) ) )
		{
			p[j + 1] = p[j];
			j -= 1;
		}
		p[j + 1] = x;
	}
	int k = 0;
	for ( int i = 0; i < n; ++i ) // lower
	{
		while ( k >= 2 && lpCutCross( hull[k - 2], hull[k - 1], p[i] ) <= 0.0f )
		{
			k -= 1;
		}
		hull[k++] = p[i];
	}
	for ( int i = n - 2, lower = k + 1; i >= 0; --i ) // upper
	{
		while ( k >= lower && lpCutCross( hull[k - 2], hull[k - 1], p[i] ) <= 0.0f )
		{
			k -= 1;
		}
		hull[k++] = p[i];
	}
	return n < 3 || k < 4 ? 0 : k - 1;
}

// The polygon's part where a u + b t <= c
static int lpCutClip( const lpCutUV* in, int n, float a, float b, float c, lpCutUV* out )
{
	int k = 0;
	for ( int i = 0; i < n; ++i )
	{
		lpCutUV p = in[i], q = in[( i + 1 ) % n];
		float sp = a * p.u + b * p.t - c, sq = a * q.u + b * q.t - c;
		if ( sp <= 0.0f )
		{
			out[k++] = p;
		}
		if ( ( sp < 0.0f && sq > 0.0f ) || ( sp > 0.0f && sq < 0.0f ) )
		{
			float s = sp / ( sp - sq );
			out[k++] = (lpCutUV){ p.u + s * ( q.u - p.u ), p.t + s * ( q.t - p.t ) };
		}
	}
	return k;
}

static float lpCutArea( const lpCutUV* p, int n, lpCutUV* centroid )
{
	float area = 0.0f, cu = 0.0f, ct = 0.0f;
	for ( int i = 0; i < n; ++i )
	{
		lpCutUV a = p[i], b = p[( i + 1 ) % n];
		float c = a.u * b.t - b.u * a.t;
		area += c;
		cu += ( a.u + b.u ) * c;
		ct += ( a.t + b.t ) * c;
	}
	if ( centroid != NULL && area > 0.0f )
	{
		*centroid = (lpCutUV){ cu / ( 3.0f * area ), ct / ( 3.0f * area ) };
	}
	return 0.5f * area;
}

// The body's frame of the stroke (def: a chop's sweep already square to its edge), made the first time one of its
// pieces is met
static int lpCutFrameOf( lpWorld* w, const lpCutDef* def, lpCutFrame* frames, int* count, int body )
{
	for ( int i = 0; i < *count; ++i )
	{
		if ( frames[i].body == body )
		{
			return i;
		}
	}
	lpCutFrame* f = frames + ( *count )++;
	lpWorldTransform xf = lpGetTransform( w, w->bodies.data + body );
	f->body = body;
	f->start = lpInvTransformWorldPoint( xf, def->start );
	f->edge = lpInvRotateVector( xf.q, def->edge );
	f->sweep = lpInvRotateVector( xf.q, def->sweep );
	f->normal = lpNormalize( lpCross( f->edge, f->sweep ) );
	f->offset = lpDot( f->normal, f->start );
	f->ee = lpDot( f->edge, f->edge );
	f->ew = lpDot( f->edge, f->sweep );
	f->ww = lpDot( f->sweep, f->sweep );
	f->det = f->ee * f->ww - f->ew * f->ew;
	f->reuse = LP_CUT_REUSE;
	f->roofOk = false;
	lpVec3 c = lpAdd( f->start, lpMulSV( 0.5f, lpAdd( f->edge, f->sweep ) ) );
	int32_t p[3];
	f->ok = lpGeom_GridPoint( c.x, c.y, c.z, p ) &&
			lpIPlane_MakeSnapped( f->normal, LP_XPOLY_SNAP_BITS, p, &f->plane, NULL );
	return *count - 1;
}

// A chop near a face of a piece it reaches takes the face's plane as its floor, so a blow deepens a notch instead of
// leaving a slab between two floors: within LP_CUT_REUSE of the floor at the patch's middle, and 3 degrees of it
static void lpCutReuseFloor( lpCutFrame* f, const lpShape* shape )
{
	lpVec3 c = lpAdd( f->start, lpMulSV( 0.5f, lpAdd( f->edge, f->sweep ) ) );
	for ( int k = 0; k < shape->faceCount; ++k )
	{
		lpPlane plane = shape->faces[k].plane;
		float along = lpDot( plane.normal, f->normal );
		float off = lpAbsFloat( lpDot( plane.normal, c ) - plane.offset );
		if ( lpAbsFloat( along ) >= 0.9986295f && off < f->reuse ) // cos 3 degrees
		{
			bool up = along > 0.0f; // the face of what is below the floor; else of what is above it
			f->reuse = off;
			f->plane = up ? shape->planes[k] : lpIPlane_Negate( shape->planes[k] );
			f->normal = up ? plane.normal : lpNeg( plane.normal );
			f->offset = up ? plane.offset : -plane.offset;
		}
	}
}

// The piece's section by the frame's plane (a chop: by its floor lifted into the notch), if the patch touches it: its
// hull into `hull` (the count into *count)
static bool lpCutSection( const lpShape* shape, const lpCutFrame* f, float lift, lpCutHit* hit, lpCutUV* hull,
						  int* count )
{
	*count = 0;
	lpVec3 points[LP_CUT_MAX_POINTS];
	lpCutUV uv[LP_CUT_MAX_POINTS], a[LP_CUT_MAX_POINTS], b[LP_CUT_MAX_POINTS];
	int n = lpShape_Section( shape, f->normal, f->offset + lift, points, LP_CUT_MAX_POINTS - 8 );
	for ( int i = 0; i < n; ++i )
	{
		uv[i] = lpCutToUV( f, points[i] );
	}
	n = lpCutHull( uv, n, hull );
	if ( n < 3 )
	{
		return false;
	}
	hit->tMin = hit->tMax = hull[0].t;
	hit->uMin = hit->uMax = hull[0].u;
	for ( int i = 1; i < n; ++i )
	{
		hit->tMin = lpMinFloat( hit->tMin, hull[i].t );
		hit->tMax = lpMaxFloat( hit->tMax, hull[i].t );
		hit->uMin = lpMinFloat( hit->uMin, hull[i].u );
		hit->uMax = lpMaxFloat( hit->uMax, hull[i].u );
	}
	lpCutUV centroid = { 0.0f, 0.0f };
	hit->area = lpCutArea( hull, n, &centroid ) * sqrtf( f->det );
	hit->center = lpAdd( f->start, lpAdd( lpMulSV( centroid.u, f->edge ), lpMulSV( centroid.t, f->sweep ) ) );
	// within the patch
	int k = lpCutClip( hull, n, -1.0f, 0.0f, 0.0f, a );
	k = lpCutClip( a, k, 1.0f, 0.0f, 1.0f, b );
	k = lpCutClip( b, k, 0.0f, -1.0f, 0.0f, a );
	k = lpCutClip( a, k, 0.0f, 1.0f, 1.0f, b );
	if ( k < 3 || lpCutArea( b, k, NULL ) <= 0.0f )
	{
		return false;
	}
	float entry = b[0].t;
	for ( int i = 1; i < k; ++i )
	{
		entry = lpMinFloat( entry, b[i].t );
	}
	entry = lpMaxFloat( entry, 0.0f );
	memcpy( &hit->key, &entry, sizeof( hit->key ) );
	*count = n;
	return true;
}

// Ropes the patch crosses before the edge stopped part, for no energy
static void lpCutRopes( lpWorld* w, const lpCutDef* def, float tStop )
{
	lpCutFrame f = { 0 };
	f.edge = def->edge;
	f.sweep = def->sweep;
	f.normal = lpNormalize( lpCross( def->edge, def->sweep ) );
	f.ee = lpDot( f.edge, f.edge );
	f.ew = lpDot( f.edge, f.sweep );
	f.ww = lpDot( f.sweep, f.sweep );
	f.det = f.ee * f.ww - f.ew * f.ew;
	for ( int i = 0; i < w->links.count; ++i )
	{
		const lpLink* l = w->links.data + i;
		if ( l->alive == false || l->def.type != lp_linkRope || l->def.strength <= 0.0f )
		{
			continue;
		}
		lpVec3 a = lpSubPos( l->points[0], def->start ), b = lpSubPos( l->points[1], def->start );
		float sa = lpDot( f.normal, a ), sb = lpDot( f.normal, b );
		if ( ( sa < 0.0f && sb < 0.0f ) || ( sa > 0.0f && sb > 0.0f ) || sa == sb )
		{
			continue;
		}
		lpCutUV p = lpCutToUV( &f, lpAdd( a, lpMulSV( sa / ( sa - sb ), lpSub( b, a ) ) ) );
		if ( p.u >= 0.0f && p.u <= 1.0f && p.t >= 0.0f && p.t <= tStop )
		{
			lpBreakLink( w, i, true );
		}
	}
}

// ---- a cut ----

typedef struct lpCut
{
	lpWorld* w;
	lpCutDef def;
	lpCutHit* hits; // crossed, in the order the edge reaches them
	int count;
	lpCutFrame* frames;
	lpCutUV* points; // the chop's sections
	lpCutReport* report;
} lpCut;

static bool lpCutHard( const lpCut* c, const lpCutHit* hit )
{
	const lpMaterialDef* m = lpMaterial( c->w, c->w->pieces.data[hit->piece].material );
	return m->breakable == false || m->hardness >= c->def.hardness;
}

static void lpCutStopAt( lpCut* c, int stop, const lpCutHit* hit )
{
	c->report->stop = (uint8_t)stop;
	c->report->piece = hit != NULL ? hit->piece : -1;
	c->report->generation = hit != NULL ? c->w->pieces.data[hit->piece].generation : 0;
}

// A slice walks the pieces as the edge reaches them, cutting through each it can, until one stops it: the t it
// stopped at
static float lpSlice( lpCut* c )
{
	lpWorld* w = c->w;
	float energy = c->def.energy, tStop = 1.0f;
	int chosen = 0;
	for ( int i = 0; i < c->count; ++i )
	{
		lpCutHit* hit = c->hits + i;
		float cost = hit->area * lpMaterial( w, w->pieces.data[hit->piece].material )->cutResistance;
		int stop = -1;
		if ( lpCutHard( c, hit ) )
		{
			stop = lp_cutHard;
		}
		else if ( hit->uMin < 0.0f || hit->uMax > 1.0f )
		{
			stop = lp_cutWide;
		}
		else if ( hit->tMin < 0.0f || hit->tMax > 1.0f )
		{
			stop = lp_cutShort;
		}
		else if ( cost > energy )
		{
			stop = lp_cutSpent;
		}
		else if ( w->jobsThisStep + chosen >= w->def.maxFractureJobsPerStep )
		{
			stop = lp_cutBudget;
		}
		if ( stop >= 0 )
		{
			memcpy( &tStop, &hit->key, sizeof( tStop ) );
			lpCutStopAt( c, stop, stop == lp_cutBudget ? NULL : hit );
			break;
		}
		hit->cut = true;
		energy -= cost;
		chosen += 1;
	}
	// What the edge has not passed when something stopped it stays whole: flesh beside a bone (the budget is no blade)
	float slack = LP_CUT_SLACK / lpLength( c->def.sweep );
	for ( int i = 0; i < c->count && c->report->stop != lp_cutBudget; ++i )
	{
		lpCutHit* hit = c->hits + i;
		if ( hit->cut && hit->tMax > tStop + slack )
		{
			hit->cut = false;
			energy += hit->area * lpMaterial( w, w->pieces.data[hit->piece].material )->cutResistance;
		}
	}
	for ( int i = 0; i < c->count; ++i )
	{
		c->report->pieces += c->hits[i].cut ? 1 : 0;
		c->report->area += c->hits[i].cut ? c->hits[i].area : 0.0f;
	}
	c->report->energyLeft = energy;
	return tStop;
}

// A chop's cost to bite to t: the area still whole at the floor between the edge's entry and t, over the pieces it
// reaches before `cap`, by their resistance; their area into *area
static float lpChopCost( const lpCut* c, float t, float cap, float* area )
{
	lpCutUV a[LP_CUT_MAX_POINTS], b[LP_CUT_MAX_POINTS];
	float cost = 0.0f;
	*area = 0.0f;
	for ( int i = 0; i < c->count; ++i )
	{
		const lpCutHit* hit = c->hits + i;
		float key;
		memcpy( &key, &hit->key, sizeof( key ) );
		if ( key >= cap || key >= t )
		{
			continue;
		}
		const lpCutFrame* f = c->frames + hit->frame;
		int k = lpCutClip( c->points + hit->first, hit->count, 0.0f, -1.0f, 0.0f, a );
		k = lpCutClip( a, k, 0.0f, 1.0f, t, b );
		float m2 = k >= 3 ? lpCutArea( b, k, NULL ) * sqrtf( f->det ) : 0.0f;
		*area += m2;
		cost += m2 * lpMaterial( c->w, c->w->pieces.data[hit->piece].material )->cutResistance;
	}
	return cost;
}

// A chop bites as deep as its energy buys, at most to the first piece too hard for it and the sweep's end: the apex's
// t. Each piece it reaches before the apex is notched whole.
static float lpChop( lpCut* c )
{
	lpWorld* w = c->w;
	float cap = 1.0f;
	const lpCutHit* hard = NULL;
	for ( int i = 0; i < c->count && hard == NULL; ++i )
	{
		hard = lpCutHard( c, c->hits + i ) ? c->hits + i : NULL;
	}
	if ( hard != NULL )
	{
		memcpy( &cap, &hard->key, sizeof( cap ) );
	}
	float area;
	float t = cap;
	if ( lpChopCost( c, cap, cap, &area ) > c->def.energy )
	{
		float lo = 0.0f, hi = cap;
		for ( int k = 0; k < 16; ++k )
		{
			float mid = 0.5f * ( lo + hi );
			bool affords = lpChopCost( c, mid, cap, &area ) <= c->def.energy;
			lo = affords ? mid : lo;
			hi = affords ? hi : mid;
		}
		t = lo;
	}
	// The step's job budget, in the order the edge reaches them
	int jobs = 0;
	for ( int i = 0; i < c->count; ++i )
	{
		float key;
		memcpy( &key, &c->hits[i].key, sizeof( key ) );
		if ( key < t && lpCutHard( c, c->hits + i ) == false )
		{
			if ( w->jobsThisStep + jobs >= w->def.maxFractureJobsPerStep )
			{
				t = key;
				lpCutStopAt( c, lp_cutBudget, NULL );
				break;
			}
			jobs += 1;
		}
	}

	// What stopped it: the budget, the energy (in the piece the apex is in), a harder piece, the sweep's end in a
	// piece, or nothing
	float cost = lpChopCost( c, t, cap, &area );
	const lpCutHit* in = NULL;
	for ( int i = 0; i < c->count && in == NULL; ++i )
	{
		float key;
		memcpy( &key, &c->hits[i].key, sizeof( key ) );
		in = key < t && c->hits[i].tMax > t ? c->hits + i : NULL;
	}
	if ( c->report->stop == lp_cutBudget )
	{
	}
	else if ( t < cap )
	{
		lpCutStopAt( c, lp_cutSpent, in );
	}
	else if ( hard != NULL )
	{
		lpCutStopAt( c, lp_cutHard, hard );
	}
	else if ( in != NULL )
	{
		lpCutStopAt( c, lp_cutShort, in );
	}

	// The roof through the apex, in each body's frame, at `wedge` from its floor
	lpCosSin cs = lpComputeCosSin( c->def.wedge );
	for ( int i = 0; i < c->count; ++i )
	{
		lpCutHit* hit = c->hits + i;
		float key;
		memcpy( &key, &hit->key, sizeof( key ) );
		hit->cut = key < t && lpCutHard( c, hit ) == false;
		lpCutFrame* f = c->frames + hit->frame;
		if ( hit->cut == false || f->roofOk )
		{
			continue;
		}
		lpVec3 apex = lpAdd( f->start, lpAdd( lpMulSV( 0.5f, f->edge ), lpMulSV( t, f->sweep ) ) );
		lpVec3 n = lpNeg( lpAdd( lpMulSV( cs.sine, lpNormalize( f->sweep ) ), lpMulSV( cs.cosine, f->normal ) ) );
		int32_t p[3];
		f->roofOk = lpGeom_GridPoint( apex.x, apex.y, apex.z, p ) &&
					lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, p, &f->roof, NULL );
	}
	for ( int i = 0; i < c->count; ++i )
	{
		c->hits[i].cut = c->hits[i].cut && c->frames[c->hits[i].frame].roofOk;
		c->report->pieces += c->hits[i].cut ? 1 : 0;
	}
	c->report->area = area;
	c->report->energyLeft = c->def.energy - cost;
	return t;
}

static void lpCutOne( lpWorld* w, const lpCutDef* given, lpCutReport* report )
{
	lpCut c = { 0 };
	c.w = w;
	c.def = *given;
	c.report = report;
	lpCutDef* def = &c.def;
	bool chop = def->wedge > 0.0f;
	float range = w->def.maxRayRange; // the patch's sides: one step's cone
	float edgeLength = lpLength( def->edge );
	def->edge = edgeLength > range ? lpMulSV( range / edgeLength, def->edge ) : def->edge;
	if ( chop && edgeLength > 0.0f ) // a chop bites square to its edge
	{
		lpVec3 e = lpMulSV( 1.0f / edgeLength, def->edge );
		def->sweep = lpSub( def->sweep, lpMulSV( lpDot( def->sweep, e ), e ) );
	}
	float sweepLength = lpLength( def->sweep );
	def->sweep = sweepLength > range ? lpMulSV( range / sweepLength, def->sweep ) : def->sweep;
	memset( report, 0, sizeof( *report ) );
	report->stop = lp_cutThrough;
	report->piece = -1;
	report->energyLeft = def->energy;
	report->point = lpOffsetPos( def->start, lpMulSV( 0.5f, def->edge ) );
	float area = lpLength( lpCross( def->edge, def->sweep ) );
	if ( ( area > 1e-8f ) == false || ( def->energy >= 0.0f ) == false || ( chop && def->wedge >= 1.5f ) )
	{
		return; // no patch, or a notch that does not close
	}

	// The candidates: the pieces in the patch's box, with physics, at most LP_CUT_MAX_PIECES, lowest index first
	lpVec3 lo = lpVec3_zero, hi = lpVec3_zero;
	lpVec3 corners[3] = { def->edge, def->sweep, lpAdd( def->edge, def->sweep ) };
	for ( int i = 0; i < 3; ++i )
	{
		lo = lpMin( lo, corners[i] );
		hi = lpMax( hi, corners[i] );
	}
	lpVec3 s = lpToVec3( def->start );
	float grow = chop ? LP_CUT_REUSE + LP_CUT_LIFT : 0.0f; // a chop reaches a floor that far off its own
	lo = lpSub( lo, (lpVec3){ grow, grow, grow } );
	hi = lpAdd( hi, (lpVec3){ grow, grow, grow } );
	lpQueryPieces( w, (lpAABB){ lpAdd( s, lo ), lpAdd( s, hi ) } );
	int count = w->scratchPieces.count < LP_CUT_MAX_PIECES ? w->scratchPieces.count : LP_CUT_MAX_PIECES;
	int* candidates = lpAlloc( sizeof( int ) * (size_t)( count > 0 ? count : 1 ) );
	c.hits = lpAlloc( sizeof( lpCutHit ) * (size_t)( count > 0 ? count : 1 ) );
	c.frames = lpAlloc( sizeof( lpCutFrame ) * (size_t)( count > 0 ? count : 1 ) );
	int frameCount = 0, n = 0;
	for ( int i = 0; i < count; ++i )
	{
		int pieceIndex = w->scratchPieces.data[i];
		const lpPiece* p = w->pieces.data + pieceIndex;
		if ( p->body >= 0 && LP_PHYS_NULL( w->bodies.data[p->body].id ) == false ) // not ghosts and scrap
		{
			candidates[n++] = pieceIndex;
			int frame = lpCutFrameOf( w, def, c.frames, &frameCount, p->body );
			if ( chop )
			{
				lpCutReuseFloor( c.frames + frame, p->shape );
			}
		}
	}
	count = n;
	n = 0;
	LP_ARRAY( lpCutUV ) points = { 0 };
	lpCutUV hull[LP_CUT_MAX_POINTS + 1];
	for ( int i = 0; i < count; ++i )
	{
		const lpPiece* p = w->pieces.data + candidates[i];
		lpCutHit* hit = c.hits + n;
		hit->piece = candidates[i];
		hit->frame = lpCutFrameOf( w, def, c.frames, &frameCount, p->body );
		hit->cut = false;
		const lpCutFrame* f = c.frames + hit->frame;
		// exactly: a slice's plane parts the piece; something of it is above a chop's floor
		int side = f->ok ? lpShape_Side( p->shape, &f->plane ) : 0;
		int k = 0;
		bool reached = chop ? ( side & 2 ) != 0 : side == 3;
		if ( reached && lpCutSection( p->shape, f, chop ? LP_CUT_LIFT : 0.0f, hit, hull, &k ) )
		{
			hit->first = points.count;
			hit->count = k;
			for ( int j = 0; j < k && chop; ++j )
			{
				lpArray_Push( points, hull[j] );
			}
			n += 1;
		}
	}
	c.count = n;
	c.points = points.data;
	if ( n > 1 )
	{
		qsort( c.hits, (size_t)n, sizeof( lpCutHit ), lpCompareCutHits );
	}

	float t = chop ? lpChop( &c ) : lpSlice( &c );
	report->depth = t * lpLength( def->sweep );
	report->point = lpOffsetPos( def->start, lpAdd( lpMulSV( 0.5f, def->edge ), lpMulSV( t, def->sweep ) ) );
	lpCutRopes( w, def, t );

	// Each piece cut by its body's planes, in parallel; integrated in the order the edge reached them. The chip
	// flies from the apex, out of the notch.
	w->jobCount = 0;
	for ( int i = 0; i < c.count; ++i )
	{
		const lpCutHit* hit = c.hits + i;
		if ( hit->cut == false )
		{
			continue;
		}
		const lpPiece* p = w->pieces.data + hit->piece;
		const lpCutFrame* f = c.frames + hit->frame;
		lpWakeRubble( w, p->body );
		lpDetonate( w, hit->piece );
		lpVec3 at = chop ? lpAdd( f->start, lpAdd( lpMulSV( 0.5f, f->edge ), lpMulSV( t, f->sweep ) ) ) : hit->center;
		lpWorldTransform xf = lpGetTransform( w, w->bodies.data + p->body );
		lpImpactDef impact = { 0 }; // no energy: it damages no bond
		impact.point = lpTransformWorldPoint( xf, at );
		impact.direction = lpNormalize( def->sweep );
		impact.radius = 1e-3f;
		lpFractureJob* job = lpNextJob( w );
		lpPrepareFractureJob( w, job, hit->piece, at, &impact, false, false );
		job->input.cutCount = chop ? 2 : 1;
		job->input.cuts[0] = f->plane;
		job->input.cuts[1] = f->roof;
	}
	w->jobsThisStep += w->jobCount;
	w->fullJobsThisStep += w->jobCount;
	lpRunFractureJobs( w, 0, NULL );
	lpArray_Free( points );
	lpFree( c.frames );
	lpFree( c.hits );
	lpFree( candidates );
}

void lpProcessCuts( lpWorld* w )
{
	for ( int i = 0; i < w->cuts.count; ++i )
	{
		lpCutReport report;
		lpCutOne( w, w->cuts.data + i, &report );
		lpArray_Push( w->cutReports, report );
	}
	w->cuts.count = 0;
}

void lpWorld_AddCut( lpWorld* w, const lpCutDef* cut )
{
	lpGuardFp( w ); // between steps, on the caller's thread
	lpArray_Push( w->cuts, *cut );
}

const lpCutReport* lpWorld_GetCutReports( const lpWorld* w, int* count )
{
	*count = w->cutReports.count;
	return w->cutReports.data;
}
