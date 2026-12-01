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

typedef struct lpCutUV
{
	float u, t;
} lpCutUV;

// The stroke in a body's frame, and its plane there
typedef struct lpCutFrame
{
	int body;
	bool ok; // its plane is on the grid
	lpVec3 start, edge, sweep, normal;
	float ee, ew, ww, det; // the patch's metric
	lpIPlane plane;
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

// The body's frame of the stroke, made the first time one of its pieces is met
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
	f->ee = lpDot( f->edge, f->edge );
	f->ew = lpDot( f->edge, f->sweep );
	f->ww = lpDot( f->sweep, f->sweep );
	f->det = f->ee * f->ww - f->ew * f->ew;
	lpVec3 c = lpAdd( f->start, lpMulSV( 0.5f, lpAdd( f->edge, f->sweep ) ) );
	int32_t p[3];
	f->ok = lpGeom_GridPoint( c.x, c.y, c.z, p ) &&
			lpIPlane_MakeSnapped( f->normal, LP_XPOLY_SNAP_BITS, p, &f->plane, NULL );
	return *count - 1;
}

// The piece's section by the frame's plane, if the plane parts it exactly and the patch touches it
static bool lpCutSection( const lpShape* shape, const lpCutFrame* f, lpCutHit* hit )
{
	if ( f->ok == false || lpShape_Side( shape, &f->plane ) != 3 )
	{
		return false;
	}
	lpVec3 points[LP_CUT_MAX_POINTS];
	lpCutUV uv[LP_CUT_MAX_POINTS], hull[LP_CUT_MAX_POINTS + 1], a[LP_CUT_MAX_POINTS], b[LP_CUT_MAX_POINTS];
	int n = lpShape_Section( shape, f->normal, lpDot( f->normal, f->start ), points, LP_CUT_MAX_POINTS - 8 );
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

static void lpCut( lpWorld* w, const lpCutDef* given, lpCutReport* report )
{
	lpCutDef def = *given;
	float range = w->def.maxRayRange; // the patch's sides: one step's cone
	float edgeLength = lpLength( def.edge ), sweepLength = lpLength( def.sweep );
	def.edge = edgeLength > range ? lpMulSV( range / edgeLength, def.edge ) : def.edge;
	def.sweep = sweepLength > range ? lpMulSV( range / sweepLength, def.sweep ) : def.sweep;
	sweepLength = lpLength( def.sweep );
	memset( report, 0, sizeof( *report ) );
	report->stop = lp_cutThrough;
	report->piece = -1;
	report->energyLeft = def.energy;
	report->point = lpOffsetPos( def.start, lpMulSV( 0.5f, def.edge ) );
	float area = lpLength( lpCross( def.edge, def.sweep ) );
	if ( ( area > 1e-8f ) == false || ( def.energy >= 0.0f ) == false || def.wedge > 0.0f )
	{
		return; // no patch (a chop: step 3)
	}

	// The candidates: the pieces in the patch's box, with physics, at most LP_CUT_MAX_PIECES, lowest index first
	lpVec3 lo = lpVec3_zero, hi = lpVec3_zero;
	lpVec3 corners[3] = { def.edge, def.sweep, lpAdd( def.edge, def.sweep ) };
	for ( int i = 0; i < 3; ++i )
	{
		lo = lpMin( lo, corners[i] );
		hi = lpMax( hi, corners[i] );
	}
	lpVec3 s = lpToVec3( def.start );
	lpQueryPieces( w, (lpAABB){ lpAdd( s, lo ), lpAdd( s, hi ) } );
	int count = w->scratchPieces.count < LP_CUT_MAX_PIECES ? w->scratchPieces.count : LP_CUT_MAX_PIECES;
	lpCutHit* hits = lpAlloc( sizeof( lpCutHit ) * (size_t)( count > 0 ? count : 1 ) );
	lpCutFrame* frames = lpAlloc( sizeof( lpCutFrame ) * (size_t)( count > 0 ? count : 1 ) );
	int frameCount = 0, n = 0;
	for ( int i = 0; i < count; ++i )
	{
		int pieceIndex = w->scratchPieces.data[i];
		const lpPiece* p = w->pieces.data + pieceIndex;
		if ( p->body < 0 || LP_PHYS_NULL( w->bodies.data[p->body].id ) )
		{
			continue; // ghosts and scrap
		}
		lpCutHit* hit = hits + n;
		hit->piece = pieceIndex;
		hit->frame = lpCutFrameOf( w, &def, frames, &frameCount, p->body );
		hit->cut = false;
		n += lpCutSection( p->shape, frames + hit->frame, hit ) ? 1 : 0;
	}
	if ( n > 1 )
	{
		qsort( hits, (size_t)n, sizeof( lpCutHit ), lpCompareCutHits );
	}

	// The edge goes through them as it reaches them, until one stops it
	float energy = def.energy, tStop = 1.0f;
	int chosen = 0;
	for ( int i = 0; i < n; ++i )
	{
		lpCutHit* hit = hits + i;
		const lpPiece* p = w->pieces.data + hit->piece;
		const lpMaterialDef* m = lpMaterial( w, p->material );
		float cost = hit->area * m->cutResistance;
		int stop = -1;
		if ( m->breakable == false || m->hardness >= def.hardness )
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
			report->stop = (uint8_t)stop;
			report->piece = stop == lp_cutBudget ? -1 : hit->piece;
			report->generation = stop == lp_cutBudget ? 0 : p->generation;
			break;
		}
		hit->cut = true;
		energy -= cost;
		chosen += 1;
	}
	// What the edge has not passed when something stopped it stays whole: flesh beside a bone (the budget is no blade)
	for ( int i = 0; i < n && report->stop != lp_cutBudget; ++i )
	{
		lpCutHit* hit = hits + i;
		if ( hit->cut && hit->tMax > tStop + LP_CUT_SLACK / sweepLength )
		{
			hit->cut = false;
			energy += hit->area * lpMaterial( w, w->pieces.data[hit->piece].material )->cutResistance;
			chosen -= 1;
		}
	}
	report->energyLeft = energy;
	report->depth = tStop * sweepLength;
	report->point = lpOffsetPos( def.start, lpAdd( lpMulSV( 0.5f, def.edge ), lpMulSV( tStop, def.sweep ) ) );
	lpCutRopes( w, &def, tStop );

	// Each piece cut by its body's plane, in parallel; integrated in the order the edge reached them
	w->jobCount = 0;
	for ( int i = 0; i < n; ++i )
	{
		const lpCutHit* hit = hits + i;
		if ( hit->cut == false )
		{
			continue;
		}
		const lpPiece* p = w->pieces.data + hit->piece;
		lpWakeRubble( w, p->body );
		lpDetonate( w, hit->piece );
		lpWorldTransform xf = lpGetTransform( w, w->bodies.data + p->body );
		lpImpactDef impact = { 0 }; // no energy: it damages no bond
		impact.point = lpTransformWorldPoint( xf, hit->center );
		impact.direction = lpNormalize( def.sweep );
		impact.radius = 1e-3f;
		lpFractureJob* job = lpNextJob( w );
		lpPrepareFractureJob( w, job, hit->piece, hit->center, &impact, false, false );
		job->input.cutCount = 1;
		job->input.cuts[0] = frames[hit->frame].plane;
		report->pieces += 1;
		report->area += hit->area;
	}
	w->jobsThisStep += w->jobCount;
	w->fullJobsThisStep += w->jobCount;
	lpRunFractureJobs( w, 0, NULL );
	lpFree( frames );
	lpFree( hits );
}

void lpProcessCuts( lpWorld* w )
{
	for ( int i = 0; i < w->cuts.count; ++i )
	{
		lpCutReport report;
		lpCut( w, w->cuts.data + i, &report );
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
