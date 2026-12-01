// SPDX-License-Identifier: MIT
// Cuts (lpf.h, lpCutDef): which pieces an edge crosses and in what order, what it can pay for, and the exact planes it
// cuts them by. A cut is a fracture job with given planes (xpattern.c's lpXCutBy), run and integrated by impact.c. The
// choice is in floats, made once per cut in call order; each body's plane is exact, so its pieces' cut faces are
// coplanar. The design: docs/research/m11b-cutting.md.

#include "world.h"

#include <math.h>
#include <string.h>

#define LP_CUT_MAX_PIECES 1024 // pieces a cut's plane reaches that it takes, the nearest (by entry) first
#define LP_CUT_MAX_POINTS 512  // a section's points
// An edge stopped at t still cuts what it passed by then, and what ends within this of it along the sweep (m): a log
// resting on the ground that stops the edge, sunk into it by the contact's slop
#define LP_CUT_SLACK 0.01f
// A chop: the face it may take as its floor instead (m, at the patch's middle); and how far above its floor it measures
// what is still whole, past what an earlier blow opened (m)
#define LP_CUT_REUSE 0.02f
#define LP_CUT_LIFT 0.001f

// The stroke in a body's frame, and its planes there
typedef struct lpCutFrame
{
	int body;
	bool ok, roofOk;		   // its planes are on the grid
	lpVec3 start, edge, sweep; // the patch, start + u edge + t sweep (lpVec2 x, y); a chop's sweep square to its edge
	lpVec3 normal;			   // of the float plane sections are taken on: the cut's, or a chop's floor
	float offset;			   // that plane's
	float ee, ew, ww, det;	   // the patch's metric
	lpIPlane plane, roof;	   // the cut, or a chop's floor; a chop's roof, through its apex
	float reuse;			   // a chop: how far off its floor the face it took instead is (m); LP_CUT_REUSE: none
} lpCutFrame;

typedef struct lpCutHit
{
	float entry; // the t at which the edge reaches it (>= 0)
	int piece, frame;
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
	if ( x->entry != y->entry )
	{
		return x->entry < y->entry ? -1 : 1;
	}
	return ( x->piece > y->piece ) - ( x->piece < y->piece );
}

static void lpCutPatch( lpCutFrame* f, lpVec3 start, lpVec3 edge, lpVec3 sweep )
{
	f->start = start;
	f->edge = edge;
	f->sweep = sweep;
	f->normal = lpNormalize( lpCross( edge, sweep ) );
	f->offset = lpDot( f->normal, start );
	f->ee = lpDot( edge, edge );
	f->ew = lpDot( edge, sweep );
	f->ww = lpDot( sweep, sweep );
	f->det = f->ee * f->ww - f->ew * f->ew;
}

// The point in the middle of the edge at t
static lpVec3 lpCutApex( const lpCutFrame* f, float t )
{
	return lpAdd( f->start, lpAdd( lpMulSV( 0.5f, f->edge ), lpMulSV( t, f->sweep ) ) );
}

static lpVec2 lpCutToUV( const lpCutFrame* f, lpVec3 p )
{
	lpVec3 r = lpSub( p, f->start );
	float a = lpDot( r, f->edge ), b = lpDot( r, f->sweep );
	return (lpVec2){ ( f->ww * a - f->ew * b ) / f->det, ( f->ee * b - f->ew * a ) / f->det };
}

// The polygon's part with t <= tMax (and t >= 0, 0 <= u <= 1 when `patch`); its area in m^2, centroid into *c
static float lpCutClip( const lpCutFrame* f, const lpVec2* in, int n, float tMax, bool patch, lpVec2* c )
{
	lpVec2 a[LP_POLYGON2_MAX], b[LP_POLYGON2_MAX];
	if ( patch )
	{
		n = lpClipPolygon2( in, n, (lpVec2){ 0.0f, 0.0f }, (lpVec2){ 0.0f, 1.0f }, -1.0f, a );
		n = lpClipPolygon2( a, n, (lpVec2){ 1.0f, 0.0f }, (lpVec2){ 1.0f, 1.0f }, 1.0f, b );
	}
	n = lpClipPolygon2( patch ? b : in, n, (lpVec2){ 0.0f, 0.0f }, (lpVec2){ 1.0f, 0.0f }, 1.0f, a );
	n = lpClipPolygon2( a, n, (lpVec2){ 0.0f, tMax }, (lpVec2){ 1.0f, tMax }, -1.0f, b );
	if ( c != NULL ) // its least t
	{
		c->y = n > 0 ? b[0].y : 0.0f;
		for ( int i = 1; i < n; ++i )
		{
			c->y = lpMinFloat( c->y, b[i].y );
		}
	}
	return n >= 3 ? lpPolygonArea2( b, n, NULL ) * sqrtf( f->det ) : 0.0f;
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
	*f = (lpCutFrame){ 0 };
	lpWorldTransform xf = lpGetTransform( w, w->bodies.data + body );
	lpCutPatch( f, lpInvTransformWorldPoint( xf, def->start ), lpInvRotateVector( xf.q, def->edge ),
				lpInvRotateVector( xf.q, def->sweep ) );
	f->body = body;
	f->reuse = LP_CUT_REUSE;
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
// corners into `hull` (the count into *count)
static bool lpCutSection( const lpShape* shape, const lpCutFrame* f, float lift, lpCutHit* hit, lpVec2* hull,
						  int* count )
{
	lpVec3 points[LP_CUT_MAX_POINTS];
	lpVec2 uv[LP_CUT_MAX_POINTS];
	int order[LP_CUT_MAX_POINTS], corners[2 * LP_CUT_MAX_POINTS];
	int n = lpShape_Section( shape, f->normal, f->offset + lift, points, LP_CUT_MAX_POINTS );
	for ( int i = 0; i < n; ++i )
	{
		uv[i] = lpCutToUV( f, points[i] );
	}
	n = lpHull2( uv, n, order, corners );
	n = n < LP_POLYGON2_MAX ? n : 0; // (more corners than a section of a low-poly piece has: not cut)
	*count = n;
	for ( int i = 0; i < n; ++i )
	{
		hull[i] = uv[corners[i]];
		hit->tMin = i == 0 ? hull[i].y : lpMinFloat( hit->tMin, hull[i].y );
		hit->tMax = i == 0 ? hull[i].y : lpMaxFloat( hit->tMax, hull[i].y );
		hit->uMin = i == 0 ? hull[i].x : lpMinFloat( hit->uMin, hull[i].x );
		hit->uMax = i == 0 ? hull[i].x : lpMaxFloat( hit->uMax, hull[i].x );
	}
	lpVec2 c = { 0.0f, 0.0f }, entry = { 0.0f, 0.0f };
	hit->area = n >= 3 ? lpPolygonArea2( hull, n, &c ) * sqrtf( f->det ) : 0.0f;
	hit->center = lpAdd( f->start, lpAdd( lpMulSV( c.x, f->edge ), lpMulSV( c.y, f->sweep ) ) );
	bool inside = n >= 3 && lpCutClip( f, hull, n, 1.0f, true, &entry ) > 0.0f;
	hit->entry = lpMaxFloat( entry.y, 0.0f );
	return inside;
}

// Ropes the patch crosses before the edge stopped part, for no energy
static void lpCutRopes( lpWorld* w, const lpCutDef* def, float tStop )
{
	lpCutFrame f;
	lpCutPatch( &f, lpVec3_zero, def->edge, def->sweep );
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
		lpVec2 p = lpCutToUV( &f, lpAdd( a, lpMulSV( sa / ( sa - sb ), lpSub( b, a ) ) ) );
		if ( p.x >= 0.0f && p.x <= 1.0f && p.y >= 0.0f && p.y <= tStop )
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
	lpVec2* points; // the chop's sections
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

// A slice: the first piece that stops the edge whatever it has left (too hard, too wide, or the stroke ends in it);
// then the pieces before it, as the edge reaches them, each cut through if it ends before that stop and the edge can
// pay, until it cannot or the step's jobs run out. The t it stopped at.
static float lpSlice( lpCut* c )
{
	lpWorld* w = c->w;
	float energy = c->def.energy, tStop = 1.0f, slack = LP_CUT_SLACK / lpLength( c->def.sweep );
	int end = 0, chosen = 0;
	for ( ; end < c->count; ++end )
	{
		const lpCutHit* hit = c->hits + end;
		int stop = lpCutHard( c, hit )							 ? lp_cutHard
				   : hit->uMin < 0.0f || hit->uMax > 1.0f ? lp_cutWide
				   : hit->tMin < 0.0f || hit->tMax > 1.0f ? lp_cutShort
														  : -1;
		if ( stop >= 0 )
		{
			tStop = hit->entry;
			lpCutStopAt( c, stop, hit );
			break;
		}
	}
	for ( int i = 0; i < end; ++i )
	{
		lpCutHit* hit = c->hits + i;
		float cost = hit->area * lpMaterial( w, w->pieces.data[hit->piece].material )->cutResistance;
		if ( hit->tMax > tStop + slack )
		{
			continue; // it reaches past the stop: flesh beside a bone stays whole, for nothing
		}
		if ( cost > energy || w->jobsThisStep + chosen >= w->def.maxFractureJobsPerStep )
		{
			tStop = hit->entry;
			lpCutStopAt( c, cost > energy ? lp_cutSpent : lp_cutBudget, cost > energy ? hit : NULL );
			break;
		}
		hit->cut = true;
		energy -= cost;
		chosen += 1;
	}
	// What the edge has not passed where it was spent stays whole (the budget is no blade)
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
	float cost = 0.0f;
	*area = 0.0f;
	for ( int i = 0; i < c->count; ++i )
	{
		const lpCutHit* hit = c->hits + i;
		if ( hit->entry >= cap || hit->entry >= t )
		{
			continue;
		}
		const lpCutFrame* f = c->frames + hit->frame;
		float m2 = lpCutClip( f, c->points + hit->first, hit->count, t, false, NULL );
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
	const lpCutHit* hard = NULL;
	for ( int i = 0; i < c->count && hard == NULL; ++i )
	{
		hard = lpCutHard( c, c->hits + i ) ? c->hits + i : NULL;
	}
	float area, cap = hard != NULL ? hard->entry : 1.0f, t = cap;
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
		float key = c->hits[i].entry;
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
		in = c->hits[i].entry < t && c->hits[i].tMax > t ? c->hits + i : NULL;
	}
	if ( c->report->stop != lp_cutBudget && ( t < cap || hard != NULL || in != NULL ) )
	{
		bool spent = t < cap; // in the piece the apex is in
		int stop = spent ? lp_cutSpent : hard != NULL ? lp_cutHard : lp_cutShort;
		lpCutStopAt( c, stop, spent || hard == NULL ? in : hard );
	}

	// The roof through the apex, in each body's frame, at `wedge` from its floor
	lpCosSin cs = lpComputeCosSin( c->def.wedge );
	for ( int i = 0; i < c->count; ++i )
	{
		lpCutHit* hit = c->hits + i;
		hit->cut = hit->entry < t && lpCutHard( c, hit ) == false;
		lpCutFrame* f = c->frames + hit->frame;
		if ( hit->cut && f->roofOk == false )
		{
			lpVec3 apex = lpCutApex( f, t ); // on the floor, which may be a face it took instead of its own
			apex = lpMulAdd( apex, f->offset - lpDot( f->normal, apex ), f->normal );
			lpVec3 n = lpNeg( lpAdd( lpMulSV( cs.sine, lpNormalize( f->sweep ) ), lpMulSV( cs.cosine, f->normal ) ) );
			int32_t p[3];
			f->roofOk = lpGeom_GridPoint( apex.x, apex.y, apex.z, p ) &&
						lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, p, &f->roof, NULL );
		}
		hit->cut = hit->cut && f->roofOk;
		c->report->pieces += hit->cut ? 1 : 0;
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
		lpVec3 e = lpMulSV( 1.0f / lpMinFloat( edgeLength, range ), def->edge ); // the clamped edge's direction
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

	// The pieces in the patch's box; those its plane reaches, at most LP_CUT_MAX_PIECES of them, the nearest first
	lpVec3 lo = lpMin( lpMin( lpVec3_zero, def->edge ), lpMin( def->sweep, lpAdd( def->edge, def->sweep ) ) );
	lpVec3 hi = lpMax( lpMax( lpVec3_zero, def->edge ), lpMax( def->sweep, lpAdd( def->edge, def->sweep ) ) );
	lpVec3 s = lpToVec3( def->start );
	float grow = chop ? LP_CUT_REUSE + LP_CUT_LIFT : 0.0f; // a chop reaches a floor that far off its own
	lo = lpSub( lo, (lpVec3){ grow, grow, grow } );
	hi = lpAdd( hi, (lpVec3){ grow, grow, grow } );
	lpQueryPieces( w, (lpAABB){ lpAdd( s, lo ), lpAdd( s, hi ) } );
	int count = w->scratchPieces.count;
	c.hits = lpAlloc( sizeof( lpCutHit ) * (size_t)( count > 0 ? count : 1 ) );
	c.frames = lpAlloc( sizeof( lpCutFrame ) * (size_t)( count > 0 ? count : 1 ) );
	int frameCount = 0, n = 0;
	LP_ARRAY( lpVec2 ) points = { 0 };
	lpVec2 hull[LP_POLYGON2_MAX];
	for ( int pass = 0; pass < 2; ++pass ) // each body's frame (a chop: its floor) first, then the sections
	{
		for ( int i = 0; i < count; ++i )
		{
			const lpPiece* p = w->pieces.data + w->scratchPieces.data[i];
			if ( p->shape->volume < lpGhostVolume( w, p->material ) ) // split.c's floor: the edge passes through
			{
				continue;
			}
			int frame = lpCutFrameOf( w, def, c.frames, &frameCount, p->body );
			if ( pass == 0 && chop )
			{
				lpCutReuseFloor( c.frames + frame, p->shape );
			}
			if ( pass == 0 )
			{
				continue;
			}
			lpCutHit* hit = c.hits + n;
			hit->piece = w->scratchPieces.data[i];
			hit->frame = frame;
			hit->cut = false;
			const lpCutFrame* f = c.frames + frame;
			// exactly: a slice's plane parts the piece; something of it is above a chop's floor
			int side = f->ok ? lpShape_Side( p->shape, &f->plane ) : 0, k = 0;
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
	}
	c.points = points.data;
	if ( n > 1 )
	{
		qsort( c.hits, (size_t)n, sizeof( lpCutHit ), lpCompareCutHits );
	}
	c.count = n < LP_CUT_MAX_PIECES ? n : LP_CUT_MAX_PIECES;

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
		lpVec3 at = chop ? lpCutApex( f, t ) : hit->center;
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
