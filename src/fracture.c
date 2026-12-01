// SPDX-License-Identifier: MIT

#include "fracture.h"

#include "whull.h"
#include "xpattern.h"

#include <float.h>

// Sites inside the parent: dense near the impact (density ~ 1/distance, the ejecta), 4-6 ring sites around the
// damage radius that shape a jagged rim, and at most three far sites that keep the rest of the piece in large plates.
typedef struct lpSiteParams
{
	lpVec3 impact;
	float radius;
	float fragmentSize;
	float plateSize;
	int maxSites;
	lpVec3 grainAxis; // ring sites stay out of a 25 degree cone around this axis; zero for none
	float stretch;	  // the parent is squashed along grainAxis by this (> 1): distances along it count this much more
	lpMatrix3 frame;	  // stretch > 1: the square axes the sites are drawn on, in real space (its columns: lpGrainFrame)
	lpAABB frameBox;	  // the real parent's extents on them
	lpMatrix3 toParent; // a point on them into the squashed parent
	int ringSites;	  // how many ring sites to aim for (0 for none: a broken log end is one piece)
	int firstDraws;	  // a loop of draws with no site yet gives up after this many (LP_SITE_FIRST_DRAWS)
} lpSiteParams;

// ---- site generation ----

static lpVec3 lpRandomInBox( lpRandom* rng, lpAABB box )
{
	lpVec3 p; // one draw per statement: C leaves the order inside an initializer open
	p.x = lpRandom_Range( rng, box.lowerBound.x, box.upperBound.x );
	p.y = lpRandom_Range( rng, box.lowerBound.y, box.upperBound.y );
	p.z = lpRandom_Range( rng, box.lowerBound.z, box.upperBound.z );
	return p;
}

lpVec3 lpRandomUnitVector( lpRandom* rng )
{
	for ( int i = 0; i < 64; ++i )
	{
		lpVec3 p; // one draw per statement: C leaves the order inside an initializer open
		p.x = lpRandom_Range( rng, -1.0f, 1.0f );
		p.y = lpRandom_Range( rng, -1.0f, 1.0f );
		p.z = lpRandom_Range( rng, -1.0f, 1.0f );
		float l2 = lpLengthSquared( p );
		if ( l2 > 0.01f && l2 <= 1.0f )
		{
			return lpMulSV( 1.0f / sqrtf( l2 ), p );
		}
	}
	return (lpVec3){ 0.0f, 1.0f, 0.0f };
}

static bool lpIsTooClose( lpVec3 p, const lpVec3* sites, int count, float spacingSquared )
{
	for ( int i = 0; i < count; ++i )
	{
		if ( lpDistanceSquared( p, sites[i] ) < spacingSquared )
		{
			return true;
		}
	}
	return false;
}

// Half the polyhedron's least width across its faces
static float lpHalfWidth( const lpPoly* poly )
{
	float least = FLT_MAX;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpPlane* plane = &poly->faces[f].plane;
		float deepest = 0.0f;
		for ( int v = 0; v < poly->vertexCount; ++v )
		{
			deepest = lpMinFloat( deepest, lpDot( plane->normal, poly->vertices[v] ) - plane->offset );
		}
		least = lpMinFloat( least, -deepest );
	}
	return 0.5f * least;
}

// A point drawn on the frame's axes (real space) moved into the squashed parent; without a grain the axes are the
// parent's own
static lpVec3 lpFramePoint( const lpSiteParams* params, lpVec3 f )
{
	return params->stretch > 1.0f ? lpMulMV( params->toParent, f ) : f;
}

// The polyhedron's extents on a frame's axes
static lpAABB lpFrameBox( const lpPoly* poly, lpMatrix3 frame )
{
	lpAABB box = { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };
	for ( int v = 0; v < poly->vertexCount; ++v )
	{
		lpVec3 p = lpVec3_zero;
		p.x = lpDot( frame.cx, poly->vertices[v] );
		p.y = lpDot( frame.cy, poly->vertices[v] );
		p.z = lpDot( frame.cz, poly->vertices[v] );
		box.lowerBound = lpMin( box.lowerBound, p );
		box.upperBound = lpMax( box.upperBound, p );
	}
	return box;
}

// The box the inner sites are drawn in on a frame (the damage sphere's, clipped to the parent's extents), and the
// impact's point on the frame clamped to them in focus
static lpAABB lpDamageBox( lpAABB box, lpVec3 impact, float radius, lpVec3* focus )
{
	*focus = lpClamp( impact, box.lowerBound, box.upperBound );
	lpVec3 reach = { radius, radius, radius };
	lpAABB inner = { lpMax( box.lowerBound, lpSub( *focus, reach ) ), lpMin( box.upperBound, lpAdd( *focus, reach ) ) };
	return inner;
}

// The axes a grained piece's sites are drawn on (its columns), and the piece's extents on them in box. Of two: its own
// axes, which fit a piece lying along them whatever its grain (a slab cut at an angle to it), and the grain's, which
// fit a plank along its grain however it lies in its object (a roof's, a brace's): the grain, the piece's face normal
// made square to it whose box across the grain is smallest, and the third. The one whose damage box is smaller: both
// hold all the damage that reaches the piece, so the smaller wastes fewer draws.
static lpMatrix3 lpGrainFrame( const lpPoly* poly, lpVec3 grain, lpVec3 impact, float radius, lpAABB* box )
{
	lpMatrix3 own = { { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } };
	lpVec3 fallback = lpAbsFloat( grain.x ) < 0.6f ? (lpVec3){ 1.0f, 0.0f, 0.0f } : (lpVec3){ 0.0f, 1.0f, 0.0f };
	lpMatrix3 along = { grain, lpNormalize( lpCross( grain, fallback ) ), lpVec3_zero };
	along.cz = lpCross( grain, along.cy );
	float best = FLT_MAX;
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		lpVec3 n = poly->faces[f].plane.normal;
		lpVec3 b = lpMulSub( n, lpDot( n, grain ), grain );
		float length = lpLength( b );
		if ( length < 0.1f )
		{
			continue; // an end of the plank
		}
		b = lpMulSV( 1.0f / length, b );
		lpVec3 c = lpCross( grain, b );
		float lo1 = FLT_MAX, hi1 = -FLT_MAX, lo2 = FLT_MAX, hi2 = -FLT_MAX;
		for ( int v = 0; v < poly->vertexCount; ++v )
		{
			float s1 = lpDot( b, poly->vertices[v] ), s2 = lpDot( c, poly->vertices[v] );
			lo1 = lpMinFloat( lo1, s1 );
			hi1 = lpMaxFloat( hi1, s1 );
			lo2 = lpMinFloat( lo2, s2 );
			hi2 = lpMaxFloat( hi2, s2 );
		}
		float area = ( hi1 - lo1 ) * ( hi2 - lo2 );
		if ( area < best )
		{
			best = area;
			along.cy = b;
			along.cz = c;
		}
	}
	const lpMatrix3 frames[2] = { own, along };
	lpAABB boxes[2];
	float volume[2];
	for ( int k = 0; k < 2; ++k )
	{
		lpVec3 focus;
		boxes[k] = lpFrameBox( poly, frames[k] );
		lpAABB inner = lpDamageBox( boxes[k], lpMulMV( lpTranspose( frames[k] ), impact ), radius, &focus );
		lpVec3 e = lpMax( lpSub( inner.upperBound, inner.lowerBound ), lpVec3_zero );
		volume[k] = e.x * e.y * e.z;
	}
	int k = volume[1] < volume[0] ? 1 : 0;
	*box = boxes[k];
	return frames[k];
}

// Each loop of draws (inner, ring, far) gives up when its first params->firstDraws draws place no site: on a piece the
// damage barely reaches nearly every draw misses (outside the damage sphere, thinned out by the density, not inside
// the piece by the margin). A loop that has placed a site runs its attempts out. A count, so the same on every machine.
// tally (may be NULL): [0] draws made, [1] loops that gave up.
static int lpGenerateImpactSites( const lpPoly* parent, const lpSiteParams* params, lpRandom* rng, lpVec3* sites, int* tally )
{
	int maxSites = params->maxSites < LP_MAX_SITES ? params->maxSites : LP_MAX_SITES;
	float radius = params->radius;
	float fragmentSize = params->fragmentSize;
	lpAABB bounds = lpPoly_ComputeBounds( parent );
	lpVec3 extent = lpSub( bounds.upperBound, bounds.lowerBound );

	// A grained piece's inner and far sites are drawn in real space, where the damage reaches as a sphere, on a frame
	// fitted to the piece (lpGrainFrame), and squashed into the parent after: the frame is square and the squash
	// linear, so draws even on the frame are even in the squashed parent. (In the squashed parent's axes the sphere is
	// an ellipsoid along the grain, and a box around one at an angle to them is mostly outside it.)
	bool squashed = params->stretch > 1.0f;
	lpAABB space = squashed ? params->frameBox : bounds; // the parent's extents on the axes drawn on
	lpVec3 impact = squashed ? lpMulMV( lpTranspose( params->frame ), params->impact ) : params->impact;
	lpVec3 realFocus;
	lpAABB innerBox = lpDamageBox( space, impact, radius, &realFocus );
	lpVec3 focus = lpFramePoint( params, realFocus );
	float volumeScale = squashed ? 1.0f / params->stretch : 1.0f; // real volumes to squashed ones

	// Sites too close to the surface make thin slivers against it; keep them in by a margin, but never so much that
	// a thin plank or pane has no room left. A squashed piece's bounds overstate how thin it is when the grain is at an
	// angle to its faces (a squashed box is no box), and so do a piece's at an angle to its axes: its width across its
	// faces says.
	float spacing = 0.7f * fragmentSize;
	float thinnest = squashed ? lpHalfWidth( parent ) : 0.5f * lpMinFloat( extent.x, lpMinFloat( extent.y, extent.z ) );
	float margin = lpMinFloat( 0.5f * spacing, 0.45f * thinnest );
	float minRadius = lpMaxFloat( 0.15f * radius, spacing );

	// Damaged volume: that box scaled to a sphere (and squashed)
	lpVec3 damaged = lpMax( lpSub( innerBox.upperBound, innerBox.lowerBound ), lpVec3_zero );
	float damagedVolume = 0.5236f * damaged.x * damaged.y * damaged.z * volumeScale;
	float cellVolume = fragmentSize * fragmentSize * fragmentSize;

	// A few ring and plate sites are always reserved; the inner (ejecta) sites get the rest of the budget.
	int innerTarget = lpFloatToInt( damagedVolume / cellVolume );
	innerTarget = innerTarget < 2 ? 2 : innerTarget;
	innerTarget = innerTarget > maxSites - 9 ? maxSites - 9 : innerTarget;
	innerTarget = innerTarget < 2 ? 2 : innerTarget;

	int count = 0;

	int draws = 0, giveUps = 0;
	int attempts = 30 * innerTarget + 64;
	int refused = 0;
	bool placed = false; // this loop has a site: it runs its attempts out
	for ( int a = 0; a < attempts && count < innerTarget && ( placed || refused < params->firstDraws ); ++a )
	{
		draws += 1;
		refused += 1;
		lpVec3 r = lpRandomInBox( rng, innerBox );
		float d = lpDistance( realFocus, r );
		if ( d > radius )
		{
			continue;
		}
		// density ~ 1/d: small fragments at the focus, larger toward the rim
		float u = lpRandom_Float( rng );
		if ( d > minRadius && u * d > minRadius )
		{
			continue;
		}
		lpVec3 p = lpFramePoint( params, r );
		if ( lpPoly_OutsideMargin( parent, p, margin ) || lpIsTooClose( p, sites, count, spacing * spacing ) )
		{
			continue;
		}
		sites[count++] = p;
		placed = true;
	}
	giveUps += placed == false && refused >= params->firstDraws ? 1 : 0;

	// A handful of ring sites around the damage radius: their cells stay on the piece and give the hole (or the broken
	// end of a log) a jagged rim of a few big facets. Sites near the grain axis are skipped so the rim cuts across the
	// grain at varied angles instead of splitting the log lengthwise.
	int ringTarget = params->ringSites;
	float ringSpacing = lpMaxFloat( spacing, 0.6f * radius );
	int ringEnd = count + ringTarget < maxSites ? count + ringTarget : maxSites;
	bool avoidAxis = lpLengthSquared( params->grainAxis ) > 0.0f;
	refused = 0;
	placed = false;
	for ( int a = 0; a < 12 * ringTarget && count < ringEnd && ( placed || refused < params->firstDraws ); ++a )
	{
		draws += 1;
		refused += 1;
		lpVec3 dir = lpRandomUnitVector( rng );
		if ( avoidAxis && lpAbsFloat( lpDot( dir, params->grainAxis ) ) > 0.906f ) // within 25 degrees
		{
			continue;
		}
		if ( params->stretch > 1.0f )
		{
			dir = lpMulSub( dir, ( 1.0f - 1.0f / params->stretch ) * lpDot( dir, params->grainAxis ), params->grainAxis );
		}
		float r = radius * lpRandom_Range( rng, 0.95f, 1.5f );
		lpVec3 p = lpMulAdd( focus, r, dir );
		if ( lpPoly_OutsideMargin( parent, p, margin ) || lpIsTooClose( p, sites, count, ringSpacing * ringSpacing ) )
		{
			continue;
		}
		sites[count++] = p;
		placed = true;
	}
	giveUps += placed == false && refused >= params->firstDraws ? 1 : 0;

	// Grained pieces get an anchor site on the grain line through the middle, just past the damage radius on each
	// side. Each claims the whole remaining end of a log or plank, which then breaks off as one piece whose broken
	// face is the few jagged planes it shares with the splinter sites.
	if ( squashed )
	{
		lpVec3 center = lpLerp( space.lowerBound, space.upperBound, 0.5f );
		for ( int side = -1; side <= 1 && count < maxSites; side += 2 )
		{
			float along = realFocus.x + (float)side * lpRandom_Range( rng, 1.15f, 1.4f ) * radius;
			lpVec3 p = lpFramePoint( params, (lpVec3){ along, center.y, center.z } );
			if ( lpPoly_OutsideMargin( parent, p, margin ) || lpIsTooClose( p, sites, count, spacing * spacing ) )
			{
				continue;
			}
			sites[count++] = p;
		}
	}

	// At most three far sites: the rest of the piece stays in a few large plates (a log keeps two whole ends)
	lpVec3 spaceExtent = lpSub( space.upperBound, space.lowerBound );
	float totalVolume = spaceExtent.x * spaceExtent.y * spaceExtent.z * volumeScale;
	float plate = lpMaxFloat( lpMaxFloat( 3.0f * fragmentSize, 1.2f * radius ), params->plateSize );
	int farTarget = lpFloatToInt( ( totalVolume - damagedVolume ) / ( plate * plate * plate ) );
	farTarget = farTarget < 0 ? 0 : ( farTarget > 3 ? 3 : farTarget );
	int farEnd = count + farTarget < maxSites ? count + farTarget : maxSites;
	float farSpacing = 0.8f * plate;
	refused = 0;
	placed = false;
	for ( int a = 0; a < 16 * farTarget && count < farEnd && ( placed || refused < params->firstDraws ); ++a )
	{
		draws += 1;
		refused += 1;
		lpVec3 r = lpRandomInBox( rng, space );
		if ( lpDistance( realFocus, r ) < 1.4f * radius )
		{
			continue;
		}
		lpVec3 p = lpFramePoint( params, r );
		if ( lpPoly_OutsideMargin( parent, p, margin ) || lpIsTooClose( p, sites, count, farSpacing * farSpacing ) )
		{
			continue;
		}
		sites[count++] = p;
		placed = true;
	}
	giveUps += placed == false && refused >= params->firstDraws ? 1 : 0;

	if ( tally != NULL )
	{
		tally[0] += draws;
		tally[1] += giveUps;
	}
	return count;
}

// ---- patterns ----

int lpFracture_VoronoiSites( const lpFractureInput* input, lpVec3* sites, int* tally )
{
	return lpFracture_VoronoiSitesWithin( input, sites, tally, LP_SITE_FIRST_DRAWS );
}

int lpFracture_VoronoiSitesWithin( const lpFractureInput* input, lpVec3* sites, int* tally, int firstDraws )
{
	// The pattern's seed (lpXFracture, xpattern.c)
	lpRandom rng;
	lpRandom_Seed( &rng, input->seed, 0x5EEDu );
	const lpPoly* parent = input->parent;
	lpPoly* squashed = NULL;
	lpMatrix3 squash = { 0 }, unsquash = { 0 };
	bool grain = input->pattern == lp_breakGrain && input->stretch > 1.0f;
	if ( grain )
	{
		squashed = lpAlloc( sizeof( lpPoly ) ); // the parent copied only to be squashed
		*squashed = *input->parent;
		parent = squashed;
		lpVec3 a = input->axis;
		float s = 1.0f / input->stretch;
		float k = s - 1.0f;
		squash = (lpMatrix3){
			{ 1.0f + k * a.x * a.x, k * a.y * a.x, k * a.z * a.x },
			{ k * a.x * a.y, 1.0f + k * a.y * a.y, k * a.z * a.y },
			{ k * a.x * a.z, k * a.y * a.z, 1.0f + k * a.z * a.z },
		};
		float g = input->stretch - 1.0f;
		unsquash = (lpMatrix3){
			{ 1.0f + g * a.x * a.x, g * a.y * a.x, g * a.z * a.x },
			{ g * a.x * a.y, 1.0f + g * a.y * a.y, g * a.z * a.y },
			{ g * a.x * a.z, g * a.y * a.z, 1.0f + g * a.z * a.z },
		};
		lpPoly_ApplyLinear( squashed, squash );
	}
	lpSiteParams params = { 0 };
	params.impact = input->impact;
	if ( grain )
	{
		params.frame = lpGrainFrame( input->parent, input->axis, input->impact, input->radius, &params.frameBox );
		params.toParent = (lpMatrix3){ lpMulMV( squash, params.frame.cx ), lpMulMV( squash, params.frame.cy ),
									   lpMulMV( squash, params.frame.cz ) };
	}
	params.radius = input->radius;
	params.fragmentSize = input->fragmentSize;
	params.plateSize = grain ? input->plateSize / input->stretch : input->plateSize;
	params.maxSites = input->maxCells < LP_MAX_SITES ? input->maxCells : LP_MAX_SITES;
	params.grainAxis = grain ? input->axis : lpVec3_zero;
	params.stretch = grain ? input->stretch : 1.0f;
	params.ringSites = grain ? 0 : 5;
	params.firstDraws = firstDraws;
	int count = lpGenerateImpactSites( parent, &params, &rng, sites, tally );
	for ( int i = 0; i < count && grain; ++i )
	{
		sites[i] = lpMulMV( unsquash, sites[i] );
	}
	lpFree( squashed );
	return count;
}

// ---- masonry ----
//
// Brick walls break along their mortar, in two noisy ovals around the impact on the wall's course grid (shared by the
// whole wall, so every piece of it cuts on the same joints). Inside the inner oval (about the break radius) the bricks
// come loose, those near the centre as chips. In the outer, wider one (about the radius the impact damages bonds out
// to) the courses crack into bonded bands of a few bricks, and each course's cracks end at its own head joint, so the
// zone's edge is ragged. Beyond it nothing is cut but what convex pieces need: the column the zone stands in is cut
// from the blocks either side of it (when more than a brick of the wall is left there), and the plates above and below
// the zone from the column. No seam runs from the zone along the wall, and the plan is a function of the impact and
// the grid alone (never of the piece), so every piece one impact refractures follows the same plan.
//
// A plan over the cell limit is never cut short: each course with loose bricks becomes one cell, left whole for the
// same impact to refracture at once (impact.c, through its job queue); with rows too long even for that, every course
// of the zone does. Every cell is on the grid: bed joints, head joints, and the column's sides (a head joint of the even
// courses, through the odd courses' bricks), so the cuts can move to exact planes (geom.h, constructor c) unchanged.

static float lpMasonryOffset( const lpMasonryPlan* p, int k )
{
	return ( k & 1 ) != 0 ? 0.5f * p->l : 0.0f;
}

static float lpMasonryJoint( const lpMasonryPlan* p, int k, int j )
{
	return (float)j * p->l + lpMasonryOffset( p, k );
}

// Course k's loose bricks and band zone, its noise drawn from the plan's seed and k alone; false outside the zone
static bool lpMasonryCourse_Make( const lpMasonryPlan* p, int k, lpMasonryCourse* c )
{
	float l = p->l;
	float dy = lpAbsFloat( ( (float)k + 0.5f ) * p->h - p->yi );
	if ( dy >= p->ry )
	{
		return false;
	}
	float off = lpMasonryOffset( p, k );
	lpRandom rng;
	lpRandom_Seed( &rng, p->seed, 0x4D61u + (uint64_t)(uint32_t)k );
	float innerNoise = lpRandom_Range( &rng, -0.35f, 0.35f ) * l; // one draw per statement (rule 13)
	float leftNoise = lpRandom_Range( &rng, 0.0f, 1.5f ) * l;
	float rightNoise = lpRandom_Range( &rng, 0.0f, 1.5f ) * l;

	c->k = k;
	c->first = 1;
	c->last = 0;
	if ( dy < p->r )
	{
		float half = sqrtf( p->r * p->r - dy * dy ) + innerNoise;
		if ( half > 0.0f )
		{
			c->first = lpFloatToInt( ceilf( ( p->ui - half - off ) / l - 0.5f ) );
			c->last = lpFloatToInt( floorf( ( p->ui + half - off ) / l - 0.5f ) );
		}
	}
	if ( c->first > c->last && p->yi >= (float)k * p->h && p->yi < (float)( k + 1 ) * p->h )
	{
		c->first = c->last = lpFloatToInt( floorf( ( p->ui - off ) / l ) ); // at least the brick that was hit
	}
	float s = dy / p->ry;
	float hw = p->ru * sqrtf( 1.0f - s * s );
	c->left = lpFloatToInt( floorf( ( p->ui - hw - leftNoise - off ) / l ) );
	c->right = lpFloatToInt( ceilf( ( p->ui + hw + rightNoise - off ) / l ) );
	if ( c->first <= c->last )
	{
		// A band is at least two bricks long
		c->left = c->left < c->first - 2 ? c->left : c->first - 2;
		c->right = c->right > c->last + 3 ? c->right : c->last + 3;
	}
	else if ( c->right - c->left < 4 )
	{
		int centre = lpFloatToInt( floorf( ( p->ui - off ) / l ) );
		c->left = c->left < centre - 2 ? c->left : centre - 2;
		c->right = c->right > centre + 2 ? c->right : centre + 2;
	}
	return true;
}

static void lpMasonryPush( lpMasonrySpan* spans, int* n, float hi, int site, int brick, bool chip )
{
	if ( spans != NULL && *n < lp_masonryMaxSpans )
	{
		spans[*n] = (lpMasonrySpan){ hi, site, brick, chip };
	}
	*n += 1;
}

// A band from head joint a to b, cracked at head joints into bonded pieces of three to six bricks
static void lpMasonryBand( const lpMasonryPlan* p, int k, int a, int b, int side, lpMasonrySpan* spans, int* n )
{
	lpRandom rng;
	lpRandom_Seed( &rng, p->seed ^ lpMix64( (uint64_t)(uint32_t)k ), 0xBA4Du + (uint64_t)side );
	int at = a;
	while ( b - at >= 6 )
	{
		int length = 3 + (int)( lpRandom_Next( &rng ) % 4u );
		length = b - at - length < 3 ? b - at - 3 : length;
		at += length;
		lpMasonryPush( spans, n, lpMasonryJoint( p, k, at ), LP_SITE_KEEP, 0, false );
	}
	lpMasonryPush( spans, n, lpMasonryJoint( p, k, b ), LP_SITE_KEEP, 0, false );
}

// Course c's row, left to right: a filler out to the column's side, the cracked band, the loose bricks (in groups of
// `group`, chipped near the centre when `chips`), the other band and filler; in lp_rowWhole, a course with loose
// bricks is one cell between its fillers. Writes the spans (spans may be NULL) and returns how many there are.
static int lpMasonryRow( const lpMasonryPlan* p, const lpMasonryCourse* c, lpMasonryMode mode, int group, bool chips,
						 lpMasonrySpan* spans, int* chipCount )
{
	int n = 0;
	int k = c->k;
	float slack = 1e-3f * p->l;
	*chipCount = 0;
	if ( lpMasonryJoint( p, k, c->left ) > p->colLo + slack )
	{
		lpMasonryPush( spans, &n, lpMasonryJoint( p, k, c->left ), LP_SITE_KEEP, 0, false ); // the filler
	}
	if ( c->first > c->last )
	{
		lpMasonryBand( p, k, c->left, c->right, 0, spans, &n );
	}
	else if ( mode == lp_rowWhole )
	{
		lpMasonryPush( spans, &n, lpMasonryJoint( p, k, c->right ), LP_SITE_REFRACTURE, 0, false );
	}
	else
	{
		lpMasonryBand( p, k, c->left, c->first, 1, spans, &n );
		float r2 = 0.25f * p->r * p->r; // bricks within half the break radius shatter into chips
		float dy = ( (float)k + 0.5f ) * p->h - p->yi;
		for ( int j = c->first; j <= c->last; j += group )
		{
			int end = j + group - 1 < c->last ? j + group - 1 : c->last;
			float du = lpMasonryJoint( p, k, j ) + 0.5f * p->l - p->ui;
			bool chip = chips && group == 1 && du * du + dy * dy < r2;
			*chipCount += chip ? 1 : 0;
			lpMasonryPush( spans, &n, lpMasonryJoint( p, k, end + 1 ), LP_SITE_LOOSE, j, chip );
		}
		lpMasonryBand( p, k, c->last + 1, c->right, 2, spans, &n );
	}
	if ( lpMasonryJoint( p, k, c->right ) < p->colHi - slack )
	{
		lpMasonryPush( spans, &n, p->colHi, LP_SITE_KEEP, 0, false ); // the other filler
	}
	return n;
}

// Cells course c's row may make (a chipped brick up to four)
static int lpMasonryRowCost( const lpMasonryPlan* p, const lpMasonryCourse* c, lpMasonryMode mode, int group, bool chips )
{
	int chipCount;
	int n = lpMasonryRow( p, c, mode, group, chips, NULL, &chipCount );
	return n + 3 * chipCount;
}

int lpMasonryPlan_Make( const lpFractureInput* input, int capacity, lpMasonryPlan* p )
{
	lpVec3 up = { 0.0f, 1.0f, 0.0f };
	lpVec3 run = { input->axis.x, 0.0f, input->axis.z };
	run = lpLengthSquared( run ) > 1e-6f ? lpNormalize( run ) : (lpVec3){ 1.0f, 0.0f, 0.0f };
	lpVec3 o = input->gridOrigin;
	const lpPoly* parent = input->parent;

	p->run = run;
	p->h = input->courseHeight;
	p->l = input->brickLength;
	p->ui = lpDot( input->gridImpact, run );
	p->yi = lpDot( input->gridImpact, up );
	p->r = input->radius;
	float outer = input->outerRadius > p->r ? input->outerRadius : p->r;
	p->ru = lpClampFloat( outer, 1.5f * p->r, 2.5f * p->r );
	p->ry = lpMaxFloat( p->r + p->h, 0.75f * p->ru );
	p->seed = input->planSeed;
	p->count = 0;
	float h = p->h, l = p->l;

	float y0 = FLT_MAX, y1 = -FLT_MAX, u0 = FLT_MAX, u1 = -FLT_MAX;
	for ( int i = 0; i < parent->vertexCount; ++i )
	{
		lpVec3 v = lpSub( parent->vertices[i], o );
		float y = lpDot( v, up ), u = lpDot( v, run );
		y0 = y < y0 ? y : y0;
		y1 = y > y1 ? y : y1;
		u0 = u < u0 ? u : u0;
		u1 = u > u1 ? u : u1;
	}
	// The ranges first: every course and brick index below comes from one of these quotients, a
	// few bricks either way. Past the limit (a grid finer than the range can count, an impact or a radius out of this
	// world; not a number), the integers would overflow, so: the impact pattern. A piece within the grid's range on a
	// grid of a millimetre or more is far inside it (128 m / 1 mm is 2^17).
	const float limit = (float)LP_MASONRY_INDEX_MAX;
	float quotients[8] = { y0 / h, y1 / h, ( p->yi - p->ry ) / h, ( p->yi + p->ry ) / h,
						   u0 / l, u1 / l, ( p->ui - p->ru ) / l, ( p->ui + p->ru ) / l };
	for ( int i = 0; i < 8; ++i )
	{
		if ( ( lpAbsFloat( quotients[i] ) < limit ) == false )
		{
			return -1;
		}
	}
	int k0 = lpFloatToInt( floorf( y0 / h + 1e-4f ) );
	int k1 = lpFloatToInt( ceilf( y1 / h - 1e-4f ) ) - 1;

	// The courses of the zone this piece holds
	int ka = lpFloatToInt( floorf( ( p->yi - p->ry ) / h ) );
	int kb = lpFloatToInt( ceilf( ( p->yi + p->ry ) / h ) );
	ka = ka > k0 ? ka : k0;
	kb = kb < k1 ? kb : k1;
	if ( kb - ka + 1 > lp_masonryMaxCourses )
	{
		return -1; // a zone this tall: the impact pattern
	}
	for ( int k = ka; k <= kb; ++k )
	{
		p->count += lpMasonryCourse_Make( p, k, p->courses + p->count ) ? 1 : 0;
	}
	if ( p->count == 0 )
	{
		return 0; // the zone misses this piece: it stays whole
	}
	for ( int i = 0; i < p->count; ++i )
	{
		if ( p->courses[i].right - p->courses[i].left > LP_MASONRY_ROW_MAX )
		{
			return -1; // a row no wall has (the rows are walked brick by brick below): the impact pattern
		}
	}
	int kz0 = p->courses[0].k, kz1 = p->courses[p->count - 1].k;

	// The column: a block either side when more than a brick of the piece is left there
	float lo = FLT_MAX, hi = -FLT_MAX;
	for ( int i = 0; i < p->count; ++i )
	{
		float a = lpMasonryJoint( p, p->courses[i].k, p->courses[i].left );
		float b = lpMasonryJoint( p, p->courses[i].k, p->courses[i].right );
		lo = a < lo ? a : lo;
		hi = b > hi ? b : hi;
	}
	p->colLo = floorf( lo / l ) * l; // on a head joint of the even courses
	p->colHi = ceilf( hi / l ) * l;
	bool blockLo = u0 < p->colLo - l;
	bool blockHi = u1 > p->colHi + l;
	p->colLo = blockLo ? p->colLo : -FLT_MAX;
	p->colHi = blockHi ? p->colHi : FLT_MAX;
	bool plateLo = y0 < (float)kz0 * h - 1e-3f;
	bool plateHi = y1 > (float)( kz1 + 1 ) * h + 1e-3f;
	int fixed = ( blockLo ? 1 : 0 ) + ( blockHi ? 1 : 0 ) + ( plateLo ? 1 : 0 ) + ( plateHi ? 1 : 0 );

	// The cells it may make decide how it is cut: all of it now, or courses left whole to be refractured at once
	lpMasonryMode mode = lp_rowBricks;
	int group = 1;
	bool chips = true;
	bool slabs = false; // every course of the zone one cell
	int cost = fixed;
	for ( int i = 0; i < p->count; ++i )
	{
		cost += lpMasonryRowCost( p, p->courses + i, lp_rowBricks, 1, true );
	}
	if ( cost > capacity && p->count >= 2 )
	{
		mode = lp_rowWhole;
		cost = fixed;
		for ( int i = 0; i < p->count; ++i )
		{
			cost += lpMasonryRowCost( p, p->courses + i, lp_rowWhole, 1, false );
		}
		// Rows too long even so: every course of the zone one cell, fillers and all, refractured at once (alone, it
		// fits: one course takes the single course's way below)
		if ( cost > capacity )
		{
			slabs = true;
			cost = fixed + p->count;
		}
	}
	else if ( cost > capacity )
	{
		// One course: no chips, then loose bricks in groups
		chips = false;
		for ( group = 1; group <= 8; ++group )
		{
			cost = fixed + lpMasonryRowCost( p, p->courses, lp_rowBricks, group, false );
			if ( cost <= capacity )
			{
				break;
			}
		}
	}
	if ( cost > capacity )
	{
		return -1; // never on a wall a blast can make: the impact pattern
	}
	p->blockLo = blockLo;
	p->blockHi = blockHi;
	p->plateLo = plateLo;
	p->plateHi = plateHi;
	p->mode = mode;
	p->group = group;
	p->chips = chips;
	p->slabs = slabs;
	return 1;
}

int lpMasonryPlan_Row( const lpMasonryPlan* plan, const lpMasonryCourse* c, lpMasonrySpan* spans )
{
	int chipCount;
	int n = lpMasonryRow( plan, c, plan->mode, plan->group, plan->chips, spans, &chipCount );
	LP_ASSERT( n <= lp_masonryMaxSpans );
	return n < lp_masonryMaxSpans ? n : lp_masonryMaxSpans;
}

uint64_t lpMasonryPlan_BrickSeed( const lpMasonryPlan* plan, int k, int brick )
{
	return plan->seed ^ lpMix64( ( (uint64_t)(uint32_t)k << 32 ) | (uint32_t)brick );
}

// The cell at the other side of face f of a Voronoi cell, or -1
static int lpFaceCell( const lpShape* shape, const int* siteToCell, int f )
{
	int tag = shape->faces[f].tag;
	return tag >= 0 && tag < LP_MAX_SITES ? siteToCell[tag] : -1;
}

// Whether an earlier face of the shape than f lies against cell b too: the pair's bond was made at that face
static bool lpFacetsSeen( const lpShape* shape, const int* siteToCell, int f, int b )
{
	for ( int g = 0; g < f; ++g )
	{
		if ( lpFaceCell( shape, siteToCell, g ) == b )
		{
			return true;
		}
	}
	return false;
}

// Two cells of one fracture touch in one contact and get one bond, whatever the number of faces it runs over. A cell
// has one face against each neighbour until the keeper merge joins cells: the piece made of two has a facet against a
// neighbour of both from each, on different planes, and the neighbour has its two faces against the piece. Bonded facet
// by facet, the pair would hold several bonds, each over the whole patch on a later fracture. So: every face of the
// shape against cell b, from f on, as one patch (lpShape_FacesContact). Returns the faces joined past the first.
static int lpFacetsContact( const lpShape* shape, const int* siteToCell, int f, int b, lpContact* contact )
{
	int faces[LP_POLY_MAX_FACES];
	int count = 0;
	for ( int g = f; g < shape->faceCount && count < LP_POLY_MAX_FACES; ++g )
	{
		if ( lpFaceCell( shape, siteToCell, g ) == b )
		{
			faces[count++] = g;
		}
	}
	lpShape_FacesContact( shape, faces, count, contact );
	return count - 1;
}

int lpFindCellBonds( lpShape* const* cells, const int* cellSites, int count, lpCellBond* bonds, int capacity,
					 lpFractureStats* stats )
{
	int siteToCell[LP_MAX_SITES];
	for ( int i = 0; i < LP_MAX_SITES; ++i )
	{
		siteToCell[i] = -1;
	}
	for ( int i = 0; i < count; ++i )
	{
		if ( cellSites != NULL && cellSites[i] >= 0 && cellSites[i] < LP_MAX_SITES )
		{
			siteToCell[cellSites[i]] = i;
		}
	}

	int n = 0;
	int byContact = 0;
	int facets = 0;
	for ( int a = 0; a < count; ++a )
	{
		bool voronoi = cellSites != NULL && cellSites[a] >= 0;
		if ( voronoi )
		{
			const lpShape* shape = cells[a];
			for ( int f = 0; f < shape->faceCount && n < capacity; ++f )
			{
				int tag = shape->faces[f].tag;
				if ( tag < 0 || tag >= LP_MAX_SITES )
				{
					continue;
				}
				int b = siteToCell[tag];
				if ( b <= a || lpFacetsSeen( shape, siteToCell, f, b ) )
				{
					continue;
				}
				lpCellBond bond = { a, b };
				facets += lpFacetsContact( shape, siteToCell, f, b, &bond.contact );
				if ( bond.contact.area > LP_BOND_MIN_AREA )
				{
					bonds[n++] = bond;
				}
			}
		}
		else
		{
			for ( int b = a + 1; b < count && n < capacity; ++b )
			{
				// Cells share a face where they hold one plane (no tolerance)
				if ( lpBoxesTouch( cells[a]->bounds, cells[b]->bounds, LP_BOND_BOUNDS ) == false )
				{
					continue;
				}
				lpCellBond bond = { a, b };
				if ( lpShape_ContactExact( cells[a], cells[b], &bond.contact ) && bond.contact.area > LP_BOND_MIN_AREA )
				{
					bonds[n++] = bond;
					byContact += 1;
				}
			}
		}
	}

	// A merged cell's hull can bulge past the plane it shared with a neighbour, so only the neighbour still has the
	// face. Faces of the higher cell add the bonds the lower one had no face for.
	int direct = n;
	for ( int a = 0; a < count && cellSites != NULL; ++a )
	{
		if ( cellSites[a] < 0 )
		{
			continue;
		}
		const lpShape* shape = cells[a];
		for ( int f = 0; f < shape->faceCount && n < capacity; ++f )
		{
			int tag = shape->faces[f].tag;
			if ( tag < 0 || tag >= LP_MAX_SITES )
			{
				continue;
			}
			int b = siteToCell[tag];
			if ( b < 0 || b >= a )
			{
				continue;
			}
			bool known = false;
			for ( int k = 0; k < direct && known == false; ++k )
			{
				known = bonds[k].a == b && bonds[k].b == a;
			}
			if ( known || lpFacetsSeen( shape, siteToCell, f, b ) )
			{
				continue;
			}
			lpCellBond bond = { b, a };
			facets += lpFacetsContact( shape, siteToCell, f, b, &bond.contact );
			bond.contact.normal = lpNeg( bond.contact.normal ); // the face is a's; the bond runs from b to a
			if ( bond.contact.area > LP_BOND_MIN_AREA )
			{
				bonds[n++] = bond;
			}
		}
	}
	if ( stats != NULL )
	{
		stats->bondsByContact += byContact;
		stats->bondsByTag += n - byContact;
		stats->bondFacetsJoined += facets;
	}
	return n;
}

// ---- the fracture job (impact.c prepares it and integrates its output) ----

// Phase 2. Must not touch the world. Cells inside the break radius are ejecta: their bonds would break anyway, so
// they skip bonding and connectivity and go straight to their tier. Puffs and ghosts need no physics hull at all.
bool lpFracture_HasCheapForm( int pattern, bool snap )
{
	return snap == false && ( pattern == lp_breakImpact || pattern == lp_breakGrain );
}

void lpFractureJob_SetPiece( lpFractureJob* job, const lpShape* shape, const int8_t grain[3], lpVec3 localImpact )
{
	// The exact form beside the poly (its faces and vertices are the shape's, in order): every piece has one
	LP_ASSERT( shape->planes != NULL );
	job->localImpact = localImpact;
	job->center = shape->centroid;
	lpShape_ToPoly( shape, &job->poly );
	memcpy( job->grain, grain, sizeof( job->grain ) );
	memcpy( job->planes, shape->planes, sizeof( lpIPlane ) * (size_t)shape->faceCount );
	memcpy( job->triples, shape->triples, 3 * (size_t)shape->vertexCount );
	for ( int f = 0; f < job->poly.faceCount; ++f )
	{
		if ( job->poly.faces[f].tag >= 0 )
		{
			job->poly.faces[f].tag = LP_TAG_CUT; // cut faces of an earlier fracture
		}
	}
	lpPoly_Translate( &job->poly, lpNeg( job->center ) );
	job->input.parent = &job->poly;
	job->input.impact = lpSub( localImpact, job->center );
	job->input.gridOrigin = lpNeg( job->center ); // the object frame's origin, in the job frame
	// The masonry plan comes from the impact alone, so every piece it refractures follows it: its point in the grid's
	// frame (the body frame)
	job->input.gridImpact = localImpact;
}

bool lpFracture_CellEjected( const lpFractureJob* job, const lpShape* cell, int site )
{
	if ( site == LP_SITE_LOOSE )
	{
		return true;
	}
	if ( site == LP_SITE_KEEP || site == LP_SITE_REFRACTURE )
	{
		return false;
	}
	return lpDistanceSquared( cell->centroid, job->localImpact ) < job->input.radius * job->input.radius;
}

uint8_t lpFracture_ClassifyCell( const lpFractureJob* job, const lpShape* cell, int site )
{
	float volume = cell->volume;
	if ( site == LP_SITE_KEEP || site == LP_SITE_REFRACTURE )
	{
		return lp_cellKeep;
	}
	// Flying ejecta are real geometry down to the tiny particle volume; a sliver left on the piece turns to dust
	if ( lpFracture_CellEjected( job, cell, site ) )
	{
		return lpLooseClass( volume, job->particleVolume, job->ghostVolume, job->lightVolume );
	}
	return volume < job->input.absorbVolume ? lp_cellPuff : lp_cellKeep;
}

int lpFracture_ChipGhost( const lpFractureJob* job, int cell, int cellCount, lpShape** chips, lpFractureStats* stats )
{
	bool oriented = job->input.pattern == lp_breakGrain || job->input.pattern == lp_breakRadial;
	lpRandom rng;
	lpRandom_Seed( &rng, job->input.seed, 0xC41Full + (uint64_t)cell );
	int room = LP_MAX_SITES - cellCount + 1;
	lpFractureStats ignored;
	memset( &ignored, 0, sizeof( ignored ) );
	return lpXChipCell( job->cells[cell], job->chipSplits, oriented ? job->input.axis : lpVec3_zero, job->grain,
						job->input.interiorMaterial, job->particleVolume, &rng, chips, room < 4 ? room : 4,
						stats != NULL ? stats : &ignored );
}

// A cell's hull by its class (a loose ball needs none), counted as the job's own are
static void lpCascadeHull( lpFractureJob* job, int i )
{
	uint8_t cls = job->cellClass[i];
	lpHullPath path = lp_hullPathNone;
	bool welded = false;
	bool needsHull = cls == lp_cellLight || cls == lp_cellFull;
	job->hulls[i] = needsHull ? lpShape_CreateHull( job->cells[i], &path, &welded ) : NULL;
	job->hullPaths[i] = (uint8_t)path;
	job->hullWelded[i] = welded;
	job->stats.hullsBuilt += job->hulls[i] != NULL ? 1 : 0;
	job->stats.hullsFaces += path == lp_hullPathFaces ? 1 : 0;
	job->stats.hullsReduced += path == lp_hullPathReduced ? 1 : 0;
}

// Finer fragments (lpFractureJob.cascadeBudget): in passes, each loose cell over its floor splits in two by one exact
// plane near its centroid (lpXChipCell) with probability cascadeQ, nearest the impact first; a cell that does not split
// stops. The halves take their classes by volume and their hulls; nothing here is bonded. A count, so the same on every
// machine; the draws are the job's seed's own stream.
static bool lpCascadeCells( lpFractureJob* job )
{
	if ( job->cascadeBudget <= 0 || job->input.cutCount > 0 || job->input.snap )
	{
		return false;
	}
	lpRandom rng;
	lpRandom_Seed( &rng, job->input.seed, 0xCA5CADEull );
	bool oriented = job->input.pattern == lp_breakGrain || job->input.pattern == lp_breakRadial;
	bool done[LP_MAX_SITES] = { 0 };
	int order[LP_MAX_SITES];
	float key[LP_MAX_SITES];
	float radius = lpMaxFloat( job->input.radius, 1e-3f );
	int splits = 0;
	bool split = true;
	while ( split && splits < job->cascadeBudget && job->cellCount < LP_MAX_SITES )
	{
		split = false;
		// this pass's candidates, nearest the impact first (index on ties)
		int n = 0;
		for ( int i = 0; i < job->cellCount; ++i )
		{
			uint8_t cls = job->cellClass[i];
			if ( done[i] || cls == lp_cellKeep || cls == lp_cellPuff )
			{
				continue;
			}
			float d = lpDistance( job->cells[i]->centroid, job->localImpact );
			int k = n++;
			while ( k > 0 && key[k - 1] > d )
			{
				order[k] = order[k - 1];
				key[k] = key[k - 1];
				k -= 1;
			}
			order[k] = i;
			key[k] = d;
		}
		for ( int k = 0; k < n && splits < job->cascadeBudget && job->cellCount < LP_MAX_SITES; ++k )
		{
			int i = order[k];
			float stop = job->cascadeFloor * ( 1.0f + job->cascadeGrowth * key[k] / radius );
			float edge = lpCbrt( job->cells[i]->volume );
			float u = lpRandom_Float( &rng );
			// halves under the floor, or the draw says stop: the cell is done
			if ( edge < 1.26f * stop || u >= job->cascadeQ )
			{
				done[i] = true;
				continue;
			}
			float least = 0.2f * stop * stop * stop;
			lpShape* halves[2];
			int count = lpXChipCell( job->cells[i], 1, oriented ? job->input.axis : lpVec3_zero, job->grain,
									 job->input.interiorMaterial, least, &rng, halves, 2, &job->stats );
			if ( count != 2 )
			{
				for ( int h = 0; h < count; ++h )
				{
					lpShape_Destroy( halves[h] );
				}
				done[i] = true;
				continue;
			}
			int c = job->cellCount++;
			lpShape_Destroy( job->cells[i] );
			if ( job->hulls[i] != NULL )
			{
				lpPhys_DestroyHull( job->hulls[i] );
			}
			job->cells[i] = halves[0];
			job->cells[c] = halves[1];
			job->cellSites[c] = LP_SITE_NONE;
			done[c] = false;
			for ( int h = 0; h < 2; ++h )
			{
				int j = h == 0 ? i : c;
				job->cellClass[j] = lpLooseClass( job->cells[j]->volume, job->particleVolume, job->ghostVolume, job->lightVolume );
				lpCascadeHull( job, j );
			}
			job->stats.chipsMade += 1;
			job->stats.cascadeSplits += 1;
			splits += 1;
			split = true;
		}
	}
	return true;
}

// The output cells' sizes, for the bench's histograms
static void lpJobOutputStats( lpFractureJob* job )
{
	job->stats.outputCells = job->cellCount;
	for ( int i = 0; i < job->cellCount; ++i )
	{
		const lpShape* cell = job->cells[i];
		job->stats.maxFaces = cell->faceCount > job->stats.maxFaces ? cell->faceCount : job->stats.maxFaces;
		job->stats.maxVertices = cell->vertexCount > job->stats.maxVertices ? cell->vertexCount : job->stats.maxVertices;
		job->stats.faceBins[lpCellBin( true, cell->faceCount )] += 1;
		job->stats.vertexBins[lpCellBin( false, cell->vertexCount )] += 1;
	}
}

int lpFracture_RunPattern( const lpFractureJob* job, lpFractureWork* work, lpShape** cells, int* cellSites,
						   lpFractureStats* stats, lpXPoly** xcells )
{
	lpFractureStats ignored;
	if ( stats == NULL )
	{
		memset( &ignored, 0, sizeof( ignored ) );
		stats = &ignored;
	}
	lpXPoly* voronoi = NULL;
	lpFractureInput input = job->input;
	input.parent = &job->poly; // the job array may have moved since the job was prepared
	int count = lpXFracture( job, &input, work, cells, cellSites, LP_MAX_SITES, stats, &voronoi );
	stats->patternCells += count;
	if ( xcells != NULL )
	{
		*xcells = voronoi;
	}
	return count;
}

void lpFracture_RunJob( lpFractureJob* job )
{
	lpFractureWork* work = lpFractureWork_Create();
	lpFracture_RunJobIn( job, work );
	lpFractureWork_Destroy( work );
}

void lpFracture_RunJobIn( lpFractureJob* job, lpFractureWork* work )
{
	job->input.parent = &job->poly; // the job array may have moved since the job was prepared
	memset( &job->stats, 0, sizeof( job->stats ) );
	uint64_t ticks = lpGetTicks();
	lpXPoly* xcells = NULL;
	job->cellCount = lpFracture_RunPattern( job, work, job->cells, job->cellSites, &job->stats, &xcells );
	job->stats.voronoiMs = lpGetMillisecondsAndReset( &ticks );
	job->bondCount = 0;
	job->leftWhole = false;
	for ( int i = 0; i < job->cellCount; ++i )
	{
		job->hulls[i] = NULL; // the job slot is reused: never leave a stale hull for lpFracture_FreeJob
		job->hullPaths[i] = (uint8_t)lp_hullPathNone;
		job->hullWelded[i] = false;
	}
	if ( job->cellCount < 2 )
	{
		return;
	}
	for ( int i = 0; i < job->cellCount; ++i )
	{
		job->cellClass[i] = lpFracture_ClassifyCell( job, job->cells[i], job->cellSites[i] );
	}

	// Under load, a blast that throws nothing out of the piece leaves it whole: no cell is ejected
	// (lpFracture_CellEjected), so all would stay on the piece, merged back into one or as plates
	// with damaged bonds between them. The merge, the hulls and the bonds are most of such a job's cost. No cells: the
	// piece is as it was, and impact.c marks it as weakened.
	if ( job->underLoad && lpFracture_HasCheapForm( job->input.pattern, job->input.snap ) )
	{
		bool ejects = false;
		for ( int i = 0; i < job->cellCount && ejects == false; ++i )
		{
			ejects = lpFracture_CellEjected( job, job->cells[i], job->cellSites[i] );
		}
		if ( ejects == false )
		{
			job->stats.leftWhole += 1;
			job->stats.leftWholeCells += job->cellCount;
			for ( int i = 0; i < job->cellCount; ++i )
			{
				lpShape_Destroy( job->cells[i] );
				job->cells[i] = NULL;
			}
			job->cellCount = 0;
			job->leftWhole = true;
			return;
		}
	}

	// Cells that stay on the piece merge where their union is nearly convex: a log end becomes one piece
	if ( xcells != NULL )
	{
		lpXMergeStats merge = { 0 };
		job->cellCount = lpXMerge_Cells( xcells, job->cells, job->cellSites, job->cellClass, job->cellCount, lp_cellKeep,
										 job->mergeSlack, job->input.interiorMaterial, job->localImpact, &work->merge, NULL,
										 &merge );
		job->stats.mergeTried += merge.tried;
		job->stats.mergeTooBig += merge.tooBig + merge.overflows;
		job->stats.mergeTooManyEdges += merge.tooManyEdges;
		job->stats.mergePrerejected += merge.prerejected;
		job->stats.mergeHulls += merge.hulls;
		job->stats.mergeAccepted += merge.accepted;
		job->stats.mergeRetagged += merge.planesKept;
		job->stats.mergeBridges += merge.bridges;
	}
	job->stats.mergeMs = lpGetMillisecondsAndReset( &ticks );

	// What is still too small to carry load does not stay on the piece: it falls as debris. Structures keep chunks,
	// not crumbs, which is cheaper for physics and keeps the stress solve well conditioned (no tiny bonds). A crumb is
	// small in every direction: half a snapped plank is thin but long, and stays. Masonry's bands and fillers stay
	// whatever their size: whole bricks in their mortar, outside the blast's inner oval.
	float crumbReach = 4.0f * job->input.fragmentSize;
	for ( int i = 0; i < job->cellCount; ++i )
	{
		float volume = job->cells[i]->volume;
		bool laid = job->cellSites[i] == LP_SITE_KEEP || job->cellSites[i] == LP_SITE_REFRACTURE;
		if ( job->cellClass[i] == lp_cellKeep && laid == false && volume < job->lightVolume && job->cells[i]->radius < crumbReach )
		{
			job->cellClass[i] = volume < job->ghostVolume ? lp_cellGhost : lp_cellLight;
			job->stats.cellsCrumbled += 1;
		}
	}

	// Merged back into one piece, and no chips to come of it: the piece stays whole (impact.c drops a job of fewer than
	// two cells), so its physics hull, bonds and chips would be thrown away. The job's output is the same without them:
	// below two cells, classes and hulls are not part of it.
	bool chipped = job->cellCount == 1 && job->cellClass[0] == lp_cellGhost && job->chipSplits > 0;
	if ( job->cellCount < 2 && chipped == false )
	{
		job->stats.hullMs = lpGetMillisecondsAndReset( &ticks );
		lpJobOutputStats( job );
		return;
	}

	for ( int i = 0; i < job->cellCount; ++i )
	{
		uint8_t cls = job->cellClass[i];
		bool needsHull = cls == lp_cellKeep || cls == lp_cellLight || cls == lp_cellFull;
		lpHullPath path = lp_hullPathNone;
		bool welded = false;
		job->hulls[i] = needsHull ? lpShape_CreateHull( job->cells[i], &path, &welded ) : NULL;
		job->hullPaths[i] = (uint8_t)path;
		job->hullWelded[i] = welded;
		if ( needsHull )
		{
			const lpShape* cell = job->cells[i];
			job->stats.hullsBuilt += job->hulls[i] != NULL ? 1 : 0;
			job->stats.hullsFaces += path == lp_hullPathFaces ? 1 : 0;
			job->stats.hullsWelded += path == lp_hullPathFaces && welded ? 1 : 0;
			if ( path == lp_hullPathReduced )
			{
				float kept = lpPhys_GetHullVolume( job->hulls[i], NULL );
				job->stats.hullsReduced += 1;
				job->stats.reducedVolume += kept < cell->volume ? cell->volume - kept : 0.0f;
			}
			bool thin = job->hulls[i] == NULL && lpShape_IsThin( cell );
			job->stats.hullFailsOther += job->hulls[i] == NULL && thin == false ? 1 : 0;
			job->stats.hullFailsThin += thin ? 1 : 0;
			job->stats.thinVolume += thin ? cell->volume : 0.0f;
			job->stats.noHullVolume += job->hulls[i] == NULL ? cell->volume : 0.0f;
			job->stats.hullFailVolume += job->hulls[i] == NULL && thin == false ? cell->volume : 0.0f;
		}
		else if ( cls == lp_cellPuff )
		{
			// Dust by its rule: ejecta under the particle volume, or a sliver left on the piece
			const lpShape* cell = job->cells[i];
			bool ejecta = lpFracture_CellEjected( job, cell, job->cellSites[i] );
			job->stats.dustVolume += ejecta ? cell->volume : 0.0f;
			job->stats.sliverVolume += ejecta ? 0.0f : cell->volume;
		}
	}
	job->stats.hullMs = lpGetMillisecondsAndReset( &ticks );
	// A slice's halves are parted: no bond between them
	job->bondCount = job->input.cutCount == 1 ? 0
											  : lpFindCellBonds( job->cells, job->cellSites, job->cellCount, job->bonds,
																 LP_MAX_CELL_BONDS, &job->stats );
	job->stats.bondMs = lpGetMillisecondsAndReset( &ticks );

	// Ghost ejecta break into a few real chips: a dirtier spray for a few plane clips. After the bonds, which only
	// keepers use, so the chips need none. Wood splits along the grain, glass across the pane.
	bool cascaded = lpCascadeCells( job );
	int original = job->cellCount;
	for ( int i = 0; i < original && job->chipSplits > 0 && cascaded == false; ++i )
	{
		if ( job->cellClass[i] != lp_cellGhost )
		{
			continue;
		}
		lpShape* chips[4];
		int count = lpFracture_ChipGhost( job, i, job->cellCount, chips, &job->stats );
		if ( count == 0 )
		{
			continue;
		}
		job->stats.ghostsChipped += 1;
		job->stats.chipsMade += count;
		lpShape_Destroy( job->cells[i] );
		job->cells[i] = chips[0];
		for ( int k = 1; k < count; ++k )
		{
			int c = job->cellCount++;
			job->cells[c] = chips[k];
			job->cellSites[c] = -1;
			job->cellClass[c] = lp_cellGhost;
			job->hulls[c] = NULL;
			job->hullPaths[c] = (uint8_t)lp_hullPathNone;
			job->hullWelded[c] = false;
		}
	}
	job->stats.chipMs = lpGetMillisecondsAndReset( &ticks );
	lpJobOutputStats( job );
}

void lpFracture_FreeJob( lpFractureJob* job )
{
	for ( int i = 0; i < job->cellCount; ++i )
	{
		if ( job->cells[i] != NULL )
		{
			lpShape_Destroy( job->cells[i] );
		}
		if ( job->hulls[i] != NULL )
		{
			lpPhys_DestroyHull( job->hulls[i] );
		}
	}
	job->cellCount = 0;
}

// ---- digests ----

static uint32_t lpBitsOf( float x )
{
	uint32_t u;
	memcpy( &u, &x, 4 );
	return u;
}

static uint64_t lpDigestU32( uint64_t h, uint32_t v )
{
	return lpHashWords( h, &v, sizeof( v ) );
}

static uint64_t lpDigestFloat( uint64_t h, float x )
{
	return lpDigestU32( h, lpBitsOf( x ) );
}

static uint64_t lpDigestVec3( uint64_t h, lpVec3 v )
{
	h = lpDigestFloat( h, v.x );
	h = lpDigestFloat( h, v.y );
	return lpDigestFloat( h, v.z );
}

static uint64_t lpDigestPlane( uint64_t h, const lpIPlane* plane )
{
	for ( int k = 0; k < 3; ++k )
	{
		h = lpDigestU32( h, (uint32_t)plane->n[k] );
	}
	h = lpDigestU32( h, (uint32_t)( (uint64_t)plane->d & 0xFFFFFFFFu ) );
	return lpDigestU32( h, (uint32_t)( (uint64_t)plane->d >> 32 ) );
}

static uint64_t lpDigestShape( uint64_t h, const lpShape* s )
{
	h = lpDigestU32( h, (uint32_t)s->vertexCount );
	h = lpDigestU32( h, (uint32_t)s->faceCount );
	h = lpDigestU32( h, (uint32_t)s->indexCount );
	for ( int i = 0; i < s->vertexCount; ++i )
	{
		h = lpDigestVec3( h, s->vertices[i] );
	}
	for ( int f = 0; f < s->faceCount; ++f )
	{
		const lpFace* face = s->faces + f;
		h = lpDigestVec3( h, face->plane.normal );
		h = lpDigestFloat( h, face->plane.offset );
		h = lpDigestU32( h, face->first );
		h = lpDigestU32( h, face->count );
		h = lpDigestU32( h, face->material );
		h = lpDigestU32( h, (uint32_t)face->tag );
	}
	h = lpHashWords( h, s->indices, (size_t)s->indexCount );
	h = lpDigestFloat( h, s->volume );
	h = lpDigestVec3( h, s->centroid );
	h = lpDigestFloat( h, s->radius );
	h = lpDigestVec3( h, s->bounds.lowerBound );
	h = lpDigestVec3( h, s->bounds.upperBound );
	// The exact form, which the next cut, the anchor and the welds read: a plane per face, a triple per vertex
	h = lpDigestU32( h, s->planes != NULL ? 1u : 0u );
	for ( int f = 0; f < s->faceCount && s->planes != NULL; ++f )
	{
		h = lpDigestPlane( h, s->planes + f );
	}
	if ( s->triples != NULL )
	{
		h = lpHashWords( h, s->triples, 3 * (size_t)s->vertexCount );
	}
	return h;
}

// ---- snapshots ----

typedef struct lpWriter
{
	uint8_t data[LP_JOB_SNAPSHOT_MAX];
	int size;
} lpWriter;

static void lpPutU8( lpWriter* w, uint32_t v )
{
	if ( w->size < LP_JOB_SNAPSHOT_MAX )
	{
		w->data[w->size] = (uint8_t)v;
	}
	w->size += 1;
}

static void lpPutU16( lpWriter* w, uint32_t v )
{
	lpPutU8( w, v & 0xFFu );
	lpPutU8( w, ( v >> 8 ) & 0xFFu );
}

static void lpPutU32( lpWriter* w, uint32_t v )
{
	for ( int k = 0; k < 4; ++k )
	{
		lpPutU8( w, ( v >> ( 8 * k ) ) & 0xFFu );
	}
}

static void lpPutU64( lpWriter* w, uint64_t v )
{
	lpPutU32( w, (uint32_t)( v & 0xFFFFFFFFu ) );
	lpPutU32( w, (uint32_t)( v >> 32 ) );
}

static void lpPutF32( lpWriter* w, float x )
{
	lpPutU32( w, lpBitsOf( x ) );
}

static void lpPutVec3( lpWriter* w, lpVec3 v )
{
	lpPutF32( w, v.x );
	lpPutF32( w, v.y );
	lpPutF32( w, v.z );
}

static uint64_t lpChecksum( const uint8_t* data, int size )
{
	return lpMix64( lpHashBytes( LP_HASH_INIT, data, (size_t)size ) );
}

const lpSnapField lp_snapFields[] = {
	{ (int)offsetof( lpFractureJob, piece ), lp_snapInt, -1, INT32_MAX },
	{ (int)offsetof( lpFractureJob, localImpact ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, center ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, impact.point ), lp_snapVec3, 0, 1e7 },
	{ (int)offsetof( lpFractureJob, impact.direction ), lp_snapVec3, 0, 1e3 },
	{ (int)offsetof( lpFractureJob, impact.radius ), lp_snapF32, 0, 1e7 },
	{ (int)offsetof( lpFractureJob, impact.energy ), lp_snapF32, 0, 1e30 },
	{ (int)offsetof( lpFractureJob, impact.impulse ), lp_snapF32, 0, 1e30 },
	{ (int)offsetof( lpFractureJob, impact.explosion ), lp_snapBool, 0, 1 },
	{ (int)offsetof( lpFractureJob, particleVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, ghostVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, lightVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, mergeSlack ), lp_snapF32, 0, 100 },
	{ (int)offsetof( lpFractureJob, chipSplits ), lp_snapInt, 0, 64 },
	{ (int)offsetof( lpFractureJob, input.impact ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.radius ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.fragmentSize ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.plateSize ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.maxCells ), lp_snapInt, 0, 1 << 20 },
	{ (int)offsetof( lpFractureJob, input.absorbVolume ), lp_snapF32, 0, 1e9 },
	{ (int)offsetof( lpFractureJob, input.pattern ), lp_snapInt, lp_breakImpact, lp_breakMasonry },
	{ (int)offsetof( lpFractureJob, input.axis ), lp_snapVec3, 0, 2 },
	{ (int)offsetof( lpFractureJob, input.stretch ), lp_snapF32, 0, 1e3 },
	{ (int)offsetof( lpFractureJob, input.interiorMaterial ), lp_snapByte, 0, lp_materialCount - 1 },
	{ (int)offsetof( lpFractureJob, input.seed ), lp_snapU64, 0, 0 },
	{ (int)offsetof( lpFractureJob, input.snap ), lp_snapBool, 0, 1 },
	{ (int)offsetof( lpFractureJob, input.cutCount ), lp_snapInt, 0, 2 },
	{ (int)offsetof( lpFractureJob, input.courseHeight ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.brickLength ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.gridOrigin ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.gridImpact ), lp_snapVec3, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.outerRadius ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, input.planSeed ), lp_snapU64, 0, 0 },
	{ (int)offsetof( lpFractureJob, cascadeQ ), lp_snapF32, 0, 1 },
	{ (int)offsetof( lpFractureJob, cascadeFloor ), lp_snapF32, 0, LP_SNAP_FAR },
	{ (int)offsetof( lpFractureJob, cascadeGrowth ), lp_snapF32, 0, 1e3 },
	{ (int)offsetof( lpFractureJob, cascadeBudget ), lp_snapInt, 0, LP_MAX_SITES },
};
const int lp_snapFieldCount = (int)( sizeof( lp_snapFields ) / sizeof( lp_snapFields[0] ) );

int lpFractureJob_Write( const lpFractureJob* job, uint8_t* bytes, int capacity )
{
	lpWriter* w = lpAlloc( sizeof( lpWriter ) );
	w->size = 0;
	lpPutU8( w, 'L' );
	lpPutU8( w, 'P' );
	lpPutU8( w, 'F' );
	lpPutU8( w, 'J' );
	lpPutU32( w, LP_JOB_SNAPSHOT_VERSION );
	for ( int k = 0; k < lp_snapFieldCount; ++k )
	{
		const char* place = (const char*)job + lp_snapFields[k].offset;
		switch ( lp_snapFields[k].kind )
		{
			case lp_snapInt:
				lpPutU32( w, (uint32_t)*(const int*)place );
				break;
			case lp_snapByte:
				lpPutU8( w, *(const uint8_t*)place );
				break;
			case lp_snapBool:
				lpPutU8( w, *(const bool*)place ? 1u : 0u );
				break;
			case lp_snapU64:
				lpPutU64( w, *(const uint64_t*)place );
				break;
			case lp_snapF32:
				lpPutF32( w, *(const float*)place );
				break;
			case lp_snapVec3:
				lpPutVec3( w, *(const lpVec3*)place );
				break;
		}
	}

	const lpPoly* poly = &job->poly;
	lpPutU32( w, (uint32_t)poly->vertexCount );
	lpPutU32( w, (uint32_t)poly->faceCount );
	lpPutU32( w, (uint32_t)poly->indexCount );
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		lpPutVec3( w, poly->vertices[i] );
	}
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		const lpFace* face = poly->faces + f;
		lpPutVec3( w, face->plane.normal );
		lpPutF32( w, face->plane.offset );
		lpPutU16( w, face->first );
		lpPutU8( w, face->count );
		lpPutU8( w, face->material );
		lpPutU32( w, (uint32_t)face->tag );
	}
	for ( int i = 0; i < poly->indexCount; ++i )
	{
		lpPutU8( w, poly->indices[i] );
	}

	// The exact form: the snapped axis, then a plane per face and a triple per vertex
	for ( int k = 0; k < 3; ++k )
	{
		lpPutU8( w, (uint8_t)job->grain[k] );
	}
	for ( int f = 0; f < poly->faceCount; ++f )
	{
		for ( int k = 0; k < 3; ++k )
		{
			lpPutU32( w, (uint32_t)job->planes[f].n[k] );
		}
		lpPutU64( w, (uint64_t)job->planes[f].d );
	}
	for ( int i = 0; i < poly->vertexCount; ++i )
	{
		for ( int k = 0; k < 3; ++k )
		{
			lpPutU8( w, job->triples[i][k] );
		}
	}
	for ( int c = 0; c < job->input.cutCount; ++c ) // a cut's planes
	{
		for ( int k = 0; k < 3; ++k )
		{
			lpPutU32( w, (uint32_t)job->input.cuts[c].n[k] );
		}
		lpPutU64( w, (uint64_t)job->input.cuts[c].d );
	}
	lpPutU8( w, job->underLoad ? 1u : 0u );
	LP_ASSERT( w->size + 8 <= LP_JOB_SNAPSHOT_MAX );
	lpPutU64( w, lpChecksum( w->data, w->size ) );

	int size = w->size;
	if ( bytes != NULL && size <= capacity )
	{
		memcpy( bytes, w->data, (size_t)size );
	}
	lpFree( w );
	return size;
}

// The checksum of the job's snapshot: everything it was given
uint64_t lpFractureJob_InputDigest( const lpFractureJob* job )
{
	uint8_t* bytes = lpAlloc( LP_JOB_SNAPSHOT_MAX );
	int size = lpFractureJob_Write( job, bytes, LP_JOB_SNAPSHOT_MAX );
	LP_ASSERT( size <= LP_JOB_SNAPSHOT_MAX );
	uint64_t digest = lpChecksum( bytes, size );
	lpFree( bytes );
	return digest;
}

uint64_t lpFractureJob_Digest( const lpFractureJob* job )
{
	uint64_t h = LP_HASH_INIT;
	h = lpDigestU32( h, (uint32_t)job->cellCount );
	h = lpDigestU32( h, (uint32_t)job->bondCount );
	h = lpDigestU32( h, job->leftWhole ? 1u : 0u );
	bool classified = job->cellCount >= 2; // below that the job stopped after the pattern: classes and hulls are unset
	for ( int i = 0; i < job->cellCount; ++i )
	{
		h = lpDigestShape( h, job->cells[i] );
		h = lpDigestU32( h, (uint32_t)job->cellSites[i] );
		if ( classified == false )
		{
			continue;
		}
		h = lpDigestU32( h, job->cellClass[i] );
		const lpPhysHull* hull = job->hulls[i];
		if ( hull == NULL )
		{
			h = lpDigestU32( h, 0xFFFFFFFFu );
			continue;
		}
		int vertices = lpPhys_GetHullVertexCount( hull );
		int faces = lpPhys_GetHullFaceCount( hull );
		h = lpDigestU32( h, (uint32_t)vertices );
		h = lpDigestU32( h, (uint32_t)faces );
		for ( int k = 0; k < vertices; ++k )
		{
			h = lpDigestVec3( h, lpPhys_GetHullPoint( hull, k ) );
		}
		for ( int k = 0; k < faces; ++k )
		{
			lpPlane plane = lpPhys_GetHullPlane( hull, k );
			h = lpDigestVec3( h, plane.normal );
			h = lpDigestFloat( h, plane.offset );
			// and the face's loop: the hull's features are what collision reads
			uint8_t loop[LP_PHYS_MAX_POINTS];
			int count = lpPhys_GetHullFace( hull, k, loop, LP_PHYS_MAX_POINTS );
			h = lpDigestU32( h, (uint32_t)count );
			h = lpHashWords( h, loop, (size_t)( count > 0 ? count : 0 ) );
		}
	}
	for ( int i = 0; i < job->bondCount; ++i )
	{
		const lpCellBond* b = job->bonds + i;
		h = lpDigestU32( h, (uint32_t)b->a );
		h = lpDigestU32( h, (uint32_t)b->b );
		h = lpDigestFloat( h, b->contact.area );
		h = lpDigestVec3( h, b->contact.centroid );
		h = lpDigestVec3( h, b->contact.normal );
		h = lpDigestFloat( h, b->contact.h1 );
		h = lpDigestFloat( h, b->contact.h2 );
	}
	return lpMix64( h );
}
