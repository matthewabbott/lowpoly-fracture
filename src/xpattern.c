// SPDX-License-Identifier: MIT

#include "xpattern.h"

#include <math.h>

// A plane about the snapped axis takes a direction snapped to 2^18: with |g_i| <= 16 its normal always fits
// (2 16 2^18 <= A, geom.h's constructor d), and the plane is within 3e-6 rad of the float one
#define LP_XPATTERN_AXIAL_BITS 18

lpFractureWork* lpFractureWork_Create( void )
{
	return lpAlloc( sizeof( lpFractureWork ) );
}

void lpFractureWork_Destroy( lpFractureWork* work )
{
	lpFree( work );
}

// One pattern's cuts: where its cells go, and what it counts
typedef struct lpXCut
{
	const lpFractureInput* input;
	lpVec3 center; // the job frame's origin in the body frame
	lpFractureStats* stats;
	lpXClipStats clips;
	lpShape** cells;
	int* cellSites;
	int count;
	int capacity;
} lpXCut;

static void lpXCut_Finish( lpXCut* cut )
{
	cut->stats->exactClips += (int)cut->clips.clips;
	cut->stats->clipOverflows += (int)cut->clips.overflows;
}

// The grid point nearest a point of the job's frame
static bool lpXGridPoint( const lpXCut* cut, lpVec3 p, int32_t out[3] )
{
	return lpGeom_GridPoint( (double)p.x + (double)cut->center.x, (double)p.y + (double)cut->center.y,
							 (double)p.z + (double)cut->center.z, out );
}

// The part of `in` inside the plane, in out: false when nothing is left there, or when the clip ran out of room (counted
// as a failure: that part is lost, as the float patterns lose it)
static bool lpXKeep( lpXCut* cut, const lpXPoly* in, const lpIPlane* plane, int32_t tag, lpXPoly* out )
{
	lpClipResult result = lpXPoly_ClipCounted( in, plane, cut->input->interiorMaterial, tag, out, &cut->clips );
	if ( result == lp_clipUnchanged )
	{
		lpXPoly_Copy( out, in );
		return true;
	}
	if ( result == lp_clipCut )
	{
		return true;
	}
	cut->stats->failureCount += result != lp_clipEmpty ? 1 : 0;
	return false;
}

// A cell of the pattern; false when it has no volume in floats (counted, with the volume lost)
static bool lpXEmit( lpXCut* cut, const lpXPoly* poly, int site )
{
	lpShape* shape = cut->count < cut->capacity ? lpShape_CreateExact( poly ) : NULL;
	if ( shape == NULL )
	{
		double volume, centroid[3];
		lpXPoly_ComputeMassPrecise( poly, &volume, centroid );
		cut->stats->cellsDropped += 1;
		cut->stats->droppedVolume += (float)volume;
		return false;
	}
	cut->cellSites[cut->count] = site;
	cut->cells[cut->count++] = shape;
	return true;
}

// ---- chips ----

int lpXChipCell( const lpShape* cell, int splits, lpVec3 grainAxis, const int8_t* grain, uint8_t material, float minVolume,
				 lpRandom* rng, lpShape** chips, int capacity, lpFractureStats* stats )
{
	enum
	{
		lp_maxChips = 4
	};
	splits = splits < lp_maxChips - 1 ? splits : lp_maxChips - 1;
	if ( splits <= 0 || capacity < 2 || cell->volume < 2.0f * minVolume || cell->planes == NULL )
	{
		return 0;
	}

	lpXPoly* polys = lpAlloc( ( lp_maxChips + 1 ) * sizeof( lpXPoly ) );
	lpXPoly* scratch = polys + lp_maxChips;
	lpPoly* rounded = lpAlloc( sizeof( lpPoly ) );
	double volumes[lp_maxChips];
	double centroids[lp_maxChips][3];
	lpShape_ToXPoly( cell, polys );
	volumes[0] = (double)cell->volume;
	centroids[0][0] = (double)cell->centroid.x;
	centroids[0][1] = (double)cell->centroid.y;
	centroids[0][2] = (double)cell->centroid.z;
	int count = 1;
	bool oriented = grain != NULL && lpLengthSquared( grainAxis ) > 0.0f;
	int32_t g[3] = { oriented ? grain[0] : 0, oriented ? grain[1] : 0, oriented ? grain[2] : 0 };
	lpXClipStats clips = { 0 };

	for ( int s = 0; s < splits && count < capacity && count < lp_maxChips; ++s )
	{
		// Always split the biggest chip so far (lowest index on ties)
		int big = 0;
		for ( int i = 1; i < count; ++i )
		{
			big = volumes[i] > volumes[big] ? i : big;
		}
		if ( volumes[big] < 2.0 * (double)minVolume )
		{
			break;
		}

		lpVec3 n = lpRandomUnitVector( rng );
		if ( oriented )
		{
			n = lpMulSub( n, lpDot( n, grainAxis ), grainAxis );
			if ( lpLengthSquared( n ) < 1e-4f )
			{
				continue;
			}
			n = lpNormalize( n );
		}
		float reach = 0.15f * cell->radius;
		float along = lpRandom_Range( rng, -reach, reach );
		int32_t p[3];
		lpIPlane plane;
		bool made = lpGeom_GridPoint( centroids[big][0] + (double)along * (double)n.x, centroids[big][1] + (double)along * (double)n.y,
									  centroids[big][2] + (double)along * (double)n.z, p );
		if ( made && oriented )
		{
			// About the axis: the plane holds the axis and the direction across both it and n, so its normal is along n
			// (the constructor's is g x s: against n, so the plane is turned over)
			made = lpIPlane_MakeAxial( g, p, lpCross( grainAxis, n ), LP_XPATTERN_AXIAL_BITS, &plane, NULL );
			if ( made )
			{
				plane = lpIPlane_Negate( plane );
			}
		}
		else if ( made )
		{
			made = lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, p, &plane, NULL );
		}
		if ( made == false )
		{
			stats->planeRejects += 1;
			continue;
		}
		lpIPlane flipped = lpIPlane_Negate( plane );

		if ( lpXPoly_ClipCounted( polys + big, &plane, material, LP_TAG_CUT, scratch, &clips ) != lp_clipCut )
		{
			continue;
		}
		double va, vb, ca[3], cb[3];
		lpXPoly_Round( scratch, rounded->vertices );
		lpXPoly_ComputeMass( scratch, rounded->vertices, &va, ca );
		lpXPoly* other = polys + count;
		if ( lpXPoly_ClipCounted( polys + big, &flipped, material, LP_TAG_CUT, other, &clips ) != lp_clipCut )
		{
			continue;
		}
		lpXPoly_Round( other, rounded->vertices );
		lpXPoly_ComputeMass( other, rounded->vertices, &vb, cb );
		if ( va < (double)minVolume || vb < (double)minVolume )
		{
			continue;
		}
		lpXPoly_Copy( polys + big, scratch );
		volumes[big] = va;
		memcpy( centroids[big], ca, sizeof( ca ) );
		volumes[count] = vb;
		memcpy( centroids[count], cb, sizeof( cb ) );
		count += 1;
	}

	int written = 0;
	if ( count > 1 )
	{
		for ( int i = 0; i < count; ++i )
		{
			lpShape* chip = lpShape_CreateExact( polys + i );
			if ( chip != NULL )
			{
				chips[written++] = chip;
			}
		}
	}
	stats->exactClips += (int)clips.clips;
	stats->clipOverflows += (int)clips.overflows;
	lpFree( rounded );
	lpFree( polys );
	return written;
}

// ---- snap ----

// lpFractureSnap's cut: the same two draws, the plane through the grid point nearest the overloaded point
static int lpXSnap( lpXCut* cut, const lpXPoly* parent, lpRandom* rng, lpXPoly* halves )
{
	const lpFractureInput* input = cut->input;
	if ( cut->capacity < 2 )
	{
		return 0;
	}
	lpVec3 n = input->axis;
	lpVec3 t1, t2;
	lpContactBasis( n, &t1, &t2 );
	float tilt2 = lpRandom_Range( rng, -0.35f, 0.35f ); // one draw per statement (and in the float pattern's order)
	float tilt1 = lpRandom_Range( rng, -0.35f, 0.35f );
	n = lpNormalize( lpAdd( n, lpAdd( lpMulSV( tilt1, t1 ), lpMulSV( tilt2, t2 ) ) ) );
	int32_t p[3];
	lpIPlane plane;
	if ( lpXGridPoint( cut, input->impact, p ) == false || lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, p, &plane, NULL ) == false )
	{
		cut->stats->planeRejects += 1;
		cut->stats->failureCount += 1;
		return 0;
	}
	lpIPlane flipped = lpIPlane_Negate( plane );
	if ( lpXPoly_ClipCounted( parent, &plane, input->interiorMaterial, LP_TAG_CUT, halves, &cut->clips ) == lp_clipCut &&
		 lpXPoly_ClipCounted( parent, &flipped, input->interiorMaterial, LP_TAG_CUT, halves + 1, &cut->clips ) == lp_clipCut )
	{
		lpXEmit( cut, halves, LP_SITE_NONE );
		lpXEmit( cut, halves + 1, LP_SITE_NONE );
	}
	else
	{
		cut->stats->failureCount += 1;
	}
	return cut->count;
}

// ---- radial ----

// lpFractureRadial's wedges and rings, from the same draws. The wedges' sides are planes about the piece's snapped axis
// through one grid point, so they all hold one line and the wedges tile the piece round it; each wedge is cut once from
// the piece and its rings from what is left of it, inside out. A side or a ring the constructors refuse (never, for an
// impact inside the grid) leaves the piece whole.
static int lpXRadial( lpXCut* cut, const lpXPoly* parent, const int8_t* grain, lpRandom* rng, lpXPoly* polys )
{
	const lpFractureInput* input = cut->input;
	lpVec3 n = input->axis;
	lpVec3 t = lpAbsFloat( n.x ) < 0.57f ? (lpVec3){ 1.0f, 0.0f, 0.0f } : (lpVec3){ 0.0f, 1.0f, 0.0f };
	lpVec3 u = lpNormalize( lpCross( t, n ) );
	lpVec3 v = lpCross( n, u );
	enum
	{
		lp_maxWedges = 12,
		lp_maxRings = 8
	};
	int wedgeCount = 6 + (int)( lpRandom_Next( rng ) % 5u );
	float step = 2.0f * LP_PI / (float)wedgeCount;
	lpVec3 dirs[lp_maxWedges + 1];
	for ( int k = 0; k < wedgeCount; ++k )
	{
		float angle = step * ( (float)k + lpRandom_Range( rng, -0.3f, 0.3f ) );
		lpCosSin cs = lpComputeCosSin( angle );
		dirs[k] = lpAdd( lpMulSV( cs.cosine, u ), lpMulSV( cs.sine, v ) );
	}
	dirs[wedgeCount] = dirs[0];
	float rings[lp_maxRings];
	int ringCount = 0;
	float r = 1.2f * input->fragmentSize;
	while ( ringCount < lp_maxRings && r < input->radius )
	{
		rings[ringCount++] = r;
		r *= lpRandom_Range( rng, 1.6f, 2.0f );
	}

	int32_t g[3] = { grain[0], grain[1], grain[2] };
	int32_t p[3];
	lpIPlane sides[lp_maxWedges + 1];
	bool made = lpXGridPoint( cut, input->impact, p );
	for ( int k = 0; k < wedgeCount && made; ++k )
	{
		made = lpIPlane_MakeAxial( g, p, dirs[k], LP_XPATTERN_AXIAL_BITS, sides + k, NULL );
	}
	if ( made == false )
	{
		cut->stats->planeRejects += 1;
		cut->stats->failureCount += 1;
		return 0;
	}
	sides[wedgeCount] = sides[0];

	lpXPoly* wedge = polys;
	lpXPoly* rest = polys + 1;
	lpXPoly* cell = polys + 2;
	lpXPoly* next = polys + 3;
	for ( int k = 0; k < wedgeCount; ++k )
	{
		// Inside side k + 1 and outside side k (the float pattern's side1 and side0)
		lpIPlane side0 = lpIPlane_Negate( sides[k] );
		if ( lpXKeep( cut, parent, &side0, 1000 + k, wedge ) == false ||
			 lpXKeep( cut, wedge, sides + k + 1, 1000 + ( k + 1 ) % wedgeCount, rest ) == false )
		{
			continue;
		}
		lpVec3 mid = lpNormalize( lpAdd( dirs[k], dirs[k + 1] ) );
		float cosHalf = lpDot( mid, dirs[k] );
		bool hasRest = true;
		for ( int j = 0; j < ringCount && hasRest; ++j )
		{
			int32_t q[3];
			lpIPlane ring;
			if ( lpXGridPoint( cut, lpMulAdd( input->impact, rings[j] * cosHalf, mid ), q ) == false ||
				 lpIPlane_MakeSnapped( mid, LP_XPOLY_SNAP_BITS, q, &ring, NULL ) == false )
			{
				cut->stats->planeRejects += 1; // past the grid: the wedge ends here, in one cell
				break;
			}
			lpIPlane beyond = lpIPlane_Negate( ring );
			int32_t tag = 2000 + k * 16 + j;
			if ( lpXKeep( cut, rest, &ring, tag, cell ) )
			{
				lpXEmit( cut, cell, LP_SITE_NONE );
			}
			hasRest = lpXKeep( cut, rest, &beyond, tag, next );
			lpXPoly* swap = rest;
			rest = next;
			next = swap;
		}
		if ( hasRest )
		{
			lpXEmit( cut, rest, LP_SITE_NONE );
		}
	}
	return cut->count;
}

// ---- masonry ----

// A joint that passes within this of the piece's surface does not cut it (grid units: 30 um). The plan puts joints
// where the piece ends (a head joint at a wall's end, a bed joint at its top), in floats: off the piece's own face by
// rounding, up to a float's step at 128 m (15 um), and by the snap of two directions (1.2e-7 rad). The float clip's
// tolerance (20 um) took such a joint for the face; cut exactly, it would shave a slab a micrometre thick off the
// piece, a cell of its own. Decided exactly, on the piece's vertices against the joint moved by this either way.
#define LP_XPATTERN_THIN 2

// 1 when `in` reaches more than LP_XPATTERN_THIN past the plane on both sides (cut it), else which side has it all: 0
// behind (inside the plane), 2 in front. A piece thinner than that on both sides goes behind.
static int lpXJointSide( const lpXPoly* in, const lpIPlane* plane )
{
	int64_t t = lpXPoly_Growth( plane, LP_XPATTERN_THIN );
	lpIPlane inner = { { plane->n[0], plane->n[1], plane->n[2] }, plane->d - t };
	lpIPlane outer = { { plane->n[0], plane->n[1], plane->n[2] }, plane->d + t };
	lpDPlane innerDoubles = lpIPlane_ToDouble( &inner ), outerDoubles = lpIPlane_ToDouble( &outer );
	bool behind = false, front = false;
	for ( int i = 0; i < in->vertexCount && ( behind == false || front == false ); ++i )
	{
		behind = behind || lpIVertex_ClassifyFrom( in->vertices + i, in->approx[i], &inner, &innerDoubles ) < 0;
		front = front || lpIVertex_ClassifyFrom( in->vertices + i, in->approx[i], &outer, &outerDoubles ) > 0;
	}
	return behind && front ? 1 : ( front && behind == false ? 2 : 0 );
}

// `in` cut by the plane n.x = d of the body frame (n a unit vector, d in metres), through the grid point nearest n d: the
// part behind it and the part in front. A plane past the grid's range has all of the piece on one side.
static void lpXSplit( lpXCut* cut, const lpXPoly* in, lpVec3 n, float d, lpXPoly* behind, bool* hasBehind, lpXPoly* front,
					  bool* hasFront )
{
	int32_t p[3];
	lpIPlane plane;
	if ( lpGeom_GridPoint( (double)n.x * (double)d, (double)n.y * (double)d, (double)n.z * (double)d, p ) == false ||
		 lpIPlane_MakeSnapped( n, LP_XPOLY_SNAP_BITS, p, &plane, NULL ) == false )
	{
		cut->stats->planeRejects += 1;
		bool below = d > 0.0f;
		*hasBehind = below;
		*hasFront = below == false;
		lpXPoly_Copy( below ? behind : front, in );
		return;
	}
	int side = lpXJointSide( in, &plane );
	if ( side != 1 )
	{
		*hasBehind = side == 0;
		*hasFront = side == 2;
		lpXPoly_Copy( side == 0 ? behind : front, in );
		return;
	}
	lpIPlane flipped = lpIPlane_Negate( plane );
	*hasBehind = lpXKeep( cut, in, &plane, LP_TAG_CUT, behind );
	*hasFront = lpXKeep( cut, in, &flipped, LP_TAG_CUT, front );
}

// A loose brick near the centre shatters into chips, seeded by the brick so any piece cut by the plan chips it alike
static void lpXEmitBrick( lpXCut* cut, const lpMasonryPlan* plan, int k, const lpMasonrySpan* span, const lpXPoly* poly )
{
	if ( span->chip == false || cut->count + 4 > cut->capacity )
	{
		lpXEmit( cut, poly, LP_SITE_LOOSE );
		return;
	}
	if ( lpXEmit( cut, poly, LP_SITE_LOOSE ) == false )
	{
		return; // counted as dropped
	}
	lpShape* shape = cut->cells[cut->count - 1];
	lpRandom rng;
	lpRandom_Seed( &rng, lpMasonryPlan_BrickSeed( plan, k, span->brick ), 0xC41Bu );
	lpShape* chips[4];
	int chipCount = lpXChipCell( shape, 2, lpVec3_zero, NULL, cut->input->interiorMaterial, 1e-5f, &rng, chips, 4, cut->stats );
	if ( chipCount == 0 )
	{
		return;
	}
	lpShape_Destroy( shape );
	cut->count -= 1;
	for ( int c = 0; c < chipCount; ++c )
	{
		cut->cellSites[cut->count] = LP_SITE_LOOSE;
		cut->cells[cut->count++] = chips[c];
	}
}

// lpFractureMasonry's cuts, by the same plan: the blocks either side of the column, the plates below and above the
// zone, then the zone a course at a time, each cut left to right. In the body frame the bed joint under course k is the
// plane y = k h, and a head joint the plane run.x = u. Returns the plan's verdict when it made no cells (0 or -1).
static int lpXMasonry( lpXCut* cut, const lpXPoly* parent, lpXPoly* polys )
{
	lpMasonryPlan* plan = lpAlloc( sizeof( lpMasonryPlan ) );
	int verdict = lpMasonryPlan_Make( cut->input, cut->capacity, plan );
	if ( verdict <= 0 )
	{
		lpFree( plan );
		return verdict;
	}
	lpVec3 up = { 0.0f, 1.0f, 0.0f };
	lpVec3 run = plan->run;
	float h = plan->h;
	int kz0 = plan->courses[0].k, kz1 = plan->courses[plan->count - 1].k;

	lpMasonrySpan* spans = lpAlloc( sizeof( lpMasonrySpan ) * lp_masonryMaxSpans );
	lpXPoly* column = polys; // then the zone, then what is left of it above the rows cut so far
	lpXPoly* rest = polys + 1;
	lpXPoly* row = polys + 2; // a course, then what is left of it right of the cells cut so far
	lpXPoly* rowRest = polys + 3;
	lpXPoly* cell = polys + 4;
	lpXPoly* side = polys + 5;
	lpXPoly* swap;
	bool hasColumn = true, hasSide;

	lpXPoly_Copy( column, parent );
	if ( plan->blockLo )
	{
		lpXSplit( cut, column, run, plan->colLo, side, &hasSide, rest, &hasColumn );
		if ( hasSide )
		{
			lpXEmit( cut, side, LP_SITE_KEEP );
		}
		swap = column, column = rest, rest = swap;
	}
	if ( plan->blockHi && hasColumn )
	{
		lpXSplit( cut, column, run, plan->colHi, rest, &hasColumn, side, &hasSide );
		if ( hasSide )
		{
			lpXEmit( cut, side, LP_SITE_KEEP );
		}
		swap = column, column = rest, rest = swap;
	}
	if ( plan->plateLo && hasColumn )
	{
		lpXSplit( cut, column, up, (float)kz0 * h, side, &hasSide, rest, &hasColumn );
		if ( hasSide )
		{
			lpXEmit( cut, side, LP_SITE_KEEP ); // the plate below the zone
		}
		swap = column, column = rest, rest = swap;
	}
	if ( plan->plateHi && hasColumn )
	{
		lpXSplit( cut, column, up, (float)( kz1 + 1 ) * h, rest, &hasColumn, side, &hasSide );
		if ( hasSide )
		{
			lpXEmit( cut, side, LP_SITE_KEEP ); // the plate above it
		}
		swap = column, column = rest, rest = swap;
	}

	// The zone, bottom to top: a course at a time, each cut left to right
	for ( int i = 0; i < plan->count && hasColumn; ++i )
	{
		bool hasRow = true;
		if ( i < plan->count - 1 )
		{
			lpXSplit( cut, column, up, (float)( plan->courses[i].k + 1 ) * h, row, &hasRow, rest, &hasColumn );
			swap = column, column = rest, rest = swap;
		}
		else
		{
			swap = row, row = column, column = swap;
			hasColumn = false;
		}
		if ( hasRow == false )
		{
			continue;
		}
		if ( plan->slabs )
		{
			lpXEmit( cut, row, LP_SITE_REFRACTURE ); // the whole course
			continue;
		}
		const lpMasonryCourse* c = plan->courses + i;
		int n = lpMasonryPlan_Row( plan, c, spans );
		for ( int s = 0; s < n && hasRow; ++s )
		{
			bool hasCell = true;
			const lpXPoly* brick = cell;
			if ( s < n - 1 )
			{
				lpXSplit( cut, row, run, spans[s].hi, cell, &hasCell, rowRest, &hasRow );
				swap = row, row = rowRest, rowRest = swap;
			}
			else
			{
				brick = row;
				hasRow = false;
			}
			if ( hasCell == false )
			{
				continue;
			}
			if ( spans[s].site == LP_SITE_LOOSE )
			{
				lpXEmitBrick( cut, plan, c->k, spans + s, brick );
			}
			else
			{
				lpXEmit( cut, brick, spans[s].site );
			}
		}
	}
	for ( int i = 0; i < cut->count; ++i )
	{
		cut->stats->cellsRefractured += cut->cellSites[i] == LP_SITE_REFRACTURE ? 1 : 0;
	}
	lpFree( spans );
	lpFree( plan );
	return cut->count;
}

// ---- the pattern ----

int lpXFracture( const lpFractureJob* job, const lpFractureInput* input, lpFractureWork* work, lpShape** cells, int* cellSites,
				 int capacity, lpFractureStats* stats, lpXPoly** xcells )
{
	*xcells = NULL;
	lpXPoly* parent = &work->parent;
	lpXPoly_FromForm( job->poly.faces, job->poly.faceCount, job->poly.indices, job->poly.indexCount, job->poly.vertexCount,
					  job->planes, (const uint8_t( * )[3])job->triples, parent );

	lpRandom rng;
	lpRandom_Seed( &rng, input->seed, 0x5EEDu ); // as the float patterns
	lpXCut cut = { input, job->center, stats, { 0 }, cells, cellSites, 0, capacity };

	if ( input->snap )
	{
		int count = lpXSnap( &cut, parent, &rng, work->polys );
		lpXCut_Finish( &cut );
		return count;
	}
	if ( input->pattern == lp_breakRadial )
	{
		int count = lpXRadial( &cut, parent, job->grain, &rng, work->polys );
		lpXCut_Finish( &cut );
		return count;
	}
	if ( input->pattern == lp_breakMasonry && input->courseHeight > 0.0f && input->brickLength > 0.0f )
	{
		// Brick never breaks off its mortar: a plan of fewer than two cells leaves the piece whole
		int count = lpXMasonry( &cut, parent, work->polys );
		lpXCut_Finish( &cut );
		if ( count >= 2 )
		{
			return count;
		}
		for ( int i = 0; i < count; ++i )
		{
			lpShape_Destroy( cells[i] );
		}
		if ( count >= 0 )
		{
			return 0;
		}
	}

	lpXVoronoiStats voronoi = { 0 };
	int count = lpXVoronoi_Run( parent, input, job->center, job->grain, &work->voronoi, cells, cellSites, capacity, &voronoi );
	stats->sitesDrawn += voronoi.sitesDrawn;
	stats->siteDraws += voronoi.siteDraws;
	stats->siteGiveUps += voronoi.siteGiveUps;
	stats->sliversAbsorbed += voronoi.sliversAbsorbed;
	stats->cellsDropped += voronoi.cellsEmpty + voronoi.cellsDropped;
	stats->siteDuplicates += voronoi.siteDuplicates;
	stats->sitesOutside += voronoi.sitesOutside;
	stats->planeRejects += voronoi.planeRejects + voronoi.metricRejects;
	stats->exactClips += (int)voronoi.clip.clips;
	stats->clipOverflows += (int)voronoi.clip.overflows;
	stats->failureCount += (int)voronoi.clip.overflows + voronoi.planeRejects;
	*xcells = work->voronoi.cells;
	return count;
}
