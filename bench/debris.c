// SPDX-License-Identifier: MIT
// lpf_bench's debris measurements (debris.h): they read world internals between steps and never change them.

#include "debris.h"

#include "lpf/lplab.h"
#include "phys_extra.h"
#include "world.h"

#include <stdlib.h>
#include <string.h>

// ---- the per-tick log ----

// Contact classes: the ground, other structures, frozen rubble, moving full and light debris, a shape that is no piece
enum
{
	cls_ground,
	cls_struct,
	cls_rubble,
	cls_full,
	cls_light,
	cls_none,
	cls_count
};
static const char s_classes[] = "GSRFLN";
static const char* s_fields[] = { "stepMs", "physMs",  "fracMs", "stressMs",	 "b3stepMs", "b3pairsMs", "b3collideMs",
								  "b3solveMs", "b3constraintsMs", "b3sleepMs", "full",	 "light",	 "ghost",
								  "rubble", "awake", "b3bodies", "islands", "awakeContacts", "touching", "points", "balls", "shedFull", "shedLight", "shedBall", "shedRubble", "shedScrap", "splits", "splitsCapped" };
#define FIELDS ( (int)( sizeof( s_fields ) / sizeof( s_fields[0] ) ) )
#define TIMED 10 // the first fields are times

struct lpDebrisLog
{
	FILE* f;
	const lpWorld* world; // during a visit
	int pairs[cls_count][cls_count], points[cls_count][cls_count];
};

static int ClassOf( const lpWorld* w, int piece )
{
	if ( piece < 0 || piece >= w->pieces.count || w->pieces.data[piece].body < 0 )
	{
		return cls_none;
	}
	const lpPiece* p = w->pieces.data + piece;
	const lpBody* b = w->bodies.data + p->body;
	if ( b->kind == lp_kindStructure )
	{
		return p->material == lp_ground ? cls_ground : cls_struct;
	}
	return b->kind == lp_kindRubble ? cls_rubble : ( b->tier == lp_tierLight ? cls_light : cls_full );
}

static void CountContact( int pieceA, int pieceB, bool staticA, bool staticB, int points, int feature, void* context )
{
	(void)staticA;
	(void)staticB;
	(void)feature;
	lpDebrisLog* log = context;
	int a = ClassOf( log->world, pieceA ), b = ClassOf( log->world, pieceB );
	log->pairs[a < b ? a : b][a < b ? b : a] += 1;
	log->points[a < b ? a : b][a < b ? b : a] += points;
}

static FILE* OpenLog( const char* path, int workers, const char* suffix )
{
	char name[512];
	snprintf( name, sizeof( name ), "%s.w%d%s.txt", path, workers, suffix );
	return fopen( name, "w" );
}

lpDebrisLog* lpDebrisLog_Begin( const char* path, int workers )
{
	FILE* f = OpenLog( path, workers, "" );
	lpDebrisLog* log = f != NULL ? calloc( 1, sizeof( lpDebrisLog ) ) : NULL;
	if ( log == NULL )
	{
		return NULL;
	}
	log->f = f;
	fprintf( f, "tick" );
	for ( int i = 0; i < FIELDS; ++i )
	{
		fprintf( f, " %s", s_fields[i] );
	}
	for ( int a = 0; a < cls_count; ++a )
	{
		for ( int b = a; b < cls_count; ++b )
		{
			fprintf( f, " %c%c", s_classes[a], s_classes[b] );
		}
	}
	fprintf( f, "\n" );
	return log;
}

void lpDebrisLog_Tick( lpDebrisLog* log, lpWorld* w, int tick, float stepMs )
{
	if ( log == NULL )
	{
		return;
	}
	lpStats st = lpWorld_GetStats( w );
	lpPhysProfile pf = lpPhys_GetProfile( w->phys );
	memset( log->pairs, 0, sizeof( log->pairs ) );
	memset( log->points, 0, sizeof( log->points ) );
	log->world = w;
	lpPhys_VisitContacts( w->phys, CountContact, log );
	int touching = 0, points = 0;
	for ( int a = 0; a < cls_count; ++a )
	{
		for ( int b = a; b < cls_count; ++b )
		{
			touching += log->pairs[a][b];
			points += log->points[a][b];
		}
	}
	double v[FIELDS] = { stepMs,		  st.physicsMs,	  st.fractureMs,   st.stressMs,		pf.step,
						 pf.pairs,		  pf.collide,	  pf.solve,		   pf.constraints,	pf.sleepIslands,
						 st.fullDebris,	  st.lightDebris, st.ghostBodies,  st.rubbleBodies, st.awakeDebris,
						 pf.bodies,		  pf.islands,	  st.awakeContacts, touching,		points, st.ballBodies, st.shedThisStep[0], st.shedThisStep[1], st.shedThisStep[2], st.shedThisStep[3], st.shedThisStep[4],
						 st.finerSplits, st.finerCapped };
	fprintf( log->f, "%d", tick );
	for ( int i = 0; i < FIELDS; ++i )
	{
		fprintf( log->f, i < TIMED ? " %.3f" : " %.0f", v[i] );
	}
	for ( int a = 0; a < cls_count; ++a )
	{
		for ( int b = a; b < cls_count; ++b )
		{
			fprintf( log->f, " %d", log->pairs[a][b] );
		}
	}
	fprintf( log->f, "\n" );
}

void lpDebrisLog_End( lpDebrisLog* log )
{
	if ( log != NULL )
	{
		fclose( log->f );
		free( log );
	}
}

// ---- rain ----

static float RainUnit( uint64_t* s ) // PCG32 (XSH RR), kept as the lab drew its rocks
{
	*s = *s * 6364136223846793005ull + 1442695040888963407ull;
	uint32_t x = (uint32_t)( ( ( *s >> 18u ) ^ *s ) >> 27u ), rot = (uint32_t)( *s >> 59u );
	return (float)( ( ( x >> rot ) | ( x << ( ( -rot ) & 31u ) ) ) >> 8 ) * ( 1.0f / 16777216.0f );
}

static void RockPoints( uint64_t* rng, lpVec3 pts[12] ) // a rain rock's hull points, the draws in the lab's order
{
	float size = 0.1f + 0.125f * RainUnit( rng ), r[4];
	for ( int i = 0; i < 12; ++i )
	{
		for ( int k = 0; k < 4; ++k )
		{
			r[k] = RainUnit( rng ); // in order: a direction's x, y, z, then its length
		}
		lpVec3 d = lpNormalize( (lpVec3){ r[0] - 0.5f, r[1] - 0.5f, r[2] - 0.5f } );
		pts[i] = lpMulSV( size * ( 0.8f + 0.4f * r[3] ), d );
	}
}

void lpAddDebrisRain( lpWorld* world, int count, float span, uint64_t seed )
{
	lpAddDebrisRainAt( world, count, span, 0.0f, 0.0f, seed );
}

void lpAddDebrisRainAt( lpWorld* world, int count, float span, float cx, float cz, uint64_t seed )
{
	uint64_t rng = seed;
	int side = 1;
	while ( side * side * 12 < count )
	{
		++side; // about 12 layers of side x side
	}
	int layers = ( count + side * side - 1 ) / ( side * side );
	float pitch = span / (float)side;
	for ( int n = 0; n < count; ++n )
	{
		int layer = n / ( side * side ), cell = n % ( side * side );
		lpVec3 pts[12];
		float r[6];
		RockPoints( &rng, pts );
		lpPartDef part = lpDefaultPartDef();
		part.points = pts;
		part.pointCount = 12;
		part.material = lp_stone;
		part.color = 0x9a958cu;
		lpObjectDef def = lpDefaultObjectDef();
		float x = cx - 0.5f * span + ( (float)( cell % side ) + 0.5f ) * pitch;
		float z = cz - 0.5f * span + ( (float)( cell / side ) + 0.5f ) * pitch;
		def.transform.p = (lpPos){ x, 4.0f + 12.0f * ( (float)layer + 0.5f ) / (float)layers, z };
		def.parts = &part;
		def.partCount = 1;
		for ( int k = 0; k < 6; ++k )
		{
			r[k] = RainUnit( &rng ); // in order: vx, vz, vy, then the spin
		}
		def.linearVelocity = (lpVec3){ 4.0f * ( r[0] - 0.5f ) + 0.08f * x, 2.0f * r[2],
									   4.0f * ( r[1] - 0.5f ) + 0.08f * z };
		def.angularVelocity = (lpVec3){ 6.0f * ( r[3] - 0.5f ), 6.0f * ( r[4] - 0.5f ), 6.0f * ( r[5] - 0.5f ) };
		lpCreateObject( world, &def );
	}
}

// ---- the bubble under demolition ----

#define DELAYS 3 // a bubble at each: the units holding a seed
#define RING 13				// past the longest delay
static const int s_delays[DELAYS] = { 4, 8, 12 };

typedef struct Window
{
	int tick, slots; // tick -1: empty
	uint64_t *exist, *member[DELAYS], *counted[DELAYS]; // per slot: createdTick + 1 (0: none): moving at t, in, counted
	int crossings[DELAYS];
} Window;

typedef struct PredictTick
{
	int size[DELAYS], crossings[DELAYS], awake; // size -1: no actor
	bool done[DELAYS];
} PredictTick;

struct lpPredictLog
{
	FILE* f;
	const lpWorld* world;
	Window ring[RING];
	int *units, *pairs; // pairs: this tick's touching bodies
	char *inUnit, *actor;
	int cap, pairCount, pairCap, tickCount, tickCap;
	PredictTick* ticks;
};

static bool Moving( const lpBody* b )
{
	return b->alive && ( b->kind == lp_kindDebris || b->kind == lp_kindGhost );
}

// The body's bounds swept over `ticks` of delay, every way by its speed and by gravity's fall (a conservative box)
static lpAABB SweptBox( const lpWorld* w, const lpBody* b, int ticks )
{
	lpAABB box;
	float speed = 0.0f, t = (float)ticks / 60.0f;
	bool dynamic = b->kind == lp_kindGhost;
	if ( LP_PHYS_NULL( b->id ) == false )
	{
		box = lpPhys_GetBounds( w->phys, b->id );
		dynamic = lpPhys_IsDynamic( w->phys, b->id );
		lpVec3 v = lpPhys_GetLinearVelocity( w->phys, b->id ), omega = lpPhys_GetAngularVelocity( w->phys, b->id );
		speed = dynamic ? lpLength( v ) + lpLength( omega ) * lpLength( lpPhys_GetMaxExtent( w->phys, b->id ) ) : 0.0f;
	}
	else
	{
		float r = 0.0f;
		for ( int k = 0; k < b->pieces.count; ++k )
		{
			r = lpMaxFloat( r, w->pieces.data[b->pieces.data[k]].shape->radius );
		}
		lpVec3 c = lpToVec3( b->com ), h = { r, r, r };
		box = (lpAABB){ lpSub( c, h ), lpAdd( c, h ) };
		speed = dynamic ? lpLength( b->v ) : 0.0f;
	}
	float grow = speed * t + ( dynamic ? 4.905f * t * t : 0.0f );
	lpVec3 g = { grow, grow, grow };
	return (lpAABB){ lpSub( box.lowerBound, g ), lpAdd( box.upperBound, g ) };
}

static bool Overlap( lpAABB a, lpAABB b )
{
	return a.lowerBound.x <= b.upperBound.x && b.lowerBound.x <= a.upperBound.x && a.lowerBound.y <= b.upperBound.y &&
		   b.lowerBound.y <= a.upperBound.y && a.lowerBound.z <= b.upperBound.z && b.lowerBound.z <= a.upperBound.z;
}

static void CollectPair( int pieceA, int pieceB, bool staticA, bool staticB, int points, int feature, void* context )
{
	(void)staticA, (void)staticB, (void)points, (void)feature;
	lpPredictLog* log = context;
	const lpWorld* w = log->world;
	int a = pieceA >= 0 && pieceA < w->pieces.count ? w->pieces.data[pieceA].body : -1;
	int b = pieceB >= 0 && pieceB < w->pieces.count ? w->pieces.data[pieceB].body : -1;
	if ( a >= 0 && b >= 0 && a != b )
	{
		if ( log->pairCount + 2 > log->pairCap )
		{
			log->pairCap = 2 * log->pairCap + 256;
			log->pairs = realloc( log->pairs, sizeof( int ) * (size_t)log->pairCap );
		}
		log->pairs[log->pairCount++] = a;
		log->pairs[log->pairCount++] = b;
	}
}

lpPredictLog* lpPredictLog_Begin( const char* path, int workers )
{
	FILE* f = OpenLog( path, workers, ".predict" );
	lpPredictLog* log = f != NULL ? calloc( 1, sizeof( lpPredictLog ) ) : NULL;
	for ( int i = 0; i < RING && log != NULL; ++i )
	{
		log->ring[i].tick = -1;
	}
	if ( log != NULL )
	{
		log->f = f;
		fprintf( f, "tick actorBodies awake units4 units8 units12\n" );
	}
	return log;
}

// This tick's touching pairs against the open windows: a body moving at t outside t's bubble touching one of its bodies
static void CountCrossings( lpPredictLog* log, const lpWorld* w, int tick )
{
	for ( int r = 0; r < RING; ++r )
	{
		Window* win = log->ring + r;
		for ( int set = 0; set < DELAYS && win->tick >= 0 && win->tick < tick; ++set )
		{
			int d = s_delays[set];
			for ( int k = 0; k < log->pairCount && tick <= win->tick + d; ++k )
			{
				int in = log->pairs[k], out = log->pairs[k ^ 1];
				const lpBody *bi = w->bodies.data + in, *bo = w->bodies.data + out;
				uint64_t so = bo->createdTick + 1;
				if ( in < win->slots && out < win->slots && Moving( bi ) && Moving( bo ) &&
					 win->member[set][in] == bi->createdTick + 1 && win->exist[out] == so &&
					 win->member[set][out] != so && win->counted[set][out] != so )
				{
					win->counted[set][out] = so;
					win->crossings[set] += 1;
				}
			}
			if ( tick == win->tick + d )
			{
				log->ticks[win->tick].crossings[set] = win->crossings[set];
				log->ticks[win->tick].done[set] = log->ticks[win->tick].size[set] >= 0;
			}
		}
	}
}

// The actor: rig 0's torso and every body links join to it, link over link; its body count (0: no torso)
static int MarkActor( lpPredictLog* log, const lpWorld* w )
{
	int torso = w->rigs.data[0].alive ? w->rigs.data[0].body : -1, count = torso >= 0 ? 1 : 0;
	memset( log->actor, 0, (size_t)w->bodies.count );
	for ( bool grew = torso >= 0 && ( log->actor[torso] = 1 ); grew; )
	{
		grew = false;
		for ( int i = 0; i < w->links.count; ++i )
		{
			const lpLink* l = w->links.data + i;
			bool ends = l->alive && l->ends[0].piece >= 0 && l->ends[1].piece >= 0;
			int a = ends ? w->pieces.data[l->ends[0].piece].body : -1;
			int b = ends ? w->pieces.data[l->ends[1].piece].body : -1;
			if ( a >= 0 && b >= 0 && log->actor[a] != log->actor[b] )
			{
				log->actor[a] = log->actor[b] = 1;
				count += 1;
				grew = true;
			}
		}
	}
	return count;
}

void lpPredictLog_Tick( lpPredictLog* log, lpWorld* w, int tick )
{
	if ( log == NULL || w->rigs.count == 0 )
	{
		return;
	}
	int n = w->bodies.count;
	if ( n > log->cap || tick >= log->tickCap )
	{
		log->cap = 2 * n;
		log->tickCap = 2 * tick + 64;
		log->units = realloc( log->units, sizeof( int ) * (size_t)log->cap );
		log->inUnit = realloc( log->inUnit, (size_t)log->cap );
		log->actor = realloc( log->actor, (size_t)log->cap );
		log->ticks = realloc( log->ticks, sizeof( PredictTick ) * (size_t)log->tickCap );
	}
	memset( log->ticks + log->tickCount, 0, sizeof( PredictTick ) * (size_t)( tick + 1 - log->tickCount ) );
	log->tickCount = tick + 1;
	log->world = w;
	log->pairCount = 0;
	lpPhys_VisitContacts( w->phys, CollectPair, log );
	CountCrossings( log, w, tick );
	int unitCount = lpWorld_GetUnits( w, log->units, log->cap ), actorBodies = MarkActor( log, w );
	PredictTick* pt = log->ticks + tick;
	Window* win = log->ring + tick % RING;
	for ( int k = 0; k < 2 * DELAYS + 1 && win->slots < n; ++k )
	{
		uint64_t** a = k == 0 ? &win->exist : ( k <= DELAYS ? win->member + k - 1 : win->counted + k - 1 - DELAYS );
		*a = realloc( *a, sizeof( uint64_t ) * (size_t)n );
	}
	win->slots = n;
	win->tick = tick;
	for ( int i = 0; i < n; ++i )
	{
		const lpBody* b = w->bodies.data + i;
		win->exist[i] = Moving( b ) ? b->createdTick + 1 : 0;
		bool simulated = LP_PHYS_NULL( b->id ) == false && lpPhys_IsAwake( w->phys, b->id );
		pt->awake += Moving( b ) && ( b->kind == lp_kindGhost || simulated );
	}
	fprintf( log->f, "%d %d %d", tick, actorBodies, pt->awake );
	for ( int d = 0; d < DELAYS; ++d )
	{
		lpAABB box = { 0 };
		bool first = true;
		for ( int i = 0; i < n && actorBodies > 0; ++i )
		{
			lpAABB b = log->actor[i] && w->bodies.data[i].alive ? SweptBox( w, w->bodies.data + i, s_delays[d] ) : box;
			box = first ? b : (lpAABB){ lpMin( box.lowerBound, b.lowerBound ), lpMax( box.upperBound, b.upperBound ) };
			first = first && ( log->actor[i] && w->bodies.data[i].alive ) == false;
		}
		memset( log->inUnit, 0, (size_t)( unitCount > 0 ? unitCount : 1 ) );
		for ( int i = 0; i < n; ++i ) // the seeds: the actor and every moving body whose swept bounds reach it
		{
			const lpBody* b = w->bodies.data + i;
			bool seed = log->actor[i] || ( Moving( b ) && Overlap( SweptBox( w, b, s_delays[d] ), box ) );
			log->inUnit[log->units[i] >= 0 ? log->units[i] : 0] |= seed && log->units[i] >= 0;
		}
		int size = 0;
		for ( int i = 0; i < n; ++i )
		{
			const lpBody* b = w->bodies.data + i;
			bool in = Moving( b ) && log->units[i] >= 0 && log->inUnit[log->units[i]];
			win->member[d][i] = in ? b->createdTick + 1 : 0;
			win->counted[d][i] = 0;
			size += in ? 1 : 0;
		}
		win->crossings[d] = 0;
		pt->size[d] = actorBodies > 0 ? size : -1;
		fprintf( log->f, " %d", pt->size[d] );
	}
	fprintf( log->f, "\n" );
}

static int CompareDouble( const void* a, const void* b )
{
	double x = *(const double*)a, y = *(const double*)b;
	return ( x > y ) - ( x < y );
}

void lpPredictLog_End( lpPredictLog* log )
{
	if ( log == NULL )
	{
		return;
	}
	double* size = malloc( sizeof( double ) * (size_t)( 2 * log->tickCount + 2 ) );
	double* ratio = size + log->tickCount + 1;
	printf( "        the bubble under demolition (rig 0 the actor; bubble = moving bodies in the units the actor's "
			"swept bounds reach; crossings by window start; re-step = bubble x d per tick, against the awake "
			"bodies):\n" );
	for ( int set = 0; set < DELAYS; ++set )
	{
		int d = s_delays[set], m = 0, windows = 0, withCrossing = 0;
		double total = 0.0, restep = 0.0, awake = 0.0;
		for ( int t = 0; t < log->tickCount; ++t )
		{
			const PredictTick* pt = log->ticks + t;
			if ( pt->size[set] < 0 )
			{
				continue;
			}
			ratio[m] = (double)pt->size[set] * d / (double)( pt->awake > 0 ? pt->awake : 1 );
			size[m++] = pt->size[set];
			restep += (double)pt->size[set] * d;
			awake += pt->awake;
			windows += pt->done[set] ? 1 : 0;
			total += pt->done[set] ? pt->crossings[set] : 0;
			withCrossing += pt->done[set] && pt->crossings[set] > 0 ? 1 : 0;
		}
		qsort( size, (size_t)m, sizeof( double ), CompareDouble );
		qsort( ratio, (size_t)m, sizeof( double ), CompareDouble );
		for ( int out = 0; out < 2 && m > 0; ++out )
		{
			fprintf( out == 0 ? stdout : log->f,
					 "%sd %2d: bubble p50 %.0f p95 %.0f max %.0f | crossings %.1f/s, %.1f%% of windows | re-step %.0f "
					 "body-steps a tick against %.0f awake (x%.2f p50, x%.2f p95)\n",
					 out == 0 ? "          " : "# ", d, size[m / 2], size[( m * 95 ) / 100], size[m - 1],
					 windows > 0 ? 60.0 * total / windows : 0.0, windows > 0 ? 100.0 * withCrossing / windows : 0.0,
					 restep / m, awake / m, ratio[m / 2], ratio[( m * 95 ) / 100] );
		}
	}
	for ( int r = 0; r < RING; ++r )
	{
		free( log->ring[r].exist );
		for ( int set = 0; set < DELAYS; ++set )
		{
			free( log->ring[r].member[set] );
			free( log->ring[r].counted[set] );
		}
	}
	fclose( log->f );
	void* owned[] = { size, log->units, log->pairs, log->inUnit, log->actor, log->ticks, log };
	for ( int i = 0; i < (int)( sizeof( owned ) / sizeof( owned[0] ) ); ++i )
	{
		free( owned[i] );
	}
}

// ---- floor caps (build/review/floor-caps.md): debris of one tier at any count ----

void lpRainToBalls( lpWorld* world )
{
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		if ( world->bodies.data[i].alive && world->bodies.data[i].kind == lp_kindDebris )
		{
			lpMakeBall( world, i );
		}
	}
}

int lpAddRestingRocks( lpWorld* world, int count, bool scrap, int scrapAfter, lpVec3 centre, uint64_t seed )
{
	uint64_t rng = seed;
	int rubble = count;
	count += scrapAfter;
	const float pitch = 0.5f;
	int side = 1;
	while ( side * side < count + count / 2 )
	{
		++side; // room for the cells a scene's own pieces fill
	}
	int placed = 0;
	for ( int cell = 0; cell < side * side && placed < count; ++cell )
	{
		float x = centre.x + pitch * ( (float)( cell % side ) - 0.5f * (float)( side - 1 ) );
		float z = centre.z + pitch * ( (float)( cell / side ) - 0.5f * (float)( side - 1 ) );
		lpVec3 pts[12];
		RockPoints( &rng, pts );
		float low = 0.0f;
		for ( int i = 0; i < 12; ++i )
		{
			low = pts[i].y < low ? pts[i].y : low;
		}
		lpAABB box = { { x - 0.3f, 0.02f, z - 0.3f }, { x + 0.3f, 0.6f, z + 0.3f } };
		lpQueryPieces( world, box );
		bool taken = false;
		for ( int k = 0; k < world->scratchPieces.count && taken == false; ++k )
		{
			int body = world->pieces.data[world->scratchPieces.data[k]].body;
			taken = body >= 0 && world->bodies.data[body].kind != lp_kindRubble &&
					world->bodies.data[body].kind != lp_kindScrap; // the rocks laid already are rubble or scrap
		}
		if ( taken )
		{
			continue;
		}
		lpPartDef part = lpDefaultPartDef();
		part.points = pts;
		part.pointCount = 12;
		part.material = lp_stone;
		part.color = 0x9a958cu;
		lpObjectDef def = lpDefaultObjectDef();
		def.transform.p = (lpPos){ x, 0.001f - low, z };
		def.isStatic = false;
		def.parts = &part;
		def.partCount = 1;
		int i = world->freeBody != -1 ? world->freeBody : world->bodies.count; // the body lpCreateObject takes
		lpCreateObject( world, &def );
		lpBody* b = world->bodies.data + i;
		if ( b->alive == false || b->kind != lp_kindDebris || b->pieces.count != 1 )
		{
			continue; // not the body lpCreateObject took: not laid
		}
		if ( scrap || placed >= rubble )
		{
			lpConvertToScrap( world, i );
		}
		else
		{
			b->kind = lp_kindRubble; // as lpFreezeBody (debris.c) freezes a resting body
			b->freezePending = false;
			b->frozenOnLink = false;
			b->restTick = world->tick + 1;
			lpPhys_SetDynamic( world->phys, b->id, false );
			lpHashMark( world, i );
			lpFileBody( world, i );
		}
		placed += 1;
	}
	return placed;
}

#if defined( _WIN32 )
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
double lpPeakMemoryMb( void )
{
	PROCESS_MEMORY_COUNTERS pmc;
	return GetProcessMemoryInfo( GetCurrentProcess(), &pmc, sizeof( pmc ) ) ? (double)pmc.PeakWorkingSetSize / 1048576.0 : 0.0;
}
#else
#include <sys/resource.h>
double lpPeakMemoryMb( void )
{
	struct rusage u;
	getrusage( RUSAGE_SELF, &u );
#if defined( __APPLE__ )
	return (double)u.ru_maxrss / 1048576.0; // bytes
#else
	return (double)u.ru_maxrss / 1024.0; // kilobytes
#endif
}
#endif
