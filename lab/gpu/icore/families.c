// families.c: every kernel family of the integer core (src/icore/) on every Vulkan GPU against its C twin, on real
// scenes (milestone 12, §7: each family compared on the GPUs once). lpIw_labHook (iworld.h) shows the lab every
// dispatch: on the chosen ticks its buffers are copied before the CPU runs it, the same SPIR-V runs on each GPU over
// the copy, and every writable buffer and the saturation count must equal the CPU's, byte for byte. The ticks are
// chosen by a first pass over the scene (first contact, peak rows, the first time of impact, the last tick, and the
// first tick of each feature the others miss). The wild pass reruns the first dispatches of each family on a copy of
// its inputs with value fields replaced by PCG32 draws (velocities, impulses, masses, separations, poses; never an
// index, a count or an exponent), CPU and GPU on the same bytes, so that saturating dispatches are compared too.
//
//   icore_families [--spv build/kernels] [--wild 4] [--raw-q1]   exit 0: every GPU equals the twin, every family ran
//   (--raw-q1: the sweep's q1 drawn as raw words, out of contract: a repro, not the bar)
#include <stdlib.h>
#include <string.h>
// The heap zeroed when allocated or grown (iworld.c's, and the lab's): the core leaves scratch it never writes (the
// hubs' copies and gathers, an unlisted pair's contacts), which the digests below must not read
static void* LabRealloc( void* p, size_t n )
{
	size_t* q = (size_t*)realloc( p ? (size_t*)p - 2 : NULL, n + 2 * sizeof( size_t ) );
	size_t was = p ? q[0] : 0;
	q[0] = n;
	n > was ? (void)memset( (char*)( q + 2 ) + was, 0, n - was ) : (void)0;
	return q + 2;
}
static void LabFree( void* p )
{
	p ? free( (size_t*)p - 2 ) : (void)0;
}
#define malloc( n ) LabRealloc( NULL, n )
#define calloc( k, n ) LabRealloc( NULL, ( k ) * ( n ) )
#define realloc LabRealloc
#define free LabFree
#include "iworld.c"
#include "ictwin.h"
#include "iscene.h"
#include "select64.h"
#include "vk_util.h"

#include <stddef.h>

void DeckTicks( int ticks ); // deck.c: test_ihub.c's deck on rubble, on the core
enum
{
	FAMILIES = 17,
	SLOTS = 11,
	TICKS = 1024,
	PICKS = 8
};
static const char* names[FAMILIES] = { "bodies",	  "integrate v", "integrate p", "prepare", "warm start",
									   "push",		  "solve",		 "restitution", "store",   "gather hubs",
									   "copy hubs", "collide",	 "sweep",		"prepare j", "warm j",
									   "push j",	  "relax j" };
static const char* spvs[FAMILIES] = { "lpkPrepareBodies", "lpkIntegrateVelocities", "lpkIntegratePositions",
									  "lpkPrepareContacts", "lpkWarmStart", "lpkPushContacts", "lpkSolveContacts",
									  "lpkRestitution", "lpkStoreImpulses", "lpkGatherHubs", "lpkCopyHubs", "lpkCollide",
									  "lpkSweep", "lpkPrepareJoints", "lpkWarmStartJoints", "lpkPushJoints",
									  "lpkRelaxJoints" };
static uint32_t ( *const jointKernels[4] )( const lpkJointArgs*, uint32_t, uint32_t ) = {
	lpkPrepareJoints, lpkWarmStartJoints, lpkPushJoints, lpkRelaxJoints }; // families 13-16
static uint32_t ( *const solves[11] )( const lpkSolveArgs*, uint32_t, uint32_t ) = {
	lpkPrepareBodies, lpkIntegrateVelocities, lpkIntegratePositions, lpkPrepareContacts, lpkWarmStart, lpkPushContacts,
	lpkSolveContacts, lpkRestitution,		  lpkStoreImpulses,		 lpkGatherHubs,		  lpkCopyHubs };

typedef struct Field // value words to mutate in an element: offset, count of words, 64-bit words (a position)
{
	uint16_t at, words, wide;
} Field;

typedef struct Slot
{
	void* data; // the CPU's buffer
	size_t size;
	bool rw;
	size_t element; // for the mutation
	const Field* fields;
	int fieldCount;
} Slot;

typedef struct Tick // what the first pass saw on a tick
{
	int rows, pairs, toi, recycled, patches, split, deferred;
} Tick;

typedef struct Gpu
{
	VkGpu g;
	VkDescriptorSetLayout dsl;
	VkPipelineLayout layout;
	VkPipeline pipe[FAMILIES];
	VkBuf buf[SLOTS + 1]; // slot 11: the counters (binding 15)
	VkDescriptorPool pool;
	VkDescriptorSet set;
	bool select64; // a known-bad driver (select64.h): its differences printed and excused
} Gpu;

typedef struct Family // per scene
{
	int dispatches, items, wild, wildSaturating, failures;
	uint32_t saturations, wildSaturations;
	char features[96];
} Family;

static Gpu gpus[4];
static int gpuCount, wildBudget = 4, pass, picked[PICKS], pickCount, failures;
static const char* spvDir = "build/kernels";
static Tick ticks[TICKS];
static const int carTicks[PICKS] = { 0, 20, 60, 140, 185, 220, -1, -1 }; // rest x2, launch, turn, brake, handbrake
static const int* fixedTicks; // a scene's own picks: the car has no contact rows, so its phases by CarTick's script
static Family fam[FAMILIES];
static Slot slots[SLOTS];
static void* copy[SLOTS]; // the inputs, as the CPU had them
static size_t copySize[SLOTS];
static uint32_t satBefore;
static uint64_t digest[2]; // a scene's, real and wild: each compared dispatch's writable buffers and saturations
static lpRandom rng;
static int32_t most; // an int32 value's draws: within +-2^30 - 1, or the whole format where one product meets it
static bool rawQ1;

#define FIELD( type, member, n ) { (uint16_t)offsetof( type, member ), (uint16_t)( n ), 0 }
static const Field stateFields[] = { FIELD( lpkBodyState, v, 6 ), FIELD( lpkBodyState, dp, 3 ) }; // not dq
static const Field massFields[] = { FIELD( lpkBodyMass, invIl, 13 ), FIELD( lpkBodyMass, gravity, 1 ) }; // not the e*
static const Field pushFields[] = { FIELD( lpkBodyPush, dv, 6 ) }; // dv, dw
static Field manifoldFields[3 * LPK_MANIFOLD_POINTS + 4];
static const Field gatherFields[] = { { 0, sizeof( lpkGather ) / 8, 2 } };
static const Field poseFields[] = { { (uint16_t)offsetof( lpkPose, p ), 3, 1 } }; // not q
static Field contactFields[4 + 1];
static const Field rawSweep[] = { FIELD( lpkSweepItem, dp, 7 ) }; // --raw-q1's: dp and q1
static const Field sweepFields[] = { FIELD( lpkSweepItem, dp, 3 ), { (uint16_t)offsetof( lpkSweepItem, q1 ), 1, 3 } };
static const Field jointFields[] = { FIELD( lpkJoint, linearImpulse, 11 ) }; // the carried impulses, not eP

static void MakeFields( void )
{
	int n = 0;
	for ( int k = 0; k < LPK_MANIFOLD_POINTS; ++k ) // separation to restitution impulse, the relative velocity
	{
		size_t p = offsetof( lpkManifold, points ) + (size_t)k * sizeof( lpkContactPoint );
		manifoldFields[n++] = ( Field ){ (uint16_t)( p + offsetof( lpkContactPoint, separation ) ), 5, 0 };
		manifoldFields[n++] = ( Field ){ (uint16_t)( p + offsetof( lpkContactPoint, relativeVelocity ) ), 1, 0 };
		manifoldFields[n++] = ( Field ){ (uint16_t)( p + offsetof( lpkContactPoint, normalMass ) ), 1, 0 };
	}
	manifoldFields[n++] = ( Field )FIELD( lpkManifold, frictionImpulse, 3 );
	manifoldFields[n++] = ( Field )FIELD( lpkManifold, invIA, 14 ); // invIA, invIB, invMassA, invMassB
	manifoldFields[n++] = ( Field )FIELD( lpkManifold, tangentMassXX, 8 ); // the masses and the friction impulses
	manifoldFields[n++] = ( Field )FIELD( lpkManifold, friction, 7 ); // to the allowance, rolling impulse and resistance
	for ( int k = 0; k < 4; ++k )
	{
		size_t p = offsetof( lpkContactOut, points ) + (size_t)k * sizeof( lpkPointOut );
		contactFields[k] = ( Field ){ (uint16_t)( p + offsetof( lpkPointOut, separation ) ), 1, 0 };
	}
	contactFields[4] = ( Field )FIELD( lpkContactOut, satSep, 1 );
}

static int FamilyOf( const lpIwRun* r )
{
	for ( int f = 0; f < 11; ++f )
	{
		if ( r->solve == solves[f] )
		{
			return f;
		}
	}
	for ( int f = 0; f < 4; ++f )
	{
		if ( r->joint && r->joint == jointKernels[f] )
		{
			return 13 + f;
		}
	}
	return r->solve == NULL && r->joint == NULL ? 11 : -1;
}

static void Set( int i, const void* data, size_t element, int count, bool rw, const Field* fields, int fieldCount )
{
	slots[i] = ( Slot ){ (void*)data, data ? element * (size_t)( count > 0 ? count : 0 ) : 0, rw, element, fields,
						 fieldCount };
}

// The dispatch's buffers, in binding order
static void Slots( const lpIWorld* w, int f, const lpkSolveArgs* a, const lpkCollideArgs* c, const lpkJointArgs* j )
{
	memset( slots, 0, sizeof( slots ) );
	if ( j )
	{
		Set( 0, j->params, sizeof( lpkJointParams ), 1, false, NULL, 0 );
		Set( 1, j->list, 4, (int)( j->start + j->count ), false, NULL, 0 );
		Set( 2, j->joints, sizeof( lpkJoint ), w->jointCount, true, jointFields, 1 );
		Set( 3, j->bodies, sizeof( lpkBodyState ), w->count, true, stateFields, 2 );
		Set( 4, j->masses, sizeof( lpkBodyMass ), w->count, false, NULL, 0 );
		Set( 5, j->poses, sizeof( lpkPose ), w->count, false, NULL, 0 );
		Set( 6, j->copies, sizeof( lpkBodyState ), w->count, false, NULL, 0 );
		Set( 7, j->gathers, sizeof( lpkGather ), w->rowCount + w->jointRows, true, gatherFields, 1 );
		return;
	}
	if ( a )
	{
		int listed = a->list ? (int)( a->start + a->count ) : 0;
		Set( 0, a->params, sizeof( lpkSolveParams ), 1, false, NULL, 0 );
		Set( 1, a->list, 4, listed, false, NULL, 0 );
		Set( 2, a->manifolds, sizeof( lpkManifold ), w->rowCount, true, manifoldFields, 3 * LPK_MANIFOLD_POINTS + 4 );
		Set( 3, a->bodies, sizeof( lpkBodyState ), w->count, true, stateFields, 2 );
		Set( 4, a->masses, sizeof( lpkBodyMass ), w->count, true, massFields, 2 );
		Set( 5, a->rotations, sizeof( lpkQ4 ), w->count, false, NULL, 0 );
		Set( 6, a->copies, sizeof( lpkBodyState ), w->count, true, stateFields, 2 );
		Set( 7, a->gathers, sizeof( lpkGather ), w->rowCount + w->jointRows, true, gatherFields, 1 ); // joints' last
		Set( 8, a->hubs, sizeof( lpkHub ), w->itemCapacity, false, NULL, 0 );
		Set( 9, a->entries, 4, w->itemCapacity, false, NULL, 0 );
		Set( 10, a->pushes, sizeof( lpkBodyPush ), w->count, false, pushFields, 1 );
		return;
	}
	bool sweep = f == 12;
	Set( 0, c->shapes, sizeof( lpkShape ), w->colliders, false, NULL, 0 );
	Set( 1, c->poses, sizeof( lpkPose ), w->colliders, false, poseFields, 1 );
	Set( 2, c->pairs, sizeof( lpkPairIn ), w->pairCount, false, NULL, 0 );
	Set( 3, c->list, 4, (int)( c->start + c->count ), false, NULL, 0 );
	Set( 4, c->contacts, sizeof( lpkContactOut ), w->pairCount, true, NULL, 0 );
	Set( 5, c->prev, sizeof( lpkContactOut ), w->lastCount, false, contactFields, 5 );
	Set( 6, c->vertices, sizeof( lpkHullVertex ), w->hullVertexCount, false, NULL, 0 );
	Set( 7, c->faces, sizeof( lpkHullFace ), w->hullFaceCount, false, NULL, 0 );
	Set( 8, c->edges, 4, w->hullEdgeCount, false, NULL, 0 );
	Set( 9, c->sweeps, sizeof( lpkSweepItem ), sweep ? (int)c->count : 0, true, rawQ1 ? rawSweep : sweepFields,
		 rawQ1 ? 1 : 2 );
	Set( 10, c->patches, sizeof( lpkHullFace ), w->patchCount, false, NULL, 0 );
}

static void Open( Gpu* g, VkInstance inst, VkPhysicalDevice phys )
{
	vku_open_gpu( inst, phys, &g->g );
	VkDescriptorSetLayoutBinding b[SLOTS + 1];
	for ( int i = 0; i <= SLOTS; ++i )
	{
		b[i] = ( VkDescriptorSetLayoutBinding ){ i < SLOTS ? (uint32_t)i : 15u, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
												 VK_SHADER_STAGE_COMPUTE_BIT, NULL };
	}
	VkDescriptorSetLayoutCreateInfo dci = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, NULL, 0, SLOTS + 1, b };
	VK_CHECK( vkCreateDescriptorSetLayout( g->g.device, &dci, NULL, &g->dsl ) );
	VkPushConstantRange pcr = { VK_SHADER_STAGE_COMPUTE_BIT, 0, 16 };
	VkPipelineLayoutCreateInfo lci = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, NULL, 0, 1, &g->dsl, 1, &pcr };
	VK_CHECK( vkCreatePipelineLayout( g->g.device, &lci, NULL, &g->layout ) );
	for ( int f = 0; f < FAMILIES; ++f )
	{
		char path[512];
		snprintf( path, sizeof( path ), "%s/%s.spv", spvDir, spvs[f] );
		g->pipe[f] = vku_pipeline( &g->g, g->layout, path, "main" );
		if ( g->pipe[f] == VK_NULL_HANDLE )
		{
			fprintf( stderr, "no pipeline from %s\n", path );
			exit( 1 );
		}
	}
	VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, SLOTS + 1 };
	VkDescriptorPoolCreateInfo pci = { VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, NULL, 0, 1, 1, &ps };
	VK_CHECK( vkCreateDescriptorPool( g->g.device, &pci, NULL, &g->pool ) );
	VkDescriptorSetAllocateInfo ai = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, NULL, g->pool, 1, &g->dsl };
	VK_CHECK( vkAllocateDescriptorSets( g->g.device, &ai, &g->set ) );
}

static void Close( Gpu* g )
{
	vkDestroyDescriptorPool( g->g.device, g->pool, NULL );
	for ( int i = 0; i <= SLOTS; ++i )
	{
		g->buf[i].buffer ? vku_free( &g->g, &g->buf[i] ) : (void)0;
	}
	for ( int f = 0; f < FAMILIES; ++f )
	{
		vkDestroyPipeline( g->g.device, g->pipe[f], NULL );
	}
	vkDestroyPipelineLayout( g->g.device, g->layout, NULL );
	vkDestroyDescriptorSetLayout( g->g.device, g->dsl, NULL );
	vku_close_gpu( &g->g );
}

// One dispatch on a GPU over the bytes in, start and count as the CPU's; the writable buffers read back into out.
// Returns its saturations
static uint32_t RunGpu( Gpu* g, int f, void* const* in, void** out, uint32_t start, uint32_t count )
{
	VkDescriptorBufferInfo bi[SLOTS + 1];
	VkWriteDescriptorSet wr[SLOTS + 1];
	for ( int i = 0; i <= SLOTS; ++i )
	{
		size_t size = i < SLOTS ? slots[i].size : 16, need = size < 16 ? 16 : size;
		if ( g->buf[i].size < need )
		{
			g->buf[i].buffer ? vku_free( &g->g, &g->buf[i] ) : (void)0;
			g->buf[i] = vku_buffer( &g->g, need + need / 2, true );
		}
		memset( g->buf[i].mapped, 0, need );
		i < SLOTS && size ? (void)memcpy( g->buf[i].mapped, in[i], size ) : (void)0;
		bi[i] = ( VkDescriptorBufferInfo ){ g->buf[i].buffer, 0, VK_WHOLE_SIZE };
		wr[i] = ( VkWriteDescriptorSet ){ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
		wr[i].dstSet = g->set, wr[i].dstBinding = i < SLOTS ? (uint32_t)i : 15u, wr[i].descriptorCount = 1;
		wr[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, wr[i].pBufferInfo = &bi[i];
	}
	vkUpdateDescriptorSets( g->g.device, SLOTS + 1, wr, 0, NULL );
	VkCommandBuffer cb = vku_begin( &g->g );
	vkCmdBindPipeline( cb, VK_PIPELINE_BIND_POINT_COMPUTE, g->pipe[f] );
	vkCmdBindDescriptorSets( cb, VK_PIPELINE_BIND_POINT_COMPUTE, g->layout, 0, 1, &g->set, 0, NULL );
	uint32_t push[4] = { start, count, 0, 0 };
	vkCmdPushConstants( cb, g->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof( push ), push );
	vkCmdDispatch( cb, ( count + 63 ) / 64, 1, 1 );
	vku_submit_wait( &g->g, cb );
	for ( int i = 0; i < SLOTS; ++i )
	{
		slots[i].rw && slots[i].size ? (void)memcpy( out[i], g->buf[i].mapped, slots[i].size ) : (void)0;
	}
	return ( (const uint32_t*)g->buf[SLOTS].mapped )[0];
}

// Each GPU against the CPU's result (want, its saturations sat), the inputs in. Returns the GPUs that differ
static int Compare( const lpIWorld* w, int f, void* const* in, void* const* want, uint32_t sat, uint32_t start,
					uint32_t count, const char* what )
{
	static void* got[SLOTS];
	static size_t gotSize[SLOTS];
	int bad = 0;
	for ( int i = 0; i < SLOTS; ++i )
	{
		if ( slots[i].size > gotSize[i] )
		{
			got[i] = realloc( got[i], slots[i].size ), gotSize[i] = slots[i].size;
		}
	}
	for ( int k = 0; k < gpuCount; ++k )
	{
		uint32_t gs = RunGpu( gpus + k, f, in, got, start, count );
		int slot = -1;
		size_t word = 0;
		for ( int i = 0; i < SLOTS && slot < 0; ++i )
		{
			for ( size_t j = 0; slots[i].rw && j < slots[i].size / 4 && slot < 0; ++j )
			{
				slot = ( (const uint32_t*)got[i] )[j] != ( (const uint32_t*)want[i] )[j] ? i : -1, word = j;
			}
		}
		if ( slot >= 0 || gs != sat )
		{
			printf( "  DIFFERS: %s %s, tick %d, GPU %s: %s (start %u, count %u)", what, names[f], w->tick,
					gpus[k].g.props.deviceName, slot < 0 ? "saturations" : "buffer", start, count );
			slot >= 0 ? printf( " binding %d word %zu: CPU %08x GPU %08x", slot, word,
								( (const uint32_t*)want[slot] )[word], ( (const uint32_t*)got[slot] )[word] )
					  : printf( " CPU %u GPU %u", sat, gs );
			printf( gpus[k].select64 ? " (excused: known-bad driver: select64)\n" : "\n" );
			bad += !gpus[k].select64;
		}
	}
	return bad;
}

// The CPU's kernel on the buffers b (in binding order) in place of the world's. Returns its saturations
static uint32_t RunCpu( int f, const lpIwRun* r, const lpkCollideArgs* c, uint32_t count, void* const* b )
{
	if ( r && r->joint )
	{
		lpkJointArgs a = *r->jointArgs;
		a.params = b[0], a.list = b[1], a.joints = b[2], a.bodies = b[3], a.masses = b[4], a.poses = b[5];
		a.copies = b[6], a.gathers = b[7];
		return r->joint( &a, 0, count );
	}
	if ( r && r->solve )
	{
		lpkSolveArgs a = *r->solveArgs;
		a.params = b[0], a.list = a.list ? b[1] : NULL, a.manifolds = b[2], a.bodies = b[3], a.masses = b[4];
		a.rotations = b[5], a.copies = b[6], a.gathers = b[7], a.hubs = b[8], a.entries = b[9], a.pushes = b[10];
		return r->solve( &a, 0, count );
	}
	lpkCollideArgs a = r ? *r->collideArgs : *c;
	a.shapes = b[0], a.poses = b[1], a.pairs = b[2], a.list = b[3], a.contacts = b[4], a.prev = b[5];
	a.vertices = b[6], a.faces = b[7], a.edges = b[8], a.sweeps = b[9], a.patches = b[10];
	return f == 12 ? lpkSweep( &a, 0, count ) : lpkCollide( &a, 0, count );
}

static void Digest( int k, void* const* b, uint32_t sat )
{
	for ( int i = 0; i < SLOTS; ++i )
	{
		for ( size_t j = 0; slots[i].rw && j < slots[i].size / 4; ++j )
		{
			digest[k] = lpMix64( digest[k] ^ ( (const uint32_t*)b[i] )[j] );
		}
	}
	digest[k] = lpMix64( digest[k] ^ sat );
}

// A value word inside its contract. An int32 (0 taken as a draw's top 20 bits) times 2 to 2^12, or a quarter of the
// time the largest, within +-(2^30 - 1): lpkMas' operands (test/icore/prove.c:47). The integrations and the store
// take the whole int32: their values meet one product (lpkMul, lpnum.h:116) or two with unit tangents (contact.c:816)
// at a time, below 2^62. A position (wide 1) moved by up to 2^23 m: below ProvePosDelta's 2^29 m (prove.c:169;
// lpkDeltaAt wraps, narrow.c:74). A gathered share (2) within +-(2^47 - 1): lpkFloorTerm's clamp (contact.c:218, in
// lpkShare). A quaternion (3) lpkQuatNormalize of four draws below 2^30: its contract, below sqrt 2 (prove.c:155)
static void Mutate( char* at, int j, int wide )
{
	uint32_t draw = lpRandom_Next( &rng ), more = lpRandom_Next( &rng );
	if ( wide == 3 )
	{
		lpkQ4 q = lpkQ4Make( (int32_t)draw >> 1, (int32_t)more >> 1, 0, 0 );
		q.z = (int32_t)lpRandom_Next( &rng ) >> 1;
		q.s = (int32_t)lpRandom_Next( &rng ) >> 1;
		q = lpkQuatNormalize( q );
		memcpy( at, &q, sizeof( q ) );
		return;
	}
	if ( rawQ1 && !wide ) // --raw-q1: a raw word (the sweep's dp and q1 as words: q1 out of contract)
	{
		memcpy( at + 4 * j, &draw, 4 );
		return;
	}
	int32_t x = 0;
	int64_t p = 0;
	memcpy( wide ? (void*)&p : (void*)&x, at + ( wide ? 8 : 4 ) * j, wide ? 8 : 4 );
	int64_t y = (int64_t)( x != 0 ? x : (int32_t)more >> 12 ) * ( (int64_t)1 << ( 1 + draw % 12u ) );
	const int64_t share = ( (int64_t)1 << 47 ) - 1;
	x = y > most ? most : y < -most ? -most : (int32_t)y;
	x = ( draw >> 8 ) % 4u == 0u ? ( more & 1u ? most : -most ) : x;
	p = (int64_t)( (uint64_t)p + ( (uint64_t)(int64_t)(int32_t)more << ( wide == 1 ? 24 : LPK_GATHER_BITS ) ) );
	p = wide == 2 ? ( p > share ? share : p < -share ? -share : p ) : p;
	memcpy( at + ( wide ? 8 : 4 ) * j, wide ? (void*)&p : (void*)&x, wide ? 8 : 4 );
}

// The wild pass on this dispatch: the inputs with value fields drawn, the CPU's kernel and each GPU on the same bytes
static void Wild( const lpIWorld* w, int f, const lpIwRun* r, const lpkCollideArgs* c, uint32_t start, uint32_t count )
{
	static void *in[SLOTS], *cpu[SLOTS];
	static size_t size[SLOTS];
	most = f == 1 || f == 2 || f == 8 ? INT32_MAX : ( 1 << 30 ) - 1;
	for ( int i = 0; i < SLOTS; ++i )
	{
		if ( slots[i].size > size[i] )
		{
			in[i] = realloc( in[i], slots[i].size ), cpu[i] = realloc( cpu[i], slots[i].size ), size[i] = slots[i].size;
		}
		slots[i].size ? (void)memcpy( in[i], copy[i], slots[i].size ) : (void)0;
		for ( size_t e = 0; slots[i].fields && e < slots[i].size / slots[i].element; ++e )
		{
			uint32_t pick = lpRandom_Next( &rng ); // a quarter of the elements
			for ( int k = 0; k < slots[i].fieldCount && pick % 4u == 0u; ++k )
			{
				for ( int j = 0; j < slots[i].fields[k].words; ++j ) // a value scaled by 2 to 2^12, or moved
				{
					Mutate( (char*)in[i] + e * slots[i].element + slots[i].fields[k].at, j, slots[i].fields[k].wide );
				}
			}
		}
		slots[i].size ? (void)memcpy( cpu[i], in[i], slots[i].size ) : (void)0;
	}
	uint32_t sat = RunCpu( f, r, c, count, cpu );
	int bad = Compare( w, f, in, cpu, sat, start, count, "wild" );
	Digest( 1, cpu, sat );
	fam[f].wild += 1, fam[f].wildSaturating += sat > 0, fam[f].wildSaturations += sat, fam[f].failures += bad;
	failures += bad;
}

static void Note( int f, const char* feature )
{
	if ( !strstr( fam[f].features, feature ) && strlen( fam[f].features ) + strlen( feature ) + 2 < 96 )
	{
		strcat( strcat( fam[f].features, fam[f].features[0] ? ", " : "" ), feature );
	}
}

// What a tick holds, for the first pass's choice and the table
static void Survey( const lpIWorld* w, int f, const lpkCollideArgs* c, Tick* t )
{
	t->rows = w->rowCount > t->rows ? w->rowCount : t->rows, t->pairs = w->pairCount;
	t->patches = w->patchCount;
	for ( int k = 0; f == 11 && k < w->pairCount; ++k )
	{
		t->recycled += (int)w->contacts[k].recycled;
	}
	for ( int k = 0; f == 12 && k < (int)c->count; ++k )
	{
		t->toi += c->sweeps[k].fraction < ( 1 << 30 );
	}
	for ( int k = 0; f == 3 && k < w->rowCount; ++k )
	{
		t->split += w->rows[k].split != 0u, t->deferred += w->hubSide[k] != 0;
	}
}

static void Hook( const lpIWorld* w, const void* run, const lpkCollideArgs* sweep, bool after )
{
	const lpIwRun* r = (const lpIwRun*)run;
	const lpkCollideArgs* c = sweep ? sweep : ( r ? r->collideArgs : NULL );
	int f = r ? FamilyOf( r ) : 12;
	uint32_t count = r ? r->count : c->count;
	uint32_t start = r && r->solve ? r->solveArgs->start : r && r->joint ? r->jointArgs->start : c->start;
	Tick* t = ticks + ( w->tick < TICKS ? w->tick : TICKS - 1 );
	if ( count == 0 || f < 0 )
	{
		return;
	}
	if ( pass == 0 ) // the first pass: what each tick holds
	{
		after ? Survey( w, f, c, t ) : (void)0;
		return;
	}
	bool chosen = false;
	for ( int k = 0; k < pickCount; ++k )
	{
		chosen = chosen || picked[k] == w->tick;
	}
	if ( !chosen )
	{
		return;
	}
	Slots( w, f, r && r->solve ? r->solveArgs : NULL, c, r && r->joint ? r->jointArgs : NULL );
	if ( !after )
	{
		for ( int i = 0; i < SLOTS; ++i )
		{
			if ( slots[i].size > copySize[i] )
			{
				copy[i] = realloc( copy[i], slots[i].size ), copySize[i] = slots[i].size;
			}
			slots[i].size ? (void)memcpy( copy[i], slots[i].data, slots[i].size ) : (void)0;
		}
		satBefore = w->stats.saturations;
		return;
	}
	uint32_t sat = w->stats.saturations - satBefore;
	void* want[SLOTS];
	for ( int i = 0; i < SLOTS; ++i )
	{
		want[i] = slots[i].data;
	}
	int bad = Compare( w, f, copy, want, sat, start, count, "real" );
	Digest( 0, want, sat );
	fam[f].dispatches += 1, fam[f].items += (int)count, fam[f].saturations += sat, fam[f].failures += bad;
	failures += bad;
	f == 11 && t->recycled ? Note( f, "recycled" ) : (void)0;
	f == 11 && t->patches ? Note( f, "ghost patches" ) : (void)0;
	f == 12 && t->toi ? Note( f, "times of impact" ) : (void)0;
	f == 3 && t->split ? Note( f, "split rows" ) : (void)0;
	( f == 9 || f == 10 ) && t->deferred ? Note( f, "deferred rows" ) : (void)0;
	sat ? Note( f, "saturating" ) : (void)0;
	fam[f].wild < wildBudget && ( !rawQ1 || f == 12 ) ? Wild( w, f, r, c, start, count ) : (void)0;
}

static void RockPile( int ticksRun ) // iscene's fourth scene: pile200 of rocks, seed 1
{
	static lpIcHull rocks[200];
	lpIwDef d = lpIw_DefaultDef();
	lpIcTwin* t = lpIcTwin_Create( false, &d );
	lpIcPile200( t, 1, NULL, rocks );
	for ( int k = 0; k < ticksRun; ++k )
	{
		lpIcTwin_Step( t );
	}
	lpIcTwin_Destroy( t );
}

static void Joints( int ticksRun ) // iscene's fifth scene (bench/iscene.c): every joint type, a hub of 20 welds
{
	(void)ticksRun, lpIScene_Run( 4, NULL );
}

static void Car( int ticksRun ) // iscene's sixth (bench/iscene.c): four wheels launched, turned and braked
{
	(void)ticksRun, lpIScene_Run( 5, NULL );
}

static void Board( int ticksRun ) // row 8 (TestIworldBoard): the right tyres over a 10 kg board, a dynamic ground
{
	lpIwDef def = lpIw_DefaultDef();
	lpIWorld* w = lpIw_Create( &def );
	lpIwBodyDef g = lpIcBox( 100, 0.5, 100, 0, -0.5, 0, 0 ), b = lpIcBox( 0.25, 0.012, 0.7, 0.78, 0.012, 1.35, 600 );
	lpIwBodyDef c = lpIcBox( 0.85, 0.3, 2.1, 0, 1.05, 0, 415 );
	lpIw_AddBody( w, &g ), lpIw_AddBody( w, &b ), lpIw_AddBody( w, &c );
	for ( int k = 0; k < 4 + 4 * ticksRun; ++k ) // the wheels (0, 1 the rear, driven), then each tick's
	{
		lpIwWheelDef d = { .chassis = 2, .mount = { k & 1 ? 0.78 : -0.78, -0.3, k & 2 ? 1.35 : -1.35 }, .radius = 0.36,
						   .width = 0.24, .restLength = 0.5, .maxLength = 0.5, .stiffness = 34371, .damping = 3907,
						   .grip = 1.2, .slidingGrip = 0.8, .driveForce = k & 2 ? 0 : 5000, .maxSpeed = 30 };
		lpIwWheelTick t = { .frame = { 0, 0, 0, 1 }, .supply = 1, .throttle = 1 };
		k < 4 ? (void)lpIw_AddWheel( w, &d ) : lpIw_CastWheel( w, k % 4, ( lpIwFilter ){ ~0ull, ~0ull }, &t );
		k < 4 ? (void)0 : ( lpIw_SetWheel( w, k % 4, &t ), k % 4 == 3 ? lpIw_Step( w ) : (void)0 );
	}
	lpIw_Destroy( w );
}

// The first pass picks the ticks, the second compares them
static void Scene( const char* name, void ( *run )( int ), int ticksRun )
{
	memset( ticks, 0, sizeof( ticks ) );
	memset( fam, 0, sizeof( fam ) );
	lpRandom_Seed( &rng, 1u, 0u );
	pass = 0;
	run( ticksRun );
	int first = -1, peak = 0, toi = -1, last = 0;
	for ( int k = 0; k < ticksRun; ++k )
	{
		first = first < 0 && ticks[k].rows > 0 ? k : first;
		last = ticks[k].rows > 0 ? k : last;
		peak = ticks[k].rows > ticks[peak].rows ? k : peak;
		toi = toi < 0 && ticks[k].toi > 0 ? k : toi;
	}
	int want[PICKS] = { first, peak, toi, last, -1, -1, -1, -1 };
	for ( int k = 0; k < ticksRun; ++k ) // a feature none of the picks holds: its first tick
	{
		bool has[4] = { false, false, false, false };
		for ( int p = 0; p < 4; ++p )
		{
			const Tick* t = want[p] >= 0 ? ticks + want[p] : NULL;
			has[0] |= t && t->split, has[1] |= t && t->deferred, has[2] |= t && t->recycled, has[3] |= t && t->patches;
		}
		const Tick* t = ticks + k;
		int need = !has[0] && t->split ? 4 : !has[1] && t->deferred ? 5 : !has[2] && t->recycled ? 6 : -1;
		need = need < 0 && !has[3] && t->patches ? 7 : need;
		want[need >= 0 && want[need] < 0 ? need : 0] = need >= 0 && want[need] < 0 ? k : want[0];
	}
	for ( int p = 0; fixedTicks != NULL && p < PICKS; ++p )
	{
		want[p] = fixedTicks[p];
	}
	pickCount = 0;
	for ( int p = 0; p < PICKS; ++p )
	{
		bool again = false;
		for ( int q = 0; q < pickCount; ++q )
		{
			again = again || picked[q] == want[p];
		}
		want[p] >= 0 && !again ? picked[pickCount++] = want[p] : 0;
	}
	printf( "%s, %d ticks; compared ticks", name, ticksRun );
	for ( int p = 0; p < pickCount; ++p )
	{
		const Tick* t = ticks + picked[p];
		printf( " %d (rows %d, pairs %d, toi %d, recycled %d, patches %d, split %d, deferred %d)", picked[p], t->rows,
				t->pairs, t->toi, t->recycled, t->patches, t->split, t->deferred );
	}
	printf( "\n" );
	pass = 1, digest[0] = digest[1] = 0;
	run( ticksRun );
	printf( "  digests of the compared dispatches: real %016llx, wild %016llx\n", (unsigned long long)digest[0],
			(unsigned long long)digest[1] );
	printf( "  %-12s %10s %10s %11s %6s %13s  %s\n", "family", "dispatches", "items", "saturations", "wild",
			"wild sat.", "features" );
	for ( int f = 0; f < FAMILIES; ++f )
	{
		printf( "  %-12s %10d %10d %11u %6d %6d (%5u)  %s%s\n", names[f], fam[f].dispatches, fam[f].items,
				fam[f].saturations, fam[f].wild, fam[f].wildSaturating, fam[f].wildSaturations, fam[f].features,
				fam[f].failures ? " DIFFERS" : "" );
	}
}

int main( int argc, char** argv )
{
	for ( int i = 1; i < argc; ++i )
	{
		bool value = i + 1 < argc;
		spvDir = value && strcmp( argv[i], "--spv" ) == 0 ? argv[i + 1] : spvDir;
		wildBudget = value && strcmp( argv[i], "--wild" ) == 0 ? atoi( argv[i + 1] ) : wildBudget;
		rawQ1 = rawQ1 || strcmp( argv[i], "--raw-q1" ) == 0;
	}
	MakeFields();
	VkInstance inst = vku_create_instance();
	VkPhysicalDevice phys[4];
	gpuCount = vku_list_gpus( inst, phys, 4 );
	double start = vku_now_ms();
	for ( int k = 0; k < gpuCount; ++k )
	{
		Open( gpus + k, inst, phys[k] );
		printf( "GPU %d: %s (%s, driver %u.%u)\n", k, gpus[k].g.props.deviceName, gpus[k].g.vendor,
				VK_API_VERSION_MAJOR( gpus[k].g.props.driverVersion ),
				VK_API_VERSION_MINOR( gpus[k].g.props.driverVersion ) );
		gpus[k].select64 = lpSelect64_KnownBad( &gpus[k].g, argv[0] );
	}
	lpIw_labHook = Hook;
	Scene( "the rock pile (pile200 of rocks, seed 1)", RockPile, 300 );
	Family rock[FAMILIES];
	memcpy( rock, fam, sizeof( fam ) );
	Scene( "the deck on rubble (test_ihub.c's HubDeck)", DeckTicks, 240 );
	Family deck[FAMILIES];
	memcpy( deck, fam, sizeof( fam ) );
	Scene( "the joints (iscene's fifth)", Joints, 240 );
	Family joints[FAMILIES], board[FAMILIES];
	memcpy( joints, fam, sizeof( fam ) );
	Scene( "the board under the tyres (row 8)", Board, 90 );
	memcpy( board, fam, sizeof( fam ) );
	fixedTicks = carTicks;
	Scene( "the car (iscene's sixth)", Car, 240 );
	fixedTicks = NULL;
	lpIw_labHook = NULL;
	int unchecked = 0;
	for ( int f = 0; f < FAMILIES; ++f )
	{
		bool none = rock[f].dispatches + deck[f].dispatches + joints[f].dispatches + board[f].dispatches +
						fam[f].dispatches == 0;
		unchecked += none;
		none ? printf( "NOT CHECKED: %s (no non-empty dispatch compared)\n", names[f] ) : 0;
		rock[f].wildSaturating + deck[f].wildSaturating + joints[f].wildSaturating + board[f].wildSaturating +
					fam[f].wildSaturating == 0
			? printf( "no saturating dispatch: %s\n", names[f] )
			: 0;
	}
	for ( int k = 0; k < gpuCount; ++k )
	{
		Close( gpus + k );
	}
	printf( "%s (%d GPUs, %.0f s)\n", gpuCount == 0 ? "FAIL: no GPU ran" : failures ? "FAIL: a GPU differs"
										: unchecked ? "FAIL: a family unchecked" : "PASS: every GPU equals the twin",
			gpuCount, ( vku_now_ms() - start ) / 1000.0 );
	return gpuCount == 0 || failures || unchecked ? 1 : 0;
}
