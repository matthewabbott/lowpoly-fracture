// rows.c: the integer core's contact push (src/icore/contact.c) on every Vulkan GPU and on its C twin, compared word
// for word (milestone 12's step 1 gate: one real contact row compiled by Slang, run on the 780 Ti and the twin,
// bit-equal). The rows are check/icrows.h's, tame (no saturation) and wild (saturating); each GPU runs the same colours
// and substeps as the twin, one dispatch a colour, and its bodies, manifolds and saturation count must equal the
// twin's. The kernel is tools/kernels.py's SPIR-V (build/kernels/lpkPushContacts.spv).
//
//   icore_rows [--spv build/kernels/lpkPushContacts.spv]
#include "icrows.h"
#include "vk_util.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct Push
{
	uint32_t start, count, aux, pad;
} Push;

// The same colours and substeps on a GPU; the result is read back into rows
static uint32_t RunGpu( VkGpu* g, const char* spv, lpIcRows* rows, int substeps, double* msPerSubstep )
{
	enum
	{
		BINDINGS = 5
	};
	uint32_t slots[BINDINGS] = { 0, 1, 2, 3, 15 };
	VkDescriptorSetLayoutBinding b[BINDINGS];
	for ( int i = 0; i < BINDINGS; ++i )
	{
		b[i] = ( VkDescriptorSetLayoutBinding ){ slots[i], VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
												 NULL };
	}
	VkDescriptorSetLayoutCreateInfo dci = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO };
	dci.bindingCount = BINDINGS;
	dci.pBindings = b;
	VkDescriptorSetLayout dsl;
	VK_CHECK( vkCreateDescriptorSetLayout( g->device, &dci, NULL, &dsl ) );
	VkPushConstantRange pcr = { VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof( Push ) };
	VkPipelineLayoutCreateInfo lci = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO };
	lci.setLayoutCount = 1;
	lci.pSetLayouts = &dsl;
	lci.pushConstantRangeCount = 1;
	lci.pPushConstantRanges = &pcr;
	VkPipelineLayout layout;
	VK_CHECK( vkCreatePipelineLayout( g->device, &lci, NULL, &layout ) );
	VkPipeline pipe = vku_pipeline( g, layout, spv, "main" );
	if ( pipe == VK_NULL_HANDLE )
	{
		fprintf( stderr, "no pipeline from %s\n", spv );
		exit( 1 );
	}

	size_t sizes[BINDINGS] = { sizeof( lpkSolveParams ), (size_t)rows->manifoldCount * sizeof( uint32_t ),
							   (size_t)rows->manifoldCount * sizeof( lpkManifold ),
							   (size_t)rows->bodyCount * sizeof( lpkBodyState ), 16 };
	const void* data[BINDINGS] = { &rows->params, rows->list, rows->manifolds, rows->bodies, NULL };
	VkBuf buf[BINDINGS];
	for ( int i = 0; i < BINDINGS; ++i )
	{
		buf[i] = vku_buffer( g, sizes[i], true );
		if ( data[i] != NULL )
		{
			memcpy( buf[i].mapped, data[i], sizes[i] );
		}
		else
		{
			memset( buf[i].mapped, 0, sizes[i] );
		}
	}
	VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, BINDINGS };
	VkDescriptorPoolCreateInfo pci = { VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO };
	pci.maxSets = 1;
	pci.poolSizeCount = 1;
	pci.pPoolSizes = &ps;
	VkDescriptorPool pool;
	VK_CHECK( vkCreateDescriptorPool( g->device, &pci, NULL, &pool ) );
	VkDescriptorSetAllocateInfo ai = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO };
	ai.descriptorPool = pool;
	ai.descriptorSetCount = 1;
	ai.pSetLayouts = &dsl;
	VkDescriptorSet set;
	VK_CHECK( vkAllocateDescriptorSets( g->device, &ai, &set ) );
	VkDescriptorBufferInfo bi[BINDINGS];
	VkWriteDescriptorSet w[BINDINGS];
	for ( int i = 0; i < BINDINGS; ++i )
	{
		bi[i] = ( VkDescriptorBufferInfo ){ buf[i].buffer, 0, VK_WHOLE_SIZE };
		w[i] = ( VkWriteDescriptorSet ){ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET };
		w[i].dstSet = set;
		w[i].dstBinding = slots[i];
		w[i].descriptorCount = 1;
		w[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
		w[i].pBufferInfo = &bi[i];
	}
	vkUpdateDescriptorSets( g->device, BINDINGS, w, 0, NULL );

	// one submission a substep (short, under the 780 Ti's 2 s watchdog), a dispatch a colour, a barrier between
	double start = vku_now_ms();
	for ( int s = 0; s < substeps; ++s )
	{
		VkCommandBuffer cb = vku_begin( g );
		vkCmdBindPipeline( cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipe );
		vkCmdBindDescriptorSets( cb, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0, 1, &set, 0, NULL );
		for ( int c = 0; c < rows->colourCount; ++c )
		{
			Push p = { rows->colourStart[c], rows->colourStart[c + 1] - rows->colourStart[c], 0, 0 };
			vkCmdPushConstants( cb, layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof( p ), &p );
			vkCmdDispatch( cb, ( p.count + 63 ) / 64, 1, 1 );
			vku_barrier( cb );
		}
		vku_submit_wait( g, cb );
	}
	*msPerSubstep = ( vku_now_ms() - start ) / substeps;
	memcpy( rows->manifolds, buf[2].mapped, sizes[2] );
	memcpy( rows->bodies, buf[3].mapped, sizes[3] );
	uint32_t saturations = ( (const uint32_t*)buf[4].mapped )[0];

	vkDestroyDescriptorPool( g->device, pool, NULL );
	for ( int i = 0; i < BINDINGS; ++i )
	{
		vku_free( g, &buf[i] );
	}
	vkDestroyPipeline( g->device, pipe, NULL );
	vkDestroyPipelineLayout( g->device, layout, NULL );
	vkDestroyDescriptorSetLayout( g->device, dsl, NULL );
	return saturations;
}

int main( int argc, char** argv )
{
	const char* spv = argc == 3 && strcmp( argv[1], "--spv" ) == 0 ? argv[2] : "build/kernels/lpkPushContacts.spv";
	int bodies = 8192, colours = 16, substeps = 4;
	VkInstance inst = vku_create_instance();
	VkPhysicalDevice phys[8];
	int gpus = vku_list_gpus( inst, phys, 8 );
	int failures = 0, ran = 0;
	for ( int wild = 0; wild < 2; ++wild )
	{
		lpIcRows twin;
		lpIcRows_Make( &twin, 1, bodies, colours, wild == 1 );
		uint32_t twinSat = lpIcRows_Push( &twin, substeps, 1 );
		printf( "%s rows: %d bodies, %d manifolds in %d colours, %d substeps; twin hash %016llx, saturations %u\n",
				wild ? "wild" : "tame", bodies, twin.manifoldCount, colours, substeps,
				(unsigned long long)lpIcRows_Hash( &twin ), twinSat );
		for ( int k = 0; k < gpus; ++k )
		{
			VkGpu g;
			vku_open_gpu( inst, phys[k], &g );
			lpIcRows rows;
			lpIcRows_Make( &rows, 1, bodies, colours, wild == 1 );
			double ms = 0.0;
			uint32_t sat = RunGpu( &g, spv, &rows, substeps, &ms );
			bool same = sat == twinSat &&
						memcmp( rows.bodies, twin.bodies, (size_t)bodies * sizeof( lpkBodyState ) ) == 0 &&
						memcmp( rows.manifolds, twin.manifolds, (size_t)rows.manifoldCount * sizeof( lpkManifold ) ) == 0;
			printf( "  GPU %d %s (%s, driver %u.%u): hash %016llx, saturations %u, %.3f ms a substep: %s\n", k,
					g.props.deviceName, g.vendor, VK_API_VERSION_MAJOR( g.props.driverVersion ),
					VK_API_VERSION_MINOR( g.props.driverVersion ), (unsigned long long)lpIcRows_Hash( &rows ), sat, ms,
					same ? "bit-equal" : "DIFFERS" );
			failures += same ? 0 : 1;
			ran += 1;
			lpIcRows_Free( &rows );
			vku_close_gpu( &g );
		}
		lpIcRows_Free( &twin );
	}
	printf( ran == 0 ? "FAIL: no GPU ran\n" : failures ? "FAIL: %d runs differ\n" : "PASS: every GPU equals the twin\n",
			failures );
	return ran == 0 || failures ? 1 : 0;
}
