// select64.c: the select64 probe (select64.h), select64.spv beside the executable
#include "select64.h"
#include <string.h>

bool lpSelect64_KnownBad( VkGpu* g, const char* exe )
{
	const int64_t ends[3] = { 0x00007fffffffffffll, -0x00007fffffffffffll, 0x4000000000000000ll };
	char spv[1024];
	const char *a = strrchr( exe, '/' ), *b = strrchr( exe, '\\' ), *end = a > b ? a : b;
	snprintf( spv, sizeof( spv ), "%.*sselect64.spv", end ? (int)( end - exe + 1 ) : 0, exe );
	VkDescriptorSetLayoutBinding lb = { 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, NULL };
	VkDescriptorSetLayoutCreateInfo dci = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, NULL, 0, 1, &lb };
	VkDescriptorSetLayout dsl;
	VK_CHECK( vkCreateDescriptorSetLayout( g->device, &dci, NULL, &dsl ) );
	VkPipelineLayoutCreateInfo lci = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, NULL, 0, 1, &dsl, 0, NULL };
	VkPipelineLayout layout;
	VK_CHECK( vkCreatePipelineLayout( g->device, &lci, NULL, &layout ) );
	VkPipeline pipe = vku_pipeline( g, layout, spv, "main" );
	if ( pipe == VK_NULL_HANDLE )
	{
		printf( "  select64 probe: no %s, not run (nothing excused)\n", spv );
		return false;
	}
	VkBuf buf = vku_buffer( g, 3 * 64 * sizeof( int64_t ), true );
	VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1 };
	VkDescriptorPoolCreateInfo pci = { VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, NULL, 0, 1, 1, &ps };
	VkDescriptorPool pool;
	VK_CHECK( vkCreateDescriptorPool( g->device, &pci, NULL, &pool ) );
	VkDescriptorSetAllocateInfo ai = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, NULL, pool, 1, &dsl };
	VkDescriptorSet set;
	VK_CHECK( vkAllocateDescriptorSets( g->device, &ai, &set ) );
	VkDescriptorBufferInfo bi = { buf.buffer, 0, VK_WHOLE_SIZE };
	VkWriteDescriptorSet w = { VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, NULL, set, 0, 0, 1,
							   VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, NULL, &bi, NULL };
	vkUpdateDescriptorSets( g->device, 1, &w, 0, NULL );
	VkCommandBuffer cb = vku_begin( g );
	vkCmdBindPipeline( cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipe );
	vkCmdBindDescriptorSets( cb, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0, 1, &set, 0, NULL );
	vkCmdDispatch( cb, 1, 1, 1 );
	vku_submit_wait( g, cb );
	int wrong = 0;
	for ( int i = 0; i < 3 * 64; ++i )
	{
		int64_t x = i / 3 % 5 - 1;
		wrong += ( (const int64_t*)buf.mapped )[i] != ( x > i % 3 ? ends[i % 3] : x );
	}
	wrong ? printf( "  known-bad driver: select64 (%d of 192 selects wrong)\n", wrong ) : 0;
	return wrong > 0;
}
