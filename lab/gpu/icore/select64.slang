// select64.slang: the select64 probe's kernel (select64.c): each thread selects the census's 64-bit constants
// (contact.h:211's clamp ends, lpnum.h:390's 2^62) against its input x, 3 results a thread
RWStructuredBuffer<int64_t> items;
static const int64_t ends[3] = { 140737488355327, -140737488355327, 4611686018427387904 };
[shader("compute")] [numthreads(64, 1, 1)]
void main( uint3 id : SV_DispatchThreadID )
{
	int64_t x = (int64_t)( id.x % 5u ) - 1; // a select taken where x > k
	[ForceUnroll] for ( int k = 0; k < 3; ++k )
	{
		items[3 * id.x + k] = x > k ? ends[k] : x;
	}
}
