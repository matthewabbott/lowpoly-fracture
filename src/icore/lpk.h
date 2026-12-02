// SPDX-License-Identifier: MIT
// lpk.h: the kernel shim. A file under src/icore/ is C17 and Slang at once (docs/research/m12-integer-core.md §1):
// gcc, clang and MSVC build it as the CPU twin, slangc builds the same text to SPIR-V for Vulkan 1.2.
//
// The subset: int32_t, uint32_t, int64_t, uint64_t; structs of scalars and fixed arrays (LPK_STRUCT, LPK_ARRAY);
// functions (LPK_FN) that take and return values; buffers through LPK_ARGS and LPK_BUF; kernels as LPK_KERNEL over
// LPK_INDEX; constant loop bounds. Not allowed: a 64-bit multiply, a signed right shift, a division or a remainder
// outside the primitives below (lpkMulWide, lpkAsr32, lpkAsr64), array parameters, bool in a buffer struct, pointers,
// inout or out, mutable statics, goto, wave operations, any float, and the C types int, unsigned, long, short and char
// (the subset's widths are explicit). Signed overflow is a bug (UBSan finds it in the twin; Slang would wrap): a sum
// that may overflow goes through a helper that saturates (lpnum.h's lpkAddSat) or wraps on purpose (lpkAddWrap64).
//
// Compilers check the subset (§1, R8): src/icore/ builds with -Wconversion -Wsign-conversion -Werror (/W4 /WX on
// MSVC), and a C++ build (lpk_check.hpp, LPK_CHECK) maps the four types to classes that lack the forbidden operators.
// tools/kernels.py scans for what no compiler sees (float tokens, the C types above, intrinsics) and checks that the
// SPIR-V holds no float instruction.
//
// A kernel's buffers and its dispatch (C: a struct the caller fills; Slang: bindings and push constants):
//
//   LPK_ARGS_BEGIN( lpkFooArgs )          C: typedef struct lpkFooArgs { uint32_t start, count; ...
//   LPK_RO( lpkThing, things, 0 )         C: const lpkThing* things;   Slang: StructuredBuffer at binding 0
//   LPK_RW( lpkOther, others, 1 )         C: lpkOther* others;         Slang: RWStructuredBuffer at binding 1
//   LPK_ARGS_END( lpkFooArgs )
//
//   LPK_KERNEL( lpkFoo, lpkFooArgs )      C: uint32_t lpkFoo( const lpkFooArgs* args, uint32_t begin, uint32_t end )
//   {                                     runs indices [begin, end) of [0, count) and returns the saturations it
//       if ( LPK_INDEX >= LPK_COUNT )     counted; any split of the range gives the same bits (no lane crosses)
//           return;
//       lpkThing t = LPK_BUF( things )[LPK_START + LPK_INDEX];
//   }
//
//   LPK_FN lpkThing lpkLoad( LPK_ARGS_PARAM( lpkFooArgs ) uint32_t i )   a helper that reads buffers: C passes the
//       lpkLoad( LPK_ARGS_PASS i )                                     args on, Slang reads its globals
#ifndef LPK_H
#define LPK_H

#if defined( __SLANG__ )

#define LPK_FN static
#define LPK_STRUCT( name ) struct name
#define LPK_ARGS_BEGIN( name )
#define LPK_RO( type, name, slot ) [[vk::binding( slot, 0 )]] StructuredBuffer<type> name;
#define LPK_RW( type, name, slot ) [[vk::binding( slot, 0 )]] RWStructuredBuffer<type> name;
#define LPK_ARGS_END( name )
#define LPK_ARRAY( type, name, n ) type name[n]

// The dispatch: the kernel's index list starts at start, count indices; binding 15 counts saturations (atomics are
// the kernels' one exception: the count is never hashed)
struct lpkDispatch
{
	uint32_t start;
	uint32_t count;
	uint32_t aux;
	uint32_t pad;
};
[[vk::push_constant]] ConstantBuffer<lpkDispatch> lpkPush;
[[vk::binding( 15, 0 )]] RWStructuredBuffer<uint32_t> lpkCounters;

#define LPK_KERNEL( name, args )                                                                                      \
	[shader( "compute" )] [numthreads( 64, 1, 1 )] void name( uint3 lpkThread : SV_DispatchThreadID )
#define LPK_INDEX ( lpkThread.x )
#define LPK_START ( lpkPush.start )
#define LPK_COUNT ( lpkPush.count )
#define LPK_BUF( name ) name
#define LPK_ARGS_PARAM( args )
#define LPK_ARGS_PASS
#define LPK_SATURATED() InterlockedAdd( lpkCounters[0], 1u )

#else

#if defined( LPK_CHECK )
#include "lpk_check.hpp" // the four types as classes, and the primitives on them
#else
#include <stdbool.h>
#include <stdint.h>
#endif

#if defined( _MSC_VER )
#define LPK_THREAD_LOCAL __declspec( thread )
#else
#define LPK_THREAD_LOCAL _Thread_local
#endif

#define LPK_FN static inline
#define LPK_STRUCT( name )                                                                                            \
	typedef struct name name;                                                                                         \
	struct name
#define LPK_ARGS_BEGIN( name )                                                                                        \
	typedef struct name name;                                                                                         \
	struct name                                                                                                       \
	{                                                                                                                 \
		uint32_t start;                                                                                               \
		uint32_t count;
#if defined( LPK_CHECK )
#define LPK_RO( type, name, slot ) lpkc::Ptr<const type> name;
#define LPK_RW( type, name, slot ) lpkc::Ptr<type> name;
#define LPK_ARRAY( type, name, n ) lpkc::Array<type, n> name
#else
#define LPK_RO( type, name, slot ) const type* name;
#define LPK_RW( type, name, slot ) type* name;
#define LPK_ARRAY( type, name, n ) type name[n]
#endif
#define LPK_ARGS_END( name )                                                                                          \
	}                                                                                                                 \
	;

// The twin counts saturations per thread: a kernel's runner zeroes the count, runs its range and returns it
#if defined( LPK_CHECK )
extern uint32_t lpk_saturations;
#else
extern LPK_THREAD_LOCAL uint32_t lpk_saturations;
#endif

#define LPK_KERNEL( name, args )                                                                                      \
	static void name##_At( const args* lpkArgs, uint32_t lpkIndex );                                                  \
	uint32_t name( const args* lpkArgs, uint32_t begin, uint32_t end );                                               \
	uint32_t name( const args* lpkArgs, uint32_t begin, uint32_t end )                                                \
	{                                                                                                                 \
		lpk_saturations = 0u;                                                                                         \
		for ( uint32_t i = begin; i < end; ++i )                                                                      \
		{                                                                                                             \
			name##_At( lpkArgs, i );                                                                                  \
		}                                                                                                             \
		return lpk_saturations;                                                                                       \
	}                                                                                                                 \
	static void name##_At( const args* lpkArgs, uint32_t lpkIndex )
#define LPK_INDEX lpkIndex
#define LPK_START ( lpkArgs->start )
#define LPK_COUNT ( lpkArgs->count )
#define LPK_BUF( name ) ( lpkArgs->name )
#define LPK_ARGS_PARAM( args ) const args* lpkArgs,
#define LPK_ARGS_PASS lpkArgs,
#define LPK_SATURATED() ( lpk_saturations += 1u )

#endif

// ---- the primitives: the only 64-bit multiply and signed right shifts ----

#if !defined( LPK_CHECK ) // the check build has the same three on its classes

// a b exactly (|a b| <= 2^62). Under CBMC the same bits in unsigned arithmetic: a product of two int32 cannot overflow
// int64, and CBMC would check that with a 128-bit multiplier (minutes a product)
LPK_FN int64_t lpkMulWide( int32_t a, int32_t b )
{
#if defined( __CPROVER__ )
	return (int64_t)( (uint64_t)(int64_t)a * (uint64_t)(int64_t)b );
#else
	return (int64_t)a * (int64_t)b;
#endif
}

// x >> k rounded toward minus infinity, k in [0, 31] (C leaves a negative x's shift to the implementation: gcc, clang
// and MSVC shift arithmetically, as SPIR-V's OpShiftRightArithmetic does)
LPK_FN int32_t lpkAsr32( int32_t x, int32_t k )
{
	return x >> k;
}

// x >> k rounded toward minus infinity, k in [0, 63]
LPK_FN int64_t lpkAsr64( int64_t x, int32_t k )
{
	return x >> k;
}

#endif

#endif
