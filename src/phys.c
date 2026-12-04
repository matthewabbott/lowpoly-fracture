// SPDX-License-Identifier: MIT
// phys.h's table of two: a world is Box3D's (phys_box3d.c) or the integer core's (phys_int.c, on iworld.h), chosen by
// lpPhysDef.integer, and each call goes to its backend (phys_table.h lists them). The hull calls stay Box3D's in both:
// a hull is checked data, and the integer backend reads its points and faces when it makes a shape.

#include "phys_table.h"

#include "core.h"

#include <stdio.h>
#include <stdlib.h>

struct lpPhys
{
	lpB3World* b3; // one of the two
	lpPiWorld* pi;
};

lpPhys* lpPhys_Create( const lpPhysDef* def )
{
	lpPhys* p = calloc( 1, sizeof( lpPhys ) );
	LP_ASSERT( p != NULL );
	p->b3 = def->integer ? NULL : lpB3_Create( def );
	p->pi = def->integer ? lpPi_Create( def ) : NULL;
	return p;
}

void lpPhys_Destroy( lpPhys* p )
{
	if ( p->pi != NULL )
	{
		lpPi_Destroy( p->pi );
	}
	else
	{
		lpB3_Destroy( p->b3 );
	}
	free( p );
}

int lpPhys_CopyContacts( lpPhys* dst, const lpPhys* src, const uint8_t* bodies, int bodyCount )
{
	LP_ASSERT( ( dst->pi == NULL ) == ( src->pi == NULL ) );
	if ( dst->pi != NULL )
	{
		lpPhys_Refuse( "lpPhys_CopyContacts (milestone 12's step 5a2)", -1, bodyCount );
	}
	return lpB3_CopyContacts( dst->b3, src->b3, bodies, bodyCount );
}

static int lpComparePhysOrder( const void* a, const void* b )
{
	const lpPhysOrder* x = a;
	const lpPhysOrder* y = b;
	if ( x->key != y->key )
	{
		return ( x->key > y->key ) - ( x->key < y->key );
	}
	return ( x->index > y->index ) - ( x->index < y->index );
}

void lpPhys_SortOrder( lpPhysOrder* order, int count )
{
	if ( count > 1 )
	{
		qsort( order, (size_t)count, sizeof( lpPhysOrder ), lpComparePhysOrder );
	}
}

static int lpCompareHits( const void* a, const void* b )
{
	const lpHitRecord* rx = a;
	const lpHitRecord* ry = b;
	const lpPhysHit* x = &rx->hit;
	const lpPhysHit* y = &ry->hit;
	if ( x->pair != y->pair )
	{
		return ( x->pair > y->pair ) - ( x->pair < y->pair );
	}
	if ( x->speed != y->speed )
	{
		return x->speed > y->speed ? -1 : 1; // the fastest first
	}
	if ( x->point.x != y->point.x )
	{
		return x->point.x < y->point.x ? -1 : 1;
	}
	if ( x->point.y != y->point.y )
	{
		return x->point.y < y->point.y ? -1 : 1;
	}
	if ( x->point.z != y->point.z )
	{
		return x->point.z < y->point.z ? -1 : 1;
	}
	return ( rx->event > ry->event ) - ( rx->event < ry->event ); // identical hits: either order acts the same
}

void lpPhys_SortHits( lpHitRecord* records, int count )
{
	if ( count > 1 )
	{
		qsort( records, (size_t)count, sizeof( lpHitRecord ), lpCompareHits );
	}
}

void lpPhys_Refuse( const char* what, int piece, int count )
{
	fprintf( stderr, "lpf: the integer physics refuses %s (piece %d, %d)\n", what, piece, count );
	abort();
}

lpB3World* lpPhys_Box3DWorld( const lpPhys* p )
{
	LP_ASSERT( p->b3 != NULL );
	return p->b3;
}

lpIWorld* lpPhys_IntegerWorld( const lpPhys* p, lpPhysBody body, int* index )
{
	return p->pi != NULL ? lpPi_IntegerWorld( p->pi, body, index ) : NULL;
}

#define LP_UNPACK( ... ) __VA_ARGS__
#define LP_PHYS_WRAP_R( ret, name, params, args )                                                                     \
	ret lpPhys_##name params                                                                                          \
	{                                                                                                                 \
		return p->pi != NULL ? lpPi_##name( p->pi LP_UNPACK args ) : lpB3_##name( p->b3 LP_UNPACK args );            \
	}
#define LP_PHYS_WRAP_V( name, params, args )                                                                          \
	void lpPhys_##name params                                                                                         \
	{                                                                                                                 \
		if ( p->pi != NULL )                                                                                          \
		{                                                                                                             \
			lpPi_##name( p->pi LP_UNPACK args );                                                                      \
		}                                                                                                             \
		else                                                                                                          \
		{                                                                                                             \
			lpB3_##name( p->b3 LP_UNPACK args );                                                                      \
		}                                                                                                             \
	}
#define W lpPhys
LP_PHYS_CALLS( LP_PHYS_WRAP_R, LP_PHYS_WRAP_V )
#undef W
#define LP_PHYS_LATER_R( ret, name, params, args )                                                                    \
	ret lpPhys_##name params                                                                                          \
	{                                                                                                                 \
		if ( p->pi != NULL )                                                                                          \
		{                                                                                                             \
			lpPhys_Refuse( "lpPhys_" #name " (milestone 12's step 5, after 5d, or 5c)", -1, 0 );                         \
		}                                                                                                             \
		return lpB3_##name( p->b3 LP_UNPACK args );                                                                   \
	}
#define LP_PHYS_LATER_V( name, params, args )                                                                         \
	void lpPhys_##name params                                                                                         \
	{                                                                                                                 \
		if ( p->pi != NULL )                                                                                          \
		{                                                                                                             \
			lpPhys_Refuse( "lpPhys_" #name " (milestone 12's step 5, after 5d, or 5c)", -1, 0 );                         \
		}                                                                                                             \
		lpB3_##name( p->b3 LP_UNPACK args );                                                                          \
	}
#define W lpPhys
LP_PHYS_LATER( LP_PHYS_LATER_R, LP_PHYS_LATER_V )
#undef W
