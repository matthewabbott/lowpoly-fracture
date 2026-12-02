// SPDX-License-Identifier: MIT
// Contact rows for the push kernel's checks (src/icore/contact.c), made the same on every machine from a seed: bodies
// with masses from 0.1 kg to 1 t, anchors at exponents e_r 0 to 4, manifolds of one to four points, one body in eight
// static, coloured so no two rows of a colour move the same body. lpf_test icore runs them on the twin; the GPU lab's
// icore runner (lab/gpu/icore) runs the same rows on a GPU and on the twin and compares every word. Header-only, so the
// lab can build it without the engine: integer arithmetic and its own PCG32.
#pragma once

#include "icore/contact.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

typedef struct lpIcRows
{
	lpkSolveParams params;
	lpkBodyState* bodies;
	lpkManifold* manifolds;
	uint32_t* list; // colour by colour
	uint32_t* colourStart;
	int bodyCount, manifoldCount, colourCount;
} lpIcRows;

typedef struct lpIcRng
{
	uint64_t state;
} lpIcRng;

static inline uint32_t lpIcNext( lpIcRng* r )
{
	uint64_t old = r->state;
	r->state = old * 6364136223846793005ull + 1442695040888963407ull;
	uint32_t x = (uint32_t)( ( ( old >> 18u ) ^ old ) >> 27u );
	uint32_t rot = (uint32_t)( old >> 59u );
	return ( x >> rot ) | ( x << ( ( 32u - rot ) & 31u ) );
}

// In [lo, hi]
static inline int32_t lpIcInt( lpIcRng* r, int32_t lo, int32_t hi )
{
	return lo + (int32_t)( lpIcNext( r ) % (uint32_t)( hi - lo + 1 ) );
}

// A vector with components in [-limit, limit], drawn in order
static inline lpkV3 lpIcVec( lpIcRng* r, int32_t limit )
{
	lpkV3 v;
	v.x = lpIcInt( r, -limit, limit );
	v.y = lpIcInt( r, -limit, limit );
	v.z = lpIcInt( r, -limit, limit );
	return v;
}

// Bodies, then colours of rows: each colour pairs the bodies of a shuffle two by two, so every body is moved by at most
// one row a colour. Wild rows spin fast with anchors 16 times too far out: their arithmetic saturates (and counts).
static inline void lpIcRows_Make( lpIcRows* rows, uint64_t seed, int bodyCount, int colourCount, bool wild )
{
	lpIcRng rng = { seed * 2u + 1u };
	lpIcRng* r = &rng;
	memset( rows, 0, sizeof( *rows ) );
	rows->params.invH = 240 << LPK_S_IH; // 60 Hz, 4 substeps
	rows->params.dynBiasRate = 143364733; // Box3D's softness at 30 Hz and damping 10 (the static's at 60 and 5)
	rows->params.dynMassScale = 1011764717;
	rows->params.dynImpulseScale = 61977107;
	rows->params.staBiasRate = 518116313;
	rows->params.staMassScale = 1017745922;
	rows->params.staImpulseScale = 55995902;
	rows->params.negContactSpeed = -( 3 << LPK_S_V );

	rows->bodyCount = bodyCount;
	rows->bodies = (lpkBodyState*)calloc( (size_t)bodyCount, sizeof( lpkBodyState ) );
	int32_t* massExp = (int32_t*)calloc( (size_t)bodyCount, sizeof( int32_t ) );
	int32_t* radiusExp = (int32_t*)calloc( (size_t)bodyCount, sizeof( int32_t ) );
	uint32_t* isStatic = (uint32_t*)calloc( (size_t)bodyCount, sizeof( uint32_t ) );
	for ( int i = 0; i < bodyCount; ++i )
	{
		lpkBodyState* b = rows->bodies + i;
		massExp[i] = lpIcInt( r, -3, 10 ); // 2^-3 to 2^10 kg
		radiusExp[i] = lpIcInt( r, 0, 4 ); // 1 to 16 m
		b->v = lpIcVec( r, 8 << LPK_S_V );
		b->w = lpIcVec( r, ( 8 << LPK_S_W ) >> ( wild ? 0 : radiusExp[i] ) ); // its surface below 14 m/s
		b->dp = lpIcVec( r, 1 << ( LPK_S_DP - 7 ) );
		lpkV3 t = lpIcVec( r, 1 << 24 ); // a small turn
		b->dq = lpkQuatNormalize( lpkQ4Make( t.x, t.y, t.z, 1 << LPK_S_Q ) );
		isStatic[i] = lpIcNext( r ) % 8u == 0u ? 1u : 0u;
	}

	int perColour = bodyCount / 2;
	rows->colourCount = colourCount;
	rows->manifoldCount = perColour * colourCount;
	rows->manifolds = (lpkManifold*)calloc( (size_t)rows->manifoldCount, sizeof( lpkManifold ) );
	rows->list = (uint32_t*)calloc( (size_t)rows->manifoldCount, sizeof( uint32_t ) );
	rows->colourStart = (uint32_t*)calloc( (size_t)colourCount + 1u, sizeof( uint32_t ) );
	uint32_t* order = (uint32_t*)calloc( (size_t)bodyCount, sizeof( uint32_t ) );
	for ( int c = 0; c < colourCount; ++c )
	{
		for ( int i = 0; i < bodyCount; ++i )
		{
			order[i] = (uint32_t)i;
		}
		for ( int i = bodyCount - 1; i > 0; --i )
		{
			int j = lpIcInt( r, 0, i );
			uint32_t t = order[i];
			order[i] = order[j];
			order[j] = t;
		}
		rows->colourStart[c] = (uint32_t)( c * perColour );
		for ( int k = 0; k < perColour; ++k )
		{
			int index = c * perColour + k;
			rows->list[index] = (uint32_t)( ( index * 7919 ) % rows->manifoldCount ); // rows lie scattered
			lpkManifold* m = rows->manifolds + rows->list[index];
			uint32_t a = order[2 * k], b = order[2 * k + 1];
			m->bodyA = a;
			m->bodyB = b;
			m->flags = ( isStatic[a] ? 0u : LPK_SOLVE_A ) | ( isStatic[b] ? 0u : LPK_SOLVE_B );
			m->flags |= isStatic[a] || isStatic[b] ? LPK_SOFT_STATIC : 0u;
			m->normal = lpkUnit3( lpIcVec( r, 1 << 20 ) );
			// impulses at e_P = 20 - log2 of the lighter mass: 2^-23 N s for 0.125 kg, 2^-10 N s for 1 t
			int32_t lighter = massExp[a] < massExp[b] ? massExp[a] : massExp[b];
			int32_t eP = 20 - lighter;
			m->shRA = LPK_S_R - radiusExp[a];
			m->shRB = LPK_S_R - radiusExp[b];
			// 1 / m = 2^-massExp: a mantissa 2^30 at exponent 30 + massExp; to velocity: 30 + massExp + eP - S_V
			m->invMassA = isStatic[a] ? 0 : 1 << 30;
			m->invMassB = isStatic[b] ? 0 : 1 << 30;
			m->shMA = lpkShiftOf( 30 + massExp[a] + eP - LPK_S_V );
			m->shMB = lpkShiftOf( 30 + massExp[b] + eP - LPK_S_V );
			// a diagonal inverse inertia, about 2.5 / (m r^2) with r = 2^e_r m: angular impulse (eP) -> Q11.20
			int32_t ia = lpIcInt( r, 1 << 29, 1 << 30 );
			int32_t ib = lpIcInt( r, 1 << 29, 1 << 30 );
			m->invIA.xx = m->invIA.yy = m->invIA.zz = isStatic[a] ? 0 : ia;
			m->invIB.xx = m->invIB.yy = m->invIB.zz = isStatic[b] ? 0 : ib;
			m->shIA = lpkShiftOf( 29 + massExp[a] + 2 * radiusExp[a] + eP - LPK_S_W );
			m->shIB = lpkShiftOf( 29 + massExp[b] + 2 * radiusExp[b] + eP - LPK_S_W );
			m->pointCount = (uint32_t)lpIcInt( r, 1, LPK_MANIFOLD_POINTS );
			for ( uint32_t j = 0; j < m->pointCount; ++j )
			{
				lpkContactPoint* p = m->points + j;
				p->anchorA = lpIcVec( r, wild ? 1 << 28 : 1 << 24 ); // within the body: 2^e_r m
				p->anchorB = lpIcVec( r, wild ? 1 << 28 : 1 << 24 );
				// the separation s0 (+-6 cm) less (rB - rA) . n, as prepare stores it
				int32_t s0 = lpIcInt( r, -( 1 << ( LPK_S_S - 4 ) ), 1 << ( LPK_S_S - 4 ) );
				int32_t nb = lpkDot3( m->normal, p->anchorB, LPK_S_Q + m->shRB - LPK_S_S );
				int32_t na = lpkDot3( m->normal, p->anchorA, LPK_S_Q + m->shRA - LPK_S_S );
				p->baseSeparation = lpkSubSat( s0, lpkSubSat( nb, na ) );
				p->normalImpulse = lpIcInt( r, 0, 1 << 20 );
				// k ~ 1 / m of the lighter body: normalMass 2^lighter kg as a mantissa 2^29 at 29 - lighter
				p->normalMass = lpIcInt( r, 1 << 28, 1 << 29 );
				p->shN = lpkShiftOf( 29 - lighter + LPK_S_V - eP );
			}
		}
	}
	rows->colourStart[colourCount] = (uint32_t)rows->manifoldCount;
	free( order );
	free( massExp );
	free( radiusExp );
	free( isStatic );
}

static inline void lpIcRows_Free( lpIcRows* rows )
{
	free( rows->bodies );
	free( rows->manifolds );
	free( rows->list );
	free( rows->colourStart );
	memset( rows, 0, sizeof( *rows ) );
}

// Every colour of the rows, substeps times, each colour's range in chunks (the task pool's split: any split gives the
// same bits); the saturations counted
static inline uint32_t lpIcRows_Push( lpIcRows* rows, int substeps, int chunks )
{
	uint32_t saturations = 0;
	for ( int s = 0; s < substeps; ++s )
	{
		for ( int c = 0; c < rows->colourCount; ++c )
		{
			lpkSolveArgs args = { rows->colourStart[c], rows->colourStart[c + 1] - rows->colourStart[c], &rows->params,
								 rows->list, rows->manifolds, rows->bodies };
			for ( uint32_t k = 0; k < (uint32_t)chunks; ++k )
			{
				uint32_t begin = (uint32_t)( (uint64_t)args.count * k / (uint32_t)chunks );
				uint32_t end = (uint32_t)( (uint64_t)args.count * ( k + 1u ) / (uint32_t)chunks );
				saturations += lpkPushContacts( &args, begin, end );
			}
		}
	}
	return saturations;
}

// FNV-1a over the bodies and the manifolds, as bytes (the structs hold int32 fields only: no padding)
static inline uint64_t lpIcRows_Hash( const lpIcRows* rows )
{
	uint64_t h = 0xCBF29CE484222325ull;
	const uint8_t* p = (const uint8_t*)rows->bodies;
	for ( size_t i = 0; i < (size_t)rows->bodyCount * sizeof( lpkBodyState ); ++i )
	{
		h = ( h ^ p[i] ) * 0x100000001B3ull;
	}
	p = (const uint8_t*)rows->manifolds;
	for ( size_t i = 0; i < (size_t)rows->manifoldCount * sizeof( lpkManifold ); ++i )
	{
		h = ( h ^ p[i] ) * 0x100000001B3ull;
	}
	return h;
}
