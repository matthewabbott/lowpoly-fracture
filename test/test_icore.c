// SPDX-License-Identifier: MIT
// The integer core (milestone 12, src/icore/): the helper battery's hashes (the same on every leg), and the contact
// push on the twin: any split of a colour's range gives the same bits, and a speculative contact stops an approach
// where Box3D does.
#include "test_macros.h"

#include "battery.h"
#include "core.h"
#include "icrows.h"

#include <inttypes.h>

// The battery's hashes, per helper (check/battery.h): any change to a helper's arithmetic or the battery's inputs shows
// here first, on every leg that runs the tests (the emulated legs print theirs: lpf_bench --battery)
static const uint64_t s_batteryHashes[LP_BATTERY_HELPERS] = {
	0x9e1e6e550fe7ffb9ull, 0xdd0888fb5e9b0de6ull, 0xcb61953d1c9d80eeull, 0x4b99571c81b0a6beull,
	0x9b78c426a31dd0aaull, 0xcc59bbaf42d522fbull, 0x89fb5203cca110f4ull, 0x001f06fe5609a5b6ull,
	0xe4cbcba2332bc0bfull, 0x56234b457d72b88bull, 0x5982f71dc3e68638ull, 0xa6e1e4d3ad3dea6full,
	0x279cf685307516afull, 0x7655cf322e488fccull, 0x5c50330734532345ull, 0x5fd31562d4be1ae7ull,
	0xeb0bf759a843ba36ull, 0xadaa6ba9b4d6ce9full, 0xb0cab8f37f362a6eull, 0xc74befd2102fc03aull,
	0xea8126badab698b5ull, 0x1b91d05316c777a6ull, 0x8065ed894547d51bull, 0xa27a65b78e15912dull,
	0xd9cac9287ec6cc45ull, 0xfcabf34d73f35f05ull,
};

static int TestIcoreBattery( void )
{
	lpBattery b;
	lpBattery_Run( &b );
	int differ = 0;
	for ( int h = 0; h < LP_BATTERY_HELPERS; ++h )
	{
		bool same = b.hash[h] == s_batteryHashes[h];
		differ += same ? 0 : 1;
		if ( same == false )
		{
			printf( "  %-14s %5d vectors  hash 0x%016" PRIx64 "ull (pinned 0x%016" PRIx64 ")  saturations %u\n", b.name[h],
					b.vectors[h], b.hash[h], s_batteryHashes[h], b.saturations[h] );
		}
	}
	printf( "  battery %016" PRIx64 ": %d helpers differ from their pinned hashes, %d inexact\n", b.all, differ,
			b.inexact );
	ENSURE( b.inexact == 0 );
	ENSURE( differ == 0 );
	return 0;
}

// Tame rows (no saturation) and wild ones (saturating): the same bits whatever the split, and pinned
static int TestIcoreContactRows( void )
{
	const uint64_t pinned[2] = { 0x2ebca42e9c44509aull, 0xee70bb5f509e865aull }; // R moved both (masked: as before)
	for ( int wild = 0; wild < 2; ++wild )
	{
		uint64_t hashes[3];
		uint32_t saturations[3];
		int chunks[3] = { 1, 7, 64 };
		for ( int i = 0; i < 3; ++i )
		{
			lpIcRows rows;
			lpIcRows_Make( &rows, 1, 512, 8, wild == 1 );
			saturations[i] = lpIcRows_Push( &rows, 4, chunks[i] );
			hashes[i] = lpIcRows_Hash( &rows );
			for ( int m = 0; m < rows.manifoldCount; ++m )
			{
				for ( uint32_t j = 0; j < rows.manifolds[m].pointCount; ++j )
				{
					ENSURE( rows.manifolds[m].points[j].normalImpulse >= 0 );
				}
			}
			lpIcRows_Free( &rows );
		}
		printf( "  %s rows: hash 0x%016" PRIx64 "ull, saturations %u\n", wild ? "wild" : "tame", hashes[0], saturations[0] );
		ENSURE( hashes[1] == hashes[0] && hashes[2] == hashes[0] );
		ENSURE( saturations[1] == saturations[0] && saturations[2] == saturations[0] );
		ENSURE( wild == 1 ? saturations[0] > 0 : saturations[0] == 0 );
		ENSURE( hashes[0] == pinned[wild] );
	}
	return 0;
}

// A 1 kg body approaching static ground at 2 m/s, one point at its centre: a gap of 1 cm lets it close by 2.4 m/s at
// 240 substeps a second (no impulse), a gap of 0.5 cm by 1.2 m/s (the push takes the rest: speculative contacts are
// rigid); and resting 1 cm deep it is pushed out at the soft bias, never faster than 3 m/s
static int TestIcoreContactPush( void )
{
	lpIcRows rows;
	lpIcRows_Make( &rows, 2, 2, 1, false );
	lpkManifold* m = rows.manifolds;
	memset( m, 0, sizeof( *m ) );
	m->bodyA = 0;
	m->flags = LPK_SOLVE_A | LPK_SOFT_STATIC; // A on top of the ground: the normal from A to B points down
	m->normal = lpkV3Make( 0, -( 1 << LPK_S_Q ), 0 );
	m->invMassA = 1 << 30;
	m->shMA = 30 + 16 - LPK_S_V;
	m->shIA = 1;
	m->shRA = LPK_S_R;
	m->shRB = LPK_S_R;
	m->pointCount = 1;
	m->points[0].normalMass = 1 << 30; // 1 kg
	m->points[0].shN = 30 + LPK_S_V - 16;
	int32_t gaps[3] = { 41943, 20971, -41943 }; // 1 cm, 0.5 cm and 1 cm deep in Q9.22
	double want[3] = { -2.0, -20971.0 * 240.0 / 4194304.0, 0.0 }; // the gap closed in one substep
	for ( int i = 0; i < 3; ++i )
	{
		memset( rows.bodies, 0, sizeof( lpkBodyState ) );
		rows.bodies[0].v = lpkV3Make( 0, -( 2 << LPK_S_V ), 0 );
		rows.bodies[0].dq = lpkQ4Make( 0, 0, 0, 1 << LPK_S_Q );
		m->points[0].baseSeparation = gaps[i];
		m->points[0].normalImpulse = 0;
		lpkSolveArgs args = { 0, 1, &rows.params, rows.list, rows.manifolds, rows.bodies };
		rows.list[0] = 0;
		ENSURE( lpkPushContacts( &args, 0, 1 ) == 0 );
		double vy = (double)rows.bodies[0].v.y / ( 1 << LPK_S_V );
		printf( "  gap %+.3f m: vy %+.6f m/s, impulse %.6f N s\n", (double)gaps[i] / ( 1 << LPK_S_S ), vy,
				(double)m->points[0].normalImpulse / 65536.0 );
		if ( i < 2 )
		{
			ENSURE_NEAR( vy, want[i], 1.0 / 65536.0 ); // to the impulse's resolution, 2^-16 N s on 1 kg
		}
		else
		{
			ENSURE( vy > 0.0 && vy <= 3.0 );
		}
	}
	lpIcRows_Free( &rows );
	return 0;
}

// lpkSolve3 and lpkInvSym3 on Gram matrices G^T G (symmetric positive definite: the gyroscopic Jacobian's and the
// joints' kind) against the inverse in doubles: each entry within 2^-26 cond of the largest, cond = |M| |M^-1| in the
// max norm (a float solve's is about 2^-24 cond)
static int TestIcoreSolve3( void )
{
	lpRandom rng;
	lpRandom_Seed( &rng, 3, 0 );
	double worst = 0.0;
	for ( int t = 0; t < 4096; ++t )
	{
		int32_t g[9], m[9], bits = 1 + (int32_t)( lpRandom_Next( &rng ) % 14u ), e2;
		for ( int j = 0; j < 9; ++j )
		{
			g[j] = (int32_t)( lpRandom_Next( &rng ) >> ( 32 - bits ) ) - ( 1 << ( bits - 1 ) );
		}
		for ( int j = 0; j < 9; ++j ) // M = G^T G, row by row
		{
			m[j] = g[j / 3 * 3] * g[j % 3 * 3] + g[j / 3 * 3 + 1] * g[j % 3 * 3 + 1] + g[j / 3 * 3 + 2] * g[j % 3 * 3 + 2];
		}
		double c[9], det = 0.0, most = 0.0, inv = 0.0; // the cofactors
		for ( int j = 0; j < 9; ++j )
		{
			int r1 = ( j / 3 + 1 ) % 3, r2 = ( j / 3 + 2 ) % 3, c1 = ( j % 3 + 1 ) % 3, c2 = ( j % 3 + 2 ) % 3;
			c[j] = (double)m[3 * r1 + c1] * m[3 * r2 + c2] - (double)m[3 * r1 + c2] * m[3 * r2 + c1];
			det += j < 3 ? m[j] * c[j] : 0.0, most = fmax( most, fabs( (double)m[j] ) );
		}
		for ( int j = 0; j < 9; ++j )
		{
			inv = fmax( inv, fabs( c[j] / det ) );
		}
		(void)frexp( inv, &e2 ); // exact: the inverse's largest entry in [2^28, 2^29) at 2^k
		int32_t k = 29 - e2;
		lpkSym3 a = { m[0], m[1], m[2], m[4], m[5], m[8] };
		lpkSym3 x = det == 0.0 || most * inv > 1e5 ? ( lpkSym3 ){ 0 } : lpkInvSym3( a, k ); // well conditioned only
		lpkV3 y = lpkSolve3( lpkV3Make( m[0], m[1], m[2] ), lpkV3Make( m[3], m[4], m[5] ), lpkV3Make( m[6], m[7], m[8] ),
							 lpkV3Make( 0, 1 << 28, 0 ), k - 28 ); // M^-1's second column
		int32_t got[12] = { x.xx, x.xy, x.xz, x.xy, x.yy, x.yz, x.xz, x.yz, x.zz, y.x, y.y, y.z };
		for ( int j = 0; j < 12 && x.xx != 0; ++j ) // M^-1 is symmetric: c[j] at 9 + i is the cofactor of (1, i)
		{
			double e = fabs( got[j] - ldexp( c[j < 9 ? j : 3 * ( j - 9 ) + 1] / det, k ) );
			worst = fmax( worst, e / ( ldexp( inv, k ) * most * inv ) );
		}
	}
	printf( "  worst error 2^%.1f cond of the largest entry\n", log2( worst ) );
	ENSURE( worst < 1.0 / 67108864.0 );
	return 0;
}

int IworldTest( void );
int IphysTest( void );

int IcoreTest( void )
{
	RUN_TEST( TestIcoreBattery, MECHANISM );
	RUN_TEST( TestIcoreContactRows, MECHANISM );
	RUN_TEST( TestIcoreContactPush, MECHANISM );
	RUN_TEST( TestIcoreSolve3, MECHANISM );
	int failed = IworldTest();
	return failed ? failed : IphysTest(); // step 5's row 2 (test_iphys.c)
}
