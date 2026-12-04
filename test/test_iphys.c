// SPDX-License-Identifier: MIT
// Step 5's row 2 (docs/research/m12-integer-core.md, step 5's rows): each call family of phys.h on the integer backend,
// a table each, on the twin's scenes, against the core's own reads (lpIw_*) and against Box3D through phys.h. The ties
// are the row's, fixed before any number: a pair whose least separation on either engine lies within 0.1 mm + e_d of
// the speculative distance that decides touching, a hit whose approach speed on either lies within 1 mm/s of the
// threshold, or two reports at equal keys; counted per table, and a table past 5% ties fails (to the lead before it is
// judged). Each table catches its injected fault outside ties (a pose off by one unit, a touching pair dropped, two
// hits swapped, ...), or the test fails.
#include "test_macros.h"

#include "core.h"
#include "ictwin.h"
#include "iworld_int.h"
#include "phys_extra.h"
#include "test_sim.h"
#include "world.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if !defined( _WIN32 )
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

// e_d, rows 3, 4 and 6's (§8): 2 (3 2^(e_r - 24) + 18 2^(e_p - 24) m + 2^-25 d) at e_r 0, e_p 4 and d 20 m
#define IP_ED 3.6e-5
#define IP_BAND ( 1e-4 + IP_ED )
#define IP_SPECULATIVE 0.02 // both engines': B3_SPECULATIVE_DISTANCE, LP_IW_SPECULATIVE at 2^-22 m
#define IP_BODIES 205

typedef struct IpScene
{
	lpIwBodyDef defs[IP_BODIES];
	lpIcHull rocks[200];
	int count, first; // bodies; the first dynamic one
} IpScene;

static lpIwDef IpDef( bool sleep )
{
	lpIwDef d = lpIw_DefaultDef();
	d.sleep = sleep;
	return d;
}

// stack10 (which 0) or pile200 of rocks, seed 1 (which 1), its defs kept in the scene
static lpIcTwin* IpMake( IpScene* s, int which, bool integer, bool sleep, float hitSpeed )
{
	lpIwDef d = IpDef( sleep );
	lpIcTwin* t = lpIcTwin_CreatePhys( &d, integer, hitSpeed );
	if ( which == 1 )
	{
		lpIcPile200( t, 1, s->defs, s->rocks );
		s->count = IP_BODIES, s->first = 5;
		return t;
	}
	s->defs[0] = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
	for ( int i = 0; i < 10; ++i )
	{
		s->defs[i + 1] = lpIcBox( 0.25, 0.25, 0.25, 0, 0.25 + 0.5 * i, 0, 1000 );
	}
	for ( int i = 0; i < 11; ++i )
	{
		lpIcTwin_Add( t, s->defs + i );
	}
	s->count = 11, s->first = 1;
	return t;
}

// The scene again from its defs, every body where t has it, at rest
static lpIcTwin* IpPosed( const IpScene* s, lpIcTwin* t, bool integer, bool sleep, float hitSpeed )
{
	const lpPhysBody* tb;
	lpPhys* tp = lpIcTwin_Phys( t, &tb );
	lpIwDef d = IpDef( sleep );
	lpIcTwin* out = lpIcTwin_CreatePhys( &d, integer, hitSpeed );
	for ( int k = 0; k < s->count; ++k )
	{
		lpIwBodyDef b = s->defs[k];
		if ( k >= s->first )
		{
			lpWorldTransform x = lpPhys_GetTransform( tp, tb[k] );
			double p[3] = { x.p.x, x.p.y, x.p.z }, q[4] = { x.q.v.x, x.q.v.y, x.q.v.z, x.q.s };
			memcpy( b.p, p, sizeof( p ) ), memcpy( b.q, q, sizeof( q ) );
		}
		lpIcTwin_Add( out, &b );
	}
	return out;
}

static double IpRelative( double a, double b, double scale )
{
	return fabs( a - b ) / scale;
}

// The core's inverse inertia, world frame, in doubles: R invI R^T
static void IpInvInertia( const lpIWorld* w, int iw, double out[9] )
{
	const lpkSym3* l = &w->masses[iw].invIl;
	double e = ldexp( 1.0, -w->masses[iw].eI ), q[4], r[9];
	double m[9] = { l->xx * e, l->xy * e, l->xz * e, l->xy * e, l->yy * e, l->yz * e, l->xz * e, l->yz * e, l->zz * e };
	lpIw_GetRotation( w, iw, q );
	double x = q[0], y = q[1], z = q[2], s = q[3];
	double rot[9] = { 1 - 2 * ( y * y + z * z ), 2 * ( x * y - s * z ), 2 * ( x * z + s * y ),
					  2 * ( x * y + s * z ), 1 - 2 * ( x * x + z * z ), 2 * ( y * z - s * x ),
					  2 * ( x * z - s * y ), 2 * ( y * z + s * x ), 1 - 2 * ( x * x + y * y ) };
	for ( int i = 0; i < 9; ++i )
	{
		r[i] = 0.0;
		for ( int k = 0; k < 3; ++k )
		{
			r[i] += rot[3 * ( i / 3 ) + k] * m[3 * k + i % 3];
		}
	}
	for ( int i = 0; i < 9; ++i )
	{
		out[i] = 0.0;
		for ( int k = 0; k < 3; ++k )
		{
			out[i] += r[3 * ( i / 3 ) + k] * rot[3 * ( i % 3 ) + k];
		}
	}
}

// A def's mass, centre (body frame) and inverse inertia (world frame) in doubles: a box in closed form, a hull by its
// faces' triangles fanned to the origin (each tetrahedron's second moment V / 20 (sum v v^T + (sum v)(sum v)^T))
static double IpExact( const lpIwBodyDef* d, double c[3], double inv[9] )
{
	double v = 0.0, m1[3] = { 0, 0, 0 }, m2[9] = { 0 }, rho = d->density;
	const lpIwShapeDef* h = d->shapeCount > 0 && d->shapes[0].pointCount > 0 ? d->shapes : NULL;
	if ( h == NULL )
	{
		const double* e = d->half;
		v = 8.0 * e[0] * e[1] * e[2];
		for ( int i = 0; i < 3; ++i )
		{
			m2[4 * i] = v * e[i] * e[i] / 3.0;
		}
	}
	for ( int f = 0, at = 0; h && f < h->faceCount; at += h->faceSizes[f++] )
	{
		rho = h->density;
		const double* a = h->points + 3 * h->indices[at];
		for ( int k = 1; k + 1 < h->faceSizes[f]; ++k )
		{
			const double* b = h->points + 3 * h->indices[at + k];
			const double* g = h->points + 3 * h->indices[at + k + 1];
			double t = ( a[0] * ( b[1] * g[2] - b[2] * g[1] ) + a[1] * ( b[2] * g[0] - b[0] * g[2] ) +
						 a[2] * ( b[0] * g[1] - b[1] * g[0] ) ) /
					   6.0;
			double sum[3] = { a[0] + b[0] + g[0], a[1] + b[1] + g[1], a[2] + b[2] + g[2] };
			v += t;
			for ( int i = 0; i < 3; ++i )
			{
				m1[i] += t * sum[i] / 4.0;
				for ( int j = 0; j < 3; ++j )
				{
					m2[3 * i + j] += t / 20.0 * ( a[i] * a[j] + b[i] * b[j] + g[i] * g[j] + sum[i] * sum[j] );
				}
			}
		}
	}
	double mass = rho * v, in[9];
	for ( int i = 0; i < 3; ++i )
	{
		c[i] = m1[i] / v;
	}
	for ( int i = 0; i < 9; ++i ) // about the centre: tr(C) E - C, C the second moment less v c c^T
	{
		int r = i / 3, k = i % 3;
		double cc = m2[i] - v * c[r] * c[k], tr = m2[0] + m2[4] + m2[8] - v * ( c[0] * c[0] + c[1] * c[1] + c[2] * c[2] );
		in[i] = rho * ( ( r == k ? tr : 0.0 ) - cc );
	}
	double a = in[0], b = in[1], e = in[2], f = in[4], g = in[5], k = in[8];
	double co[6] = { f * k - g * g, e * g - b * k, b * g - e * f, a * k - e * e, b * e - a * g, a * f - b * b };
	double det = a * co[0] + b * co[1] + e * co[2];
	double l[9] = { co[0], co[1], co[2], co[1], co[3], co[4], co[2], co[4], co[5] };
	double n = sqrt( d->q[0] * d->q[0] + d->q[1] * d->q[1] + d->q[2] * d->q[2] + d->q[3] * d->q[3] );
	double x = d->q[0] / n, y = d->q[1] / n, z = d->q[2] / n, s = d->q[3] / n, r[9];
	double rot[9] = { 1 - 2 * ( y * y + z * z ), 2 * ( x * y - s * z ), 2 * ( x * z + s * y ),
					  2 * ( x * y + s * z ), 1 - 2 * ( x * x + z * z ), 2 * ( y * z - s * x ),
					  2 * ( x * z - s * y ), 2 * ( y * z + s * x ), 1 - 2 * ( x * x + y * y ) };
	for ( int i = 0; i < 9; ++i )
	{
		r[i] = 0.0;
		for ( int j = 0; j < 3; ++j )
		{
			r[i] += rot[3 * ( i / 3 ) + j] * l[3 * j + i % 3] / det;
		}
	}
	for ( int i = 0; i < 9; ++i )
	{
		inv[i] = 0.0;
		for ( int j = 0; j < 3; ++j )
		{
			inv[i] += r[3 * ( i / 3 ) + j] * rot[3 * ( i % 3 ) + j];
		}
	}
	return mass;
}

// The worst relative errors of a mass, a centre (over the reach) and an inverse inertia (over its largest entry)
static void IpErrors( double m, const double c[3], const double* ii, double mx, const double cx[3], const double* ix,
					  double reach, double e[3] )
{
	double big = 0.0;
	for ( int j = 0; j < 9; ++j )
	{
		big = fmax( big, fabs( ix[j] ) );
	}
	e[0] = IpRelative( m, mx, mx ), e[1] = 0.0, e[2] = 0.0;
	for ( int j = 0; j < 3; ++j )
	{
		e[1] = fmax( e[1], IpRelative( c[j], cx[j], reach ) );
	}
	for ( int j = 0; j < 9; ++j )
	{
		e[2] = fmax( e[2], IpRelative( ii[j], ix[j], big ) );
	}
}

// Row 2, bodies: a body made this tick answers its def: the core's mass and inverse inertia (in doubles) within 2^-24
// relative of the def's (IpExact: the mass's, the largest entry), its centre within half a unit of its grid (2^(e_r -
// 24) m: correctly rounded), and phys.h's reads of mass and centre bit-equal to the core's rounded to float; Box3D's
// against the def, reported; faults: the mass off by 2^-22, the centre one unit off
static int TestIphysBodies( void )
{
	static IpScene s;
	double worst[2][3] = { { 0, 0, 0 }, { 0, 0, 0 } }, units = 0.0, unit = 0.0;
	int over[3] = { 0, 0, 0 }, caught = 0, rows = 0, reads = 0, far = 0, moved = 0, worstRow = -1;
	for ( int which = 0; which < 2; ++which )
	{
		lpIcTwin* ti = IpMake( &s, which, true, true, 1000.0f );
		lpIcTwin* tb = IpMake( &s, which, false, true, 1000.0f );
		const lpPhysBody *bi, *bb;
		lpPhys* pi = lpIcTwin_Phys( ti, &bi );
		lpPhys* pb = lpIcTwin_Phys( tb, &bb );
		for ( int k = s.first; k < s.count; ++k, ++rows )
		{
			int iw;
			const lpIWorld* w = lpPhys_IntegerWorld( pi, bi[k], &iw );
			double cx[3], ix[9], mx = IpExact( s.defs + k, cx, ix ), ii[9], ib[9], e[3];
			double m = lpIw_GetMass( w, iw ), reach = ldexp( w->extent[iw], -LPK_S_S );
			int sc = LPK_S_R - w->masses[iw].eR;
			double c[3] = { ldexp( w->center[iw].x, -sc ), ldexp( w->center[iw].y, -sc ), ldexp( w->center[iw].z, -sc ) };
			IpInvInertia( w, iw, ii );
			IpErrors( m, c, ii, mx, cx, ix, reach, e );
			double u = 0.0;
			for ( int j = 0; j < 3; ++j )
			{
				worst[0][j] = fmax( worst[0][j], e[j] );
				over[j] += e[j] > 1.0 / 16777216.0 ? 1 : 0;
				u = fmax( u, fabs( c[j] - cx[j] ) / ldexp( 1.0, -sc ) );
			}
			far += u > 0.5 ? 1 : 0;
			moved += fabs( c[0] + ldexp( 1.0, -sc ) - cx[0] ) / ldexp( 1.0, -sc ) > 0.5 ? 1 : 0;
			worstRow = u > units ? rows : worstRow;
			unit = u > units ? ldexp( 1.0, -sc ) : unit;
			units = fmax( units, u );
			lpVec3 cb = lpPhys_GetLocalCenter( pb, bb[k] ), ci = lpPhys_GetLocalCenter( pi, bi[k] );
			lpMatrix3 mb = lpPhys_GetInvInertia( pb, bb[k] );
			double cbd[3] = { cb.x, cb.y, cb.z };
			for ( int j = 0; j < 9; ++j )
			{
				ib[j] = ( &mb.cx.x )[j]; // column-major, symmetric
			}
			IpErrors( lpPhys_GetMass( pb, bb[k] ), cbd, ib, mx, cx, ix, reach, e );
			for ( int j = 0; j < 3; ++j )
			{
				worst[1][j] = fmax( worst[1][j], e[j] );
			}
			reads += lpPhys_GetMass( pi, bi[k] ) == (float)m && ci.x == (float)c[0] && ci.y == (float)c[1] &&
							 ci.z == (float)c[2]
						 ? 1
						 : 0;
			caught += IpRelative( m * ( 1.0 + 1.0 / 4194304.0 ), mx, mx ) > 1.0 / 16777216.0 ? 1 : 0;
		}
		lpIcTwin_Destroy( ti ), lpIcTwin_Destroy( tb );
	}
	for ( int k = 0; k < 2; ++k )
	{
		printf( "  bodies, %s against the def: worst relative error: mass 2^%.1f, centre 2^%.1f, inverse inertia "
				"2^%.1f\n",
				k ? "Box3D" : "the core", log2( worst[k][0] + 1e-30 ), log2( worst[k][1] + 1e-30 ),
				log2( worst[k][2] + 1e-30 ) );
	}
	printf( "  bodies: %d rows (stack10, pile200), 0 ties; the core's mass and inertia past 2^-24: %d, %d; its centre "
			"past half a unit: %d (the worst, row %d: %.4f of 2^%.0f m); phys.h's reads equal on %d; the faults caught "
			"on %d (mass), %d (centre)\n",
			rows, over[0], over[2], far, worstRow, units, log2( unit ), reads, caught, moved );
	ENSURE( over[0] == 0 && over[2] == 0 && far == 0 && reads == rows && caught == rows && moved == rows );
	return 0;
}

// Row 2, poses and velocities: phys.h's reads bit-equal to lpIw_Get*'s (rounded to float) on every dynamic body of
// pile200 every tick for 4 s; fault: the position off by one unit of the body's grid (2^(e_r - 24) m)
static int TestIphysPoses( void )
{
	static IpScene s;
	lpIcTwin* t = IpMake( &s, 1, true, true, 1000.0f );
	const lpPhysBody* b;
	lpPhys* p = lpIcTwin_Phys( t, &b );
	long rows = 0, differ = 0, caught = 0;
	for ( int tick = 0; tick < 240; ++tick )
	{
		lpIcTwin_Step( t );
		for ( int k = s.first; k < s.count; ++k, ++rows )
		{
			int iw;
			lpIWorld* w = lpPhys_IntegerWorld( p, b[k], &iw );
			double c[3], q[4], v[3], o[3];
			lpIw_GetPosition( w, iw, c ), lpIw_GetRotation( w, iw, q ), lpIw_GetVelocity( w, iw, v, o );
			lpPos pc = lpPhys_GetWorldCenter( p, b[k] );
			lpWorldTransform x = lpPhys_GetTransform( p, b[k] );
			lpVec3 pv = lpPhys_GetLinearVelocity( p, b[k] ), pw = lpPhys_GetAngularVelocity( p, b[k] );
			float want[13] = { (float)c[0], (float)c[1], (float)c[2], (float)q[0], (float)q[1], (float)q[2], (float)q[3],
							   (float)v[0], (float)v[1], (float)v[2], (float)o[0], (float)o[1], (float)o[2] };
			float got[13] = { pc.x, pc.y, pc.z, x.q.v.x, x.q.v.y, x.q.v.z, x.q.s, pv.x, pv.y, pv.z, pw.x, pw.y, pw.z };
			differ += memcmp( want, got, sizeof( want ) ) != 0 ? 1 : 0;
			double unit = ldexp( 1.0, w->masses[iw].eR - LPK_S_R );
			float fault[3] = { (float)( c[0] + unit ), (float)( c[1] + unit ), (float)( c[2] + unit ) };
			caught += memcmp( fault, got, sizeof( fault ) ) != 0 ? 1 : 0;
		}
	}
	lpIcTwin_Destroy( t );
	printf( "  poses: %ld rows (pile200, 240 ticks), 0 ties, %ld differ; the one-unit fault caught on %ld (%.1f%%)\n",
			rows, differ, caught, 100.0 * (double)caught / (double)rows );
	ENSURE( differ == 0 && caught > 0 );
	return 0;
}

typedef struct IpPair
{
	int a, b;
	float separation; // the least
} IpPair;

static int IpComparePairs( const void* x, const void* y )
{
	const IpPair* a = (const IpPair*)x;
	const IpPair* b = (const IpPair*)y;
	return a->a != b->a ? ( a->a > b->a ) - ( a->a < b->a ) : ( a->b > b->b ) - ( a->b < b->b );
}

// The touching pairs of the scene's dynamic bodies, sorted, each once at its least separation
static int IpTouching( lpIcTwin* t, const IpScene* s, IpPair* out )
{
	const lpPhysBody* b;
	lpPhys* p = lpIcTwin_Phys( t, &b );
	int n = 0;
	for ( int k = s->first; k < s->count; ++k )
	{
		const lpPhysContact* c;
		int m = lpPhys_GetBodyContacts( p, b[k], &c );
		for ( int j = 0; j < m; ++j )
		{
			int lo = c[j].piece < c[j].other ? c[j].piece : c[j].other, hi = c[j].piece ^ c[j].other ^ lo;
			bool found = false;
			for ( int i = n - 1; i >= 0 && !found; --i )
			{
				found = out[i].a == lo && out[i].b == hi;
				out[i].separation = found ? fminf( out[i].separation, c[j].separation ) : out[i].separation;
			}
			if ( !found )
			{
				out[n++] = (IpPair){ lo, hi, c[j].separation };
			}
		}
	}
	qsort( out, (size_t)n, sizeof( IpPair ), IpComparePairs );
	return n;
}

// The pairs in one set only: ties (a least separation within the band of the speculative distance), else counted
static void IpJudgePairs( const IpPair* x, int nx, const IpPair* y, int ny, int* ties, int* untied )
{
	for ( int i = 0, j = 0; i < nx || j < ny; )
	{
		int order = i == nx ? 1 : j == ny ? -1 : IpComparePairs( x + i, y + j );
		if ( order == 0 )
		{
			i += 1, j += 1;
			continue;
		}
		const IpPair* one = order < 0 ? x + i : y + j;
		bool tie = one->separation >= IP_SPECULATIVE - IP_BAND;
		*ties += tie ? 1 : 0, *untied += tie ? 0 : 1;
		i += order < 0 ? 1 : 0, j += order > 0 ? 1 : 0;
	}
}

// Row 2, touching: the touching sets equal Box3D's outside ties on a resting stack and on pile200, both posed where the
// integer engine settled them (4 s, 8 s) and stepped once from rest; fault: a touching pair dropped
static int TestIphysTouching( void )
{
	static IpScene s;
	static IpPair xi[2048], xb[2048];
	for ( int which = 0; which < 2; ++which )
	{
		lpIcTwin* settle = IpMake( &s, which, true, true, 1000.0f );
		for ( int tick = 0; tick < 240 * ( which + 1 ); ++tick )
		{
			lpIcTwin_Step( settle );
		}
		lpIcTwin* ti = IpPosed( &s, settle, true, false, 1000.0f );
		lpIcTwin* tb = IpPosed( &s, settle, false, false, 1000.0f );
		lpIcTwin_Step( ti ), lpIcTwin_Step( tb );
		int ni = IpTouching( ti, &s, xi ), nb = IpTouching( tb, &s, xb ), ties = 0, untied = 0, faultTies = 0, caught = 0;
		IpJudgePairs( xi, ni, xb, nb, &ties, &untied );
		int drop = 0; // the fault: the first pair both have, outside the band, dropped from the integer set
		while ( drop < ni && xi[drop].separation >= IP_SPECULATIVE - IP_BAND )
		{
			drop += 1;
		}
		memmove( xi + drop, xi + drop + 1, (size_t)( ni - drop - 1 ) * sizeof( IpPair ) );
		IpJudgePairs( xi, ni - 1, xb, nb, &faultTies, &caught );
		printf( "  touching (%s): %d pairs on the core, %d on Box3D, %d ties (%.1f%%), %d untied; a pair dropped: %d "
				"untied\n",
				which ? "pile200 at 8 s" : "stack10 at 4 s", ni, nb, ties, 100.0 * ties / ( nb > 0 ? nb : 1 ), untied,
				caught );
		ENSURE( untied == 0 && ties * 20 <= nb && caught == untied + 1 );
		lpIcTwin_Destroy( settle ), lpIcTwin_Destroy( ti ), lpIcTwin_Destroy( tb );
	}
	return 0;
}

typedef struct IpTick
{
	lpPhysHit hits[64];
	lpPhysMove moves[64];
	int hitCount, moveCount;
} IpTick;

// A hit is a tie when its speed lies within 1 mm/s of the threshold, its pair is reported twice, or its pair's least
// separation (the engine that has it, this tick) lies within the band of the speculative distance
static bool IpHitTie( const IpTick* x, int k, lpIcTwin* t, const IpScene* s, float threshold )
{
	const lpPhysHit* h = x->hits + k;
	int twice = 0;
	for ( int j = 0; j < x->hitCount; ++j )
	{
		twice += x->hits[j].pair == h->pair ? 1 : 0;
	}
	static IpPair pairs[512];
	int n = IpTouching( t, s, pairs );
	float least = -1.0f;
	for ( int j = 0; j < n; ++j )
	{
		least = pairs[j].a == h->pieceA && pairs[j].b == h->pieceB ? pairs[j].separation : least;
	}
	return fabsf( h->speed - threshold ) <= 0.001f || twice > 1 || least >= IP_SPECULATIVE - IP_BAND;
}

// One tick's hits judged: the reports in one engine only (by pair), then those both have in another order
static void IpJudgeHits( const IpTick* x, const IpTick* y, lpIcTwin* tx, lpIcTwin* ty, const IpScene* s, float h,
						 int* ties, int* untied )
{
	for ( int side = 0; side < 2; ++side )
	{
		const IpTick* a = side ? y : x;
		const IpTick* b = side ? x : y;
		for ( int k = 0; k < a->hitCount; ++k )
		{
			bool found = false;
			for ( int j = 0; j < b->hitCount && !found; ++j )
			{
				found = b->hits[j].pair == a->hits[k].pair;
			}
			bool tie = !found && IpHitTie( a, k, side ? ty : tx, s, h );
			*ties += !found && tie ? 1 : 0, *untied += !found && !tie ? 1 : 0;
		}
	}
	for ( int k = 0; k < x->hitCount && k < y->hitCount && x->hitCount == y->hitCount; ++k )
	{
		bool tie = IpHitTie( x, k, tx, s, h ) || IpHitTie( y, k, ty, s, h );
		bool swapped = x->hits[k].pair != y->hits[k].pair;
		*ties += swapped && tie ? 1 : 0, *untied += swapped && !tie ? 1 : 0;
	}
}

static int IpMovesDiffer( const IpTick* x, const IpTick* y )
{
	int n = x->moveCount != y->moveCount ? 1 : 0;
	for ( int k = 0; k < x->moveCount && k < y->moveCount; ++k )
	{
		n += x->moves[k].body != y->moves[k].body || x->moves[k].fellAsleep != y->moves[k].fellAsleep ? 1 : 0;
	}
	return n;
}

static void IpRecord( lpIcTwin* t, IpTick* r )
{
	const lpPhysBody* b;
	lpPhys* p = lpIcTwin_Phys( t, &b );
	const lpPhysHit* h;
	const lpPhysMove* m;
	r->hitCount = lpPhys_GetHits( p, &h );
	r->moveCount = lpPhys_GetMoves( p, &m );
	LP_ASSERT( r->hitCount <= 64 && r->moveCount <= 64 );
	r->hitCount > 0 ? (void)memcpy( r->hits, h, (size_t)r->hitCount * sizeof( lpPhysHit ) ) : (void)0; // h NULL at 0
	r->moveCount > 0 ? (void)memcpy( r->moves, m, (size_t)r->moveCount * sizeof( lpPhysMove ) ) : (void)0;
}

// The drop scenes (a ground and 24 boxes of three shapes, from 0.3 to 1.45 m, level or turned, two at each height so
// hits share a tick), sleep off, hits at 1 m/s, on the core (t[0]) and Box3D; mixed: the ground's and the even boxes'
// hit events off
static void IpDrop( lpIcTwin* t[2], IpScene* s, bool mixed )
{
	static const double half[3][3] = { { 0.25, 0.25, 0.25 }, { 0.5, 0.1, 0.5 }, { 0.1, 0.5, 0.1 } };
	for ( int e = 0; e < 2; ++e )
	{
		lpIwDef d = IpDef( false );
		t[e] = lpIcTwin_CreatePhys( &d, e == 0, 1.0f );
		s->defs[0] = lpIcBox( 20, 0.5, 20, 0, -0.5, 0, 0 );
		for ( int k = 0; k < 24; ++k )
		{
			const double* h = half[k % 3];
			lpIwBodyDef b = lpIcBox( h[0], h[1], h[2], -15.0 + 2.5 * ( k % 12 ), h[1] + 0.3 + 0.1 * ( k / 2 ),
									 k < 12 ? -3.0 : 3.0, 1000 );
			lpCosSin cs = lpComputeCosSin( k % 4 == 3 ? 0.15f : 0.0f ); // a quarter turned 0.3 about z: an edge first
			b.q[2] = cs.sine, b.q[3] = cs.cosine;
			s->defs[k + 1] = b;
		}
		s->count = 25, s->first = 1;
		for ( int k = 0; k < s->count; ++k )
		{
			lpIcTwin_SetHits( t[e], !mixed || k % 2 == 1 );
			lpIcTwin_Add( t[e], s->defs + k );
		}
	}
}

// Row 2, hits and moves: the drop scenes, each tick's hits and moves in the same order and count on both engines
// outside ties; faults: two hits swapped, two moves swapped
static int TestIphysHits( void )
{
	static IpScene s;
	lpIcTwin* t[2];
	IpDrop( t, &s, false );
	static IpTick x[2];
	int hits = 0, ties = 0, untied = 0, moves = 0, moveDiffers = 0, swapCaught = 0, swapTries = 0, moveCaught = 0;
	for ( int tick = 0; tick < 120; ++tick )
	{
		lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
		IpRecord( t[0], x + 0 ), IpRecord( t[1], x + 1 );
		hits += x[1].hitCount, moves += x[1].moveCount;
		IpJudgeHits( x + 0, x + 1, t[0], t[1], &s, 1.0f, &ties, &untied );
		moveDiffers += IpMovesDiffer( x + 0, x + 1 );
		for ( int k = 0; k + 1 < x[0].hitCount; ++k ) // the fault: two hits of other pairs swapped
		{
			if ( x[0].hits[k].pair != x[0].hits[k + 1].pair && !IpHitTie( x + 0, k, t[0], &s, 1.0f ) &&
				 !IpHitTie( x + 0, k + 1, t[0], &s, 1.0f ) )
			{
				static IpTick f;
				f = x[0];
				f.hits[k] = x[0].hits[k + 1], f.hits[k + 1] = x[0].hits[k];
				int ft = 0, fu = 0;
				IpJudgeHits( &f, x + 1, t[0], t[1], &s, 1.0f, &ft, &fu );
				swapTries += 1, swapCaught += fu > 0 ? 1 : 0;
				break;
			}
		}
		if ( x[0].moveCount >= 2 )
		{
			static IpTick f;
			f = x[0];
			f.moves[0] = x[0].moves[1], f.moves[1] = x[0].moves[0];
			moveCaught += IpMovesDiffer( &f, x + 1 ) > 0 ? 1 : 0;
		}
	}
	printf( "  hits: %d on Box3D over 2 s, %d ties (%.1f%%), %d untied; two swapped: caught on %d of %d ticks\n", hits,
			ties, 100.0 * ties / ( hits > 0 ? hits : 1 ), untied, swapCaught, swapTries );
	printf( "  moves: %d on Box3D, %d differ; two swapped: caught on %d of 120 ticks\n", moves, moveDiffers, moveCaught );
	ENSURE( hits > 0 && untied == 0 && ties * 20 <= hits && swapTries > 0 && swapCaught == swapTries );
	ENSURE( moveDiffers == 0 && moveCaught == 120 );
	lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	return 0;
}

// Row 2, hits with hit events off (phys_int.c's per-shape gate, Box3D's contact.c:791/843): the mixed drop scene, a
// pair hits on either engine only when one of its shapes has hit events, and the hits match Box3D's outside ties;
// the fault (every pair reports) is the gate's mutant, run by hand
static int TestIphysHitsOff( void )
{
	static IpScene s;
	lpIcTwin* t[2];
	IpDrop( t, &s, true );
	static IpTick x[2];
	int hits = 0, off = 0, ties = 0, untied = 0;
	for ( int tick = 0; tick < 120; ++tick )
	{
		lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
		IpRecord( t[0], x + 0 ), IpRecord( t[1], x + 1 );
		hits += x[1].hitCount;
		for ( int e = 0; e < 2; ++e )
		{
			for ( int k = 0; k < x[e].hitCount; ++k ) // the ground and the even boxes have none
			{
				off += x[e].hits[k].pieceA % 2 == 0 && x[e].hits[k].pieceB % 2 == 0 ? 1 : 0;
			}
		}
		IpJudgeHits( x + 0, x + 1, t[0], t[1], &s, 1.0f, &ties, &untied );
	}
	printf( "  hits, events off on the ground and the even boxes: %d on Box3D, %d on pairs with none, %d ties, %d "
			"untied\n",
			hits, off, ties, untied );
	ENSURE( hits > 0 && off == 0 && untied == 0 && ties * 20 <= hits );
	lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	return 0;
}

static lpPhysCastHit IpCast( lpPhys* p, const double o[3], const double d[3], double radius, const int* skip )
{
	lpPhysCastSkip k = { skip, skip ? 1 : 0, -1, false, false, true };
	lpPos origin = { (float)o[0], (float)o[1], (float)o[2] };
	lpVec3 t = { (float)d[0], (float)d[1], (float)d[2] };
	if ( radius > 0.0 )
	{
		lpVec3 at = lpVec3_zero;
		return lpPhys_CastShape( p, origin, &at, 1, (float)radius, t, lp_physQueryAll, &k );
	}
	return lpPhys_CastRay( p, origin, t, lp_physQueryAll, &k );
}

// A cast's Box3D answer is a tie when it changes with the origin moved the band across the cast (four ways), or when
// the shape behind its hit is hit within the band of it
static bool IpCastTie( lpPhys* p, const double o[3], const double d[3], double radius, lpPhysCastHit h )
{
	double len = sqrt( d[0] * d[0] + d[1] * d[1] + d[2] * d[2] );
	double u[3] = { -d[2], 0.0, d[0] }, lu = sqrt( u[0] * u[0] + u[2] * u[2] ); // across: horizontal, then up-ish
	u[0] = lu > 0 ? u[0] / lu : 1.0, u[2] = lu > 0 ? u[2] / lu : 0.0;
	double v[3] = { d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0] };
	for ( int i = 0; i < 3; ++i )
	{
		v[i] /= len;
	}
	for ( int k = 0; k < 4; ++k )
	{
		const double* a = k < 2 ? u : v;
		double s = k & 1 ? -IP_BAND : IP_BAND, m[3] = { o[0] + s * a[0], o[1] + s * a[1], o[2] + s * a[2] };
		lpPhysCastHit g = IpCast( p, m, d, radius, NULL );
		if ( g.hit != h.hit || g.piece != h.piece )
		{
			return true;
		}
	}
	lpPhysCastHit behind = h.hit ? IpCast( p, o, d, radius, &h.piece ) : h; // pieces are the bodies' indices
	return behind.hit && ( behind.fraction - h.fraction ) * len <= IP_BAND;
}

// Row 2, queries: step 4's rows through phys.h on pile200 posed where the core settled it (8 s): 2,000 rays and 500
// casts of a 5 cm ball, each bit-equal to lpIw_CastRay / lpIw_CastShape's and as Box3D's (hit, piece, the stop
// within the band) outside ties; 300 boxes' pieces equal lpIw_OverlapBox's, each within 2 cm of the box by its
// bounds; faults: a cast's stop 1 mm long, a box's piece dropped
static int TestIphysQueries( void )
{
	static IpScene s;
	lpIcTwin* settle = IpMake( &s, 1, true, true, 1000.0f );
	for ( int tick = 0; tick < 480; ++tick )
	{
		lpIcTwin_Step( settle );
	}
	lpIcTwin* ti = IpPosed( &s, settle, true, false, 1000.0f );
	lpIcTwin* tb = IpPosed( &s, settle, false, false, 1000.0f );
	const lpPhysBody *bi, *bb;
	lpPhys* pi = lpIcTwin_Phys( ti, &bi );
	lpPhys* pb = lpIcTwin_Phys( tb, &bb );
	int iw;
	lpIWorld* w = lpPhys_IntegerWorld( pi, bi[0], &iw );
	lpRandom r;
	lpRandom_Seed( &r, 12, 1 );
	int casts = 0, ties = 0, untied = 0, exact = 0, faultCaught = 0, faultRows = 0;
	for ( int k = 0; k < 2500; ++k, ++casts )
	{
		double radius = k < 2000 ? 0.0 : 0.05, o[3], d[3];
		for ( int i = 0; i < 3; ++i )
		{
			double a = lpRandom_Float( &r );
			o[i] = i == 1 ? 0.2 + 5.0 * a : -2.4 + 4.8 * a;
		}
		for ( int i = 0; i < 3; ++i )
		{
			double a = lpRandom_Float( &r );
			d[i] = i == 1 ? -1.0 - 4.0 * a : -3.0 + 6.0 * a;
		}
		lpPhysCastHit hi = IpCast( pi, o, d, radius, NULL ), hb = IpCast( pb, o, d, radius, NULL );
		lpIwSkip none = { NULL, 0, -1, false, true };
		lpIwFilter all = { ~0ull, ~0ull };
		double of[3] = { (float)o[0], (float)o[1], (float)o[2] }, df[3] = { (float)d[0], (float)d[1], (float)d[2] };
		lpIwHit h = radius > 0.0 ? lpIw_CastShape( w, of, (float)radius, df, all, &none )
								 : lpIw_CastRay( w, of, df, all, &none );
		float want[8] = { h.hit ? (float)h.fraction : FLT_MAX, (float)h.point[0], (float)h.point[1], (float)h.point[2],
						  (float)h.normal[0], (float)h.normal[1], (float)h.normal[2], (float)( h.hit ? h.shape.key : -1 ) };
		float got[8] = { hi.fraction, hi.point.x, hi.point.y, hi.point.z,
						 hi.normal.x, hi.normal.y, hi.normal.z, (float)hi.piece };
		exact += hi.hit == h.hit && memcmp( want, got, sizeof( want ) ) == 0 ? 1 : 0;
		double len = sqrt( d[0] * d[0] + d[1] * d[1] + d[2] * d[2] );
		bool same = hi.hit == hb.hit && hi.piece == hb.piece &&
					( !hi.hit || fabs( hi.fraction - hb.fraction ) * len <= IP_BAND );
		bool tie = !same && IpCastTie( pb, o, d, radius, hb );
		ties += tie ? 1 : 0, untied += !same && !tie ? 1 : 0;
		if ( same && hi.hit ) // the fault: the core's stop 1 mm long
		{
			faultRows += 1;
			faultCaught += fabs( hi.fraction + 0.001 / len - hb.fraction ) * len > IP_BAND ? 1 : 0;
		}
	}
	int boxes = 0, boxExact = 0, far = 0, dropCaught = 0;
	for ( int k = 0; k < 300; ++k, ++boxes )
	{
		double c[3], e[3];
		for ( int i = 0; i < 3; ++i )
		{
			double a = lpRandom_Float( &r );
			c[i] = i == 1 ? 0.2 + 2.0 * a : -2.4 + 4.8 * a;
		}
		for ( int i = 0; i < 3; ++i )
		{
			e[i] = 0.05 + 0.4 * lpRandom_Float( &r );
		}
		lpAABB box = { { (float)( c[0] - e[0] ), (float)( c[1] - e[1] ), (float)( c[2] - e[2] ) },
					   { (float)( c[0] + e[0] ), (float)( c[1] + e[1] ), (float)( c[2] + e[2] ) } };
		const int* found;
		int n = lpPhys_OverlapBox( pi, box, lp_physQueryAll, &found );
		const lpIwShapeRef* refs;
		double lo[3] = { box.lowerBound.x, box.lowerBound.y, box.lowerBound.z };
		double hi[3] = { box.upperBound.x, box.upperBound.y, box.upperBound.z };
		int m = lpIw_OverlapBox( w, lo, hi, (lpIwFilter){ ~0ull, ~0ull }, &refs );
		bool equal = n == m;
		for ( int j = 0; j < n && equal; ++j )
		{
			equal = found[j] == refs[j].key;
		}
		boxExact += equal ? 1 : 0;
		for ( int j = 0; j < n; ++j )
		{
			lpAABB b = lpPhys_GetBounds( pi, bi[found[j]] );
			bool apart = b.lowerBound.x > box.upperBound.x + 0.02f || b.upperBound.x < box.lowerBound.x - 0.02f ||
						 b.lowerBound.y > box.upperBound.y + 0.02f || b.upperBound.y < box.lowerBound.y - 0.02f ||
						 b.lowerBound.z > box.upperBound.z + 0.02f || b.upperBound.z < box.lowerBound.z - 0.02f;
			far += apart ? 1 : 0;
		}
		dropCaught += n > 0 && n - 1 != m ? 1 : 0; // the fault: the core's first piece dropped (n > 0 rows)
		dropCaught += n == 0 ? 1 : 0;
	}
	printf( "  queries: %d casts (2,000 rays, 500 balls), %d bit-equal to the core's, %d ties (%.1f%%), %d untied; the "
			"1 mm fault caught on %d of %d\n",
			casts, exact, ties, 100.0 * ties / casts, untied, faultCaught, faultRows );
	printf( "  boxes: %d, %d equal to the core's, %d members past 2 cm by their bounds; a piece dropped caught on %d\n",
			boxes, boxExact, far, dropCaught );
	ENSURE( exact == casts && untied == 0 && ties * 20 <= casts && faultCaught == faultRows && faultRows > 0 );
	ENSURE( boxExact == boxes && far == 0 && dropCaught == boxes );
	lpIcTwin_Destroy( settle ), lpIcTwin_Destroy( ti ), lpIcTwin_Destroy( tb );
	return 0;
}

static int IpCompareInts( const void* a, const void* b )
{
	int x = *(const int*)a, y = *(const int*)b;
	return ( x > y ) - ( x < y );
}

// The bodies a call reported touched since lpPhys_ClearTouched, sorted, once each
static int IpTouched( lpPhys* p, int* out, int capacity )
{
	static uint8_t seen[IP_BODIES];
	const int* t;
	int n = lpPhys_GetTouched( p, &t ), m = 0;
	memset( seen, 0, sizeof( seen ) );
	for ( int k = 0; k < n; ++k ) // a body touched once a row: kept once; past the buffer a failure, never a write
	{
		if ( t[k] < 0 || t[k] >= IP_BODIES || m >= capacity )
		{
			return -1;
		}
		out[m] = t[k];
		m += seen[t[k]] ? 0 : 1;
		seen[t[k]] = 1;
	}
	qsort( out, (size_t)m, sizeof( int ), IpCompareInts );
	return m;
}

// The core's rows (the next step's carried, rows and kept) of bodies other than iw, hashed in order
static uint64_t IpOtherRows( const lpIWorld* w, int iw )
{
	uint64_t h = 0xCBF29CE484222325ull;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		if ( (int)w->prev[k].bodyA != iw && (int)w->prev[k].bodyB != iw )
		{
			h = lpMix64( h ^ w->prevKeys[k] );
			const uint8_t* b = (const uint8_t*)( w->prev + k );
			for ( size_t i = 0; i < sizeof( lpkManifold ); ++i )
			{
				h = ( h ^ b[i] ) * 0x100000001B3ull;
			}
		}
	}
	return h;
}

// Every other body's motion, hashed; its sleep in awake (asleep 0, awake 1)
static uint64_t IpOthers( lpPhys* p, const lpPhysBody* b, const IpScene* s, int skip, uint8_t* awake )
{
	uint64_t h = 0;
	for ( int k = s->first; k < s->count; ++k )
	{
		if ( k != skip )
		{
			lpWorldTransform x;
			lpVec3 v, w;
			lpPhys_GetMotion( p, b[k], &x, &v, &w );
			float f[13] = { x.p.x, x.p.y, x.p.z, x.q.v.x, x.q.v.y, x.q.v.z, x.q.s, v.x, v.y, v.z, w.x, w.y, w.z };
			uint32_t u[13];
			memcpy( u, f, sizeof( u ) );
			awake[k] = lpPhys_IsAwake( p, b[k] ) ? 1 : 0;
			for ( int i = 0; i < 13; ++i )
			{
				h = lpMix64( h ^ u[i] );
			}
		}
	}
	return h;
}

// Row 2, a body's type (lpPhys_SetDynamic, ruling 3 on phys_int): turned static, a body reports touched what Box3D's
// does (itself, its touching partners, a sleeping island it wakes), and on the core every other body's motion and rows
// are as they were, and each is awake after the call only if it was or was reported touched (woken). On pile200 posed
// where the core settled it, stepped once (awake), six bodies; on stack10 asleep on both engines, three. Faults: a body
// not touched reported touched; every row's partner reported touched (the unfiltered line: touched as Box3D's on 0)
static int TestIphysSetDynamic( void )
{
	static IpScene s;
	static int ti[IP_BODIES + 1], tb[IP_BODIES + 1];
	static uint8_t before[IP_BODIES], after[IP_BODIES];
	int rows = 0, same = 0, kept = 0, caught = 0, asleep = 0;
	lpIcTwin* settle = IpMake( &s, 1, true, true, 1000.0f );
	for ( int tick = 0; tick < 480; ++tick )
	{
		lpIcTwin_Step( settle );
	}
	for ( int row = 0; row < 9; ++row, ++rows )
	{
		int which = row < 6 ? 1 : 0, k = which ? 5 + 37 * row : 2 + 3 * ( row - 6 );
		lpIcTwin* t[2];
		for ( int e = 0; e < 2; ++e )
		{
			t[e] = which ? IpPosed( &s, settle, e == 0, true, 1000.0f ) : IpMake( &s, 0, e == 0, true, 1000.0f );
			for ( int tick = 0; tick < ( which ? 1 : 400 ); ++tick )
			{
				lpIcTwin_Step( t[e] );
			}
		}
		const lpPhysBody *bi, *bb;
		lpPhys* pi = lpIcTwin_Phys( t[0], &bi );
		lpPhys* pb = lpIcTwin_Phys( t[1], &bb );
		asleep += !lpPhys_IsAwake( pi, bi[k] ) && !lpPhys_IsAwake( pb, bb[k] ) ? 1 : 0;
		int iw;
		const lpIWorld* w = lpPhys_IntegerWorld( pi, bi[k], &iw );
		uint64_t others = IpOthers( pi, bi, &s, k, before ), otherRows = IpOtherRows( w, iw );
		lpPhys_ClearTouched( pi ), lpPhys_ClearTouched( pb );
		lpPhys_SetDynamic( pi, bi[k], false ), lpPhys_SetDynamic( pb, bb[k], false );
		int ni = IpTouched( pi, ti, IP_BODIES ), nb = IpTouched( pb, tb, IP_BODIES ); // ti[ni]: the fault's slot
		ENSURE( ni >= 0 && nb >= 0 );
		bool equal = ni == nb && memcmp( ti, tb, (size_t)ni * sizeof( int ) ) == 0;
		same += equal ? 1 : 0;
		bool woke = true;
		uint64_t now = IpOthers( pi, bi, &s, k, after );
		for ( int j = s.first; j < s.count; ++j )
		{
			bool told = bsearch( &j, ti, (size_t)ni, sizeof( int ), IpCompareInts ) != NULL;
			woke = woke && ( j == k || after[j] == ( before[j] || told ) );
		}
		kept += now == others && IpOtherRows( w, iw ) == otherRows && woke ? 1 : 0;
		ti[ni] = s.count; // the fault: a body not reported (none has that index), reported
		caught += ni + 1 != nb || memcmp( ti, tb, (size_t)nb * sizeof( int ) ) != 0 ? 1 : 0;
		if ( !equal )
		{
			printf( "  %s body %d: the core reports %d touched, Box3D %d\n", which ? "pile200" : "stack10", k, ni, nb );
		}
		lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	}
	lpIcTwin_Destroy( settle );
	printf( "  a body turned static: %d rows (%d asleep), 0 ties; touched as Box3D's on %d, the others' motion, sleep "
			"and rows kept on %d; a body touched besides: caught on %d\n",
			rows, asleep, same, kept, caught );
	ENSURE( same == rows && kept == rows && caught == rows && asleep == 3 );
	return 0;
}

// The touching pairs (sorted, as IpTouching's) the table refuses
static int IpRefusedTouching( const IpPair* x, int n, const uint8_t* classOf, const uint32_t* solve )
{
	int refused = 0;
	for ( int k = 0; k < n; ++k )
	{
		refused += solve[classOf[x[k].a]] >> classOf[x[k].b] & 1u ? 0 : 1;
	}
	return refused;
}

// Row 2, collision classes (step 5a2's F, §3's class-pair table: phys.h's pairClass, looked up each step), on the
// engine's table (lpDefaultWorldDef's pairModes), light bodies asking it, each row stepped once on both engines from
// the same state: the touching sets equal Box3D's outside ties, and no pair the table refuses touches on either. Rows:
// (a) pile200 posed where the core settled it (8 s), every third rock light; (b) then rocks touching full ones demoted
// to light, their shapes made again (lpRecreateShapes: Box3D asks again); (c) then the full rocks within reach of a
// light one frozen (lpFreezeBody: static rubble, a type change); (d) stack10 asleep on both, its middle box demoted.
// The faults are the mutants run by hand: a pair's verdict kept from its birth (b), the classes read after the step
// (b, c), light against full not refused (a), a refused pair's row carried (d)
static int TestIphysPairClasses( void )
{
	static IpScene s;
	static IpPair xi[2048], xb[2048];
	static uint8_t classOf[2][IP_BODIES];
	lpWorldDef wd = lpDefaultWorldDef();
	uint32_t solve[LP_PHYS_CLASSES] = { 0 };
	for ( int a = 0; a < LP_PAIR_CLASSES; ++a )
	{
		for ( int b = 0; b < LP_PAIR_CLASSES; ++b )
		{
			solve[a] |= wd.pairModes[a][b] == lp_modeSolve ? 1u << b : 0u;
		}
	}
	lpIcTwin* settle = IpMake( &s, 1, true, true, 1000.0f );
	for ( int tick = 0; tick < 480; ++tick )
	{
		lpIcTwin_Step( settle );
	}
	int pairs = 0, ties = 0, untied = 0, refused = 0, reach = 0;
	for ( int which = 0; which < 2; ++which )
	{
		lpIcTwin* t[2];
		const lpPhysBody* b[2];
		lpPhys* p[2];
		static IpScene stack;
		for ( int e = 0; e < 2; ++e )
		{
			for ( int k = 0; k < IP_BODIES; ++k )
			{
				bool light = which == 0 && k >= s.first && k % 3 == 0;
				classOf[e][k] = (uint8_t)( k < ( which ? 1 : s.first ) ? lp_pairGround : light ? lp_pairLight : lp_pairFull );
			}
			lpIwDef d = IpDef( which == 1 );
			t[e] = lpIcTwin_CreateClassed( &d, e == 0, classOf[e], solve, 1u << lp_pairLight );
			const IpScene* from = which ? &stack : &s;
			if ( which )
			{
				stack.defs[0] = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
				for ( int i = 0; i < 10; ++i )
				{
					stack.defs[i + 1] = lpIcBox( 0.25, 0.25, 0.25, 0, 0.25 + 0.5 * i, 0, 1000 );
				}
				stack.count = 11, stack.first = 1;
			}
			const lpPhysBody* sb;
			lpPhys* sp = lpIcTwin_Phys( settle, &sb );
			for ( int k = 0; k < from->count; ++k )
			{
				lpIwBodyDef bd = from->defs[k];
				if ( which == 0 && k >= s.first )
				{
					lpWorldTransform x = lpPhys_GetTransform( sp, sb[k] );
					double pp[3] = { x.p.x, x.p.y, x.p.z }, q[4] = { x.q.v.x, x.q.v.y, x.q.v.z, x.q.s };
					memcpy( bd.p, pp, sizeof( pp ) ), memcpy( bd.q, q, sizeof( q ) );
				}
				lpIcTwin_Add( t[e], &bd );
			}
			p[e] = lpIcTwin_Phys( t[e], &b[e] );
			for ( int tick = 0; tick < ( which ? 400 : 0 ); ++tick )
			{
				lpIcTwin_Step( t[e] );
			}
		}
		const IpScene* sc = which ? &stack : &s;
		for ( int row = 0; row < ( which ? 1 : 3 ); ++row )
		{
			if ( which == 0 && row > 0 ) // (b) and (c) from the core's touching set of the last row
			{
				int n = IpTouching( t[0], sc, xi );
				for ( int k = 0; k < n; ++k )
				{
					int lo = xi[k].a, hi = xi[k].b;
					bool demote = row == 1 && lo >= s.first && lo % 5 == 0 && classOf[0][lo] == lp_pairFull &&
								  classOf[0][hi] == lp_pairFull;
					for ( int e = 0; e < 2 && demote; ++e )
					{
						classOf[e][lo] = lp_pairLight;
						lpIcTwin_Recreate( t[e], lo );
					}
				}
				for ( int k = sc->first; k < sc->count && row == 2; ++k )
				{
					bool byLight = false;
					lpAABB box = lpPhys_GetBounds( p[0], b[0][k] );
					for ( int j = sc->first; j < sc->count && classOf[0][k] == lp_pairFull && !byLight; ++j )
					{
						lpAABB o = lpPhys_GetBounds( p[0], b[0][j] );
						byLight = classOf[0][j] == lp_pairLight && box.lowerBound.x <= o.upperBound.x &&
							   o.lowerBound.x <= box.upperBound.x && box.lowerBound.y <= o.upperBound.y &&
							   o.lowerBound.y <= box.upperBound.y && box.lowerBound.z <= o.upperBound.z &&
							   o.lowerBound.z <= box.upperBound.z;
					}
					for ( int e = 0; e < 2 && byLight && k % 2 == 0; ++e )
					{
						classOf[e][k] = lp_pairRubble;
						lpPhys_SetDynamic( p[e], b[e][k], false );
					}
				}
			}
			if ( which == 1 )
			{
				for ( int e = 0; e < 2; ++e )
				{
					ENSURE( !lpPhys_IsAwake( p[e], b[e][5] ) );
					classOf[e][5] = lp_pairLight;
					lpIcTwin_Recreate( t[e], 5 );
				}
			}
			lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
			int ni = IpTouching( t[0], sc, xi ), nb = IpTouching( t[1], sc, xb ), rowTies = 0, rowUntied = 0;
			IpJudgePairs( xi, ni, xb, nb, &rowTies, &rowUntied );
			int ri = IpRefusedTouching( xi, ni, classOf[0], solve ), rb = IpRefusedTouching( xb, nb, classOf[1], solve );
			int light = 0;
			for ( int k = sc->first; k < sc->count; ++k )
			{
				light += classOf[0][k] == lp_pairLight ? 1 : 0;
			}
			printf( "  classes (%c): %d light, %d pairs on the core, %d on Box3D, %d ties, %d untied; refused pairs "
					"touching: %d, %d\n",
					'a' + ( which ? 3 : row ), light, ni, nb, rowTies, rowUntied, ri, rb );
			pairs += nb, ties += rowTies, untied += rowUntied, refused += ri + rb;
		}
		lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	}
	// the table acts: the pairs it refuses touch when nobody asks it (row a's classes, the same poses, unclassed)
	lpIcTwin* plain = IpPosed( &s, settle, true, false, 1000.0f );
	lpIcTwin_Step( plain );
	for ( int k = 0; k < IP_BODIES; ++k )
	{
		classOf[0][k] = (uint8_t)( k < s.first ? lp_pairGround : k % 3 == 0 ? lp_pairLight : lp_pairFull );
	}
	reach = IpRefusedTouching( xi, IpTouching( plain, &s, xi ), classOf[0], solve );
	printf( "  classes: %d pairs on Box3D, %d ties (%.1f%%), %d untied, %d refused pairs touching; %d the table "
			"refuses touch unasked\n",
			pairs, ties, 100.0 * ties / ( pairs > 0 ? pairs : 1 ), untied, refused, reach );
	ENSURE( untied == 0 && refused == 0 && ties * 20 <= pairs && reach > 0 );
	lpIcTwin_Destroy( plain ), lpIcTwin_Destroy( settle );
	return 0;
}

// Two bodies touch (a contact between them on the first's list)
static bool IpPairTouches( lpIcTwin* t, int a, int b )
{
	const lpPhysBody* body;
	lpPhys* p = lpIcTwin_Phys( t, &body );
	const lpPhysContact* c;
	int n = lpPhys_GetBodyContacts( p, body[a], &c );
	bool found = false;
	for ( int k = 0; k < n; ++k )
	{
		found = found || c[k].other == b;
	}
	return found;
}

// Row 2, joints (step 5a2's J: step 3b's joints through phys.h), each row on both engines from the same defs, sleep
// off but in (e). (a) a 1 x 0.1 x 0.1 m beam (10 kg) hinged at its end 2 m up, its motor at 1 rad/s and 500 N m
// (lpPhys_SetHingeMotor, _SetMotorMaxTorque); (b) the beam on a ball joint, its motor at 1 rad/s about y (its torque
// read as link.c reads it, each axis under the hinge's bar); (c) a 0.2 m
// cube on a 1 m rope from a static anchor with no shape (link.c's), released level; (f) the beam of two halves on a
// free hinge, the half at the hinge dropped at 0.5 s (the body made again: its joint's frame kept from the origin);
// sampled every 0.25 s for 2 s: the
// hinge's angle within 0.02 rad of Box3D's, its motor torque within 2% + 1 N m, the beam's and the cube's centres
// within 2 cm (step 3's weld bars). (d) two cubes side by side on the ground, on a rope (collideConnected: they touch
// on both), and two on a weld (they never do). (e) two cubes asleep on the ground: a weld made keeps them asleep;
// valid and its bodies as Box3D's on every call; destroyed without a wake they sleep on, with one they wake, as on
// Box3D. No ties (no limits). The faults are the mutants run by hand: collideConnected ignored (d), a hinge motor's
// sign flipped (a), a destroy that does not wake (e), a remade body's joint frames left (f)
static int TestIphysJoints( void )
{
	double worst[4] = { 0, 0, 0, 0 }, worstTorque = 0, worstBall = 0;
	int samples = 0, misses = 0;
	static lpIwShapeDef halves[2];
	for ( int k = 0; k < 2; ++k )
	{
		lpIwBodyDef h = lpIcBox( 0.25, 0.05, 0.05, k ? 0.25 : -0.25, 0, 0, 1000 );
		memset( halves + k, 0, sizeof( halves[k] ) );
		memcpy( halves[k].half, h.half, sizeof( h.half ) ), memcpy( halves[k].p, h.p, sizeof( h.p ) );
		halves[k].q[3] = 1, halves[k].density = 1000, halves[k].friction = 0.6, halves[k].key = 1;
	}
	for ( int row = 0; row < 4; ++row )
	{
		lpIcTwin* t[2];
		int joint = 0, body = 1;
		for ( int e = 0; e < 2; ++e )
		{
			lpIwDef d = IpDef( false );
			t[e] = lpIcTwin_CreatePhys( &d, e == 0, 1000.0f );
			lpIwBodyDef ground = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
			lpIcTwin_Add( t[e], &ground );
			lpIwBodyDef b = row != 2 ? lpIcBox( 0.5, 0.05, 0.05, 0.5, 2.0, 0, 1000 ) : lpIcBox( 0.1, 0.1, 0.1, 4, 3, 0, 1000 );
			b.shapes = row == 3 ? halves : NULL, b.shapeCount = row == 3 ? 2 : 0;
			lpIwJointDef jd = lpIw_DefaultJointDef();
			jd.bodyA = 0;
			if ( row == 2 )
			{
				lpIwBodyDef anchor = lpIcBox( 0.5, 0.5, 0.5, 3, 3, 0, 0 );
				anchor.empty = true;
				jd.bodyA = lpIcTwin_Add( t[e], &anchor );
			}
			body = lpIcTwin_Add( t[e], &b );
			jd.bodyB = body, jd.type = row == 1 ? LPK_JOINT_BALL : row == 2 ? LPK_JOINT_ROPE : LPK_JOINT_HINGE;
			jd.pA[1] = row != 2 ? 2.0 : 0.0, jd.pB[0] = row != 2 ? -0.5 : 0.0, jd.motor = row < 2, jd.length = 1.0;
			joint = lpIcTwin_AddJoint( t[e], &jd );
			const lpPhysBody* pb;
			lpPhys* p = lpIcTwin_Phys( t[e], &pb );
			lpPhysJoint j;
			lpIcTwin_Joint( t[e], joint, &j );
			if ( row == 0 )
			{
				lpPhys_SetHingeMotor( p, j, 1.0f ), lpPhys_SetMotorMaxTorque( p, j, 500.0f );
			}
			if ( row == 1 )
			{
				lpPhys_SetBallMotor( p, j, ( lpVec3 ){ 0.0f, 1.0f, 0.0f } ), lpPhys_SetMotorMaxTorque( p, j, 500.0f );
			}
		}
		for ( int tick = 1; tick <= 120; ++tick )
		{
			lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
			for ( int e = 0; e < 2 && row == 3 && tick == 30; ++e )
			{
				lpIcTwin_DropShape( t[e], body ); // the half at the hinge: the centre moves, the joint's frame stays
			}
			if ( tick % 15 != 0 )
			{
				continue;
			}
			lpIcBodyRead r[2] = { lpIcTwin_Read( t[0], body ), lpIcTwin_Read( t[1], body ) };
			double dp = sqrt( ( r[0].p[0] - r[1].p[0] ) * ( r[0].p[0] - r[1].p[0] ) +
							  ( r[0].p[1] - r[1].p[1] ) * ( r[0].p[1] - r[1].p[1] ) +
							  ( r[0].p[2] - r[1].p[2] ) * ( r[0].p[2] - r[1].p[2] ) );
			worst[row] = fmax( worst[row], dp );
			bool miss = dp > 0.02;
			if ( row == 0 )
			{
				const lpPhysBody* pb;
				lpPhysJoint j[2];
				lpIcTwin_Joint( t[0], joint, &j[0] ), lpIcTwin_Joint( t[1], joint, &j[1] );
				float a[2] = { lpPhys_GetHingeAngle( lpIcTwin_Phys( t[0], &pb ), j[0] ),
							   lpPhys_GetHingeAngle( lpIcTwin_Phys( t[1], &pb ), j[1] ) };
				float m[2] = { lpPhys_GetHingeMotorTorque( lpIcTwin_Phys( t[0], &pb ), j[0] ),
							   lpPhys_GetHingeMotorTorque( lpIcTwin_Phys( t[1], &pb ), j[1] ) };
				double dm = fabs( (double)m[0] - m[1] );
				worstTorque = fmax( worstTorque, dm );
				miss = miss || fabsf( a[0] - a[1] ) > 0.02f || dm > 0.02 * fabs( (double)m[1] ) + 1.0;
				if ( tick == 120 )
				{
					printf( "  joints (a): at 2 s the hinge at %.4f rad on the core, %.4f on Box3D; torque %.2f, %.2f N m\n",
							a[0], a[1], m[0], m[1] );
				}
			}
			if ( row == 1 ) // link.c's read of a ball's motor (lpPhys_GetBallMotorTorque), each axis under the hinge's bar
			{
				const lpPhysBody* pb;
				lpPhysJoint j[2];
				lpIcTwin_Joint( t[0], joint, &j[0] ), lpIcTwin_Joint( t[1], joint, &j[1] );
				lpVec3 m[2] = { lpPhys_GetBallMotorTorque( lpIcTwin_Phys( t[0], &pb ), j[0] ),
								lpPhys_GetBallMotorTorque( lpIcTwin_Phys( t[1], &pb ), j[1] ) };
				double m0[3] = { m[0].x, m[0].y, m[0].z }, m1[3] = { m[1].x, m[1].y, m[1].z };
				for ( int k = 0; k < 3; ++k )
				{
					double dm = fabs( m0[k] - m1[k] );
					worstBall = fmax( worstBall, dm );
					miss = miss || dm > 0.02 * fabs( m1[k] ) + 1.0;
				}
			}
			samples += 1, misses += miss ? 1 : 0;
		}
		lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	}
	// (d) and (e): a rope's and a weld's bodies, touching; then a weld on two sleepers
	bool touch[2][2], records = true, woke[2][2];
	for ( int e = 0; e < 2; ++e )
	{
		lpIwDef d = IpDef( true );
		lpIcTwin* t = lpIcTwin_CreatePhys( &d, e == 0, 1000.0f );
		lpIwBodyDef ground = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
		lpIcTwin_Add( t, &ground );
		for ( int k = 0; k < 6; ++k )
		{
			lpIwBodyDef b = lpIcBox( 0.25, 0.25, 0.25, -4.0 + 3.0 * ( k / 2 ) + 0.5 * ( k % 2 ), 0.25, 0, 1000 );
			lpIcTwin_Add( t, &b );
		}
		for ( int k = 0; k < 2; ++k )
		{
			lpIwJointDef jd = lpIw_DefaultJointDef();
			jd.bodyA = 1 + 2 * k, jd.bodyB = 2 + 2 * k, jd.type = k == 0 ? LPK_JOINT_ROPE : LPK_JOINT_WELD;
			jd.pA[0] = 0.25, jd.pB[0] = -0.25, jd.length = 1.0, jd.collide = k == 0;
			lpIcTwin_AddJoint( t, &jd );
		}
		for ( int tick = 0; tick < 120; ++tick )
		{
			lpIcTwin_Step( t );
		}
		touch[e][0] = IpPairTouches( t, 1, 2 ), touch[e][1] = IpPairTouches( t, 3, 4 );
		const lpPhysBody* pb;
		lpPhys* p = lpIcTwin_Phys( t, &pb );
		bool asleep = !lpPhys_IsAwake( p, pb[5] ) && !lpPhys_IsAwake( p, pb[6] );
		for ( int k = 0; k < 2; ++k )
		{
			lpIwJointDef jd = lpIw_DefaultJointDef();
			jd.bodyA = 5, jd.bodyB = 6, jd.pA[0] = 0.25, jd.pB[0] = -0.25;
			lpPhysJoint j;
			lpIcTwin_Joint( t, lpIcTwin_AddJoint( t, &jd ), &j );
			lpPhysBody a, b;
			lpPhys_GetJointBodies( p, j, &a, &b );
			records = records && asleep && lpPhys_IsValidJoint( p, j ) && a.handle == pb[5].handle &&
					  b.handle == pb[6].handle && !lpPhys_IsAwake( p, pb[5] );
			lpPhys_DestroyJoint( p, j, k == 1 );
			records = records && !lpPhys_IsValidJoint( p, j );
			woke[e][k] = lpPhys_IsAwake( p, pb[5] ) && lpPhys_IsAwake( p, pb[6] );
		}
		lpIcTwin_Destroy( t );
	}
	printf( "  joints: %d samples, %d past the bars (worst %.1e, %.1e, %.1e, %.1e m, torque %.1e N m, the ball's %.1e "
			"N m); a rope's bodies touch %d/%d, a weld's %d/%d (core/Box3D); records %s; woken by a destroy %d/%d, %d/%d\n",
			samples, misses, worst[0], worst[1], worst[2], worst[3], worstTorque, worstBall, touch[0][0], touch[1][0],
			touch[0][1], touch[1][1], records ? "as Box3D's" : "differ", woke[0][0], woke[1][0], woke[0][1], woke[1][1] );
	ENSURE( misses == 0 && touch[0][0] && touch[1][0] && !touch[0][1] && !touch[1][1] && records );
	ENSURE( !woke[0][0] && !woke[1][0] && woke[0][1] && woke[1][1] );
	return 0;
}

// A body's contact points on its engine (lpPhys_GetBodyContacts)
static int IpPoints( lpIcTwin* t, int body )
{
	const lpPhysBody* b;
	lpPhys* p = lpIcTwin_Phys( t, &b );
	const lpPhysContact* c;
	return lpPhys_GetBodyContacts( p, b[body], &c );
}

// Row 2, spheres (step 5a2's S: world.c's balls through phys.h, each the body's one shape at the piece's centroid, off
// the body's origin), each row on both engines from the same defs, sleep off, no rolling resistance (R's): (a) a 0.3 m
// ball 0.4 m off its origin, spinning, dropped 2 m; (b) one rolling off at 3 m/s; (c) one dropped on the edge of a box
// on the ground; (d) a 0.25 m box at rest made a ball (lpMakeBall: the piece's shape made again, a sphere), pushed at
// 2 m/s; (e) a ball at rest made the box again (lpSettleBalls) and pushed at 1 m/s; sampled every 0.25 s for 2 s and
// the tick after (d)'s and (e)'s change: the centres and origins within 2 cm (step 3's weld bar), the points touching
// as Box3D's; the tick after the change the core's rows on the body all born that step (Box3D's contacts on a new shape
// are new: a carried row's warm start moves the box made a ball only 2e-4 m). (f) the class table (F's, the engine's
// pairModes) on balls (lp_pairBall) dropped on a light and a full box, as world.c asks it: every class (filters all),
// else the light's alone (a ball is full); then by hand the ball's alone (Box3D asks when either shape does: the one
// case a single shape's flag decides): each ball rests on the full box and falls through the light one on both. The
// faults are the mutants run by hand: the centre ignored or its sign flipped (a, b, c), a single shape's class flag not
// set (f, by hand), rows carried across a change of type (d, e), Remake keeping the old type (d, e)
static int TestIphysBalls( void )
{
	double worst[5] = { 0, 0, 0, 0, 0 };
	int samples = 0, misses = 0, pointMisses = 0;
	bool fresh = true;
	for ( int row = 0; row < 5; ++row )
	{
		lpIcTwin* t[2];
		int body = 1;
		for ( int e = 0; e < 2; ++e )
		{
			lpIwDef d = IpDef( false );
			t[e] = lpIcTwin_CreatePhys( &d, e == 0, 1000.0f );
			lpIwBodyDef ground = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
			lpIcTwin_Add( t[e], &ground );
			lpIwBodyDef b = lpIcBall( 0.3, -0.4, 2.0, 0.1, 1000 );
			b.c[0] = 0.4, b.c[2] = -0.1, b.w[1] = 3.0, b.w[2] = 2.0;
			if ( row == 1 )
			{
				b.p[1] = 0.3, b.v[0] = 3.0, b.w[1] = 0.0, b.w[2] = 0.0;
			}
			if ( row == 2 )
			{
				lpIwBodyDef box = lpIcBox( 0.5, 0.5, 0.5, 0, 0.5, 0, 1000 );
				lpIcTwin_Add( t[e], &box );
				b = lpIcBall( 0.25, 0.65, 2.0, 0.1, 1000 ), b.c[0] = -0.1, b.c[2] = -0.1;
			}
			if ( row >= 3 )
			{
				b = row == 3 ? lpIcBox( 0.25, 0.25, 0.25, 0, 0.25, 0, 1000 ) : lpIcBall( 0.25, 0, 0.25, 0, 1000 );
			}
			body = lpIcTwin_Add( t[e], &b );
		}
		for ( int tick = 1; tick <= 150; ++tick )
		{
			for ( int e = 0; e < 2 && row >= 3 && tick == 31; ++e ) // the change of type, then a push
			{
				lpIwBodyDef d = row == 3 ? lpIcBall( 0.25, 0, 0.25, 0, 1000 ) : lpIcBox( 0.25, 0.25, 0.25, 0, 0.25, 0, 1000 );
				lpIcTwin_Reshape( t[e], body, &d );
				const lpPhysBody* pb;
				lpPhys* p = lpIcTwin_Phys( t[e], &pb );
				lpPhys_SetLinearVelocity( p, pb[body], ( lpVec3 ){ row == 3 ? 2.0f : 1.0f, 0.0f, 0.0f } );
			}
			lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
			if ( tick % 15 != 0 && !( row >= 3 && tick == 31 ) )
			{
				continue;
			}
			const lpPhysBody* pb[2];
			lpPhys* p[2] = { lpIcTwin_Phys( t[0], &pb[0] ), lpIcTwin_Phys( t[1], &pb[1] ) };
			lpIcBodyRead r[2] = { lpIcTwin_Read( t[0], body ), lpIcTwin_Read( t[1], body ) };
			lpWorldTransform x[2] = { lpPhys_GetTransform( p[0], pb[0][body] ), lpPhys_GetTransform( p[1], pb[1][body] ) };
			double dc[3] = { r[0].p[0] - r[1].p[0], r[0].p[1] - r[1].p[1], r[0].p[2] - r[1].p[2] };
			double dx[3] = { x[0].p.x - x[1].p.x, x[0].p.y - x[1].p.y, x[0].p.z - x[1].p.z };
			double d = fmax( sqrt( dc[0] * dc[0] + dc[1] * dc[1] + dc[2] * dc[2] ),
							 sqrt( dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2] ) );
			worst[row] = fmax( worst[row], d );
			int points[2] = { IpPoints( t[0], body ), IpPoints( t[1], body ) };
			samples += 1, misses += d > 0.02 ? 1 : 0, pointMisses += points[0] != points[1] ? 1 : 0;
			if ( row >= 3 && tick == 31 ) // the core's rows on the body new, as Box3D's on its new shape
			{
				int iw, rows = 0, born = 0;
				const lpIWorld* w = lpPhys_IntegerWorld( p[0], pb[0][body], &iw );
				for ( int k = 0; k < w->prevCount; ++k )
				{
					bool on = (int)w->prev[k].bodyA == iw || (int)w->prev[k].bodyB == iw;
					rows += on ? 1 : 0, born += on && w->prevBirth[2 * k + 1] == (int32_t)w->tick - 1 ? 1 : 0;
				}
				fresh = fresh && rows > 0 && born == rows;
				printf( "  balls (%c): the tick after the change, %d points on the core, %d on Box3D; %d of the core's %d "
						"rows new\n",
						'a' + row, points[0], points[1], born, rows );
			}
		}
		lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	}
	// (f): bodies 1, 2 a light and a full box, 3, 4 balls over them, 5 a ball over 3; world.c's filters (lpMakeShapeDef)
	lpWorldDef wd = lpDefaultWorldDef();
	uint32_t solve[LP_PHYS_CLASSES] = { 0 };
	for ( int a = 0; a < LP_PAIR_CLASSES; ++a )
	{
		for ( int b = 0; b < LP_PAIR_CLASSES; ++b )
		{
			solve[a] |= wd.pairModes[a][b] == lp_modeSolve ? 1u << b : 0u;
		}
	}
	static const uint8_t classOf[6] = { lp_pairGround, lp_pairLight, lp_pairFull, lp_pairBall, lp_pairBall, lp_pairBall };
	const uint64_t mask[3] = { LP_CAT_ALL, LP_CAT_STATIC | LP_CAT_FULL,
							   LP_CAT_STATIC | LP_CAT_FULL | LP_CAT_LIGHT | LP_CAT_VEHICLE };
	bool classes = true;
	// part 2 by hand: world.c never makes it (a ball asks only when every shape does); Box3D's either-side rule
	const uint32_t asks[3] = { ~0u, 1u << lp_pairLight, 1u << lp_pairBall };
	for ( int part = 0; part < 3; ++part )
	{
		bool on[2][4];
		for ( int e = 0; e < 2; ++e )
		{
			lpIwDef d = IpDef( false );
			lpIcTwin* t = lpIcTwin_CreateClassed( &d, e == 0, classOf, solve, asks[part] );
			lpIwBodyDef ground = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 );
			ground.category = LP_CAT_STATIC, ground.mask = part == 1 ? mask[0] : LP_CAT_ALL;
			lpIcTwin_Add( t, &ground );
			for ( int k = 0; k < 5; ++k )
			{
				lpIwBodyDef b = k < 2 ? lpIcBox( 0.5, 0.5, 0.5, -2.0 + 4.0 * k, 0.5, 0, 1000 )
									  : lpIcBall( 0.25, k == 4 ? -2.05 : -2.0 + 4.0 * ( k - 2 ), 1.5 + ( k == 4 ), 0, 1000 );
				b.c[1] = k < 2 ? 0.0 : 0.1;
				b.category = k == 0 ? LP_CAT_LIGHT : LP_CAT_FULL, b.mask = part == 1 ? mask[k == 0 ? 1 : 2] : LP_CAT_ALL;
				lpIcTwin_Add( t, &b );
			}
			memset( on[e], 0, sizeof( on[e] ) );
			for ( int tick = 0; tick < 90; ++tick ) // touched at any tick
			{
				lpIcTwin_Step( t );
				on[e][0] = on[e][0] || IpPairTouches( t, 3, 1 ) || IpPairTouches( t, 1, 3 );
				on[e][1] = on[e][1] || IpPairTouches( t, 4, 2 ) || IpPairTouches( t, 2, 4 );
				on[e][2] = on[e][2] || IpPairTouches( t, 3, 0 );
				on[e][3] = on[e][3] || IpPairTouches( t, 5, 3 ) || IpPairTouches( t, 3, 5 );
			}
			lpIcTwin_Destroy( t );
		}
		printf( "  balls (f%d): on the light box %d/%d, the full box %d/%d, the ground %d/%d, a ball %d/%d (core/Box3D)\n",
				part, on[0][0], on[1][0], on[0][1], on[1][1], on[0][2], on[1][2], on[0][3], on[1][3] );
		classes = classes && memcmp( on[0], on[1], sizeof( on[0] ) ) == 0;
	}
	printf( "  balls: %d samples, %d past the bars (worst %.1e, %.1e, %.1e, %.1e, %.1e m), %d with other points "
			"touching; the class table %s\n",
			samples, misses, worst[0], worst[1], worst[2], worst[3], worst[4], pointMisses,
			classes ? "as Box3D's" : "differs" );
	ENSURE( misses == 0 && pointMisses == 0 && classes && fresh );
	return 0;
}

// A ball of n spheres (pieces 0 to n - 1, body 7) on the integer backend, built at a step
static void IpBall( int n )
{
	lpPhysDef pd = { { 0.0f, -10.0f, 0.0f }, 1, 1000.0f, NULL, NULL, true };
	lpPhys* p = lpPhys_Create( &pd );
	lpPhysBodyDef bd = lpPhys_DefaultBodyDef();
	bd.dynamic = true, bd.body = 7;
	lpPhysBody b = lpPhys_CreateBody( p, &bd );
	for ( int k = 0; k < n; ++k )
	{
		lpPhysShapeDef sd = { 1000.0f, 0.6f, 0.0f, 0, k, lp_physQueryAll, false, false, 0.0f };
		lpPhys_CreateSphereShape( p, b, &sd, ( lpVec3 ){ 0.3f * (float)k, 0.0f, 0.0f }, 0.1f );
	}
	lpPhys_UpdateMass( p, b, 0.0f );
	lpPhys_Step( p, 1.0f / 60.0f, 4 );
	lpPhys_Destroy( p );
}

// Row 2, a ball of several pieces (step 5a2's S, ruled (i)): refused by its own name on the core, seen in a child
// (lpPhys_Refuse aborts), its whole line; a ball of one piece is not refused. No fork on Windows: skipped there
static int TestIphysBallOfPieces( void )
{
	IpBall( 1 );
#if defined( _WIN32 )
	printf( "  ball of pieces: skipped (no fork on Windows); one piece not refused\n" );
	return 0;
#else
	const char* want = "lpf: the integer physics refuses a ball of several pieces (a sphere with other shapes: "
					   "ruled after milestone 12's step 5d) (piece 7, 2)\n";
	int fd[2], status = 0;
	ENSURE( pipe( fd ) == 0 );
	fflush( stdout ), fflush( stderr );
	pid_t child = fork();
	ENSURE( child >= 0 );
	if ( child == 0 ) // builds its world after the fork: no world or pool exists at it
	{
		dup2( fd[1], 2 ), close( fd[0] ), close( fd[1] ), alarm( 30 );
		IpBall( 2 );
		_exit( 0 );
	}
	close( fd[1] );
	char got[512] = { 0 };
	size_t n = 0;
	for ( ssize_t r = 1; r > 0 && n < sizeof( got ) - 1; )
	{
		r = read( fd[0], got + n, sizeof( got ) - 1 - n );
		n += r > 0 ? (size_t)r : 0;
	}
	close( fd[0] ), waitpid( child, &status, 0 );
	bool aborted = WIFSIGNALED( status ) && WTERMSIG( status ) == SIGABRT;
	printf( "  ball of pieces: one piece not refused; two: the child %s, saying %s", aborted ? "aborted" : "ended",
			got[0] ? got : "nothing\n" );
	ENSURE( aborted && strcmp( got, want ) == 0 );
	return 0;
#endif
}

// The core's rolling impulse on the ball (body ball of p) from its row with the ground (its sign as the row's B), and its
// rows without resistance: their impulses, which must stay zero. The core's world is looked up here, in a statement of
// its own: the lookup writes the ball's index, and C leaves the order of a call's arguments open (as two arguments of
// one call, Windows x64 read the index first)
static double IpRolling( const lpPhys* p, lpPhysBody ball, int* still )
{
	int iw;
	const lpIWorld* w = lpPhys_IntegerWorld( p, ball, &iw );
	double on = 0.0;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		const lpkManifold* m = w->prev + k;
		bool held = m->rollingImpulse.x != 0 || m->rollingImpulse.y != 0 || m->rollingImpulse.z != 0;
		*still += m->rolling <= 0 && held ? 1 : 0;
		double sign = (int)m->bodyB == iw ? 1.0 : (int)m->bodyA == iw ? -1.0 : 0.0, z = ldexp( m->rollingImpulse.z, -m->eP );
		on += m->rolling > 0 ? sign * z : 0.0;
	}
	return on;
}

// The resistance of the core's row between body ball of p and a static one, Q8.24 (-1: none)
static int32_t IpGroundRolling( const lpPhys* p, lpPhysBody ball )
{
	int iw;
	const lpIWorld* w = lpPhys_IntegerWorld( p, ball, &iw );
	int32_t r = -1;
	for ( int k = 0; k < w->prevCount; ++k )
	{
		int a = (int)w->prev[k].bodyA, b = (int)w->prev[k].bodyB, other = a == iw ? b : a;
		r = ( a == iw || b == iw ) && !( w->flags[other] & LP_IW_DYNAMIC ) ? w->prev[k].rolling : r;
	}
	return r;
}

// Row 2, rolling resistance (step 5a2's R: Box3D's, contact.c:654-692 and contact_solver.c:1956-1985), each row on
// both engines from the same defs, sleep off: a 0.1 m stone ball (2400 kg/m^3, resistance 0.2: LP_BALL_ROLLING)
// rolling in x on a ground 0.2 m thick (its radius 0.25 x 0.2 below the ball's) from (a) 1, (b) 3 and (c) 10 rad/s;
// (d) from 3 and (e) from 10 rad/s, the resistance set to 1.0 (LP_BALL_ROLLING_HELD) at tick 10: Box3D's contact keeps
// its resistance while it is recycled (physics_world.c:732, "skips updating ... material parameters"), so (d) rolls on
// at 0.2 and (e), collided afresh, takes 1.0; (f) from 3 rad/s on a ground 2 m thick (its radius 0.25 x 1 m above the
// ball's: Box3D's hull term decides); (g) from 3 rad/s, the ground's shape made again at tick 10 (lpIcTwin_Recreate:
// its collider after the ball's, the row's bodies swapped); (h) sleep on, the ball at rest and asleep, its resistance
// set to 1.0 at tick 50, then hit at 1 m/s by a ball rolling at 10 rad/s at tick 60: woken by the touch, its kept rows
// come back with their resistance (Restore; Box3D's woken contacts are not collided again). Bars (the plan's, 5a2 R):
// the spin each tick within 2^-12 of the start's of Box3D's, and at rest (the spin at most that) within a tick of
// Box3D's; (a) also a ball without resistance beside it whose rows keep no rolling impulse, every tick; (g) the impulse
// on the ball across the recreate Box3D's: both bare (b3DestroyShape's contact gone: none on Box3D, 0 on the core);
// (h) the bars too, and the row with the ground woken with the resistance it kept
// (a ball touching a ball only on overlap, as Box3D's: before, the core woke the sleeper two ticks early); (j) (b) with
// the ball added before the ground, collider A, at (b)'s bars (Box3D's pair is the ground's first: its contact recycled
// as the hull's), its height printed; (i) the radius below. The faults are the mutants run by hand
static int TestIphysRolling( void )
{
	static const double spin[9] = { 1.0, 3.0, 10.0, 3.0, 10.0, 3.0, 3.0, 10.0, 3.0 };
	int misses = 0, restMisses = 0, still = 0, ticks = 0, wakeMisses = 0;
	int32_t kept = -1, woken = -1; // (h)'s row with the ground: its resistance before the switch, and as woken
	bool swapped = true;
	for ( int row = 0; row < 9; ++row )
	{
		lpIcTwin* t[2];
		int ball = 0, rest[2] = { -1, -1 };
		bool moved[2] = { row != 7, row != 7 };
		double worst = 0.0, top = ldexp( spin[row], -12 ), high = 0.0; // high: (j)'s centre's height from Box3D's
		for ( int e = 0; e < 2; ++e )
		{
			lpIwDef d = IpDef( row == 7 );
			t[e] = lpIcTwin_CreatePhys( &d, e == 0, 1000.0f );
			double hy = row == 5 ? 1.0 : 0.1;
			lpIwBodyDef ground = lpIcBox( 10, hy, 10, 0, -hy, 0, 0 ), b = lpIcBall( 0.1, -3.0, 0.1, 0, 2400 );
			b.rolling = 0.2, b.v[0] = row == 7 ? 0.0 : 0.1 * spin[row], b.w[2] = row == 7 ? 0.0 : -spin[row];
			if ( row == 8 ) // (j): the ball collider A
			{
				ball = lpIcTwin_Add( t[e], &b );
			}
			lpIcTwin_Add( t[e], &ground );
			if ( row != 8 )
			{
				ball = lpIcTwin_Add( t[e], &b );
			}
			lpIwBodyDef loose = lpIcBall( 0.1, 3.0, 0.1, 0, 2400 );
			loose.v[0] = 0.3, loose.w[2] = -3.0;
			row == 0 ? (void)lpIcTwin_Add( t[e], &loose ) : (void)0;
		}
		for ( int tick = 1; tick <= 240; ++tick )
		{
			const lpPhysBody* pb;
			lpPhys* p = lpIcTwin_Phys( t[0], &pb );
			int held = 0;
			kept = row == 7 && tick == 50 ? IpGroundRolling( p, pb[ball] ) : kept;
			for ( int e = 0; e < 2 && row == 7 && ( tick == 50 || tick == 60 ); ++e ) // asleep: switched, then hit
			{
				lpIwBodyDef hit = lpIcBall( 0.1, -3.25, 0.1, 0, 2400 );
				hit.v[0] = 1.0, hit.w[2] = -10.0;
				tick == 50 ? lpIcTwin_SetRolling( t[e], ball, 1.0 ) : (void)lpIcTwin_Add( t[e], &hit );
				if ( tick == 60 )
				{
					printf( "  rolling (h): the ball %s on the %s when hit\n", lpIcTwin_Read( t[e], ball ).awake ? "awake" : "asleep",
							e == 0 ? "core" : "Box3D" );
				}
			}
			if ( tick == 10 && ( row == 3 || row == 4 || row == 6 ) )
			{
				double before = IpRolling( p, pb[ball], &held );
				for ( int e = 0; e < 2; ++e )
				{
					row == 6 ? lpIcTwin_Recreate( t[e], 0 ) : lpIcTwin_SetRolling( t[e], ball, 1.0 );
				}
				double after = IpRolling( p, pb[ball], &held );
				const lpPhysBody* bb;
				lpPhys* pB = lpIcTwin_Phys( t[1], &bb );
				const lpPhysContact* cB;
				int onB = lpPhys_GetBodyContacts( pB, bb[ball], &cB ); // Box3D's: its contact destroyed with the shape
				swapped = swapped && ( row != 6 || ( before != 0.0 && after == 0.0 && onB == 0 ) );
				printf( "  rolling (%c): at the change the impulse on the ball %.3e, then %.3e N m s\n", 'a' + row, before,
						after );
			}
			lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
			lpIcBodyRead r[2];
			r[0] = lpIcTwin_Read( t[0], ball ); // one lookup a statement
			r[1] = lpIcTwin_Read( t[1], ball );
			bool wakes = row == 7 && woken < 0 && r[0].awake && tick > 50;
			woken = wakes ? IpGroundRolling( p, pb[ball] ) : woken;
			double d = fabs( r[0].w[0] - r[1].w[0] ) + fabs( r[0].w[1] - r[1].w[1] ) + fabs( r[0].w[2] - r[1].w[2] );
			high = fmax( high, fabs( r[0].p[1] - r[1].p[1] ) );
			worst = fmax( worst, d ), misses += d > top && row != 7 ? 1 : 0, wakeMisses += d > top && row == 7 ? 1 : 0;
			ticks += 1;
			for ( int e = 0; e < 2; ++e )
			{
				double w = fabs( r[e].w[0] ) + fabs( r[e].w[1] ) + fabs( r[e].w[2] );
				moved[e] = moved[e] || w > top;
				rest[e] = rest[e] < 0 && moved[e] && w <= top ? tick : rest[e];
			}
			IpRolling( p, pb[ball], &still );
		}
		bool late = rest[0] < 0 || rest[1] < 0 || abs( rest[0] - rest[1] ) > 1;
		restMisses += late && row != 7 ? 1 : 0, wakeMisses += late && row == 7 ? 1 : 0;
		printf( "  rolling (%c): from %.0f rad/s, the spin's worst %.1e rad/s (bar %.1e), at rest at tick %d on the "
				"core, %d on Box3D\n",
				row == 8 ? 'j' : 'a' + row, spin[row], worst, top, rest[0], rest[1] );
		if ( row == 8 )
		{
			printf( "  rolling (j): the centre's height within %.1e m of Box3D's\n", high );
		}
		lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	}
	// (i) the hulls' radius for rolling: Box3D's innerRadius as hull.c:2131-2138 computes it, in floats from its own
	// planes and centre (phys.h's), a quarter of it against the core's collider's (Q8.24: within a unit), on pile200's
	// 205 hulls
	static IpScene ps;
	lpIcTwin* pile = IpMake( &ps, 1, true, false, 1000.0f );
	const lpPhysBody* pb;
	lpPhys* pp = lpIcTwin_Phys( pile, &pb );
	double radiusWorst = 0.0;
	for ( int k = 0; k < ps.count; ++k )
	{
		const lpPhysHull* h = lpIcTwin_Hull( pile, k );
		lpVec3 c;
		lpPhys_GetHullVolume( h, &c );
		float inner = FLT_MAX;
		for ( int f = 0; f < lpPhys_GetHullFaceCount( h ); ++f )
		{
			lpPlane pl = lpPhys_GetHullPlane( h, f );
			float distance = pl.normal.x * c.x + pl.normal.y * c.y + pl.normal.z * c.z - pl.offset;
			inner = inner < -distance ? inner : -distance;
		}
		int iw;
		const lpIWorld* w = lpPhys_IntegerWorld( pp, pb[k], &iw );
		radiusWorst = fmax( radiusWorst, fabs( ldexp( w->roll[2 * w->first[iw] + 1], -LPK_S_R ) - 0.25 * inner ) );
	}
	lpIcTwin_Destroy( pile );
	printf( "  rolling (i): %d hulls' radii within %.1e m of a quarter of Box3D's inner radius (bar 2^-24 m)\n",
			ps.count, radiusWorst );
	printf( "  rolling: %d ticks, %d past the bar, %d rows not at rest as Box3D's, %d rolling impulses without "
			"resistance; the recreate %s; (h) woken with resistance %d (kept %d), %d misses\n",
			ticks, misses, restMisses, still, swapped ? "started bare as Box3D's" : "did not", woken, kept, wakeMisses );
	ENSURE( misses == 0 && restMisses == 0 && still == 0 && swapped && radiusWorst <= ldexp( 1.0, -LPK_S_R ) );
	ENSURE( kept > 0 && woken == kept && wakeMisses == 0 );
	return 0;
}

// Row 2, a velocity set (lpPhys_SetLinearVelocity, lpPhys_SetAngularVelocity; Box3D's body.c:1213, 1248): on stack10
// asleep on both engines, a zero set leaves the body asleep on both and the core's state as it was (its hash, every
// row, the body's still ticks and island), still asleep a tick later; a nonzero one, linear or angular, wakes it on
// both, and a zero then written to the awake body reads zero on both. Fault: the unconditional wake, by hand
static int TestIphysSetVelocity( void )
{
	static IpScene s;
	const int k = 5;
	int rows = 0, kept = 0, woke = 0, zeroed = 0;
	for ( int row = 0; row < 4; ++row, ++rows ) // zero linear, zero angular, nonzero linear, nonzero angular
	{
		lpIcTwin* t[2];
		for ( int e = 0; e < 2; ++e )
		{
			t[e] = IpMake( &s, 0, e == 0, true, 1000.0f );
			for ( int tick = 0; tick < 400; ++tick )
			{
				lpIcTwin_Step( t[e] );
			}
		}
		const lpPhysBody *bi, *bb;
		lpPhys* pi = lpIcTwin_Phys( t[0], &bi );
		lpPhys* pb = lpIcTwin_Phys( t[1], &bb );
		ENSURE( !lpPhys_IsAwake( pi, bi[k] ) && !lpPhys_IsAwake( pb, bb[k] ) );
		int iw;
		const lpIWorld* w = lpPhys_IntegerWorld( pi, bi[k], &iw );
		uint64_t hash = lpIw_Hash( w ), rowsHash = IpOtherRows( w, -1 );
		int32_t still = w->still[iw], island = w->island[iw];
		lpVec3 x = { 0.0f, row >= 2 ? 0.05f : 0.0f, 0.0f };
		for ( int e = 0; e < 2; ++e )
		{
			lpPhys* p = e ? pb : pi;
			lpPhysBody b = e ? bb[k] : bi[k];
			row % 2 == 0 ? lpPhys_SetLinearVelocity( p, b, x ) : lpPhys_SetAngularVelocity( p, b, x );
		}
		bool ai = lpPhys_IsAwake( pi, bi[k] ), ab = lpPhys_IsAwake( pb, bb[k] );
		if ( row < 2 )
		{
			bool same = !ai && !ab && lpIw_Hash( w ) == hash && IpOtherRows( w, -1 ) == rowsHash &&
						w->still[iw] == still && w->island[iw] == island;
			lpIcTwin_Step( t[0] ), lpIcTwin_Step( t[1] );
			kept += same && !lpPhys_IsAwake( pi, bi[k] ) && !lpPhys_IsAwake( pb, bb[k] ) ? 1 : 0;
		}
		else
		{
			woke += ai && ab ? 1 : 0;
			lpVec3 zero = lpVec3_zero;
			for ( int e = 0; e < 2; ++e )
			{
				lpPhys* p = e ? pb : pi;
				lpPhysBody b = e ? bb[k] : bi[k];
				row % 2 == 0 ? lpPhys_SetLinearVelocity( p, b, zero ) : lpPhys_SetAngularVelocity( p, b, zero );
			}
			lpVec3 vi = row % 2 == 0 ? lpPhys_GetLinearVelocity( pi, bi[k] ) : lpPhys_GetAngularVelocity( pi, bi[k] );
			lpVec3 vb = row % 2 == 0 ? lpPhys_GetLinearVelocity( pb, bb[k] ) : lpPhys_GetAngularVelocity( pb, bb[k] );
			zeroed += vi.x == 0.0f && vi.y == 0.0f && vi.z == 0.0f && vb.x == 0.0f && vb.y == 0.0f && vb.z == 0.0f &&
							  lpPhys_IsAwake( pi, bi[k] ) && lpPhys_IsAwake( pb, bb[k] )
						  ? 1
						  : 0;
		}
		lpIcTwin_Destroy( t[0] ), lpIcTwin_Destroy( t[1] );
	}
	printf( "  a velocity set on a sleeper: %d rows, 0 ties; a zero one left it asleep and the core as it was on %d of "
			"2; a nonzero one woke it on %d of 2, a zero then read zero on %d\n",
			rows, kept, woke, zeroed );
	ENSURE( kept == 2 && woke == 2 && zeroed == 2 );
	return 0;
}

// Row 3 (d), writes in the hash: for each phys.h write the engine makes, on each backend's lpWorld (a two-part box and
// a box resting on the ground, 20 ticks, or 90 asleep, rubble left unfrozen), the full hash (lpHashCategories: every
// element read now) before the write and after it, before the step. Bar: it moves on the core if and only if it moves
// on Box3D; the categories moved printed. A joint on built bodies moves neither (5b-2: neither is made again); a mass
// update alone moves both (the core's word for a body made again, Box3D's b3UpdateBodyMassData)
static int TestIphysWriteHash( void )
{
	static const char* names[20] = { "create",	"destroy", "transform", "velocity", "spin",		"impulse",	 "impulse asleep",
									 "force",	"sleep",	 "wake",	  "sleep time", "threshold", "gravity",	 "static",
									 "dynamic", "shape gone", "mass",	  "rolling",	"joint",	 "joint gone" };
	int parity = 0, movedBoth = 0, kinds = 0;
	char line[512] = "";
	for ( int kind = 0; kind < 20; ++kind )
	{
		if ( kind == 8 || kind == 10 ) // the lab's alone (lab.c), refused by name on the core
		{
			continue;
		}
		uint32_t moved[2] = { 0, 0 };
		for ( int e = 0; e < 2; ++e )
		{
			lpWorldDef wd = lpDefaultWorldDef();
			wd.physics = e ? lp_physicsBox3D : lp_physicsInteger;
			wd.freezeRubble = false; // a sleeper stays a body
			Sim s = CreateSimDef( wd, -1 );
			lpWorld* w = s.world;
			lpPartDef parts[2] = { lpDefaultPartDef(), lpDefaultPartDef() };
			for ( int k = 0; k < 2; ++k )
			{
				parts[k].halfExtents = ( lpVec3 ){ 0.2f, 0.2f, 0.2f };
				parts[k].transform.p = ( lpVec3 ){ k ? 0.2f : -0.2f, 0.0f, 0.0f };
			}
			lpObjectDef def = ObjectDef( parts, 2, false );
			def.transform.p = ( lpVec3 ){ 0.0f, 0.2f, 0.0f };
			int a = lpCreateObject( w, &def );
			def.partCount = 1, def.transform.p = ( lpVec3 ){ 2.0f, 0.2f, 0.0f };
			int b = lpCreateObject( w, &def );
			Run( &s, kind == 6 || kind == 9 ? 90 : 20 ); // asleep for an impulse that does not wake, and a wake
			lpPhys* p = w->phys;
			LP_ASSERT( !( kind == 6 || kind == 9 ) || !lpPhys_IsAwake( w->phys, w->bodies.data[a].id ) );
			lpPhysBody ia = w->bodies.data[a].id, ib = w->bodies.data[b].id;
			lpPhysShape shape = w->pieces.data[w->bodies.data[a].pieces.data[0]].shapeId;
			lpPos centre = lpPhys_GetWorldCenter( p, ia );
			lpPhysJointDef jd = { lp_physWeld, ia, ib, lpTransform_identity, lpTransform_identity };
			lpPhysJoint joint = { 0 };
			kind == 14 ? lpPhys_SetDynamic( p, ia, false ) : (void)0;
			joint = kind == 19 ? lpPhys_CreateJoint( p, &jd ) : joint;
			uint64_t before[lp_hashCategoryCount], after[lp_hashCategoryCount];
			lpHashCategories( w, before );
			lpWorldTransform xf = lpPhys_GetTransform( p, ia );
			xf.p.y += 0.01f;
			switch ( kind )
			{
				case 0: def.transform.p.x = -2.0f, lpCreateObject( w, &def ); break;
				case 1: lpDestroyBody( w, b, false ); break;
				case 2: lpPhys_SetTransform( p, ia, xf ); break;
				case 3: lpPhys_SetLinearVelocity( p, ia, ( lpVec3 ){ 0.0f, 1.0f, 0.0f } ); break;
				case 4: lpPhys_SetAngularVelocity( p, ia, ( lpVec3 ){ 0.0f, 1.0f, 0.0f } ); break;
				case 5:
				case 6: lpPhys_ApplyImpulse( p, ia, ( lpVec3 ){ 0.0f, 5.0f, 0.0f }, centre, kind == 5 ); break;
				case 7: lpPhys_ApplyForce( p, ia, ( lpVec3 ){ 0.0f, 100.0f, 0.0f }, centre, true ); break;
				case 8:
				case 9: lpPhys_SetAwake( p, ia, kind == 9 ); break;
				case 10: lpPhys_SetSleepTime( p, ia, 0.3f ); break;
				case 11: lpPhys_SetSleepThreshold( p, ia, 0.2f ); break;
				case 12: lpPhys_SetGravityScale( p, ia, 0.5f ); break;
				case 13:
				case 14: lpPhys_SetDynamic( p, ia, kind == 14 ); break;
				case 15: lpPhys_DestroyShape( p, shape ); break;
				case 16: lpPhys_UpdateMass( p, ia, 0.0f ); break;
				case 17: lpPhys_SetRollingResistance( p, shape, 0.1f ); break;
				case 18: lpPhys_CreateJoint( p, &jd ); break;
				default: lpPhys_DestroyJoint( p, joint, false ); break;
			}
			lpHashCategories( w, after );
			for ( int c = 0; c < lp_hashCategoryCount; ++c )
			{
				moved[e] |= before[c] != after[c] ? 1u << c : 0u;
			}
			DestroySim( &s );
		}
		kinds += 1, parity += ( moved[0] != 0 ) == ( moved[1] != 0 ) ? 1 : 0;
		movedBoth += moved[0] != 0 && moved[1] != 0 ? 1 : 0;
		size_t n = strlen( line );
		snprintf( line + n, sizeof( line ) - n, "%s%s 0x%x/0x%x", kind ? ", " : "", names[kind], moved[0], moved[1] );
	}
	printf( "  (d) writes in the hash (categories moved, core/Box3D): %s\n", line );
	printf( "  (d) the hash moves on both or neither on %d of %d write kinds (on both: %d)\n", parity, kinds, movedBoth );
	ENSURE( parity == kinds );
	return 0;
}

// Row 3 (d), a joint on built bodies (5b-2): two boxes resting side by side on the ground, touching, welded with
// collide off; the tick after, on both backends the pair between them gone and each one's ground pair kept, and on the
// core neither body made again (LP_IW_REMADE clear: b3CreateJoint leaves its bodies' contacts' caches, joint.c:213
// destroys only the pair between them) and every pair recycled as before the joint
static int TestIphysJointRecycle( void )
{
	int before[2] = { 0, 0 }, after[2] = { 0, 0 }, between[2] = { 0, 0 }, recycled[2] = { 0, 0 }, pairs[2] = { 0, 0 };
	bool remade = true;
	for ( int e = 0; e < 2; ++e )
	{
		lpIwDef d = IpDef( false );
		lpIcTwin* t = lpIcTwin_CreatePhys( &d, e == 0, 1000.0f );
		lpIwBodyDef ground = lpIcBox( 10, 0.5, 10, 0, -0.5, 0, 0 ), a = lpIcBox( 0.25, 0.25, 0.25, 0, 0.25, 0, 1000 );
		lpIwBodyDef b = lpIcBox( 0.25, 0.25, 0.25, 0.5, 0.25, 0, 1000 );
		lpIcTwin_Add( t, &ground ), lpIcTwin_Add( t, &a ), lpIcTwin_Add( t, &b );
		for ( int tick = 0; tick < 30; ++tick )
		{
			lpIcTwin_Step( t );
		}
		for ( int k = 0; k < 2; ++k )
		{
			const lpPhysBody* h;
			lpPhys* p = lpIcTwin_Phys( t, &h );
			int iw = 0;
			lpIWorld* w = e == 0 ? lpPhys_IntegerWorld( p, h[1], &iw ) : NULL;
			if ( w != NULL )
			{
				lpIwStats s = lpIw_GetStats( w );
				recycled[k] = s.recycled, pairs[k] = s.pairs;
			}
			for ( int body = 1; body < 3; ++body )
			{
				const lpPhysContact* c;
				int n = lpPhys_GetBodyContacts( p, h[body], &c );
				for ( int j = 0; j < n; ++j )
				{
					int* count = c[j].other == 0 ? ( k ? after : before ) : between;
					count[e] += k == 1 || c[j].other == 0 ? 1 : 0;
				}
			}
			if ( k == 0 )
			{
				lpIwJointDef jd = lpIw_DefaultJointDef();
				jd.bodyA = 1, jd.bodyB = 2, jd.pB[0] = -0.5, jd.collide = false;
				lpIcTwin_AddJoint( t, &jd );
				remade = w != NULL ? ( ( w->flags[iw] | w->flags[iw + 1] ) & LP_IW_REMADE ) != 0 : remade;
				lpIcTwin_Step( t );
			}
		}
		lpIcTwin_Destroy( t );
	}
	printf( "  (d) a joint on two built bodies: ground contacts before %d, %d and after %d, %d (core, Box3D); the pair "
			"between them after: %d, %d; the core's pairs recycled %d of %d before, %d of %d after; made again: %s\n",
			before[0], before[1], after[0], after[1], between[0], between[1], recycled[0], pairs[0], recycled[1],
			pairs[1], remade ? "yes" : "no" );
	ENSURE( before[0] > 0 && before[1] > 0 && after[0] == before[0] && after[1] == before[1] );
	ENSURE( between[0] == 0 && between[1] == 0 && !remade && recycled[1] == pairs[1] && recycled[0] == pairs[0] );
	return 0;
}

// Row 3 (5b-2), a shape made again: three debris boxes stacked (0.4 m, 3 cm offsets), settled 120 ticks (asleep) or 20
// (awake); the middle box Full to Light (light passes through debris: its rows end), or, alone on the ground, the
// bottom box Light to Full (its ground rows go on). Box3D's b3DestroyShape destroys the shape's contacts and wakes a
// touching one's bodies (shape.c:591, contact.c:475); the core drops a recreated shape's rows and wakes them so. Bars:
// the converted box's height at tick 30 within 1e-4 m of Box3D's, its sleep the same, and the impulse on the bottom
// box at the first tick within 1e-3 of Box3D's, relative
static void IpRecreate( bool box3d, int settle, bool full, double out[3] )
{
	lpWorldDef wd = lpDefaultWorldDef();
	wd.physics = box3d ? lp_physicsBox3D : lp_physicsInteger;
	wd.freezeRubble = false;
	Sim s = CreateSimDef( wd, -1 );
	lpWorld* w = s.world;
	int ids[3];
	for ( int k = 0; k < 3; ++k )
	{
		lpPartDef part = lpDefaultPartDef();
		part.halfExtents = ( lpVec3 ){ 0.2f, 0.2f, 0.2f };
		lpObjectDef def = ObjectDef( &part, 1, false );
		def.transform.p = ( lpVec3 ){ full ? 5.0f * (float)k : 0.03f * (float)k, full ? 0.2f : 0.2f + 0.4f * (float)k, 0.0f };
		ids[k] = lpCreateObject( w, &def );
		w->bodies.data[ids[k]].kind = lp_kindDebris, w->bodies.data[ids[k]].tier = lp_tierFull;
	}
	Run( &s, 1 );
	full ? lpConvertToLight( w, ids[0] ) : (void)0;
	Run( &s, settle );
	full ? lpConvertToFull( w, ids[0] ) : lpConvertToLight( w, ids[1] );
	Run( &s, 1 );
	const lpPhysContact* c;
	int n = lpPhys_GetBodyContacts( w->phys, w->bodies.data[ids[0]].id, &c );
	out[0] = 0.0;
	for ( int j = 0; j < n; ++j )
	{
		out[0] += c[j].impulse;
	}
	Run( &s, 29 );
	lpPhysBody b = w->bodies.data[ids[full ? 0 : 1]].id;
	out[1] = lpPhys_GetWorldCenter( w->phys, b ).y, out[2] = lpPhys_IsAwake( w->phys, b ) ? 1.0 : 0.0;
	DestroySim( &s );
}

static int TestIphysRecreate( void )
{
	int met = 0;
	for ( int k = 0; k < 4; ++k )
	{
		double o[2][3];
		IpRecreate( false, k & 1 ? 20 : 120, k >= 2, o[0] );
		IpRecreate( true, k & 1 ? 20 : 120, k >= 2, o[1] );
		bool ok = fabs( o[0][1] - o[1][1] ) <= 1e-4 && o[0][2] == o[1][2] && fabs( o[0][0] - o[1][0] ) <= 1e-3 * o[1][0];
		met += ok ? 1 : 0;
		printf( "  recreate, %s, %s: impulse %.6f (Box3D %.6f), height %.7f (%.7f), awake %d (%d)\n",
				k >= 2 ? "Light to Full" : "Full to Light", k & 1 ? "awake" : "asleep", o[0][0], o[1][0], o[0][1], o[1][1],
				(int)o[0][2], (int)o[1][2] );
	}
	ENSURE( met == 4 );
	return 0;
}

int IphysTest( void )
{
	RUN_TEST( TestIphysBodies, MECHANISM );
	RUN_TEST( TestIphysPoses, MECHANISM );
	RUN_TEST( TestIphysTouching, MECHANISM );
	RUN_TEST( TestIphysHits, MECHANISM );
	RUN_TEST( TestIphysHitsOff, MECHANISM );
	RUN_TEST( TestIphysQueries, MECHANISM );
	RUN_TEST( TestIphysSetDynamic, MECHANISM );
	RUN_TEST( TestIphysSetVelocity, MECHANISM );
	RUN_TEST( TestIphysPairClasses, MECHANISM );
	RUN_TEST( TestIphysJoints, MECHANISM );
	RUN_TEST( TestIphysBalls, MECHANISM );
	RUN_TEST( TestIphysBallOfPieces, MECHANISM );
	RUN_TEST( TestIphysRolling, MECHANISM );
	RUN_TEST( TestIphysWriteHash, MECHANISM );
	RUN_TEST( TestIphysJointRecycle, MECHANISM );
	RUN_TEST( TestIphysRecreate, MECHANISM );
	return 0;
}
