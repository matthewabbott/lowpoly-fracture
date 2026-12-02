// SPDX-License-Identifier: MIT
// narrow.h: step 2a's narrowphase (docs/research/m12-integer-core.md §4), spheres and boxes, in the kernel subset.
// A pair is solved in body A's frame at the pair's scale e_p = max( e_rA, e_rB ) + 2 (Q8.24 x 2^e_p, §2): box-box by
// the separating axes of the two boxes (Box3D's face preferences) and the incident face clipped to the reference face,
// at most four points kept; sphere-box by the closest feature; sphere-sphere. Every point within the pair's margin is
// a point, with its separation, a feature id that persists while the same features touch, and its anchors from each
// centre in the world frame at the body's own e_r. Hulls (2c) replace the box path.
#ifndef LPK_NARROW_H
#define LPK_NARROW_H

#include "lpnum.h"

#define LPK_SHAPE_SPHERE 0
#define LPK_SHAPE_BOX 1

// A body's shape about its centre of mass, at its anchor exponent e_r (Q8.24 x 2^e_r)
LPK_STRUCT( lpkShape )
{
	lpkV3 ext;		// a box's ext extents
	int32_t radius; // a sphere's radius
	int32_t type;	// LPK_SHAPE_*
	int32_t eR;		// 0 to 4
	int32_t fixed;	// 1 for a static body (no extent in the recycling test)
};

LPK_STRUCT( lpkPose )
{
	lpkPos3 p; // the centre of mass, Q32.32
	lpkQ4 q;   // Q1.30
};

LPK_STRUCT( lpkPointOut )
{
	lpkV3 anchorA;		// from A's centre, world frame, at A's e_r
	lpkV3 anchorB;		// at B's e_r
	int32_t separation; // Q9.22, negative when overlapping
	uint32_t id;		// the touching features
};

// What the narrowphase found for a pair, with Box3D's recycling cache: the poses at the last full narrowphase and its
// separations. A recycled contact keeps its normal, anchors and ids; only its separations follow the bodies.
LPK_STRUCT( lpkContactOut )
{
	LPK_ARRAY( lpkPointOut, points, 4 );
	lpkV3 normal; // world, Q1.30, from A to B
	uint32_t pointCount;
	uint32_t recycled;			// 1 when last tick's was kept
	LPK_ARRAY( int32_t, base, 4 ); // the cache's separations, Q9.22
	lpkQ4 qA;					// the bodies' rotations at the cache
	lpkQ4 qB;
	lpkV3 relP; // B's centre in A's frame at the cache, P units
	lpkQ4 relQ; // qA* qB at the cache
};

// The pairs to collide: body indices, each pair's margin (Q9.22: the speculative distance grown by the approach) and
// its last contact (1 + its index in prev, 0 for none or when neither may recycle: a fast body, recycling off)
LPK_STRUCT( lpkPairIn )
{
	uint32_t bodyA;
	uint32_t bodyB;
	int32_t margin;
	uint32_t prev;
};

LPK_ARGS_BEGIN( lpkCollideArgs )
LPK_RO( lpkShape, shapes, 0 ) // by body
LPK_RO( lpkPose, poses, 1 )	  // by body
LPK_RO( lpkPairIn, pairs, 2 )
LPK_RO( uint32_t, list, 3 )	   // into pairs
LPK_RW( lpkContactOut, contacts, 4 ) // by pair
LPK_RO( lpkContactOut, prev, 5 )	 // last tick's, by pair.prev - 1
LPK_ARGS_END( lpkCollideArgs )

#if !defined( __SLANG__ )
uint32_t lpkCollide( const lpkCollideArgs* args, uint32_t begin, uint32_t end );
#endif

#endif
