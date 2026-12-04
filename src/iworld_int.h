// SPDX-License-Identifier: MIT
// iworld_int.h: the integer core's world inside (iworld.c), for phys_int.c, which reads and writes its fields itself
// (one layer: iworld.c's functions are where its invariants live)
#pragma once

#include "iworld.h"

#include <math.h>

#define LP_IW_DYNAMIC 1u
#define LP_IW_AWAKE 2u
#define LP_IW_REMOVED 4u
#define LP_IW_WAKE 8u // woken at the end of this tick
#define LP_IW_REMADE 32u // made again this tick (lpIw_Remake): its pairs not recycled
#define LP_IW_FAST 16u // moved more than half its smallest extent last tick: no recycling (Box3D's isFast)

#define LP_IW_SLOP 20972		 // Box3D's linear slop, 0.005 m in Q9.22
#define LP_IW_SPECULATIVE 83886	 // 4 linear slop, 2 cm
#define LP_IW_SLEEP_SPEED 209715 // 0.05 m/s, Q9.22
#define LP_IW_SLEEP_TICKS 30
#define LP_IW_RESTITUTION_PASSES 2 // Box3D's default (b3DefaultWorldDef: restitutionIterations = 2)
#define LP_IW_MAX_COLOURS 32
#define LP_IW_CHUNKS 16 // the parallel kernels' ranges: fixed, so any worker count gives the same calls
#define LP_IW_POOLED 256 // a kernel over fewer indices runs on the caller (any split gives the same bits)

struct lpIWorld
{
	lpIwDef def;
	int tick;
	int count, capacity;
	lpkShape* shapes;  // by collider: a body's shapes (a compound's boxes baked into its frame: posed as their body)
	lpkPose* cposes;   // by collider: its body's pose
	uint32_t* owner;   // by collider: its body
	int32_t* material; // 2 a collider: friction and restitution, Q1.30
	int32_t* roll;	   // 2 a collider: rolling resistance, Q1.30, and Box3D's radius for it (a sphere's, a hull's quarter
					   // inner radius: contact.c:654-692), Q8.24
	int32_t* first;	   // by body: its first collider (a body's colliders follow one another)
	int colliders, colliderCapacity;
	lpkPose* poses;
	lpkBodyState* states;
	lpkBodyMass* masses;
	double* force;		 // 6 a body: F and its torque about the centre (lpIw_ApplyForce), cleared by the step
	lpkBodyPush* pushes; // the step's, from force
	lpkQ4* rotations;
	uint8_t* flags;
	int32_t* still;	 // still ticks
	int32_t* sleepSpeed; // by body: its sleep threshold, Q9.22 (Box3D's per body)
	int32_t* born;	 // the tick it was added at
	int32_t* extent; // the farthest point from the centre, Q9.22 (the sleep test's lever)
	int32_t* inner;	 // the smallest half extent, Q9.22 (isFast)
	int32_t* island; // a sleeper's island (its root when it fell asleep)
	int64_t* bounds; // 6 a collider: min x y z, max x y z, Q32.32
	int32_t* key;	 // by collider: the host's, for queries
	uint64_t* filter; // 2 a collider: category and mask
	uint8_t* classed;	// by collider: its pairs ask def.meets
	uint8_t* pairClass; // by body: its collision class (the host's, set before each step: phys_int.c)
	int64_t* qbounds; // as bounds, at the poses (no travel), for queries: made when queryStale
	bool queryStale;
	lpIwShapeRef* found; // lpIw_OverlapBox's
	uint32_t* awake; // the awake dynamic bodies, by index
	int awakeCount;

	lpkPairIn* pairs;
	uint64_t* pairKeys;
	uint32_t* pairList;
	lpkContactOut* contacts;
	int pairCount, pairCapacity;
	lpkContactOut* lastContacts; // last tick's pairs: recycling, the SAT cache
	uint64_t* lastKeys;
	int lastCount, lastCapacity;

	lpkManifold* rows; // this tick's, by key
	uint64_t* rowKeys;
	int32_t* rowBirth; // 2 a row: the birth separation (Q9.22, <= 0) and the birth tick
	uint32_t* rowList;
	int rowCount, rowCapacity;
	int colourCapacity; // order, colour, hubSide, gathers and jointOrder: the rows and the joints
	lpkManifold* prev; // last tick's
	uint64_t* prevKeys;
	int32_t* prevBirth;
	int prevCount, prevCapacity;

	lpkSweepItem* sweepItems; // the hull sweeps' (§4)
	int sweepCapacity;

	lpkHullVertex* hullVertices; // the hulls' (a box's 8, its 6 faces; the box's half-edges are the first 24)
	lpkHullFace* hullFaces;
	uint32_t* hullEdges;
	int hullVertexCount, hullFaceCount, hullEdgeCount;
	lpkHullFace* patches; // the static hulls' ghost patches (narrow.h), rebuilt when the statics change
	int patchCount, patchCapacity, ghostPatches;
	bool ghostsStale;

	int32_t* parent; // union-find
	lpkV3* center;	 // by body: its centre of mass in its frame, from its origin, at its e_r (the joints' anchors)

	// the joints (step 3b): by index (its key); the tick's in jointList, its rows in the colouring after the manifolds
	lpkJoint* joints;
	lpIwJointDef* jointDefs; // as added: the frames from the origins, made again when a body is (lpIw_Remake)
	uint8_t* jointOn;
	int jointCount, jointCapacity;
	uint32_t* jointList;
	int jointRows;
	uint32_t* jointOrder; // by the colouring's place: a joint's index (order holds its row)
	int32_t colourJoint[LP_IW_MAX_COLOURS + 2]; // a colour's first joint in order (its manifolds come first)
	uint64_t* joined; // the joined body pairs (lo << 32 | hi), sorted: they never collide (a wheel's do)
	int joinedCount;
	lpIwWheelDef* wheels; // by joint: a wheel's definition (step 3c)
	uint8_t* sliding;	  // by joint: a wheel at its circle last tick (its grip this tick)
	lpkJointParams jointParams;

	// the colouring (§5), rebuilt each tick: rows by colour (the remainder last), the copied bodies by colour
	uint32_t* order;
	int32_t* colour; // by row; the remainder is def.colours
	int32_t* hubSide; // by row: 1 when A is a deferred hub, 2 when B is
	int32_t colourStart[LP_IW_MAX_COLOURS + 2];
	lpkHub* hubs;
	uint32_t* entries;
	uint64_t* items; // (colour, body, entry), sorted
	int hubStart[LP_IW_MAX_COLOURS + 2];
	int itemCapacity;
	lpkBodyState* copies; // by body
	lpkGather* gathers;	  // by row
	int32_t* degree;	  // by body: the rows that write it
	int32_t* best;		  // by body: the round's highest uncoloured row
	uint32_t* used;		  // by body: the colours its rows took
	lpkSolveParams params;
	lpIwStats stats;
};

// x 2^s rounded to nearest, in doubles (exact up to the rounding: a power of two, then one addition)
static inline int64_t Q( double x, int s )
{
	double y = ldexp( x, s );
	return (int64_t)( y < 0.0 ? -floor( -y + 0.5 ) : floor( y + 0.5 ) );
}

static inline int32_t Q32( double x, int s )
{
	int64_t y = Q( x, s );
	return (int32_t)( y > LPK_MAX32 ? LPK_MAX32 : ( y < -LPK_MAX32 ? -LPK_MAX32 : y ) );
}

// v turned by the unit quaternion q (x, y, z, s), in doubles
static inline void Turn3( const double* q, const double* v, double* out )
{
	double t[3] = { 2.0 * ( q[1] * v[2] - q[2] * v[1] ), 2.0 * ( q[2] * v[0] - q[0] * v[2] ),
					2.0 * ( q[0] * v[1] - q[1] * v[0] ) }; // v + s t + q x t, t = 2 q x v
	for ( int k = 0; k < 3; ++k )
	{
		out[k] = v[k] + q[3] * t[k] + ( q[( k + 1 ) % 3] * t[( k + 2 ) % 3] - q[( k + 2 ) % 3] * t[( k + 1 ) % 3] );
	}
}
