// SPDX-License-Identifier: MIT
// phys.h's table of two (src/phys.c): the calls on a world, each listed once as R( return, name, params, args ) or
// V( name, params, args ) with W the world's type, so phys.c makes the wrappers and each backend's prototypes from
// one list. Box3D's (phys_box3d.c) are named lpB3_*, the integer core's (phys_int.c) lpPi_*; the hull calls, which
// take no world, and lpPhys_Create, lpPhys_Destroy and lpPhys_CopyContacts are phys.c's own.
#pragma once

#include "phys.h"

typedef struct lpB3World lpB3World;
typedef struct lpPiWorld lpPiWorld;

lpB3World* lpB3_Create( const lpPhysDef* def );
void lpB3_Destroy( lpB3World* p );
int lpB3_CopyContacts( lpB3World* dst, const lpB3World* src, const uint8_t* bodies, int bodyCount );
lpPiWorld* lpPi_Create( const lpPhysDef* def );
void lpPi_Destroy( lpPiWorld* p );
lpB3World* lpPhys_Box3DWorld( const lpPhys* p ); // Box3D's world (phys_extra.h's calls); asserts the backend
typedef struct lpIWorld lpIWorld;
lpIWorld* lpPi_IntegerWorld( const lpPiWorld* p, lpPhysBody body, int* index ); // phys_extra.h's lpPhys_IntegerWorld

// Shared by both backends: reports put in our own order
typedef struct lpPhysOrder
{
	uint64_t key;
	int index;
} lpPhysOrder;

typedef struct lpHitRecord
{
	lpPhysHit hit;
	int event; // in Box3D's report
} lpHitRecord;
void lpPhys_SortOrder( lpPhysOrder* order, int count ); // by key, then index
void lpPhys_SortHits( lpHitRecord* records, int count ); // by pair, the fastest first, then point and event

#define LP_PHYS_CALLS( R, V )                                                                                        \
	V( Step, ( W* p, float timeStep, int subStepCount ), ( , timeStep, subStepCount ) )                              \
	R( lpPhysCounters, GetCounters, ( const W* p ), () )                                                             \
	R( lpPhysBody, CreateBody, ( W* p, const lpPhysBodyDef* def ), ( , def ) )                                       \
	V( DestroyBody, ( W* p, lpPhysBody body ), ( , body ) )                                                          \
	R( bool, IsValidBody, ( const W* p, lpPhysBody body ), ( , body ) )                                              \
	R( int, GetShapeCount, ( const W* p, lpPhysBody body ), ( , body ) )                                             \
	R( bool, IsDynamic, ( const W* p, lpPhysBody body ), ( , body ) )                                                \
	V( SetDynamic, ( W* p, lpPhysBody body, bool dynamic ), ( , body, dynamic ) )                                    \
	R( lpWorldTransform, GetTransform, ( const W* p, lpPhysBody body ), ( , body ) )                                 \
	R( lpPos, GetWorldCenter, ( const W* p, lpPhysBody body ), ( , body ) )                                          \
	R( lpVec3, GetLocalCenter, ( const W* p, lpPhysBody body ), ( , body ) )                                         \
	R( lpVec3, GetLinearVelocity, ( const W* p, lpPhysBody body ), ( , body ) )                                      \
	R( lpVec3, GetAngularVelocity, ( const W* p, lpPhysBody body ), ( , body ) )                                     \
	R( lpVec3, GetPointVelocity, ( const W* p, lpPhysBody body, lpPos point ), ( , body, point ) )                   \
	V( SetLinearVelocity, ( W* p, lpPhysBody body, lpVec3 v ), ( , body, v ) )                                       \
	V( SetAngularVelocity, ( W* p, lpPhysBody body, lpVec3 omega ), ( , body, omega ) )                              \
	R( float, GetMass, ( const W* p, lpPhysBody body ), ( , body ) )                                                 \
	V( UpdateMass, ( W* p, lpPhysBody body, float inertiaRadius ), ( , body, inertiaRadius ) )                       \
	V( ApplyForce, ( W* p, lpPhysBody body, lpVec3 force, lpPos point, bool wake ), ( , body, force, point,          \
		wake ) )                                                                                                     \
	V( ApplyImpulse, ( W* p, lpPhysBody body, lpVec3 impulse, lpPos point, bool wake ), ( , body, impulse,           \
		point, wake ) )                                                                                              \
	R( bool, IsAwake, ( const W* p, lpPhysBody body ), ( , body ) )                                                  \
	R( bool, IsStill, ( const W* p, lpPhysBody body ), ( , body ) )                                                  \
	R( float, GetSleepThreshold, ( const W* p, lpPhysBody body ), ( , body ) )                                       \
	V( GetMotion, ( const W* p, lpPhysBody body, lpWorldTransform* transform, lpVec3* linear, lpVec3* angular ),     \
		( , body, transform, linear, angular ) )                                                                     \
	R( float, GetSleepTime, ( const W* p, lpPhysBody body ), ( , body ) )                                            \
	V( SetTransform, ( W* p, lpPhysBody body, lpWorldTransform transform ), ( , body, transform ) )                  \
	V( HashContacts, ( W* p, uint64_t* sums, int bodyCount ), ( , sums, bodyCount ) )                                \
	R( int, GetContactSlotCount, ( const W* p ), () )                                                                \
	V( HashContactRange, ( const W* p, int begin, int end, const uint8_t* only, uint8_t onlyBits, int bodyCount,     \
		lpPhysContactHash* records ), ( , begin, end, only, onlyBits, bodyCount, records ) )                         \
	R( int, GetTouched, ( const W* p, const int** bodies ), ( , bodies ) )                                           \
	V( ClearTouched, ( W* p ), () )                                                                                  \
	V( SetAwake, ( W* p, lpPhysBody body, bool awake ), ( , body, awake ) )                                          \
	V( SetSleepThreshold, ( W* p, lpPhysBody body, float speed ), ( , body, speed ) )                                \
	V( SetGravityScale, ( W* p, lpPhysBody body, float scale ), ( , body, scale ) )                                  \
	R( lpAABB, GetBounds, ( const W* p, lpPhysBody body ), ( , body ) )                                              \
	R( lpVec3, GetMaxExtent, ( const W* p, lpPhysBody body ), ( , body ) )                                           \
	R( lpPhysShape, CreateHullShape, ( W* p, lpPhysBody body, const lpPhysShapeDef* def,                             \
		const lpPhysHull* hull ), ( , body, def, hull ) )                                                            \
	V( SetRollingResistance, ( W* p, lpPhysShape shape, float rollingResistance ), ( , shape, rollingResistance ) )  \
	R( lpPhysShape, CreateSphereShape, ( W* p, lpPhysBody body, const lpPhysShapeDef* def, lpVec3 center,            \
		float radius ), ( , body, def, center, radius ) )                                                            \
	V( DestroyShape, ( W* p, lpPhysShape shape ), ( , shape ) )                                                      \
	R( bool, IsValidShape, ( const W* p, lpPhysShape shape ), ( , shape ) )                                          \
	R( lpPhysBody, GetShapeBody, ( const W* p, lpPhysShape shape ), ( , shape ) )                                    \
	R( int, GetBodyContacts, ( W* p, lpPhysBody body, const lpPhysContact** contacts ), ( , body, contacts ) )       \
	R( bool, IsTouching, ( W* p, lpPhysBody body ), ( , body ) )                                                     \
	R( int, GetHits, ( W* p, const lpPhysHit** hits ), ( , hits ) )                                                  \
	R( bool, GetContactCentroid, ( const W* p, int hit, lpPos* point ), ( , hit, point ) )                           \
	R( int, GetMoves, ( W* p, const lpPhysMove** moves ), ( , moves ) )                                              \
	R( int, OverlapBox, ( W* p, lpAABB box, lpPhysFilter filter, const int** pieces ), ( , box, filter, pieces ) )   \
	R( lpPhysCastHit, CastRay, ( const W* p, lpPos origin, lpVec3 translation, lpPhysFilter filter,                  \
		const lpPhysCastSkip* skip ), ( , origin, translation, filter, skip ) )                                      \
	R( lpPhysCastHit, CastShape, ( const W* p, lpPos origin, const lpVec3* points, int count, float radius,          \
		lpVec3 translation, lpPhysFilter filter, const lpPhysCastSkip* skip ), ( , origin, points, count, radius,    \
		translation, filter, skip ) )                                                                                \
	R( lpPhysJoint, CreateJoint, ( W* p, const lpPhysJointDef* def ), ( , def ) )                                    \
	V( DestroyJoint, ( W* p, lpPhysJoint joint, bool wakeBodies ), ( , joint, wakeBodies ) )                         \
	R( bool, IsValidJoint, ( const W* p, lpPhysJoint joint ), ( , joint ) )                                          \
	V( GetJointBodies, ( const W* p, lpPhysJoint joint, lpPhysBody* a, lpPhysBody* b ), ( , joint, a, b ) )          \
	V( WakeJoint, ( W* p, lpPhysJoint joint ), ( , joint ) )                                                         \
	V( GetJointLoad, ( const W* p, lpPhysJoint joint, lpVec3* force, lpVec3* torque ), ( , joint, force, torque ) )  \
	R( int, GetJointImpulses, ( const W* p, lpPhysJoint joint, float* impulses, int capacity ), ( , joint,           \
		impulses, capacity ) )                                                                                       \
	R( float, GetHingeAngle, ( const W* p, lpPhysJoint joint ), ( , joint ) )                                        \
	V( SetHingeMotor, ( W* p, lpPhysJoint joint, float speed ), ( , joint, speed ) )                                 \
	V( SetBallMotor, ( W* p, lpPhysJoint joint, lpVec3 omega ), ( , joint, omega ) )                                 \
	V( SetMotorMaxTorque, ( W* p, lpPhysJoint joint, float torque ), ( , joint, torque ) )                           \
	R( float, GetHingeMotorTorque, ( const W* p, lpPhysJoint joint ), ( , joint ) )                                  \
	R( lpVec3, GetBallMotorTorque, ( const W* p, lpPhysJoint joint ), ( , joint ) )                                  \
	V( SetRopeLength, ( W* p, lpPhysJoint joint, float length ), ( , joint, length ) )

// The calls the integer core takes from a later sub-step (the two-world lab's, after 5d; 5c: a wheel's inertia):
// phys.c refuses them on it by name
#define LP_PHYS_LATER( R, V )                                                                                        \
	R( lpMatrix3, GetInvInertia, ( const W* p, lpPhysBody body ), ( , body ) )                                       \
	V( SetSleepTime, ( W* p, lpPhysBody body, float seconds ), ( , body, seconds ) )                                 \
	R( bool, NudgeContact, ( W* p, int body, int ulps, int* other ), ( , body, ulps, other ) )

#define LP_PHYS_DECLARE_R( ret, name, params, args ) ret LP_PHYS_PREFIX( name ) params;
#define LP_PHYS_DECLARE_V( name, params, args ) void LP_PHYS_PREFIX( name ) params;
#define W lpB3World
#define LP_PHYS_PREFIX( name ) lpB3_##name
LP_PHYS_CALLS( LP_PHYS_DECLARE_R, LP_PHYS_DECLARE_V )
LP_PHYS_LATER( LP_PHYS_DECLARE_R, LP_PHYS_DECLARE_V )
#undef W
#undef LP_PHYS_PREFIX
#define W lpPiWorld
#define LP_PHYS_PREFIX( name ) lpPi_##name
LP_PHYS_CALLS( LP_PHYS_DECLARE_R, LP_PHYS_DECLARE_V )
#undef W
#undef LP_PHYS_PREFIX
