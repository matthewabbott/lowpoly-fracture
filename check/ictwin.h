// SPDX-License-Identifier: MIT
// ictwin.h: one scene on either backend, for step 2a's tests (docs/research/m12-integer-core.md §4, §5): the integer
// core's world (src/iworld.h) or Box3D through phys.h, built from the same body definitions (lpIwBodyDef: boxes and
// spheres) and read back in doubles. Box3D runs the reproductions first and its results are the bars.
#pragma once

#include "iworld.h"
#include "phys.h"

typedef struct lpIcTwin lpIcTwin;

typedef struct lpIcBodyRead
{
	double p[3], q[4], v[3], w[3];
	bool awake;
} lpIcBodyRead;

lpIcTwin* lpIcTwin_Create( bool box3d, const lpIwDef* def ); // Box3D takes the def's hz, substeps, gravity and sleep
// Box3D with its caches as the engine has them and every shape with hit events, reported from hitSpeed (m/s); and the
// last step's hits as lpPhys_GetHits orders them (pair keys and approach speeds; returns the count)
lpIcTwin* lpIcTwin_CreateHits( const lpIwDef* def, float hitSpeed );
int lpIcTwin_Hits( const lpIcTwin* t, uint64_t* pairs, float* speeds, int capacity );
// Through phys.h on either backend (row 2's tables, test/test_iphys.c): Box3D's caches as the engine has them, every
// shape with hit events; and the world with the bodies' handles (body k's at k)
lpIcTwin* lpIcTwin_CreatePhys( const lpIwDef* def, bool integer, float hitSpeed );
lpPhys* lpIcTwin_Phys( const lpIcTwin* t, const lpPhysBody** bodies );
// As _CreatePhys (hits from 1000 m/s), with collision classes (step 5a2's F): body k's class is classOf[k] (the
// caller's, read as it is when asked: Box3D's pairFilter, the integer backend's pairClass), the table solve (bit b of
// solve[a]: classes a and b collide); the shapes of a body whose class is in asks (a bit each) ask the table
lpIcTwin* lpIcTwin_CreateClassed( const lpIwDef* def, bool integer, const uint8_t* classOf,
								  const uint32_t solve[LP_PHYS_CLASSES], uint32_t asks );
void lpIcTwin_Recreate( lpIcTwin* t, int body ); // its one shape destroyed and made again (as lpRecreateShapes)
void lpIcTwin_Reshape( lpIcTwin* t, int body, const lpIwBodyDef* d ); // its one shape made again as d's (its pose kept)
void lpIcTwin_DropShape( lpIcTwin* t, int body ); // its first shape destroyed, its mass from the rest (phys.h's)
void lpIcTwin_Joint( const lpIcTwin* t, int joint, lpPhysJoint* out ); // phys.h's handle of a joint (phys.h's twins)
void lpIcTwin_SetHits( lpIcTwin* t, bool hits ); // the shapes added after: hit events on or off (phys.h's twins)
void lpIcTwin_Destroy( lpIcTwin* t );
int lpIcTwin_Add( lpIcTwin* t, const lpIwBodyDef* def );
void lpIcTwin_Remove( lpIcTwin* t, int body );
void lpIcTwin_SetVelocity( lpIcTwin* t, int body, const double v[3], const double w[3] );
void lpIcTwin_SetGravityScale( lpIcTwin* t, int body, double scale );
void lpIcTwin_SetRolling( lpIcTwin* t, int body, double rolling ); // its first shape's rolling resistance
void lpIcTwin_ApplyForce( lpIcTwin* t, int body, const double f[3], const double point[3] ); // for the next step
void lpIcTwin_Step( lpIcTwin* t );
int lpIcTwin_AddJoint( lpIcTwin* t, const lpIwJointDef* def ); // Box3D's through phys.h (collideConnected false)
// A hinge's servo (lpIw_SetServo); Box3D's motor speed set so from its angle before each step, as link.c does
void lpIcTwin_SetServo( lpIcTwin* t, int joint, double target, double gain, double feed, double top, double torque );
double lpIcTwin_MotorTorque( const lpIcTwin* t, int joint ); // a hinge's, N m
void lpIcTwin_JointLoad( const lpIcTwin* t, int joint, double force[3], double torque[3] ); // on B, world
void lpIcTwin_SetBallMotor( lpIcTwin* t, int joint, const double omega[3], double torque );
lpIcBodyRead lpIcTwin_Read( const lpIcTwin* t, int body );
double lpIcTwin_Mass( const lpIcTwin* t, int body );
lpIWorld* lpIcTwin_World( lpIcTwin* t ); // NULL on Box3D
const lpPhysHull* lpIcTwin_Hull( const lpIcTwin* t, int k ); // phys.h's hulls in the order made (NULL past them)
// The last step's reference choice of its touching hull pairs, the largest of them (2 face A, 3 face B, 4 an edge
// pair; 0 for none: one pair in the range gauge's drops), and on the core whether one was an exact tie
int lpIcTwin_Reference( const lpIcTwin* t, bool* tie );

// The tests' bodies: a box (density 0: static) and a ball; and a twin without sleep on a ground half wide, its top at 0
lpIwBodyDef lpIcBox( double hx, double hy, double hz, double x, double y, double z, double density );
lpIwBodyDef lpIcBall( double r, double x, double y, double z, double density );
lpIcTwin* lpIcTwin_Ground( bool box3d, double half, double gravity );
lpIcTwin* lpIcTwin_GroundOn( bool box3d, double half, double gravity, lpTaskPool* pool ); // the core on a pool

// A box made a rock for a compound's child (def, its arrays here: used where it lies): a hull of its corners cut
// unevenly (24 points), or (sides > 0) a prism of that many sides about y (radius half[0], half height half[1]), made
// as the engine makes a piece's (sides < 0: the box's own corners); its material and pose kept
typedef struct lpIcHull
{
	lpIwShapeDef def;
	double points[3 * 128], planes[4 * 128];
	uint8_t sizes[128], indices[512];
} lpIcHull;
lpIwBodyDef lpIcRock( lpIwBodyDef box, lpIcHull* h, int sides );

// The toy's scenes (lab/gpu/toy/scene.c), for the tests and the bench: stack10, a 10 m ground and ten 0.5 m cubes
// (bodies 0-10); pile200, a pit (a ground 12 m wide and four walls 2.5 m high, bodies 0-4) and 200 boxes of 0.2 to
// 0.4 m sides, turned at random by the seed, in 8 layers of 5 x 5 from 3 m up. pile200 writes the 205 bodies' defs to
// defs when given
void lpIcStack10( lpIcTwin* t );
void lpIcPile200( lpIcTwin* t, uint64_t seed, lpIwBodyDef* defs, lpIcHull* rocks ); // rocks: 200 (lpIcRock's)

// Kinetic energy of the dynamic bodies, J (translation and rotation, inertia from the body's own mass and shape)
double lpIcTwin_Energy( const lpIcTwin* t );

