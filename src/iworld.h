// SPDX-License-Identifier: MIT
// iworld.h: the integer core's host side, steps 2a and 2b (docs/research/m12-integer-core.md §4, §5): spheres and
// boxes on static ground, stepped by the kernels of src/icore (narrow.c, contact.c), the rows coloured per tick
// (Jones-Plassmann, hubs' rows deferred, a Jacobi remainder): the push is Box3D's soft step with the birth allowance
// and the overlap bias capped at 1 m/s (§4's experiment). Not behind phys.h yet (the seam is step 5): the tests and the
// bench build worlds here and Box3D's beside them. Integer C in the step; doubles only where a body is made (its mass,
// inertia and formats, once).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "icore/contact.h"
#include "icore/joint.h"
#include "icore/narrow.h"
#include "icore/query.h"

typedef struct lpTaskPool lpTaskPool;
typedef struct lpIWorld lpIWorld;

#define LP_IW_CLASSES 16 // the collision classes (lpWorldDef.pairModes'), a body's in lpIWorld.pairClass

typedef struct lpIwDef
{
	int hz;			  // ticks a second; hz substeps at least 240 (h <= 1/240 s: lpkGyroColumn)
	int substeps;	  // 1 to 16
	double gravity;	  // m/s^2, along -y
	double pushSpeed; // the overlap bias's largest speed, m/s (Box3D's contactSpeed is 3; the core's cap 1, §4)
	bool allowance;	  // a manifold born overlapping keeps its birth overlap, released at 0.5 m/s
	bool carry;		  // last tick's impulses carried by pair key and feature id (warm starting)
	bool recycle;	  // Box3D's contact recycling: last tick's contact kept while the pair barely moved
	bool grown;		  // speculative margins grown by the pair's approach over the tick
	bool sweep;		  // spheres swept against statics (time of impact)
	bool ghosts;	  // contacts refused where a static covers a static's face (ghost edges, §4)
	bool sleep;		  // islands sleep after 30 still ticks
	int colours;	  // C: Jones-Plassmann's colours (at most 32); the rows past them are the remainder (§5)
	int rounds;		  // R: its rounds
	int deferRatio;	  // R_c: a row is deferred when its body H has more than C rows and R_c times the other's mass
					  // (0: never; at most 4096)
	lpTaskPool* pool; // the narrowphase and body kernels split over workers; NULL: one
	uint32_t meets[LP_IW_CLASSES]; // the class-pair table (§3, Box3D's custom filter as data): bit b of meets[a], a
								   // pair of classes a and b collides; asked of pairs with a classed collider
} lpIwDef;

lpIwDef lpIw_DefaultDef( void );

// A compound's child: a box, or a hull of points and faces as lpPhys_CreateHullFromFaces takes them (planes: a unit
// normal and its offset; faceSizes[f] point indices a loop, counter-clockwise from outside), in the body definition's
// frame (p, q), with its own material (the engine's per-piece shape)
typedef struct lpIwShapeDef
{
	double half[3], p[3], q[4]; // q: x, y, z, s
	double density, friction, restitution;
	double rolling;		  // Box3D's rolling resistance (phys.h's: spheres only, a hull's radius counts in a pair)
	const double* points; // 3 a point; pointCount 0: the box
	const double* planes; // 4 a face
	const uint8_t* faceSizes;
	const uint8_t* indices;
	int pointCount, faceCount;
	int key;				   // the host's, for queries: their ties and hits (step 5's piece index)
	uint64_t category, mask; // Box3D's shape filter, for queries (0: its defaults, category 1, mask all)
	bool classed;			 // its pairs ask the class-pair table (lpIwDef.meets: Box3D's enableCustomFiltering)
	bool fresh; // made again on a body already made (lpIw_Remake): its rows dropped, as b3DestroyShape's contacts
} lpIwShapeDef;

#define LP_IW_MAX_SHAPES 64 // a compound's

typedef struct lpIwBodyDef
{
	int shape; // LPK_SHAPE_BOX or LPK_SHAPE_SPHERE
	bool dynamic;
	double half[3]; // a box's half extents, m
	double radius;	// a sphere's
	double c[3];	// a sphere's centre in the frame (p, q), p then the origin and v its velocity (a compound's)
	double p[3];	// the centre
	double q[4];	// x, y, z, s
	double v[3];
	double w[3];
	double density;
	double friction;
	double restitution;
	double rolling;				// the one shape's: as lpIwShapeDef's
	double inertiaRadius;		// m: m r^2 added to the inertia about every axis (lpObjectDef's, lpPhys_UpdateMass)
	int key;					// the one shape's: as lpIwShapeDef's
	uint64_t category, mask;
	const lpIwShapeDef* shapes; // a compound (half, density, friction and restitution above unused): its centre of mass
	int shapeCount;				// at p + q c; 0, the one shape above. Refused (-1): a sphere with anything, a child that
								// is not a solid (§14)
	bool empty;					// static with no collider (a joint's anchor, link.c's): the shape above unused
	bool classed;				// the one shape's: as lpIwShapeDef's
	bool fresh;					// the one shape's: as lpIwShapeDef's
} lpIwBodyDef;

lpIwBodyDef lpIw_DefaultBodyDef( void ); // a static unit box at the origin, density 1000, friction 0.6

// A joint (step 3b): Box3D's weld, revolute (hinge), spherical (ball) or distance (rope) joint as phys_box3d.c makes
// them, its frames in each body's frame (from the origin lpIwBodyDef's p names); the bodies it joins never collide
typedef struct lpIwJointDef
{
	int type; // LPK_JOINT_*
	int bodyA, bodyB;
	double pA[3], qA[4]; // A's frame: a hinge turns about its z (q: x, y, z, s)
	double pB[3], qB[4];
	double hertz, dampingRatio; // a weld's stiffness (0: rigid)
	double lower, upper;		// a hinge's limits, rad: limited when lower < upper
	double cone;				// a ball's cone, rad: limited when > 0
	double length;				// a rope's, m: the most it stretches to; slack below
	bool motor;					// a hinge's servo (lpIw_SetServo; it holds still until set), a ball's motor
	bool collide;				// its bodies collide (Box3D's collideConnected: a rope's)
} lpIwJointDef;

lpIwJointDef lpIw_DefaultJointDef( void ); // a rigid weld of bodies 0 and 1 at their origins

lpIWorld* lpIw_Create( const lpIwDef* def );
void lpIw_Destroy( lpIWorld* w );
int lpIw_AddBody( lpIWorld* w, const lpIwBodyDef* def ); // its index; a body added after the first step is born
void lpIw_RemoveBody( lpIWorld* w, int body );			 // it collides with nothing from the next step on
void lpIw_SetGravityScale( lpIWorld* w, int body, double scale ); // Box3D's: g times scale (1 when added)
void lpIw_SetRolling( lpIWorld* w, int body, int shape, double rolling ); // its rows take it when collided afresh
int lpIw_Remake( lpIWorld* w, int body, const lpIwBodyDef* def, bool cold ); // its shapes changed: at its index
int lpIw_AddJoint( lpIWorld* w, const lpIwJointDef* def ); // its index (its key); bodies at rest stay asleep
void lpIw_RemoveJoint( lpIWorld* w, int joint );
// A hinge's servo (§3, link.c's lpDriveMotors in the substep): speed gain (target - angle) + feed within +-top, its
// torque at most maxTorque; top 0 holds it still
void lpIw_SetServo( lpIWorld* w, int joint, double target, double gain, double feed, double top, double maxTorque );
double lpIw_GetMotorTorque( const lpIWorld* w, int joint ); // a hinge's, N m, at the last substep (Box3D's read)
// The force and torque the joint put on B at the last substep (world frame, N and N m; Box3D's constraint force and
// torque: a rope's along its line, a ball's torque its motor's less its cone's)
void lpIw_GetJointLoad( const lpIWorld* w, int joint, double force[3], double torque[3] );
void lpIw_SetBallMotor( lpIWorld* w, int joint, const double omega[3], double maxTorque ); // B's spin on A's, rad/s
void lpIw_GetBallMotorTorque( const lpIWorld* w, int joint, double torque[3] ); // N m, at the last substep
double lpIw_GetHingeAngle( const lpIWorld* w, int joint ); // rad, at the poses (Box3D's b3RevoluteJoint_GetAngle)
// A rope's length (b3DistanceJoint_SetLengthRange's: at least the linear slop, its impulses cleared)
void lpIw_SetRopeLength( lpIWorld* w, int joint, double length );
// The words a joint carries to its next solve (its exponent and impulses), for the state hash: their count, at most 12
int lpIw_GetJointWords( const lpIWorld* w, int joint, int32_t words[12] );

// A wheel (step 3c): wheel.c's tyre, a joint (LPK_JOINT_WHEEL) from a chassis to the ground its cast finds a tick;
// the forces are this wheel's shares of wheel.c's vehicle (maxDriveForce driveShare, ...)
typedef struct lpIwWheelDef
{
	int chassis;
	double mount[3];			  // the hub at full compression, from the chassis's origin
	double radius, width;		  // the tyre: its cast is a disc of radius - width / 2 rounded by width / 2
	double restLength, maxLength; // the spring's zero and the cast's reach, m
	double stiffness, damping;	  // N/m, N s/m
	double grip, slidingGrip, handbrakeGrip, rollFactor, rollingResistance;
	double driveForce, brakeForce, maxSpeed; // N, N, m/s
	bool handbrake;							 // locked by the handbrake
} lpIwWheelDef;

// A wheel's tick, as wheel.c's lpCastWheel and vehicle give it
typedef struct lpIwWheelTick
{
	double frame[4];				// the tyre in the chassis's frame (x, y, z, s): y up, z its heading (steered)
	int ground;						// the body the cast hit, -1 none
	double length;					// the cast's, from the mount along -y, m
	double point[3], normal[3], friction; // the contact, the ground's normal (world) and its friction
	double throttle, brake, supply; // [-1, 1], [0, 1], [0, 1]
	bool handbrake;
} lpIwWheelTick;

typedef struct lpIwWheelState
{
	double load, along, across; // N at the last substep: the push on the normal, the tyre's two forces
	bool grounded, sliding;		// sliding: at 0.999 of the circle (wheel.c's: next tick's grip)
	double reaction[3];			// the impulse on a dynamic ground over the tick, N s (lpGroundReaction's, capped)
	bool bound;					// the cap bound
} lpIwWheelState;

int lpIw_AddWheel( lpIWorld* w, const lpIwWheelDef* def ); // its joint's index; in the air until set
void lpIw_SetWheel( lpIWorld* w, int wheel, const lpIwWheelTick* tick );
lpIwWheelState lpIw_GetWheel( const lpIWorld* w, int wheel );
void lpIw_Step( lpIWorld* w );

// Reads, in doubles from the integers
void lpIw_GetPosition( const lpIWorld* w, int body, double p[3] );
void lpIw_GetRotation( const lpIWorld* w, int body, double q[4] );
void lpIw_GetVelocity( const lpIWorld* w, int body, double v[3], double omega[3] );
double lpIw_GetMass( const lpIWorld* w, int body );
bool lpIw_IsAwake( const lpIWorld* w, int body );
void lpIw_SetVelocity( lpIWorld* w, int body, const double v[3], const double omega[3] ); // nonzero wakes; NULL kept
void lpIw_Wake( lpIWorld* w, int body );
int64_t lpIw_Speed( const lpIWorld* w, int body ); // |v| + |w| extent, Q9.22: the sleep test's
void lpIw_SetTransform( lpIWorld* w, int body, const double c[3], const double q[4] ); // the centre's; no wake
void lpIw_ApplyImpulse( lpIWorld* w, int body, const double j[3], const double point[3], bool wake );
void lpIw_GetBounds( lpIWorld* w, int body, double lo[3], double hi[3] );
int lpIw_FindLast( const lpIWorld* w, uint64_t key ); // last tick's contact of a pair key, -1 none
// Box3D's b3Body_ApplyForce: F (N) at a world point, applied every substep of the next step (torque about the centre)
// to an awake body (woken when wake)
void lpIw_ApplyForce( lpIWorld* w, int body, const double f[3], const double point[3], bool wake );

typedef struct lpIwStats
{
	int bodies, awake, pairs, rows, points;
	int grownRows;		  // rows whose margin was grown past the speculative distance
	int sweeps, sweepHits; // bodies swept, and moved back to their time of impact
	int kept; // rows kept for bodies asleep (or static) through the step, for when they wake (§4, W1)
	int sweepIterations, sweepIterationsMax, sweepCapped; // the hull sweeps' gaps taken (summed, most in one), capped
	int recycled;		   // pairs whose last contact was kept
	int ghostPatches;	   // the static faces' covered patches (ghost edges)
	int ties, reference[8]; // touching contacts whose reference was an exact tie, and by reference (LPK_AXIS_*)
	int joints;			   // the tick's joints (a body awake)
	int colours, rounds;   // the colours used and Jones-Plassmann's rounds
	int deferred, hubs;	   // rows deferred, and the bodies they defer to
	int remainder;		   // rows in the remainder
	int splitBodies;	   // bodies copied in the remainder
	uint32_t saturations; // this step's
	uint64_t saturationsTotal;
	uint64_t queryCounted; // the queries' saturations, since the world was made
	double deepest; // the deepest point this step, m (>= 0)
	int remade;		// bodies made again (lpIw_Remake), since the world was made
} lpIwStats;

lpIwStats lpIw_GetStats( const lpIWorld* w );

// Lab only, measurement only (lab/gpu/icore/families.c): when set, called before and after each kernel dispatch with
// the dispatch (iworld.c's lpIwRun, or the sweep's args); it reads and may never write simulation state. NULL here.
typedef void ( *lpIwLabHook )( const lpIWorld* w, const void* run, const lpkCollideArgs* sweep, bool after );
extern lpIwLabHook lpIw_labHook;

// The state's hash: every body's pose, velocities and sleep state, every manifold's points and impulses by pair key,
// every joint's impulses by its key (none in a world without joints)
uint64_t lpIw_Hash( const lpIWorld* w );

// Queries (step 4, §13 [f]): read only, on the poses the last step left (bodies added since among them); a shape
// test's saturation is counted (stats' queryCounted). Box3D's filter: a shape counts when its category meets the
// query's mask and its mask the query's category
typedef struct lpIwFilter
{
	uint64_t category, mask;
} lpIwFilter;
// What a cast passes through (phys.h's lpPhysCastSkip less noPieces, step 5's): a hit counts unless on one of bodies,
// on another body than only (when >= 0), on a dynamic body when staticOnly, or at fraction 0 unless startInside
typedef struct lpIwSkip
{
	const int* bodies;
	int bodyCount, only;
	bool staticOnly, startInside;
} lpIwSkip;
typedef struct lpIwShapeRef
{
	int body, child, key; // child: a compound's shape (0 alone)
} lpIwShapeRef;
typedef struct lpIwHit
{
	bool hit;
	double fraction;			// of the translation
	double point[3], normal[3]; // world; the normal zero when the cast starts inside
	lpIwShapeRef shape;
	double friction;
} lpIwHit;
// The closest counted hit; at equal fractions the lower key, then body, then child
lpIwHit lpIw_CastRay( lpIWorld* w, const double origin[3], const double translation[3], lpIwFilter filter,
					  const lpIwSkip* skip );
// b3ShapeCast of a point of radius >= 0 (phys.h's lpPhys_CastShape of one point; the tyre's is lpIw_CastWheel): the
// hit's point on the shape, or halfway at a start within (fraction 0, no normal)
lpIwHit lpIw_CastShape( lpIWorld* w, const double origin[3], double radius, const double translation[3],
						lpIwFilter filter, const lpIwSkip* skip );
// wheel.c's lpCastWheel on the core's own chassis pose at t's frame (no float on the way): its disc of radius - width
// / 2 rounded by width / 2 from the mount down maxLength, the chassis passed through; fills t's ground (-1: none),
// length, point, normal and friction and sets the wheel's frames for lpIw_SetWheel, which follows it each tick
void lpIw_CastWheel( lpIWorld* w, int wheel, lpIwFilter filter, lpIwWheelTick* t );
// The shapes whose bounds (at their poses, grown by the speculative distance) overlap the box [lo, hi], by key, body
// and child; valid until the next query or step
int lpIw_OverlapBox( lpIWorld* w, const double lo[3], const double hi[3], lpIwFilter filter,
					 const lpIwShapeRef** shapes );
uint64_t lpIw_HashGhosts( const lpIWorld* w ); // the ghost patches' words (built in doubles: the legs compare them)
