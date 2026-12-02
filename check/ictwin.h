// SPDX-License-Identifier: MIT
// ictwin.h: one scene on either backend, for step 2a's tests (docs/research/m12-integer-core.md §4, §5): the integer
// core's world (src/iworld.h) or Box3D through phys.h, built from the same body definitions (lpIwBodyDef: boxes and
// spheres) and read back in doubles. Box3D runs the reproductions first and its results are the bars.
#pragma once

#include "iworld.h"

typedef struct lpIcTwin lpIcTwin;

typedef struct lpIcBodyRead
{
	double p[3], q[4], v[3], w[3];
	bool awake;
} lpIcBodyRead;

lpIcTwin* lpIcTwin_Create( bool box3d, const lpIwDef* def ); // Box3D takes the def's hz, substeps, gravity and sleep
void lpIcTwin_Destroy( lpIcTwin* t );
int lpIcTwin_Add( lpIcTwin* t, const lpIwBodyDef* def );
void lpIcTwin_Remove( lpIcTwin* t, int body );
void lpIcTwin_SetVelocity( lpIcTwin* t, int body, const double v[3], const double w[3] );
void lpIcTwin_Step( lpIcTwin* t );
lpIcBodyRead lpIcTwin_Read( const lpIcTwin* t, int body );
double lpIcTwin_Mass( const lpIcTwin* t, int body );
lpIWorld* lpIcTwin_World( lpIcTwin* t ); // NULL on Box3D

// The tests' bodies: a box (density 0: static) and a ball; and a twin without sleep on a ground half wide, its top at 0
lpIwBodyDef lpIcBox( double hx, double hy, double hz, double x, double y, double z, double density );
lpIwBodyDef lpIcBall( double r, double x, double y, double z, double density );
lpIcTwin* lpIcTwin_Ground( bool box3d, double half, double gravity );

// Kinetic energy of the dynamic bodies, J (translation and rotation, inertia from the body's own mass and shape)
double lpIcTwin_Energy( const lpIcTwin* t );
