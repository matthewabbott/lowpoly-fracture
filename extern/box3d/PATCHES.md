# Box3D (vendored)

- Upstream: https://github.com/erincatto/box3d (MIT, see LICENSE)
- Pinned commit: `5643cd81ff07fd0497e3bfcdf04f6425cc8a2e7f` (2026-09-25, "Remove compound mesh child material limit. (#172)")
- Vendored subset: `include/`, `src/`, `CMakeLists.txt`, `LICENSE`, `README.md`. Samples, tests, benchmark,
  docs and data are not vendored; clone upstream at the pinned commit to run them.
- Upstream does not accept pull requests. Any local change must be listed below with its reason, so a future
  update can re-apply or drop it.

## Local patches

- `revolute_joint.c`, `b3GetRevoluteJointTorque`: the axial impulse (spring, motor and limits) was counted twice,
  once along `rotationAxisZ` (as the solver applies it) and again along the frame's z axis, so a hinge at its limit or
  driven by its motor reported twice its axial torque. The second term is dropped. Links judge a hinge's load from
  this getter, and motorised hinges read their drive from it. (The getter still writes `perpAxisX/Y`, which
  `b3PrepareRevoluteJoint` recomputes anyway.)

- `scheduler.c`, `b3SchedulerExecuteOne`: `b3FpGuard()` before each task puts back a floating-point control word
  that flushes subnormals or changes rounding (MXCSR on x86, FPCR on ARM64), as our own workers do (`lpFpGuard`,
  determinism rule 15). Scheduler threads inherit their creator's control word on POSIX, and milestone 7's experiment
  E9 showed flush-to-zero changes the stress solver's results. Drop it if upstream ever exposes a per-task hook.

- `physics_world.c`, `b3World_VisitContactState` (new, declared in `box3d.h`): one walk over the touching contacts,
  reporting what each carries into the next step (manifolds with their warm-start impulses and feature ids, the
  recycling cache, flags, which bodies are static) with its shapes' and bodies' user data, so the state hash (milestone 10)
  covers it.
  Reading the same through `b3Body_GetContactData` per body costs 0.5 to 2 ms at the bench peaks.
  `b3World_VisitContactStateRange` and `b3World_GetContactSlotCount` split the walk among threads.
- `body.c`, `b3Body_GetSleepTime` (new): the body's sleep timer, for the state hash. `b3Body_SetSleepTime` (new) sets
  it, for the two-world lab's repair (src/lab.c).
- `joint.c`, `b3Joint_GetImpulses` (new): the impulses a joint's next solve starts from (point, limit, motor and
  spring impulses, by joint type), for the state hash: a joint's warm start carries into the next step like a
  contact's.
- `physics_world.c`, `b3World_RestoreContactState` (new): writes a touching contact's manifolds and recycling caches
  back, by its slot, for the same lab (a repair that copies warm starts, and the injected warm-start desync).
- `body.c`, `b3Body_GetMotion` (new): the transform and both velocities in one lookup instead of three, for the state
  hash, which reads every body that moved each tick.
- `simd.h`, the wide `b3MinW` and `b3MaxW` on NEON and on the scalar path, and the scalar `b3SymClampW`: SSE's rule
  (`minps`/`maxps` give `b` unless `a` is strictly less, or greater). NEON's `FMIN`/`FMAX` order -0 below +0, and the
  scalar path used `<=`/`>=`. Both disagreed with x64 on the sign of a zero. The twist clamp
  (`b3SymClampW(a, b)` with no normal impulse, so `b` = 0) left -0 in the warm start on ARM64 where x64 left +0. The
  motion was identical, but from milestone 10, which hashes warm starts, every ARM64 leg's hash split from x64 on 22
  of 24 ladder rows. With the patch, NEON and the scalar path (`BOX3D_DISABLE_SIMD`) both match x64's raw hashes on all
  24 rows; the scalar path matched none before. NEON pays two instructions per min or max: +1.2 to 1.8% physics time
  on aarch64 (perf log, 2026-10-04). Milestone 7's red team (R10) had asked for this patch.
- `hull.c`, `b3CreateHullFromFaces` (new, declared in `collision.h`): a hull from known topology instead of quickhull.
  Fracture knows each cell's faces, loops and planes (exactly, from milestone 11a), and quickhull of the same points
  costs 3.5 times as much and may split a face that is a float's width off its plane, or merge two near-coplanar ones.
  It takes the points, a plane per face and the faces' loops (counter-clockwise from outside) back to back, and keeps
  their order: vertex i is point i, face i is loop i, the face's edge starts at the loop's first point. It returns NULL
  for a surface that is open, not manifold (an edge used twice the same way or by three faces, two fans at a point) or
  inconsistently oriented, for an index out of range, an unused point, a non-finite point or a plane not of unit
  length, over `B3_MAX_HULL_VERTICES`, `B3_MAX_HULL_FACES` or `B3_MAX_HULL_EDGES`, and for no volume or a centroid not
  behind every plane (convexity itself is the caller's). The step after quickhull (allocation and layout, the SOA
  copies, each vertex's edge, bounds, bulk properties, validation, hash) is `b3MakeHull`, split off the end of
  `b3CreateHull` and shared: `b3CreateHull` fills the final arrays from its builder and calls it, so its hulls are byte
  for byte what they were (every `lpf_bench` hash unchanged). With it, `b3UpdateHullBulkProperties` loses its three
  `B3_VALIDATE`s (no volume, the centroid not behind a face, the inner radius), which it also reports by returning
  false, as faces from the caller may be degenerate and must give NULL; `b3CreateHull` validates its own result
  instead (`B3_VALIDATE( hull != NULL )`). And `b3IsValidHull`'s checks are compiled in every build as
  `b3ValidateHull` (new, declared in `collision.h`), which `b3IsValidHull` calls with validation on as before, so tests
  check hulls in release builds (`lpPhys_IsValidHull`). Milestone 11a's C4; physics hulls switch to it at C6.

## Known issues at this commit (found in a code audit; not patched, avoided instead)

- `simd.h`: other places where a zero's sign still depends on the path, none of which reaches stored state: `b3NegV`
  is `0 - a` on SSE but `-a` in the 3-lane scalar path that ARM64 uses (only the SAT's face separation calls it, and
  only compares the result), and NEON's `b3UnionAABBV` uses `vminq`/`vmaxq` (bounds are only compared).

- `solver.c:443`: CCD calls `world->preSolveFcn` without a NULL check. Never enable `enablePreSolveEvents` on a
  shape unless a presolve callback is registered.
- `body.c:1571-1591`: `b3Body_SetType` sets `world->locked` and returns early without unlocking for bodies with
  compound or height-field shapes. We only change the type of hull-shape bodies.
- `shape.c:1402-1410`: `b3Shape_SetFilter` assigns the new filter before comparing category bits, so it always
  recreates the broadphase proxy. It is slow but safe; we set filters at shape creation instead.
- `contact.c:248, 322-330`: contact-event, presolve and rolling-resistance settings are captured when a contact is
  created; toggling them on a shape only affects future contacts.
- `joint.c:1432`: `b3Joint_GetAngularSeparation` asserts on wheel joints.
- `joint.c:1379-1398`, `b3Joint_GetAngularSeparation` on a revolute joint: it takes the bodies' relative rotation, not
  the joint frames', and removes its component about the bodies' z axis as "the hinge angle". A hinge whose axis is not
  its bodies' z (a mech's knee) reads its own angle as separation, and the limit test measures the twist about the
  wrong axis. Rigs measure their joints' give against their own model instead.
- `joint.c:1114`: the wheel joint reaction force is marked "todo probably wrong".
- `wheel_joint.c`, `b3GetWheelJointForce`: adds `lowerSuspensionLimit` (a length) to impulses, has the wrong sign on
  the upper limit and permutes the axes; `b3GetWheelJointTorque` returns only the spin impulse. Our wheels use no
  joint (`src/wheel.c`), so nothing reads them.
- `prismatic_joint.c`, `b3GetPrismaticJointForce`: adds the upper limit impulse where the solver subtracts it. No
  link uses a prismatic joint yet.
- The custom filter callback runs only at pair creation, and both callbacks run on worker threads (they must be
  pure).
- `hull.c`, `b3CreateHull` (quickhull) never returns for some slabs between about 0.5 and 2 um thick: eight points of
  a 0.30 x 0.15 m plate 1.95 um thick, axis-aligned, loop for ever in `b3HullBuilder_ConnectFaces` (the walk
  `while ( edgePrev->twin->face == twin->face )` goes round a face whose every edge borders the face being merged into
  it: the hull has collapsed to a two-sided polygon). Thicker, it builds the box; thinner, it welds the plate to four
  points or returns NULL. Exact fracture met it (milestone 11a's C5: a masonry joint 0.5 um off its wall's face cut
  such a slab). Avoided twice over: the exact masonry pattern does not cut within 30 um of a piece's surface
  (`LP_XPATTERN_THIN`), and `lpShape_CreateHull` gives no hull to a shape under 0.1 mm wide (`LP_HULL_MIN_WIDTH`), fifty
  times the thickest slab that hung. Physics hulls leave quickhull at C6 (`b3CreateHullFromFaces`).
