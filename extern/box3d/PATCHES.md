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
  `b3World_VisitContactStateRange` and `b3World_GetContactSlotCount` split the walk among threads. Its `satType`
  (milestone 12): a hull pair's SAT cache feature (face A, face B, an edge pair), read by the integer core's range
  gauge (test/test_iworld.c) to tell its reference choice; never restored, never hashed.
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
- `hull.c`, quickhull (`b3CreateHull`) on hulls that collapse as they are built: it went round for ever, or walked
  into freed edges, where it now returns NULL. The inputs are slabs a few micrometres thick (thinner than the builder's
  own tolerances make faces of), needles and flat clouds: the face merges after a vertex is added
  (`b3HullBuilder_MergeFaces`) then meet faces that no longer bound a volume, which `b3HullBuilder_ConnectFaces` and
  `b3HullBuilder_ConnectEdges` took for granted. Exact fracture met it (milestone 11a's C5: eight points of a 0.30 x
  0.15 m plate 1.95 um thick, axis-aligned, a masonry joint half a micrometre off its wall's face). The builder has a
  `failed` flag (`b3HullBuilder`); each check below sets it before anything is rewired, the merge loops and
  `b3HullBuilder_AddVertexToHull` unwind, and `b3HullBuilder_Construct` returns false, so `b3CreateHull` frees its
  work and returns NULL as it does for any hull it cannot build. Six checks, each marked `lowpoly-fracture` in the
  source:
  1. **The hang.** `b3HullBuilder_ConnectFaces( edge )` walks back from `edge` while the edges of its face border the
     face being absorbed (`while ( edgePrev->twin->face == twin->face )`, and the same forward). When the two faces
     share every edge (the hull is a two-sided polygon: a plate whose two sides are all that is left), the walk never
     ends. Trigger: the plate above. Now: each walk counts its steps, and more steps than the builder's edge pool
     holds (`b->edgeCapacity`, a count: a ring cannot be longer) fails the builder. Returns NULL.
  2. **A second shared edge** (first crash: `b3NewellPlane` read through a retired edge, SEGV at address 0x10). The
     two faces share the chain the walks found and, apart from it, another edge. Once they are one face that edge is
     twinned with an edge of its own face, and the next `b3HullBuilder_ConnectEdges` rewires through it. Trigger: a cut
     plate 18 um thick (eight points). Now: before the merge, each edge the absorbed face brings is checked not to
     border the absorbing face (bounded by the same count). Returns NULL.
  3. **A single edge that the first corner drops** (second crash, the same read). The absorbed face brings one edge
     (`twinNext == twinPrev`) and the first `b3HullBuilder_ConnectEdges( edgePrev, twinNext )` finds it redundant (its
     neighbour is `edgePrev`'s neighbour too): it drops the edge and goes on from the edge's old `next`, which is in
     the chain just destroyed, and the second corner is then made with the dropped edge. Trigger: a cut plate 10 um
     thick (ten points). Now: that case fails the builder before anything is rewired. Returns NULL. (A fix that keeps
     the hull would link the second corner first; a hull that has come to this has no volume worth keeping.)
  4. **`b3HullBuilder_ConnectEdges`, the neighbour's edges out of order.** When `prev` and `next` border the same
     face the code takes that face's two edges to follow one another (`next->twin->next == prev->twin`), and the face
     not to be `prev`'s own. Neither holds on a face that touches a vertex twice. Now checked. Returns NULL.
  5. **`b3HullBuilder_ConnectEdges`, a dead triangle inside its neighbour.** When the shared face is a triangle its
     third edge's twin becomes `prev`'s twin; if that twin is in `prev`'s own face (the triangle has the one face on
     all three sides) or in the triangle, the face is twinned with itself. Now checked. Returns NULL. (4 and 5 are
     what 2 and 3 lead to one merge later; they are checked where they would do the damage.)
  6. **Fewer than three horizon edges** (`b3HullBuilder_AddVertexToHull`): upstream asserts `horizonCount >= 3` and,
     without asserts, builds a cone of one or two faces that ends as NULL. Trigger: points within 0.1 um to 0.25 mm of
     a line (a needle). Now: it fails the builder, so a build with asserts returns NULL as a release build did, in
     place of aborting. No release result changes (4,000,000 shapes, the counts the same before and after).
  A hull with volume never meets any of them: every `lpf_bench` hash is unchanged (24 of 24, state and solver). The fuzz
  was `lpf_test`'s `TestQuickhullThin` with more seeds (`--fuzz 4000000`; ASan and UBSan, Box3D's asserts on; 112 s on
  the Spark). The engine stopped running quickhull at C6, and that test and `lpPhys_CreateHull` went in the density pass
  (2026-11-28), so no test exercises this patch now: the record below is what it was. Seeded shapes: plates, plates cut
  by up to five planes, wedges, points on a plane, on a line, and a box's corners repeated, 0.1 um to 1.6 mm wide, a
  quarter axis-aligned, half out to 120 m. Result: 0 hangs, 0 crashes, 0 sanitizer errors, 0 aborts, every hull returned
  valid (`b3ValidateHull`); the same on a build with ASan and no asserts. Before the patch, of the first 1600 seeds 196
  never returned and 5 crashed (those 1600 run in every `lpf_test`). Without a hull, by width, solids (plates, cut
  plates, wedges): under 0.1 um 99.5%, 0.1 to 0.32 um 99.4%, 0.32 to 1 um 96%, 1 to 3.2 um 84%, 3.2 to 10 um 71%, 10 to
  32 um 42%, 32 um to 0.1 mm 1.1% (3303 of 311,589), 0.1 mm and over 0 of 746,834. That last number is the margin of
  `lpShape_CreateHull`'s guard, which gives no hull to a shape under 0.1 mm wide (`LP_HULL_MIN_WIDTH`, dust by rule,
  counted): what the guard lets through, quickhull builds. The exact masonry pattern also does not cut within 30 um of a
  piece's surface (`LP_XPATTERN_THIN`), which is where the slab came from. Clouds can fail at any width (a needle, four
  corners of one face) and NULL is their answer. Physics hulls leave quickhull at C6 (`b3CreateHullFromFaces`).
- `hull.c`, `b3UpdateHullBulkProperties`: the sums are in double (volume, centroid, area, the six inertia sums, and the
  Steiner term, which was `b3Steiner` in floats), and the results are rounded to float once, at the end. The inner
  radius is still the float plane distances of the rounded centre. Why: the function refuses a hull whose volume, area
  or inner radius is not positive, and both ways of making a hull end in it (`b3CreateHull` and `b3CreateHullFromFaces`,
  through `b3MakeHull`). In floats the error of a needle's volume grows with the square of its length over its width
  (each tetrahedron from the first vertex is a difference of products of long edges), and past a few thousand to one the
  volume or the radius came out negative: a valid hull was refused, whoever built its faces, and its cell became dust
  (milestone 11a's C6a met it; "The limit that is left" in section "C6a" of docs/research/m11a-exact-fracture.md at tag
  docs-archive-2026-11). Prisms of 3 to 8 sides, half of them out to 100 m, 2000 a row (`build/c5/needleprobe2.c`,
  scratch), refused before -> after:

  | width | length / width | from faces | reduced hull | both steps of `lpShape_CreateHullWelded` | quickhull | volume off, from faces: median, worst |
  |---|---|---|---|---|---|---|
  | 0.15 mm | 4000 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 5.5%, 64% -> 4.7%, 63% |
  | 0.15 mm | 8000 | 4 -> 0 | 3 -> 0 | 1 -> 0 | 129 -> 123 | 9.4%, 82% -> 4.8%, 63% |
  | 0.15 mm | 16000 | 146 -> 0 | 144 -> 0 | 49 -> 0 | 800 -> 781 | 22%, 240% -> 4.7%, 62% |
  | 0.15 mm | 32000 | 424 -> 0 | 448 -> 0 | 211 -> 0 | 1225 -> 1203 | 38%, 919% -> 4.7%, 65% |
  | 0.5 mm | 4000 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 1 -> 1 | 1.7%, 22% -> 0.8%, 5.6% |
  | 0.5 mm | 8000 | 6 -> 0 | 3 -> 0 | 1 -> 0 | 148 -> 139 | 4.1%, 79% -> 0.8%, 5.6% |
  | 0.5 mm | 16000 | 189 -> 0 | 180 -> 0 | 45 -> 0 | 921 -> 883 | 14%, 535% -> 0.8%, 4.7% |
  | 2 mm | 4000 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 0 -> 0 | 1.0%, 24% -> 0.2%, 1.3% |

  With the patch nothing built from faces is refused at any ratio the grid holds: none on rows up to 512,000 to 1
  (0.15 mm by 77 m), and of 4.5 million solids in `TestWeldedHullThin` with more seeds (`--fuzz 12000000`; needles up to
  32 m long, judged up to 256,000 to 1, half of what was found clean; 1665 past that, all with a hull). The volume
  that is left "off" is the needle's own: a section 0.15 mm across, 100 m out, has 5% of its area in the steps of
  its float vertices. Quickhull gains little (the last column but one): it refuses most needles in its builder,
  before it gets here. `TestWeldedHullThin` went in the density pass (2026-11-28), so this is the record of what it
  found; `TestWeldedHull`'s clouds and two plates keep its cases.
  Determinism: only `+ - * /` and `sqrt` on doubles, which IEEE 754 rounds the same everywhere; Box3D is compiled
  with the core's flags (`-ffp-contract=off` on gcc and clang, also set by Box3D's own CMakeLists; `/fp:precise` on
  MSVC, from the root's `add_compile_options`, which comes before `add_subdirectory(extern/box3d)`), and the object
  file has no fused multiply-add on aarch64. **Every hash changes**: a hull's mass, centre and inertia are the same
  to about 2e-7, 1 um and 2e-6 (boxes and clouds up to 3 m, 10 m from the origin), not to the bit, so every body's
  mass data moves in its last bits. Cost: none measured (the hull stage of the recorded jobs replays at 24.1 against
  24.2 ms on barrage, 8.2 against 8.2 on keep). Milestone 11a, before C6b; whether mass comes from the exact cell
  instead is C8's question.

- `distance.c`, `b3SolveSimplex4`: GJK could return distance 0 for two solids well apart, and its answer depended on
  which came first (found by the weld test's fuzz, milestone 11a C7a: one pair in four million, 0.748 m apart; the
  pair is TestGjkFlatTetrahedron's). Box3D has no convergence test, only "a support pair already in the simplex": a
  support point coplanar with the simplex's triangle (here the four Minkowski points A7-B7, A5-B7, A5-B6, A7-B6 are a
  parallelogram) is added, the flat tetrahedron reduces to the same triangle with the squared distance one ulp
  smaller, and the point is added again. The second time no vertex, edge or face region claims the origin, so the
  solve falls through to "inside the tetrahedron" with a divisor of rounding noise (2^-31 against coordinates of
  +-0.104) and barycentric coordinates of +-2.2e8: the caller takes the four-point simplex as an overlap and the
  witness points come out at (1024, -128, 128). The other order computes that divisor as exactly 0 and keeps the
  triangle. The inside region now also asks for four coordinates of one sign, else it reports no progress and the
  caller keeps the last simplex. Upstream's `b3ShapeDistance` is unchanged at 042be58 (2026-11-25).

## Known issues at this commit (found in a code audit; not patched, avoided instead)

- `body.c`, `b3Body_SetType`: turning a body static wakes its whole sleeping island (`b3WakeBody` on its solver set) and
  destroys its contacts without telling anyone, so a freeze changed bodies the state hash never heard of. Not patched:
  `lpPhys_SetDynamic` gathers the island and the contact partners first and reports them (`TestFreezeWakesIsland`).

- `solver.c`, `b3FinalizeBodiesTask`: the sleep test takes the larger of the body's speed and half the step's position
  correction over the step, so a body pinched under a heavy one (stones under a fallen 1,900-piece deck, 4 to 11 cm
  deep) reads 0.1 to 1.2 m/s while its true speed is under 1 mm/s, and its whole island never sleeps. Not patched: our
  freeze path counts a body still by its own velocities as asleep (`lpPhys_IsStill`, src/debris.c).

- `simd.h`: other places where a zero's sign still depends on the path, none of which reaches stored state: `b3NegV`
  is `0 - a` on SSE but `-a` in the 3-lane scalar path that ARM64 uses (only the SAT's face separation calls it, and
  only compares the result), and NEON's `b3UnionAABBV` uses `vminq`/`vmaxq` (bounds are only compared).

- `distance.c`, `b3ShapeDistance` (GJK): no convergence test (it stops only on a support pair already in the simplex or
  on the squared distance failing to drop), so one order can overestimate the distance. On the ladder, at one worker: 8
  of about 1.8 million calls answered differently in the two orders, all in CCD's time of impact (siege 5; barrage, town
  and track 1 each), the worst 0.0706 m against a proven 0.0595 m, the rest under 1 mm; with the patch above, 4 in 40
  million fuzz pairs, all under 0.6 mm, and no false zero. We reach it through CCD (`b3TimeOfImpact`), shape casts
  (`b3World_CastShape`: wheels, footholds) and `lpPhys_HullDistance`; Box3D's other 13 callers are for spheres,
  capsules, meshes, height fields, movers, closest-point queries and `b3World_Explode`, none of which we use. Measured
  in milestone 11a's C8 (docs/research/m11a-exact-fracture.md at tag docs-archive-2026-11, section "C8: the plan", item
  7) and left as it is. Every call asked again in both orders from empty caches, twelve rungs, 1.80 million calls: 4
  pairs answer more than 0.1 mm apart (siege 2, town 1, track 1), the two over 1 mm both the 120 m ground slab (8
  points, +-60 m) against one 14-vertex piece of debris above it: 0.0595 m one way, which is the true gap (the lowest
  vertex's height), and 0.0706 m the other. The cause is not a missing convergence test but a stall taken for one: in
  the order (debris, slab) the simplex takes a slab corner at a weight of 6e-6, the closest point's distance comes out
  at 0.0705906 where it was 0.0705903 (a rise inside the rounding of sums over coordinates of 60 m), and "the squared
  distance did not drop" ends the search one vertex short; the other order rounds the other way and goes on. Two
  variants, against today's hashes:

  | variant | rungs whose hash changes | two-order answers over 0.1 mm (over 1 mm) | worst |
  |---|---|---|---|
  | as it is | - | 4 (2) | 7.06 against 5.95 cm |
  | stop when the new support gains under 1e-6 of the distance | 10 of 12 | 4 (3) | 17.9 against 2.8 cm (barrage) |
  | go on through a rise under 1e-4, four times at most | 11 of 12 | 3 (1) | 3.9 mm against 0: a false zero (siege) |

  Neither is a fix. One that holds in float32 against so large a shape is more than a test (the search direction
  from the closest point rather than the simplex's normal, or ground that is a plane). Since milestone 11a's C8 no
  code of ours asks GJK for a decision (welds go by the exact test); what is left is Box3D's own use, where a gap
  overestimated by a centimetre lets a body arrive a centimetre late in CCD. Milestone 12's core does not inherit it.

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
