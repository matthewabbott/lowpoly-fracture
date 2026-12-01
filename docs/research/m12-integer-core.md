# Milestone 12: the integer core with its CPU twin

Written 2026-12-01 at sandbox bc51b56, before any code. The question (docs/roadmap.md §12): how to build Box3D's
replacement, a block-scaled-integer rigid-body core (V4, the owner's verdict of 2026-10-04) whose CPU twin is
bit-identical to the kernels milestone 13 will run on the GPU, behind `src/phys.h` beside Box3D, so that the catalogue
passes on it, the twin costs at most 2.5 times Box3D at one worker (1.5 with AVX2), and its hashes agree on every CI
leg. Sources: [m7-gpu-integer.md](m7-gpu-integer.md) (the design), [m11-gpu-lab.md](m11-gpu-lab.md) and `lab/gpu/toy`
(what was proven), [debris-at-scale.md](debris-at-scale.md), the moon panel (graveyard, research/2026-12-01-m13-exit)
and milestone 8's lag verdict (`git show docs-archive-2026-11:docs/roadmap.md`, "8. The physics seam", step 5).

## The plan

### Decisions in one screen

- **Source: C that is also Slang's HLSL**, one subset under a small shim (`src/icore/lpk.h`). The twin is the C
  compilers' build of the files the GPU will compile; no generated code. slangc compiles every kernel file to SPIR-V
  in one check from the first commit, so the subset cannot drift and milestone 13 adds a runtime, not a rewrite. The
  float dialect F and the double reference D are not carried: Box3D, in the same engine, is the reference.
- **Formats: the toy's V4**, plus a per-body anchor exponent so a dynamic body may span an object's whole ±128 m;
  every narrow saturates and counts. Mass and inertia come from the exact cells.
- **A second backend behind phys.h**, chosen per world, with the lag verdict's asks built in: servos and tyres as rows
  of the step, one snapshot per tick, writes as commands, filters as a class-pair table. The integer core runs **one
  tick of pipeline lag** as its semantics from the seam step on. Box3D keeps today's semantics and its 28 hashes.
- **Colouring per tick from state** (Jones-Plassmann, first fit, priorities from pair keys), at most C = 16 colours
  and R = 24 rounds, as tick inputs; what is left goes to an order-free Jacobi remainder with mass splitting. A hub's
  rows with partners under 1/R_c of its mass (R_c per class pair) give the hub their impulses as one integer sum after
  each colour: **deferred reaction**, still two-way (every impulse arrives within the substep). It takes the
  overpass's remainder from 44% of rows to under 1%.
- **Overlap is pushed out without momentum**: the push moves positions through pseudo-velocities that are dropped
  each substep, and an overlap a pair is born with is let out at 0.5 m/s, so Box3D's squeeze of a light body after a
  split (roadmap, "A block squeezed out") is not inherited; its recorded cases are step 2's tests.
- **Keys, not indices, order everything**, so a unit stepped alone or restored into other slots gives the world's
  bits (tested).
- **Verification:** a lint, UBSan, a startup battery on every machine and leg, CBMC on helpers and one contact row.
  No Eva.
- **Nine steps,** about 9,900 lines of core, 1,200 changed in callers, 2,500 of tests, about 62 agent-days. The
  vertical slice (spheres and hulls on static ground, hashed, judged on the toy's acceptance scenes) comes right after
  the arithmetic. At the end the integer core is the default if the exit holds and siege fits the floor at four
  workers; Box3D stays selectable until milestone 13's gate deletes it.

### 1. Source form and language

Three candidates, judged on what milestone 13 compiles from the same files, what agents read, debug and prove, and
what our 15 CI legs build.

- **Slang with a generated C++ twin** (the toy): proven bit-exact on five GPUs and every twin compiler tried. But the
  twin is generated: the 4,074 lines of Slang behind the toy's kernels become 24,827 lines of C++ for V4 alone
  (`lab/gpu/gen/toy/V4/kernels.cpp`, kernels like `_pushContacts( void* _S1421, ... )` among `#line` marks), which
  agents would debug and prove; Slang's CPU target is preliminary (m7 §7); every CI leg would need slangc.
- **Plain C, ported later:** readable and provable, but milestone 13 rewrites every kernel, and two sources that must
  agree to the bit are what a twin exists to avoid.
- **C that is also Slang's HLSL** (m7 §7's shared subset, with slangc for dxc): the toy already shares its layout
  header between C and Slang (`layout.h:12-19`), and its kernels are near the subset already (no overloading,
  arithmetic through helpers, constant loops); `inout` (12 uses) becomes returned values, attributes go in the shim.

**Decided: the shared subset.** Kernel files are `.c` under `src/icore/` including `lpk.h`. Allowed: `int32_t`,
`uint32_t`, `int64_t`, `uint64_t`, `bool`; structs of scalars and fixed arrays; functions that take and return values
(a helper that updates two bodies returns a pair); buffers through `LPK_LOAD( buf, i )` and `LPK_STORE( buf, i, v )`;
kernels as `LPK_KERNEL( name )` over `LPK_INDEX` into an index list; constant loop bounds. In C a kernel is
`void name( const lpkArgs* a, uint32_t index )`, run as a loop over the list and split by contiguous ranges on the
task pool: no lane-crossing, so any split gives the same bits (E11's glue). slangc builds the same file to SPIR-V for
Vulkan, and to DXIL or Metal later. dxc is not needed (its only Linux build is x64: `linux_dxc_2026_09_28.x86_x64`).

**Tools.** slangc 2026.23 ships for aarch64 and x86_64 Linux, unpacked into `tools/bin` by `tools/build.py
--kernels` and pinned on one cached CI leg. The check (`tools/check.py`): every kernel file compiles, passes
`spirv-val` and the toy's float audit (`lab/gpu/toy/gen_toy.py:60-95`, moved to `tools/kernels.py`). CBMC 6.11's arm64
`.deb` unpacks without root into `tools/bin`.

**The lint** (`tools/kernels.py`, failing the build): no `float`, `double`, `half` or float literals; no libm or HLSL
float intrinsic; `/` and `%` only inside `lpDiv*`; signed `>>` only inside `lpShr*`; shift counts constants or through
`lpClampShift`; narrowing only through `lpSat*` or `lpTrunc*` (which count); no product of two `int64_t` (every
product is 32x32->64 through `lpMul64`); no pointer declarators, `inout`, `out`, mutable statics or `goto`; no wave
operations; one atomic, the saturation counter (`num.slang:17-25`). The CPU-only integer stages (sorts, colouring's
bookkeeping, keys, islands) are ordinary C in `src/icore/`, under the house rules.

**The F dialect goes.** Multiplayer-research.md §10 kept it while cheap, in case integer rows were too slow on the
floor GPU; the floor's gate passed with V4 at 1.20 times F (m11-gpu-lab.md), and carrying it means dialect macros in
every kernel, a snap at every select and a second hash set.

### 2. Formats and ranges

The toy's V4 (`layout.h`, `num.slang`), checked against this engine's worst cases (measured in §10). Every product is
32x32->64 with one shift, rounded half away from zero where it feeds state (the toy's fix for a leaning stack:
m11-gpu-lab.md, "Rounding bias") and floored for alignments; every narrow saturates and counts per kernel.

| quantity | format | worst case here |
|---|---|---|
| body position (centre of mass) | int64 Q32.32, two words in kernels | objects anywhere |
| rotation | 4 x int32 Q1.30, renormalised each substep (`isqrt64`) | |
| hull points, body frame | int32 Q8.24, ±128 m, 6e-8 m | the grid is 2^-16 m, objects ±128 m (geom.h:43-44) |
| anchors (point less centre) | int32 Q8.24 x 2^e_r, e_r 0 to 2 per body | dynamic extent 27.6 m (the deck) |
| separation | int32 Q9.22 | |
| linear velocity | int32 Q9.22, ±512 m/s | Box3D's cap 400 m/s (types.c:26); seen 68 |
| angular velocity | int32 Q11.20, ±2,048 rad/s | seen 2,116 once (below) |
| inverse mass, inertia | int32 mantissa x 2^e per body | 0.0069 kg to 1.265e6 kg |
| effective mass, impulse | mantissa per point; e_P = e_n + 10 per manifold | pair mass ratio to 1.0e8 |
| impulse sums (loads, hits) | int64 at 2^-20 N s | |
| AABB | int32 per axis at 2^-10 m, rounded outward | ±2,097 km |
| angles, motor targets | int32 Q3.28 rad | |
| time step | h = 1/240 as Q0.32, `inv_h` = 240 | 4 substeps at 60 Hz, as today |

- **Hull points** are the exact vertices (rationals of three integer planes, xpoly.h) rounded once to the nearest
  2^-24 m (3e-8 m) by geom.c's exact rounding, which today rounds to the grid or a float and gains a third target. No
  float lies between. A vertex at exactly +128 m, Q8.24's one missing value, is refused at creation and counted (no
  scene comes within 8 m of it). The body frame is the object's for every body (a split body takes its parent's
  transform, split.c:155), so points never change frame.
- **Anchors:** m7 §2 proves its overflow table for components within ±32 m (2^29 units). The deck reaches 27.6 m; a
  body of the full ±128 m object would not fit, so a per-body exponent e_r (1 for 64 m, 2 for 128 m, at 1.2e-7 and
  2.4e-7 m) keeps the table's bound and refuses nothing.
- **Angular velocity:** Box3D caps it at 47 rad/s (pi/4 a step, solver.c:181) as it integrates positions, but the relax
  and restitution overshoot: the readback passes 256 rad/s on 2-8% of ticks (barrage, town, track, overpass) and reached
  2,116 rad/s once in barrage. The core caps as Box3D does; the rare overshoot saturates Q11.20 and is counted.
- **Mass ratios:** the impulse shift is 30 plus the ratio's log, 57 at 1.0e8, inside [1, 63]; past 2^33 it clamps at
  63, counted, which is below velocity resolution: the right answer.
- **Mass from the exact cells:** volume and centroid as `lpXPoly_ComputeMassPrecise` (xpoly.h:156-157, about 2^-50),
  inertia from the same tetrahedra (new, about 80 lines), a body's sum by the parallel axis rule, in deterministic
  doubles once per piece, then mantissas and exponents by integer logic. The collision hull never touches mass. The
  physics hull keeps `lpShape_CreateHull`'s topology, its normals from the exact planes, normalised once in 128 bits by
  an exact integer root to Q1.30, offsets rounded outward.

### 3. The seam

**A backend per world:** `lpWorldDef.physics` (`lp_physicsBox3D` or `lp_physicsInteger`), hashed in the session.
`src/phys.c` dispatches each `lpPhys_` call through a table of two; `phys_box3d.c` keeps its code, `src/phys_int.c`
implements the calls on `src/icore/`. Box3D's headers stay in `phys_box3d.c` alone (the build's include scan);
`src/icore/` never includes `world.h`. Most calls are implemented as they are (points within one contact come in the
core's order, which phys.h allows at :287-288).

**What changes shape** (the lag verdict's asks):

- *Servos and tyres inside the step.* `lpDriveMotors` reads a hinge angle and sets a motor speed between steps
  (link.c:550-574); the tyre grip is an impulse solve on a copy of the chassis's velocity (`lpSolveTyres`,
  wheel.c:415). In the core a hinge motor takes a target angle and gain and makes a speed each substep (the toy's
  servo), and a wheel is a row group against its ground body from the tick's cast contact (the cast stays on the CPU):
  soft suspension, two friction rows in a circle, drive and brakes as capped motor rows, a one-sided bottom-out stop.
  wheel.c keeps casts, controls, steering and loads, and loses the solve (-180 lines, +250 in the core).
- *One snapshot, writes as commands.* Every get reads the state the last completed step published; every set (a
  velocity, type, wake, force, motor, joint or shape edit, a body made or destroyed) is queued and applied in call
  order as the next step begins, against the state of then: a split body is made from its parent's key and the
  parent's pose of then, a freeze ("static if still asleep") is checked when applied (the verdict's freezing failure).
- *Filters as data.* `lpPairFilter` (debris.c:1441-1459) decides on tiers and kinds; it becomes the class-pair table.
  The cast accept callbacks (phys.h:336; blow.c:140, debris.c:541 and :802, gait.c:88, wheel.c:304, world.c:1507)
  become a skip list of bodies, a class mask and "ignore start-inside hits", which is what they decide today.
- *The one-tick lag.* The core double-buffers what it publishes: with lag 1 a step's CPU work reads the state of two
  steps back (m7 §6's pipeline). A core parameter, 0 or 1, so tests can tell lag from arithmetic; the integer backend
  runs 1 from step 5 and the catalogue is judged at 1, because milestone 13 needs it to overlap the CPU's 5-10 ms with
  the GPU's step, and deciding later would retune the catalogue twice. Box3D stays at 0.

**The class-pair table** replaces the filter and holds the owner's per-pair allowance (roadmap §12: "the per-pair
mass ratio is data"; debris-at-scale.md §2, "Light"). Classes are the engine's (ground, structure, full debris, light
debris, ball, rubble, scrap, chassis, limb, free), at most 16. Each pair has a mode and an R_c. Modes: *solve*
(two-way); *one-way* (the light side treats the other as infinitely heavy; the heavy side gets a counted hit event
through the hit path, as debris step 6's `lpBounceLight` does now); *event only*; *nothing*. R_c is the mass ratio past
which a hub's rows of that pair are deferred (0: never). Defaults reproduce today: light debris against chassis and
limbs one-way, light against light and full nothing (debris.c:1441-1459), balls two-way with everything (the owner,
2026-11-30), R_c = 100 for debris, balls and rubble against anything, 0 between structures. The table is session
state.

**Deferred reaction, exactly.** In a colour sweep a row writes both its bodies. A row of a pair with R_c > 0, whose
heavier body has more than C rows this tick and at least R_c times its partner's mass, is coloured on the light body
alone: it writes the light body in the sweep, and the same integer impulse joins the heavy body's sum for that colour
(integers: order-free); the sum is applied to the heavy body once, when the colour's sweep ends. Its effective mass
splits the heavy body's inverse mass by its count of deferred rows (Tonge 2012), so the Jacobi part cannot overshoot.
The heavy side receives every impulse, in the same substep, one colour later than under Gauss-Seidel; nothing is
dropped and momentum is conserved to the bit. The cost is slower convergence on the hub, which at R_c = 100 moves
under 1% per row. Causal units: the pair stays joined, since the hub receives (units.c:2-15, unchanged); only
*one-way* pairs join no unit, as the roadmap asks.

**What a true one-way cut would lose instead** (measured on Box3D, §10): the share of their contact impulse that
heavy bodies take from partners under 1/100 of their mass is 91% on the overpass (the deck lies on its own rubble:
one-way would let it sink through), 59% on walls, 32% on yard, 0-3% elsewhere; for bodies of 40-200 kg (a walker's
range) at most 0.31% (track), else 0.00-0.02%. A blanket one-way rule over a ratio is out, and colouring needs none.

**Callers** (about 1,200 lines): world.c, wheel.c, link.c, debris.c, split.c, step.c, hash.c, session.c, units.c,
lab.c, and the switch in tests, bench and sandbox.

### 4. The pipeline per tick

Kernels run on index lists, never "the world" (the toy's rule). CPU stages are integer C that milestone 13 keeps on
the host or turns into kernels.

1. **Commands** (CPU, then a kernel per kind): the queued writes in call order; new bodies take keys, exponents and
   shapes from a shape arena keyed by `lpShape.digest` (poly.h:83), so instanced cells share one shape.
2. **Bodies** (kernel): world inertia, integer AABBs, still counters.
3. **Broadphase** (CPU; milestone 13 a radix-sort kernel): sort-and-sweep on integer AABB minima, pairs keyed
   (keyA < keyB) and radix-sorted, the class-pair table applied, static-static skipped.
4. **Pair carry** (kernel): merge-join with last tick's sorted keys for the SAT cache and warm starts (§5).
5. **Narrowphase** (kernels): hull-hull by the toy's SAT and clip (Box3D's, cached axis, 4 points with feature ids);
   sphere-hull by plane distances; sphere-sphere; Box3D's contact recycling (load-bearing: m11-gpu-lab.md).
6. **Ghost edges** (in 5): a static hull's face that a static neighbour covers on the same exact plane (known since
   11a, `lpShape_ContactExact`) is flagged at creation; SAT never takes a flagged face's normal, nor an edge whose two
   static faces are coplanar across the seam. Exact planes decide it without a tolerance. Per-piece contacts stay (the
   stress loads need them), which rules out merging statics into one hull.
7. **Colouring** (CPU rounds; milestone 13 a kernel a round): Jones-Plassmann over rows sharing a written body,
   priority `lpMix64( pair key )`, first fit, C = 16, R = 24, joints first, hub rows deferred, the rest to the
   remainder.
8. **Prepare** (kernel): effective masses, exponents and shift bytes; softness from Box3D's constants; joint blocks by
   Gaussian elimination with reciprocal pivots.
9. **Four substeps** (3C+3 dispatches each): integrate velocities (gravity, damping, forces as per-step impulses); per
   colour warm start and the velocity rows (speculative where apart, `vn >= 0` where touching), then the deferred
   sums; the remainder by Jacobi; per colour the push (below); integrate positions with velocity plus push, Box3D's
   speed caps; the push dropped.
10. **Restitution and store** (kernels), with friction, twist and rolling resistance as Box3D's convex path.
11. **Still and sleep** (kernel, CPU islands): a body is still when its speed (linear, plus angular times its extent
    capped at 1 m) is under its threshold; an island (union-find over touching rows and joints) sleeps when all its
    bodies have been still 30 ticks; sleepers stay colliders; an awake contact, a command or a broken joint wakes
    them. No forced sleep.
12. **Reports and hash** (kernels, CPU sorts): moves, contacts, hits and joint loads in phys.h's orders, saturation
    counters; the hash elements (§6).
13. **Queries** (CPU, integers, any time): ray, rounded shape cast (GJK with conservative advancement), overlap; ties
    to the lower key.

**The push, and the squeeze it must not inherit.** Box3D's soft step adds the overlap bias (up to `contactSpeed`, 3
m/s, a point) to the bodies' real velocities and takes most of it back in the relax. Between heavy bodies, in the
step a body is born or split with centimetres to a metre of overlap (the keeper merge's, m11a), what stays gives the
light body 20-58 m/s with nothing but contacts on it (roadmap, "A block squeezed out from under a collapse": S5's
seed 46, C6b's seed 83, the track's wheel at tick 292, C7b's seed 24, finer fragments' seed 30). The core separates
the two jobs: the velocity rows make no bias at all where points touch, and overlap is pushed out on a pseudo-velocity
per body (split impulse, as Bullet's), solved per colour with the bias `max( beta s, -contactSpeed )` and its own
clamped accumulators, used to move the positions in that substep and then dropped, so pushing never adds momentum.
A manifold born with a body (split, spawn, thaw) or with a changed shape records each point's separation at birth
by feature id; its push targets `min( 0, s0 + 0.5 m/s t )`, so a birth overlap is let out at 0.5 m/s, in the image
and the hash. The softness of the velocity rows (Box3D's hertz and damping) stays. Same two passes a substep as the
soft step, two more velocity words a body. Step 2 rebuilds the recorded cases as tests (a block on a piece that
splits under a heavy section, a wheel under its car, chips wedged 5-11 cm in a block, a block born under a falling
tower): the light body leaves no faster than its partners approach plus 1 m/s, and a step with no external work adds
no kinetic energy beyond gravity's. If stacks creep or jitter with split impulses where the soft step held them
(stack10, pile200), the fallback is the soft step with the birth allowance and the bias capped per body.

The joints the engine uses (phys.h:230-251): weld (rigid, or soft), hinge (limits, motor, servo), ball (cone, motor),
rope (most length). Box3D's prismatic, wheel, motor and parallel joints are not transcribed. Friction mixing,
restitution and rolling follow Box3D. No continuous collision (m7 §9: speculative contacts and the speed cap).
Substeps, C and R are tick inputs (constant by default; a load rung changes them by count, never time). Capacity is
counted: 64 rows a body (past it, the remainder), high-water marks per list.

### 5. Units and images

**Global keys.** A piece's key is fixed at birth: an authored part's `lpMix64( object key, part index )`, an object's
from its creator (a command's peer and sequence, or the scene's build ordinal), a fracture cell's
`lpMix64( parent piece key, cell ordinal )` (a job's cells come in a fixed order). A body's key is
`lpMix64( smallest piece key at birth, birth tick )`: a piece is in one body at a time, so none share it. A joint's
mixes its link's piece keys. The core sorts, keys pairs and draws colour priorities by keys only; indices are storage.
A 64-bit collision (about 2^-24 for 2^20 bodies over a session) is caught at creation and counted. Index with
generation stays the API's handle.

**Stepping units alone.** The step takes a set of isolation islands: components over the tick's broadphase pairs
(fattened AABBs, so a pair that could form within the tick is already there) and joints. units.c's causal units
(contacts, links, shared controls: units.c:2-15) must contain them, which step 6 tests. A set stepped alone gives the
world's bits because its lists are built and sorted per set by keys, its sums are integers, and what it reads from the
world (substeps, C, R, caps) is fixed at the tick's start. Bodies outside the set that touch it are kinematic
boundaries at their state of then (their rows write only the stepped side): exact for a whole island, a prediction
otherwise (the bubble under a collapse, debris-at-scale.md §1). A held unit is just not stepped, so it keeps its
velocities (Box3D's wake zeroed them).

**Images.** A unit's image is its bodies' records, manifolds by pair key, joints' warm starts and still counters:
plain integers, restored by key into any slots, with a ring of the last 8 ticks for changed units. Whether manifolds
belong in it is step 2's measurement; the toy found recycling load-bearing (an aligned stack slid without it), so the
plan expects them to stay.

**Built and tested here:** all of the above, and catch-up as "step this set k times". **Made possible only:** the
snapshot to bytes (14), the bubble (15), repair over the wire (16), the out-of-sight pause (18), and the engine's
world-wide budgets as tick inputs (fracture jobs, stress share, debris ranks, read mid-step today, as
`w->classBodies` at step.c:205-208), which move into a tick-input record in 15.

### 6. The hash and determinism

On the integer backend a body's physics state is words, hashed as they are: position, rotation, velocities, still
counter, sleep and class flags and key, one element per body from a kernel, summed per category as today (order-free,
hash.c). Manifolds are elements by pair key (ids, impulses), joints by key (warm starts). hash.c's physics reads (the
motion at hash.c:165-172, the sleep time and awake flag at :373-374, joints at :417, contacts at :606) become backend
calls at the same points, Box3D's writing today's bytes, so its 28 hashes stay. The incremental hash keeps its changed
lists, reported by key; `--check-hash` runs on both backends. session.c adds the backend, the core's parameters
(formats version, substeps, C, R, lag, the class table) and the battery's hash.

**The battery.** On the first integer world of a process: every helper over 4,096 fixed vectors and the narrowphase over
1,000 fixed hull pairs, hashed against the build's `LP_ICORE_BATTERY_HASH` (beside `LP_SELF_TEST_HASH`); a mismatch
refuses the world and names the helper. It is the toy's `battery.slang` (its helpers and narrowphase) in C, and it is
why a CPU twin needs one too: MSVC ARM64 miscompiled `(int32_t)( x % D )` in a test (887eead).

Every CI leg runs the battery and the integer rungs at 1 and 8 workers against an `integer` set in
`bench/hashes.json`; only the compile check needs slangc.

### 7. Verification

- **The lint** (§1), on every build.
- **UBSan** (`undefined`, `shift`, `signed-integer-overflow`) on the asan presets, where UB fails the test; the core
  runs under it in `lpf_test` and on four rungs.
- **CBMC** on each helper (`lpMul64` and its rounding shift, `lpSat*`, `lpDivQ31`, `lpRsqrtQ31`, `isqrt64`, the
  integer atan2, quaternion normalisation): no UB on any input, and the stated property (lpDivQ31 equals C's `/`,
  isqrt64 is the floor root, saturation counted exactly when a value leaves its format); and on one contact row (push
  and relax) under its input contracts as `__CPROVER_assume`, with the overflow, shift and conversion checks. Run by
  `tools/kernels.py --prove` on the Spark, not in CI (minutes each). The toy's one UBSan find was in a row.
- **Eva, not used.** It wants a contract on every kernel and apt has its 2022 build only; the lint's "every narrow
  through a saturating helper" makes the formats hold by induction over ticks (m7 §8), and CBMC plus UBSan on real
  runs cover the rest far more cheaply. Reopened if UBSan finds an overflow in a kernel twice.
- **Differential tests against the toy** where they overlap: helpers bit for bit against its V4 battery; the
  narrowphase on its 10,000-pair corpus (axis, ids and points) where the core keeps its algorithm.

### 8. The catalogue and the ladder on the integer core

**One switch:** `--physics integer` for `lpf_test`, `lpf_bench`, the sandbox and `coop.py`; tests that build their
own def take the backend from it. CI runs `lpf_test` on both backends on every leg from step 5.

**"Passes with tolerances"** is the catalogue's own rule ("The words are the contract; the tests are its gauge"): each
outcome and determinism test passes as written, or, where it fails while its words hold, its tolerance is re-judged in
the entry after the perturbed-neighbours check, never quietly in the test. Mechanism tests that pin Box3D's internals
(the lab's warm-start nudge, contact copies) get integer counterparts. Rows expected to move: settling and rest (F23's
awake counts, sleep timing), S15 (the ghost edge fixed, so its "known defect" note goes), the tyre and servo rows (V,
R: the solve moves into the step), S4 and S5 (chaotic; S5 is set from 108 perturbed runs and re-run so), and every
determinism row (new hashes). The lead decides re-judgements on the numbers; the owner hears of changed words.

**The ladder:** `bench/hashes.json` keeps Box3D's 28 hashes and gains the integer backend's; `tools/bench.py
--physics integer` runs it; `check.py --full` runs both from step 5. **`moon` at 2^14:** a new scene and rung, the town
block under a bank of 16,384 sleeping bodies (90% balls of 5-10 cm, 10% hulls instanced from a few hundred exact
cells through the shape arena), breached at tick 60, 600 ticks on the integer backend on every leg; 2^20 timed on the
twin on spark2 (under 1 s a tick at 8 workers is a target, not a gate).

**The default at the end:** the integer backend, if the exit holds and siege's p95 step fits 16.7 ms at four workers
on potato-pc; else Box3D until milestone 13. Box3D stays selectable until its deletion (a Pascal-class and an AMD card
at milestone 13's end).

### 9. Performance

**Box3D now** (§10): physics is 56-83% of the step at one worker on the Spark (town 2.00 of 3.02 ms, siege 6.16 of
9.63); inside Box3D the solver takes 47-61% on the big rungs, narrowphase 29-39%, pairs 8-15%. The gate: the integer
backend's `physicsMs` (the step, its reports and the seam's reads) at most 2.5 times Box3D's on the town rung at one
worker (5.0 ms on the Spark), reported for every rung; 1.5 times with the SIMD path on potato-pc (AVX2) and the Spark
(NEON).

**Where the cost will be.** E11's V4 twin costs 1.87 times its own float twin at one Grace thread (126.4 against
67.6 ms, m11-gpu-lab.md "Costs"), and Box3D's solver is 4-wide SIMD against those scalar twins: a scalar integer solve
is about 4-5 times Box3D's (m7 §4 too); the integer SAT costs about what Box3D's mostly scalar one does (1.2-1.5x).
Weighted, about 3 times at one worker: over the gate. So bodies and rows are structures of arrays in blocks of four
from the first commit; compiler vectorisation is measured first; step 8 adds AVX2 and NEON intrinsics for the contact
rows only (prepare, warm start, push, relax: about 400 lines). Integer lanes are exact, so any width gives the
scalar's bits, which every x64 and ARM64 leg checks by running both. At four workers the colours split by ranges as
in Box3D; broadphase, colouring and islands go parallel by island.

**The moon's host-side ask:** the core reports changed lists and never walks all bodies; the engine still walks its
classes for the stats (step.c:336-358). `moon` at 2^20 times an all-asleep tick's host cost for milestone 13.

### 10. Measurements (2026-12-01, bc51b56, the Spark, gcc-release)

An uncommitted probe in the bench visits Box3D's awake touching contacts every tick and colours them as the core
would (raw output, the probe's patch and its source in the worktree's `build/m12probe/`: `<rung>.txt` a line a tick,
`<rung>.w1.txt` the debris log, `m12probe.patch`, `m12probe.inc`, `summarise.py`; the ladder's timings in
`timing2.txt` and `timing2-json/`). A row is a contact (a pair of shapes); a static side writes nothing. 600 ticks a
rung, one worker. "Past 16": rows whose first-fit colour is 16 or more.

| rung | contacts p50 / max | points max | max degree | colours | past 16 | JP rounds | Box3D overflow |
|---|---|---|---|---|---|---|---|
| walls | 558 / 1,569 | 5,428 | 73 | 65+ | 1.75% | 75 | 58 |
| town | 1,739 / 2,966 | 8,144 | 64 | 64 | 1.27% | 65 | 74 |
| pile | 1,019 / 1,276 | 4,928 | 18 | 18 | 0 | 26 | 0 |
| tower | 830 / 1,423 | 5,053 | 115 | 65+ | 6.09% | 116 | 138 |
| keep | 1,448 / 2,116 | 7,909 | 60 | 60 | 1.27% | 60 | 40 |
| barrage | 2,456 / 2,803 | 9,617 | 72 | 65+ | 2.47% | 72 | 152 |
| siege | 3,259 / 4,080 | 15,043 | 48 | 48 | 0.32% | 48 | 34 |
| track | 118 / 565 | 1,374 | 56 | 56 | 0.74% | 56 | 36 |
| overpass | 866 / 5,247 | 20,005 | 2,837 | 65+ | 44.35% | 400+ | 2,817 |

Lumber, ruins, yard, mech and cuts: at most 239 contacts, degree 39. The overpass's 2,837 is the fallen deck, one
body touching every piece on and under it. With the plan's rule (hub rows deferred past 16 rows at a ratio of 100,
then Jones-Plassmann with C = 16):

| rung | rows deferred | left after 16 / 24 / 32 rounds | coloured past 16 | worst tick's remainder (R = 24) |
|---|---|---|---|---|
| walls | 1.62% | 1.12 / 0.17 / 0.00% | 0.43% | 5.0% |
| town | 1.34% | 1.95 / 0.19 / 0.02% | 0.49% | 7.1% |
| tower | 5.59% | 6.28 / 1.34 / 0.13% | 1.95% | 16.3% |
| keep | 0.27% | 4.31 / 1.81 / 0.90% | 1.05% | 10.8% |
| barrage | 0.70% | 6.03 / 2.56 / 1.37% | 1.94% | 13.0% |
| siege | 0 | 2.36 / 0.40 / 0.02% | 0.31% | 3.3% |
| overpass | 45.25% | 3.07 / 0.19 / 0.00% | 0.14% | 6.2% |

The other rungs: at most 0.8% a tick. So C = 16 and R = 24 leave under 4.5% of rows to the remainder on average and
16% at the worst tick (the tower's collapse), where Box3D's serial overflow takes up to 138 rows (tower) and 2,817
(overpass). R = 24 costs 48 dispatches a tick on a GPU (milestone 13 fuses rounds or keeps them on the host).

Mass ratios per dynamic pair reach 1.0e8 (overpass, chips on the deck), 1.8e5 (barrage), 1.4e5 (tower); the other
ranges are in §2's table, the impulse a one-way cut would drop in §3.

The ladder, best of 3, ms a step at 1 / 4 workers, physics in brackets (all hashes `same`):

| rung | 1 worker | 4 workers | rung | 1 worker | 4 workers |
|---|---|---|---|---|---|
| walls | 1.03 (0.80) | 0.76 (0.51) | keep | 3.72 (2.13) | 2.78 (1.20) |
| town | 3.02 (2.00) | 1.91 (0.97) | barrage | 7.09 (3.98) | 4.43 (2.07) |
| pile | 1.31 (1.08) | 0.89 (0.69) | siege | 9.63 (6.16) | 6.20 (2.73) |
| tower | 1.40 (1.16) | 0.88 (0.64) | track | 0.28 (0.22) | 0.24 (0.17) |
| overpass | 2.62 (2.03) | 1.87 (1.30) | others | under 0.2 | |

Inside Box3D (the probe's debris logs, untimed runs, so as shares): solve 47-61% on the eight big rungs (75-82% on
track and mech), narrowphase 29-39%, pairs 8-15%.
Not measured: potato-pc's ladder at one worker (bench/timings/potato-pc.json has its last), settling without carried
pair state (step 2).

### 11. Steps

Each step is a set of commits, each leaving `python3 tools/check.py --full` green with Box3D's 28 hashes unchanged
(Box3D's code is untouched before step 5 and its semantics always). Lines: core + tests. Days: agent-days.

| step | work | lines | days |
|---|---|---|---|
| 1 | the shim, helpers (the toy's V4, divide, rsqrt, isqrt64, atan2, quaternions), battery, lint | 900 + 400 | 4 |
| 2 | **the slice**: keys, bodies, shapes, broad and narrow phase, colours, soft step, sleep, hash | 4,000 + 900 | 12 |
| 3 | joints (weld, hinge with servo, ball, rope), joint loads, the wheel row | 1,800 + 500 | 8 |
| 4 | queries: ray, rounded shape cast, overlap, GJK distance | 900 + 300 | 5 |
| 5 | the seam: backend per world, snapshot, commands, lag 1, class table, callers, hash, switches | 600 + 1,200 | 8 |
| 6 | units and images: isolation islands, stepping a set, boundaries, images by key, ring, catch-up | 700 + 400 | 6 |
| 7 | the catalogue on the core: re-judgements, the ghost edge, `moon` 2^14, integer ladder, CI | 400 + tuning | 10 |
| 8 | performance: profile, layout fixes, AVX2 and NEON rows, four workers | 600 | 6 |
| 9 | close: the default, docs, perf-log, the simplicity review | docs | 3 |

Gates, and what sends the design back:

1. The battery identical on all 15 legs and equal to the toy's helper outputs; CBMC clean on every helper; every
   kernel file through slangc, spirv-val and the audit; UBSan clean. *Back:* a helper the subset cannot express is
   rewritten; if the subset needs more than the shim, §1 is reopened.
2. The squeeze tests (§4) pass; the toy's stack10, pile200, ramp, bounce, ratio and chip as mechanism tests against
   Box3D in the same engine, at DESIGN.md's bars; a 100-ball heap and a 30-hull heap settle with no forced sleep;
   settling with and without carried pair state (decides §5); hashes equal at 1 and 8 workers, gcc and clang, ARM64 and
   x64 (box64); the pile at one worker within 3 times Box3D's physics. *Back:* if V4 stacks creep past twice Box3D's
   drift or piles do not sleep, and three days of fixes fail, the format goes back to the design (plan B: m7 §1.2's
   Q32.32); over 5 times Box3D, profile before breadth.
3. The links, vehicles and rigs suites pass on the core through a test-only switch (servo and tyre in the step, lag
   0). *Back:* a joint block that saturates on the mech's limbs gets row scaling, then a rethink.
4. 10,000 casts against Box3D: the same piece outside ties, fractions within 1 mm of travel; the gait, wheel and blow
   tests pass.
5. Box3D's hashes unchanged; `lpf_test --physics integer` runs every suite; failures listed at lag 0 and 1, and the ten
   tests milestone 8's lag broke (99 of 109 passed) pass at 1. *Back:* if more than ten contract tests fail from lag
   alone, lag becomes a switch, default 0, and milestone 13 decides.
6. On six rungs, every tick, each island stepped alone equals the world's bits; an image restored into shuffled slots
   and re-stepped equals; units.c's units contain the isolation islands. *Back:* nothing proceeds until the leaking
   list or sum is found.
7. Every outcome and determinism test passes on the core (re-judged by the catalogue's rules); integer hashes equal on
   the 15 legs at both worker counts; `moon` 2^14 in CI. *Back:* a row needing words the owner set (S5's tower, F1)
   goes to the owner.
8. Town at one worker within 2.5 times Box3D scalar, 1.5 with AVX2 (potato-pc) and NEON (the Spark); SIMD and scalar
   bits equal. *Back:* over 3 times after the fixes, the solve's work (relax passes, the remainder's share) is
   re-weighed with the lead.
9. The exit; the reviewers' proposals adjudicated.

In all about 62 agent-days (m7 §9 said 8-12 agent-weeks). The core stays small by taking one way each: one solver,
one narrowphase per shape pair, one colouring, no float twin, no generated code, nothing of Box3D the engine does not
call (capsules, meshes, height fields, compounds, sensors, the mover, prismatic and wheel joints, recording).

**Builders.** Steps 1 and 2 by one builder each in turn (the slice is one thread of decisions). Steps 3 and 4 in
parallel (disjoint files: `icore/joint*.c` and the wheel row, `icore/query.c`), meeting at step 5 (one builder). After
5, step 6 beside step 7's ghost edge and `moon` scene; step 8 after step 7's catalogue is green (tuning moves costs).

### 12. Risks not priced, and what is left out

- *The remainder's convergence:* 16% of rows in Jacobi on the tower's worst tick. Measured on step 2's heaps; if it
  bites, R rises (more dispatches on the GPU) or the remainder takes two passes.
- *A heavy body carried by light ones* (the deck: 91% of its impulse from partners under 1/100 of its mass) converges
  by Jacobi with mass splitting. If it sags, R_c rises for rubble and those rows return to the colours.
- *Hull size:* a physics hull may have 128 edges (phys.h:180), the toy's at most 24, and the edge query is quadratic.
  The cached axis and the inscribed-sphere cull keep most pairs off it; measured in step 2 on fractured cells.
- *The squeeze's cause is not pinned down* (bias left in velocity, linearised separations over a substep, or the
  wedge itself): the split impulse and birth allowance remove the first two; if step 7's reruns of S5's 108
  neighbours, C6b's seed 83 and the track still show a light body leaving at over 10 m/s from contacts alone, the
  lead hears before the catalogue is judged. The keeper merge's overlap at birth (fracture's, not the core's) stays.
- *V4 at large ratios:* the toy's ratio scene lost 1.43e-4 m at tick 1 under 2,000:1, untraced; the overpass has 1e8.
- *The lag and stress loads after a snap* ("the mechanism is not pinned down", the lag verdict).
- *Key collisions* are counted, not prevented; *slangc's subset* is pinned to a release, an upgrade is a commit.

**Left out:** the Vulkan runtime, fused colouring, the device-side hash and anonymous rubble (13); what §5 only makes
possible (14-18); breaking inside the step, merging bodies that move together, an analytic ground and free flight off
the solver (each measured later on this core); AVBD; continuous collision; deleting Box3D (13's gate).

### 13. Open questions for the owner

None. Nothing here changes direction, costs money or needs hardware: deferred reaction keeps balls two-way (every
impulse reaches the heavy body), the lag is already the roadmap's, the tools are free, and Pascal and AMD wait for
milestone 13 as ruled. The owner hears of catalogue words that change in step 7.
