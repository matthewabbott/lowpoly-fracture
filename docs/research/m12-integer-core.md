# Milestone 12: the integer core with its CPU twin

Written 2026-12-01 at sandbox bc51b56, before any code; amended 2026-12-02 after two reviews and the lead's rulings
(R1-R13). The question (docs/roadmap.md §12): how to build Box3D's
replacement, a block-scaled-integer rigid-body core (V4, the owner's verdict of 2026-10-04) whose CPU twin is
bit-identical to the kernels milestone 13 will run on the GPU, behind `src/phys.h` beside Box3D, so that the catalogue
passes on it, the twin costs at most 2.5 times Box3D at one worker (1.5 with AVX2), and its hashes agree on every CI
leg. Sources: [m7-gpu-integer.md](m7-gpu-integer.md) (the design), [m11-gpu-lab.md](m11-gpu-lab.md) and `lab/gpu/toy`
(what was proven), [debris-at-scale.md](debris-at-scale.md), the moon panel (graveyard, research/2026-12-01-m13-exit)
and milestone 8's lag verdict (`git show docs-archive-2026-11:docs/roadmap.md`, "8. The physics seam", step 5).

## The plan

### Decisions in one screen

- **Source:** C that is also Slang's HLSL, one subset under `src/icore/lpk.h`; the twin is the C build of the files
  the GPU compiles. Step 1 ends with one contact row by Slang, bit-equal on the 780 Ti and the twin. No float dialect.
- **Formats:** the toy's V4, a per-body anchor exponent from the largest point norm, shifts in the toy's [1, 62], h
  from the step's arguments; every bound proved where it is used (§2).
- **Seam:** a second backend per world. Servos and tyres are rows of the step, filters a class-pair table, writes
  commands, and bodies made or edited this tick answer reads from the command record. **Lag is a session setting, 0 by
  default**; lag 1 runs in CI as a listed, ungated set until milestone 13 decides. Box3D keeps its behaviour and hashes.
- **Continuous collision stays:** margins grown by the tick's approach, time-of-impact sweeps against statics and much
  heavier bodies, a ball's swept promotion; counted per body (§4).
- **Overlap is pushed out by Box3D's soft step** with a birth allowance and the bias capped at 1 m/s, chosen in 2a's
  experiment over the split impulse, which could not stand a stack (§4); the squeezes launch nothing.
- **Colouring per tick** (Jones-Plassmann, C = 16, R = 24, a Jacobi remainder) with **deferred reaction** for hubs,
  specified to the rounding (§5) and gated by four hub tests run serial in 2a; if the deck does not stand, the plan
  comes back to the lead.
- **Islands** are components over the tick's rows and joints through non-static bodies, and a unit is a union of
  islands: on the ladder that leaves units.c's units unchanged; islands over broadphase pairs would have grown them up
  to 15 times (§11). Keys are collision-free by construction where they can be.
- **Steps:** 1, then 2a (spheres and boxes, serial, the experiments), 2b (colouring, deferral), 2c (hulls), the seam's
  neutral half on Box3D alongside; about 18,000 lines, 104 agent-days, re-estimated after 2a. **Box3D stays the
  default** at milestone 12's end unless the core meets the floor machine, which is not expected (§10).

### 1. Source form and language

Against the toy's form (Slang with a generated C++ twin: the 4,074 lines of Slang behind its kernels become 24,827 of
generated C++ for V4 alone, which agents would debug and prove, from a CPU target Slang calls preliminary, with slangc
on every CI leg) and plain C ported later (two sources that must agree to the bit), the shared subset of m7 §7 wins:
the toy already shares its layout header between C and Slang (`layout.h:12-19`) and its kernels are near the subset.

**Decided: the shared subset.** Kernel files are `.c` under `src/icore/` including `lpk.h`. Allowed: `int32_t`,
`uint32_t`, `int64_t`, `uint64_t`; structs of scalars and fixed arrays declared through `LPK_STRUCT` (the toy's
`LSTRUCT`); functions that take and return values; buffers through `LPK_LOAD` and `LPK_STORE`; kernels as
`LPK_KERNEL( name )` over `LPK_INDEX` into an index list; constant loop bounds. Not allowed (R8): a 64-bit multiply
outside lpk's helpers (int64 x int32 is emulated too: a 32x32->64 product costs 29 times an fma on the 780 Ti,
m11-gpu-lab.md), array parameters (pointers in C, values in HLSL), `bool` in buffer structs (flags are `uint32_t`),
pointers, `inout`, mutable statics, `goto`, wave operations, any float. In C a kernel is a function of its index, run
as a loop over the list and split by contiguous ranges on the task pool: no lane-crossing, so any split gives the same
bits (E11's glue). slangc builds the same file to SPIR-V for Vulkan 1.2 (Kepler's), and to DXIL or Metal later.

**Checked by compilers, not a text lint (R8).** `src/icore/` builds with `-Wconversion -Wsign-conversion -Werror`
(gcc, clang; `/W4 /WX` with the matching warnings on MSVC); a C++ check build (compile only) maps lpk.h's types to
wrapper classes that lack the forbidden operators (`*` on 64-bit, `/`, `%`, signed `>>`), so a forbidden operation on
an operand of the wrong type does not compile. What compilers cannot see (float tokens, intrinsics) a short scan
catches, and the SPIR-V audit (the toy's, `gen_toy.py:60-95`, moved to `tools/kernels.py`) finds no float
instruction. Saturation is in the helpers that produce a sum (`lpAddSat`), not after an overflowing one.

**Probed (2026-12-02; the graveyard's research/2026-12-02-m12-probes/subset):** slangc 2026.23 for aarch64 exists
(sha256 a1c0e8ac...) and runs on the Spark. A 50-line contact push in the subset compiles with `slangc -lang slang
-profile spirv_1_5` to SPIR-V that `spirv-val --target-env vulkan1.2` accepts (Shader and Int64, no float instruction),
and builds under `gcc -Wconversion -Wsign-conversion -Werror`. Not yet run on a GPU. CBMC's smoke test (unwinding
included) is step 1's.

### 2. Formats and ranges (R6)

The toy's V4 (`layout.h`, `num.slang`): every product 32x32->64 with one shift, rounded half away from zero where it
feeds state (m11-gpu-lab.md, "Rounding bias"), floored for alignments; every narrow saturates and counts per kernel.

| quantity | format | bound and where it is proved |
|---|---|---|
| body position (centre of mass) | int64 Q32.32 | ±2.1e9 m; bodies past ±1,000 km on an axis are removed, counted |
| AABB | int32 per axis at 2^-10 m, rounded outward | ±2,097 km, so the removal above keeps every AABB in range |
| hull point, body frame | int32 Q8.24 x 2^e_r | below |
| anchor (rotated point) | int32 Q8.24 x 2^e_r | below |
| narrowphase pair frame | int32 Q8.24 x 2^e_p | e_p = max( e_rA, e_rB ) + 2 |
| rotation | 4 x int32 Q1.30, renormalised each substep | `isqrt64`, m7 §2 |
| linear velocity | int32 Q9.22 | ±512 m/s; Box3D's cap 400 m/s (types.c:26) is kept; seen 68 |
| angular velocity | int32 Q11.20 per component | ±2,048 rad/s, below |
| separation, speculative distance | int32 Q9.22 | ±512 m; a grown margin is at most 800 m/s x 1/60 s = 13.3 m |
| speculative bias `s inv_h` | int64, saturated to Q10.21 | 2^31 x 2^10 = 2^41 for inv_h up to 960 (m7 §2's row) |
| inverse mass, inertia | int32 mantissa x 2^e per body | 0.0069 kg to 1.265e6 kg seen |
| mantissa shift | clamped to [1, 62], counted | the toy's proof (num.slang:500-509); m7's 63 is not used |
| impulse | int32 at e_P = e_n + 10 per manifold, accumulators saturated | m7 §2 |
| hub gather (§5) | int64 at the hub's velocity scale x 2^16 | a row's term clamped to ±(2^47 - 1), counted [g] |
| time step | h = 2^32 / ( hz n ) as Q0.32, `inv_h` = hz n | from the step's arguments, below |

[g] Counted because a body's e_M and a row's e_P are independent, so the formats do not bound it; at most 4,096 rows
a hub: below 2^59.

- **Points and anchors.** A body's points are stored relative to its centre of mass. An object spans ±128 m
  (geom.h:43), and the centre may sit near one end, so a point may lie up to 256 m from it on an axis and 443 m away in
  norm. m7 §2 proves its overflow table for anchors whose components stay under 2^29 units (32 m). The core chooses e_r
  per body as the smallest exponent with the largest point **norm** under 32 m x 2^e_r (0 to 4), and stores points and
  anchors at Q8.24 x 2^e_r. A norm bound survives rotation, so every component of every rotated anchor stays under 2^29
  units, and m7's table holds unchanged in units; the exponent joins the angular terms (`e_I + 2 e_r` in `kNormal`, as
  m7 §2 already carries it). The narrowphase works in body A's frame at e_p = max( e_rA, e_rB ) + 2: when two bodies
  touch, B's points lie within r_A + 2 r_B of A's centre, three quarters of 2^29 units at that scale, so pair-frame
  points, edge differences (2^30) and their cross products (2^60) stay inside m7's narrowphase rows. Hull points are the
  exact vertices rounded once to the nearest grid point of the body's scale (2^-24 m at e_r = 0, 3e-8 m), by geom.c's
  exact rounding: no float lies between.
- **Angular velocity.** Box3D caps |w| at 47 rad/s as it integrates positions (pi/4 a step, solver.c:181); the relax
  and restitution then overshoot. The probe measured the vector's length (an upper bound on every component): over
  256 rad/s on 2-8% of ticks of barrage, town, track and the overpass, and once, in barrage, 2,116 rad/s. So a
  component can have saturated in that one tick at most. The core integrates with Box3D's cap and saturates stored
  components at ±2,048 rad/s, counted.
- **h from the step.** `lpWorld_Step( w, timeStep, subSteps )` keeps its arguments. The core takes the tick rate hz as
  the integer nearest 1 / timeStep (refused if they differ by more than 1e-6 relative) and n substeps in 1 to 16:
  inv_h = hz n, at most 960 (the mech's tests run 8 substeps: 480, test_rigs.c:98). Position integration keeps m7's
  pre-shift, independent of n.
- **Tests of the ranges** (step 2a, `lpf_test icore`): a 512 m plate at e_r = 4 (points 256 m out on two axes, 362 m
  in norm) on four pillars with a box and a ball on each far corner, 600 ticks with no saturation and every height
  within 1 mm of Box3D's, 0.00 mm seen (`TestIworldRangeAnchors`); a 2 cm ball skidding in at 300 m/s, its change of
  angular velocity saturated at 2,048 rad/s and counted, never through the ground (`TestIworldRangeSpin`). The centre
  near one end and the lopsided compound (a heavy block and a light one 250 m apart) need bodies of several shapes,
  which come with 2c's hull descriptors: their tests moved there (`TestIworldCompounds`: a 60 m beam with a heavy
  block at one end, its centre 28 m off, rests within 0.001 mm of Box3D's with no saturation); 2a's plate puts
  anchors at the same 256 m on an axis. The lopsided compound (10 t and 10 kg blocks 250 m apart, e_r 3) found the
  last term: a lever mass at the light block is 1,000 inverse masses, past e_K's 8 bits, so its row's `kNormal`
  saturated 10 times a tick. A compound now carries lever bits e_L (`lpkBodyMass.eL`, iworld.c), its rows' e_K that
  much lower: the lever mass is at most, over the body's vertices v, the trace of the rank-2 [v]x^T invI [v]x (twice
  its largest eigenvalue at most), and e_L is the least that keeps it within 2^(7 + e_L) inverse masses. A box's
  bound is 9 inverse masses and a ball's 5, so a one-shape body keeps e_L 0, bit-identical. The lopsided compound
  (e_L 4) rests within 0.001 mm of Box3D's (0.004 mm along z) with no saturation over its 600 ticks
  (`TestIworldCompounds`; §8's `ProveLeverMass`).
  The plate found the angular terms at the metric scale, as the toy had them: a lever mass saturated past a 2 m lever
  whatever e_r, and an angular impulse r x P overflowed 2^e_r times sooner than at e_r = 0. They now follow the rule
  above: angular impulses at e_P - e_r, and `invI r` shifted by 29 (below 2^30 for any anchor), its dot at
  e_I + 19 - 2 e_r - e_K.
- **Mass from the exact cells:** volume and centroid as `lpXPoly_ComputeMassPrecise` (xpoly.h:156-157, about 2^-50),
  inertia from the same tetrahedra (new, about 80 lines), a body's sum by the parallel axis rule, in deterministic
  doubles once per piece, then mantissas and exponents by integer logic. The collision hull never touches mass. Exact
  geometry reaches the core through a world-independent hull descriptor (planes and face triples; Box3D's constructor
  keeps its floats). Normals come from the exact planes, normalised once in 128 bits by an exact integer root to Q1.30.

### 3. The seam

**A backend per world:** `lpWorldDef.physics` (`lp_physicsBox3D` or `lp_physicsInteger`), hashed in the session. From
step 5, when there are two entries (not before: no one-entry indirection on Box3D), `src/phys.c` dispatches each
`lpPhys_` call through a table of two; `phys_box3d.c` keeps its code, `src/phys_int.c` implements the calls on
`src/icore/`. Box3D's headers stay in `phys_box3d.c` alone; `src/icore/` never includes `world.h`. Box3D's immediate
setters, tyre solve, piece-index cast ties and hash bytes stay as they are behind the switch. phys_int.c builds what
calls changed before any call that reads or writes the core, so a read never moves work (`TestHashKeptRows`).

**The neutral half lands first, on Box3D (R7):** global keys (§6), cast skip lists instead of the six accept callbacks
(phys.h:336: each decides bodies to skip, a class mask and "ignore start-inside hits"), and the class-pair table behind
`lpPairFilter` (debris.c:1441). Hash-neutral commits, the 28 hashes the same, alongside steps 1 and 2.

**The class-pair table** holds the owner's per-pair allowance (roadmap §12, "the per-pair mass ratio is data"). Classes
are the engine's (ground, structure, full debris, light debris, ball, rubble, scrap, chassis, limb, free), at most 16.
Each pair has a mode, *solve* (two-way), *one-way* (the light side treats the other as infinitely heavy; the heavy side
gets the counted, capped impulse and the damage event of the hit path, as `lpBounceLight` does now, debris.c:827-840) or
*nothing*; an R_c for deferred reaction (§5; 0: never deferred); and a sweep ratio R_s for time of impact (§4; 0:
swept against statics only). Defaults reproduce today, except that every ball contact is *solve*, ball against light
debris included (the owner, 2026-11-30): light against chassis and limbs one-way, light against light and full nothing,
R_c = 100 for debris, balls and rubble against anything, 0 between structures; R_s = 100 for balls, debris and rubble
(statics, plus bodies at least 100 times heavier), 0 for the rest. The "event only" mode is cut until a default needs
it. Session state. On the core (5a2's F) the table is data in the def and each body's class is read once at the
step's start, looked up every tick rather than kept from a pair's birth: Box3D asks again whenever a proxy is made
again (a shape recreated, a type changed), and lpIw_Remake carries a remade body's pairs by piece (a recreated
shape's dropped, its touching rows' bodies woken, as Box3D's: 5b-2).
Balls (S): 7,888 on the 13 scenes, all of one piece; mixed bodies none by construction; 2 two-piece balls, both in
TestRubbleLingers, refused by name; a row whose piece's shape is made again (of its type or another) is dropped, as
Box3D's.
Rolling resistance (R): in the row (lpkManifold 480 to 496 bytes), solved as Box3D's SIMD path (after the normal rows,
its cap with FLT_EPSILON's two terms); a row takes it at a fresh narrowphase only, a recycled or woken row keeping its
own (physics_world.c:732), so on both engines a held ball's switch (debris.c:340) reaches a contact when collided
again. Friction and restitution are recomputed on every row, which equals Box3D's keeping them only because nothing
sets them at run time: a future setter follows rolling's rule.

**Servos and tyres inside the step.** In the core a hinge motor takes a target angle, a gain and its feed-forward and
makes a speed each substep (the toy's servo); ball-joint pose servos, jam limits and motor torque caps come through the
seam as data. The servo stays in the substep (the lead's ruling at step 3's estimate; a per-tick speed set from link.c,
as Box3D's path does, was refused) so that neither lag 1 nor the GPU step drives it from a stale angle, the tyre's live
compression's reason. Its bars are absolute, not a match of Box3D's trajectory (step 3b, [b]); if step 5's rigs suite
fails on the servo, it goes to the lead, with no silent swap. A wheel is a row group against its ground body from the
tick's cast contact: soft suspension, two friction rows in a circle, drive and brakes as capped motor rows, a one-sided
bottom-out stop, the tyre reaction cap (wheel.c:338-341, :573-580). **Duplicates (R10):** wheel.c's `lpSolveTyres` and
link.c's `lpDriveMotors` stay for Box3D until it is deleted; the integer path adds about 250 lines in the core and 60 of
dispatch in wheel.c and link.c, and deletes nothing in milestone 12.

**Lag (R4): a session setting, `lag` 0 or 1, in the session description; both deterministic; 0 by default through
milestone 12.** At 0 the step's CPU work reads the state the step just made, as today: hits from step t are consumed in
tick t (`lpCollectHits`, step.c:309), casts are live. At 1 the core double-buffers what it publishes, and the CPU work
of tick t reads the results of step t-1 while step t's wait (m7 §6's pipeline; one step behind, not two): its hits are
consumed one tick later, a conditional freeze queued in tick t is checked and applied at step t+1's start and published
with it, and the wheel row recomputes its compression from the cast's hit plane against the live mount, so a stale
cast does not become a stale spring. The catalogue is judged at lag 0. At lag 1 CI runs a fixed list (the suites
milestone 8 ran: stress, links, vehicles, systems, rigs, world, debris) and lists failures without gating them, until
milestone 13 decides the default from measurement. Neither "own hits at once" nor "inputs never delayed" is touched.

**Reads after writes and ownership (R5).** Writes are commands in one queue, in call order across kinds, applied as
the step begins. Reads see this tick's writes:
- a body or shape created or edited this tick answers from the command record: mass, centre, inertia and extent from
  its cells (computed at the call, as Box3D does today), pose and velocity as made or set; impact.c:1019-1041 (a
  blast's `GetMass`, `GetMaxExtent`, `ApplyImpulse` on pieces just split) and split.c:102-106 work unchanged;
- casts and overlaps see an overlay of this tick's topology edits: new bodies at their made pose, destroyed ones gone;
- handles are reserved at the creating call, with a generation; a freed slot is reused only after the step that
  applied its destroy, and reports (contacts, hits, moves) carry the step's tick and each body's generation;
- pending writes are hashed (the queue is a hash category), with the cached state the next step reads.

Box3D applies writes at once, as now. **Call sites:** 269 in `src/` outside the backend (debris.c 55, link.c 34,
wheel.c 33, world.c 25, ...; most of them reads), 90 in tests: step 5 is re-budgeted at 1,500 lines and 14 days. Tests:
split, cast and destroy in one tick; slot reuse across a step; a moving car's and a limb's hits; the 28 Box3D hashes.

### 4. The pipeline per tick

Kernels run on index lists, never "the world" (the toy's rule). CPU stages are integer C that milestone 13 keeps on
the host or turns into kernels. Every cap inside the step is per body, per hub or per island, never world-wide, so
islands never couple through one (§6).

1. **Commands** in call order; new bodies take keys, exponents and shapes from an arena keyed by `lpShape.digest`.
2. **Bodies:** world inertia, integer AABBs grown by the tick's travel, still counters.
3. **Broadphase** (CPU; a radix-sort kernel in 13): sort-and-sweep of awake bodies against a persistent sorted index of
   sleeping and static ones (updated on sleep, wake and move, so an all-asleep tick visits no body record); the class
   table applied; then the pair carry (last tick's SAT cache and warm starts, by pair key).
4. **Narrowphase:** hull-hull is Box3D's `b3CollideHulls` ported (2c; the SIMD path Box3D compiles,
   convex_manifold.c:2017): the cached axis, the inner-radius culls, the edge pairs that make a Minkowski face,
   `b3BuildPolygon`, `b3ClipPolygon` and `b3ReduceManifoldPoints` (4 points, Box3D's feature ids and pecking order),
   contact recycling; boxes are hulls numbered as `b3CreateHullFromFaces` numbers them. Sphere-hull by the closest
   feature (face distances alone accept false corners); sphere-sphere. A pair's rows are its points within its
   margin. Checked against Box3D below.
5. **Ghost edges:** a static face is flagged where a static neighbour covers it on the same exact plane
   (`lpShape_ContactExact` gives the shared polygon); a contact feature is refused only inside the covered patch,
   separating axes are kept, adjacency is recomputed when a piece fractures, thaws or loses its neighbour. Tests: a
   partly covered face, two transformed ground objects end to end, `TestSeamLikeParts` (catalogue S15).
   *Built (2c step 3, iworld's boxes until the seam brings exact planes):* when the statics change, each static hull's
   faces that another static hull's face meets on one plane, facing it (within 2^-16 m and 2^-16 in the normals, in
   doubles from the integers, as a body is made), get a patch: the shared polygon's sides as planes in the hull's frame
   at its e_r (narrow.h's patch buffer, at most 64 planes a shape). A side moves out by the linear slop where the
   seam is flat (it lies on an edge of each face and the faces past those edges are one plane: the crate's leading
   edge meets the seam there) and in by it elsewhere (a step's or a corner's wall stays a wall). After the manifold, a
   point is refused (`lpkGhost`) when it lies within the pair's margin of a covered face's plane and inside its
   sides, and the contact is that face's: the static's reference face is it, or the other body's face is the
   reference and the static's face nearest the normal is it; an edge pair or a sphere's contact is refused when its
   normal leans towards the neighbour (past 2^-20). Points on the static's other faces are never refused (a crate
   rocking on the seam keeps its support; a rule by the normal alone refused those and moved slides aside). Only while
   the other body is at the outer surface (5a2, `lpkReach`): it reaches through the patch's flat sides no deeper than
   the margin; a body deeper, or on a patch without a flat side, is in the neighbour or wedged between the two and keeps
   its points, as Box3D's (`TestIworldGhostWedge`, `TestIworldGhostReach`). The SAT, its cache and the sweeps are
   untouched. `TestIworldGhostEdges`: S15's 192 slides of the crate (3 and 8 m/s,
   flat, pitched 3 degrees, yawed 20) over two slabs end to end against one slab differ by at most 4.0 mm along,
   25.0 mm aside and 0.087 m/s of hop; without the patches 70 of them catch (25 cm or 0.25 m/s; up to 5.05 m short,
   up at 2.27 m/s), Box3D's 115 of 264 in the engine's test. Turned 30 degrees about y (48 slides): 3.2 mm, 20.0 mm,
   0.087 m/s. Against one slab moved by 0.37 m the same slides are identical (translation is exact), so what is
   left is the seam's: the crate on two manifolds rather than one (in the run probed, yawed at 8 m/s, the only two
   points refused are on the covered face; the rest of the difference is the friction of two pairs). A step (the
   far slab 10 cm higher, its face covered below the near slab's top) stops the crate at its wall. The legs compare
   the patches (built in doubles) through iscene's third value: the seam's two slabs and five of S15's crates (flat,
   pitched, yawed, both, at 3 and 8 m/s) after 240 ticks, the state's hash mixed with `lpIw_HashGhosts`.
   pile200's pit has 8 patches (its walls on its floor), out of the crates' reach: its hash did not move.
   *Compounds (2c step 3):* a body is one or more colliders (`lpIwBodyDef.shapes`: boxes, each with its own pose in
   the body, density, friction and restitution, as the engine gives each piece its own shape on one body). The boxes
   are baked into the body's frame about its centre of mass, as phys.h's hulls are (world.c:754: a hull has no local
   transform), so a collider's pose is its body's; mass, centre and the full inertia tensor are summed once in doubles.
   Pairs, their keys, the SAT cache, recycling and warm starts are by collider (children of one body never pair);
   bounds, the hull sweep (each child against each static hull) and ghost patches are per collider, so two children
   of one static body get patches too; a row's friction and restitution mix its two colliders' (Box3D's mixing,
   moved from `lpkPrepareContacts` to the host). Islands, colours and sleep stay by body. A sphere is a body's only
   shape (asserted: the engine's only sphere is a ball body's, world.c:729-740). Tests: `TestIworldCompounds` (below,
   §5) and S15's seam as one static compound of two slabs (`TestIworldGhostEdges`: 192 slides, along 3.9 mm, aside
   24.9 mm, hop 0.087 m/s against one slab, two patches). A one-shape body is bit-identical: iscene's three values,
   the battery and rows unchanged.
   *Hulls (2d, 2157d7f):* a child is a hull of points and faces under `lpPhys_CreateHullFromFaces`'s contract
   (`lpIwShapeDef`), its half-edges numbered as `b3CreateHullFromFaces` numbers them, its mass, centre and second
   moment summed by tetrahedra in doubles; boxes keep their own path, bit-identical. The twin gives Box3D the same
   hull; `lpIcRock` makes rocks as the engine makes a piece's hull (the exact hull, then `lpShape_CreateHull`).
   The rock pile (pile200 with every box a rock, body 5 a 42-sided prism of 126 edges; 1e88db3) is iscene's fourth
   value. Its gate is the 40-seed one (graveyard `research/2026-12-02-m12-2d-rock-pairs`, 0445df2): Mann-Whitney
   against Box3D at p 0.05 and every seed within 1.5 times Box3D's worst of 40. Box3D's own rocks go 8.00 cm into the
   pit, past the 3 cm sinking bar that boxes meet, so rocks are judged against Box3D, not against 3 cm.
   *Hull seams (2d, unmet; met at 2e by A1):* a hull crate over hull slabs hopped 0.2648 m/s against one slab, over the
   core's own 0.2 (2c's bar; S15's catalogue bar, test_fracture.c:2161, is 0.5 m/s apart, so the contract holds).
   The cause is the shared edge counted twice: its points are in both statics' manifolds (probe N, graveyard
   `research/2026-12-02-m12-2d-probe-n`). How much depends on the crate's numbering, where each face's loop starts
   (relabelling the corners changes nothing): over 14 numberings one slab hops 0.0002-0.1150 m/s and the seam
   0.0654-0.2648 more (`research/2026-12-02-m12-2e-estimate`). 2c's box seam passes in the box's own numbering only,
   a weakness of that test. Fix B (the shared edge's points kept in the lower static's manifold) passed hop and
   failed aside, 0.0518 against 0.05 (`research/2026-12-02-m12-2d-fix-b`). 2e's A1 (§13 [d]): a patch's flat side
   names the neighbour, and a dynamic collider's manifolds with two statics that meet flat are merged into the earlier
   static's pair in the world frame, on the dynamic body's anchors, and reduced once more (`lpkMergeSeam`); the later
   pair keeps no points, and pairs with such a static do not recycle. Over [d]'s 8 numberings and both slab kinds the
   seam is within along 0.0069 m, aside 0.0076 m, hop 0.1381 m/s of one slab (`research/2026-12-03-m12-2e-a1`).
6. **Islands** (union-find over rows and joints through non-static bodies), **colouring** (§5), **prepare**.
7. **Substeps** (n), Box3D's soft step: integrate velocities; per colour, warm start and the biased rows (speculative
   where apart, the soft overlap bias where touching), then the hubs' gathers; the remainder; integrate positions
   under Box3D's caps; per colour the relax rows (no bias where touching), the gathers, the remainder.
8. **Continuous collision,** then restitution, two passes as Box3D's default (`restitutionIterations`, types.c:19), and
   store (friction, twist, rolling as Box3D's convex path).
9. **Still and sleep:** still when the speed (linear, plus angular times the extent capped at 1 m) is under the body's
   threshold; an island sleeps when all its bodies have been still 30 ticks; sleepers stay colliders; a row with an
   awake body, a command or a broken joint wakes them, a sleeping ball inside the substep a row touches it.
   From step 5 (W1, Box3D's b3LinkContact, physics_world.c:985, and b3WakeSolverSet, solver_set.c:36) a row that
   touches a sleeper wakes its island in that tick, after the narrow phase and before the solve, at rest; the island's
   rows kept while it slept (and its pairs' caches) come back as kept, warm and not collided again. A removed body's
   kept rows go at the next step (body.c:393); a joint from an awake body wakes the other's island (island.c:289).
10. **Reports and hash** in phys.h's orders, stamped (§3); **queries** (CPU, integers): ray, shape cast, overlap.

**Continuous collision (R1).** Box3D sweeps a body against statics when it moves more than its safety factor times its
smallest extent in a step (`enableContinuous`, types.c:29, solver.c:778-794). The core keeps that and adds what the
moon panel asked for:
- *Grown margins.* A fast pair's speculative margin is Box3D's 2 cm plus its relative approach over the tick
  (|v_rel| / hz and each body's turn at its farthest point, from the AABBs' growth), so the rows exist before contact
  and the speculative bias `vn >= -s / h` stops the approach within the substeps. A pair is fast by Box3D's own test:
  that approach is more than half the smaller inner radius of its two bodies (a static's counted infinite). A slower
  pair keeps the 2 cm, as Box3D's does: grown on every pair, the margin caught flat landings a tick early on uneven
  points and doubled their spin (the range gauge, §5). Every body takes at most 8 grown rows a tick (nearest first,
  ties by pair key); past that the rest are dropped, counted and shown in the stats.
  From step 5 a swept pair (a dynamic body's ball or hull against a static hull: the time of impact's own) keeps
  the 2 cm: its sweep stops it, as Box3D's does; grown, its row caught E1's static domino a tick early.
- *Time of impact* for a fast body (Box3D's test) against statics and, where its class pair's sweep ratio R_s is
  set, bodies at least R_s times heavier with which it has a row (R_s is its own column: R_c = 0, never deferred,
  does not mean swept against everything): an integer sweep (a ray against the hull's planes grown by the radius for
  spheres, exact; for hulls from 2c, conservative advancement on the SAT's separation: the largest gap along an axis
  it measures, rounded toward the bodies, against a bound on the approach in every direction, the iterations capped
  by Box3D's count, §8; measured with §4's pile200 below), the body moved back to the time of impact, as Box3D does,
  and its velocity less the gravity of the part of the tick it lost (Box3D's time loss, solver.c:568-575, gravity
  only; 2c): the body lived t of the tick, so it keeps t of the tick's gravity. Without it a body stopped by a time
  of impact is handed the whole tick's fall speed for a fraction of its fall, energy Box3D does not add (§14's
  energy item).
- *Fast, for recycling,* by Box3D's maxMotion before the time of impact (solver.c:775-783): the tick's move and twice
  its turn at the farthest point, or its speed's, past half its inner radius; a fast body's pairs never recycle
  (physics_world.c:649-657). On the speed after the sweep, a box stopped short kept a recycled empty floor row and
  sank 4.7 cm the next tick (pile200 seed 35, step 5).
- *A ball's swept promotion* (the moon's): a ball with a grown row against an awake hull is in that hull's solve.

Because sweeps only reach bodies a row already joins, an island holds everything a body can touch in the tick.
Tests (step 2a; hull chips in 2c): a 5 cm ball and a chip at 10, 30 and 68 m/s into a 5 cm piece, a 20 cm wall and the
ground, over 16 launch phases of the tick and at grazing edges: no tunnelling, and the hit reported. Sinking in
pile200 (8 seeds, the boxes' own overlap by separating axes, the pit and box on box apart): (a) settled (ticks
150-299), against the pit every seed at most 3 cm, box on box the worst of 8 seeds no deeper than max( 3 cm, Box3D's
worst settled, 6.00 ); and no creep, every seed and both kinds: the deepest over ticks 250-299 at most that over
150-199 + 1 mm; (b) over the 300 ticks (the drop's 12 m/s impacts) box on box, the worst of 8 seeds no deeper than
Box3D's worst; (c) against the pit likewise, a gate of 2c's. (a) was every seed at most 3 cm on both kinds until 2b;
the lead changed it there (the solve order moved seed 2 to 3.33 cm, and Box3D is over 3 cm on 6 seeds of 8).

*Measured (2a, `lpf_test iccd`; Box3D's numbers committed first):* every ball and chip shot caught, the piece
included (Box3D, sweeping only against statics, tunnels through it in 10-15 phases of 16), the chip at 68 m/s into
the wall too. It went through in 3 phases of 16 until the narrowphase stopped growing the edge's slack past the
speculative distance: Box3D's rule (an edge replaces the face when nearer than 0.9 face + 2.5 mm) was tuned for faces
within 2 cm, and on a grown margin it chose a far corner's edge, one point that turned the chip (225 rad/s) rather
than stopping it. Now the face's four points stop it at the wall, turning it as a rigid corner impact does (up to
1,324 rad/s on the stopping tick, against Box3D's 47 over the shot, whose sweep and soft contact stop it more gently).
**The narrowphase against Box3D (2c step 1, once; the checker and its command line in the graveyard's
`research/2026-12-02-m12-2c-corpus`).** The toy's 10,000-pair corpus (box-box 4,048, box-chunk 2,962, chunk-chunk
2,990, in seven pose categories) on quantised hulls (vertices Q8.24, planes Q1.30 and Q8.24, built by Box3D's
`b3CreateHullFromFaces`, the core's buffers copied from that hull) and quantised poses, through `lpkCollide` and
vendored Box3D's `b3CollideHulls`: pass 1 fresh, pass 2 with B moved and the core's pass-1 cache given to both. A
pair is a tie when Box3D's decision (axis kind and indices, point count, ids in order) changes under one of 18 jitters
(B moved 1e-5 m along each axis both ways and turned 1e-5 rad about each, A turned likewise), or when one of its
decisions lies within 1e-5 m (face A against face B, the edge against the clipped face plus the linear slop, the best
axis against the speculative distance). Outside ties the core must make Box3D's decision and its geometry. A tie must
match the geometry of one of Box3D's 19 answers (the base and the jitters), points as an unordered set and ids not
compared (they change when the reference face flips; the geometry does not). The tolerances, the same both ways: the
normal 1e-4 rad, each point 1e-4 m (in the world about A's centre), each separation 5e-5 m. A point that Box3D itself
moves by more than 1e-4 m across its 19 answers (two nearly parallel edges crossing: 534 points, spreads to 2.4 cm) is
held to that spread: the core's largest error on one is 4.8e-4 m, at most 0.50 of its spread (about 2 P units of input
at a centimetre's spread). An unmatched tie passes only when the core stands on the other side of one of those three
decisions from Box3D with the two quantities within 1e-5 m (margin-explained); any other is a STOP. Result (§11):
mismatches outside ties 0 and unexplained ties 0 on both passes in every category; 16 margin-explained (0.16%, pass
1, parallel faces); saturations 0. Ties are 42.4% of pass 1, nearly all in the degenerate poses the corpus builds on
purpose and the core meets all day (stacks, parallel faces, a vertex on a face). The toy counted 8.1% on the same
poses with its margin rule alone; here 18 jitters are added. At 1e-6 the generic, tilted and edge categories' ties
fall from 58 to 5 (11.6 times, with the jitter): boundary sensitivity, not noise. The degenerate categories at 1e-6
show 18 mismatches among twisted parallel faces, where Box3D's own rounding (above 1e-6 m) decides face A against B;
1e-6 is not their gate. The range gauge (§5) applies the same idea to the drops: its 12 swept rows are not checked
for differing references, since their trajectories part before the catch (the sweeps are step 2's).

On pile200 the core's manifolds equal Box3D's on the same poses (six poses, contacts and points exact, §11), but
its pile sleeps whole at about tick 226 where Box3D's keeps 190 bodies awake past tick 300: recorded, not gated, and a
caution for per-tick comparisons there. Nothing is born overlapping in pile200; over 300 ticks the deepest points are
the drop's impacts:

| pile200, 8 seeds | against the pit | box on box |
|---|---|---|
| core, 300 ticks | 2.04-6.20 cm (5.18 before the edge rule) | 11.89-15.49 cm (17.35 before) |
| Box3D, 300 ticks | 1.32-3.03 cm | 16.63-23.36 cm |
| core, settled, serial (53d386a) | 0.20-2.02 cm | 0.97-1.98 cm |
| core, settled, coloured (2b) | 0.33-0.78 cm | 0.99-3.33 cm |
| Box3D, settled | 0.20-1.47 cm | 2.86-6.00 cm |

*2c, cm, by seed 1-8: step 1 (the hull port, 6b421c3), step 2 (the hull sweep, 7a8bca3: not met there), step 2's
static rows coloured last (§5: met):*

| pile200 | against the pit (gate 3.0326) |
|---|---|
| step 1 | 3.08 2.40 2.58 2.31 2.68 2.94 3.15 **5.08** |
| sweep | 2.57 2.15 2.47 **3.18** 2.77 **3.21** 2.18 2.70 |
| statics last | 2.30 1.87 1.98 1.93 2.03 2.04 2.28 1.67 |
| Box3D | 3.03 1.90 2.03 1.38 2.14 1.32 2.37 1.76 |

| pile200 | box on box | settled box on box (bar 5.9986) |
|---|---|---|
| step 1 | 8.62 11.76 8.40 11.78 7.42 10.94 12.23 11.25 | 2.79 3.62 3.04 2.60 3.23 2.97 3.33 4.18 |
| sweep | 9.43 13.98 11.45 10.53 9.62 11.00 9.42 12.53 | 2.71 1.48 4.45 4.81 3.67 2.49 3.92 2.40 |
| statics last | 9.56 12.71 8.61 12.04 17.13 11.10 9.42 12.44 | 3.98 2.52 1.98 5.82 2.39 3.24 2.41 3.06 |
| Box3D | 19.11 21.27 18.07 19.48 18.87 23.36 16.63 17.45 | worst 6.00 |

(c) was not met at the sweep's commit (7a8bca3): the pit's worst was 3.2100 (seed 6) and 3.1790 (seed 4) against 3.0326,
and every seed was deeper than Box3D's own at step 1 (box on box the other way). The sweep closed the fast events (seed
8, 5.08 to 2.70); the two left are slow boxes under the pile that no sweep reaches: seed 6, body 28 at tick 57 against
the ground at about 1.2 m/s and 2 rad/s; seed 4, body 13 at tick 63 at 0.4 m/s and 5.9 rad/s (in step 1 these seeds were
2.94 and 2.31: the sweeps moved the piles). The settled box on box rose from 4.1775 to 4.8135 (seed 4), inside its bar
but rising. The sweep's iterations over the 8 seeds (`lpkSweep`'s items, a fast hull against a static it has a pair
with):

| items | touching at the start | gaps taken p50 / p90 / p99 / max | moved to a time of impact | capped at 25 |
|---|---|---|---|---|
| 3,156 | 1,388 | 2 / 11 / 25 / 25 | 668 | 49 (1.6%) |

A capped sweep leaves the body at the last time whose gap was proved above the target (§8), as Box3D's failed state
does (distance.c:1748, the solver taking any fraction in (0, 1)): safe, with time lost. Touching at the start (a gap
within the target and tolerance at t = 0) is no impact, as Box3D's fraction 0 is ignored (solver.c:446); this Box3D
computes the shape's centroids but tests nothing with them. The difference: the core's gap is a lower bound, so it
can call a start touching that Box3D's exact distance (above 6.25 mm) would sweep; the rows' 2 cm then hold it.
pile200 seed 1 takes 0.344 s with the sweep, 0.362-0.368 without (one worker, timed.py, best of 3).

What was left was the colour order. Seed 6's body 28 had its ground row in colour 0 and the box above it (53) in
colour 1, so in each iteration 53's impulses came last and drove its corner from +1.1 mm to -27.3 mm in tick 57: the
body left the solve at -1.22 m/s while touching the ground. No deferral, hub or remainder was involved, and neither
the bias cap (a bias of about 0.42 m/s at the 12.9 mm overlap) nor the allowance held a row. Box3D solves a body's
static contacts after its dynamic ones as a rule (constraint_graph.c:115); the core's colouring now does the same
(§5), and (c) is met: 1.67-2.30 cm, every seed under 3.0326. Body 28's deepest static point at a tick's start went
from 32.1 to 17.9 mm. Box on box rose to 17.13 cm (seed 5), inside Box3D's worst of 23.36; the settled box on box
to 5.82 cm (seed 4), 1.8 mm under its bar (§14). Arms measured and not adopted (graveyard
`research/2026-12-02-m12-2c-pit-arms`): Box3D's push speed of 3 m/s, worst 3.2100; the allowance off, identical
(nothing is born overlapping in pile200); recycling off, 3.6059; statics without grown margins, 4.0308 (and a
grazing ball tunnels at 68 m/s).

The 300-tick core row is the first 2a run; 2a's last (53d386a) 2.99-5.95 cm against the pit and 10.47-21.65 cm box
on box, 2b's coloured core 3.52-8.17 cm and 12.09-20.43 cm.
(a) and (b) are met; (c) is not: 2c's gate, with the box sweeps against statics; if they do not close it, it goes to
the lead, not to tuning. 2b moved (c)'s worst from 5.95 cm (seed 5) to 8.17 cm (seed 7). By seed, serial 671835f ->
coloured 16e378f, cm: 5.58 -> 4.39, 4.69 -> 4.69, 4.99 -> 4.74, 4.32 -> 4.33, 5.95 -> 5.95, 5.01 -> 5.01, 5.83 ->
8.17, 2.99 -> 3.52. Three seeds are the same, two better and three worse, and pile200 defers no row (no hub and no
remainder on any seed), so only the colour order differs. Seed 7's worst is body 7, of the first layer, against
the ground at tick 51 at 2.52 m/s and 9.68 rad/s (1.29 and 6.77 the tick before). The box tumbles, is 1.5 cm in at
tick 50, and is driven to 8.2 cm through tick 51 as box 32 of the next layer, falling at 7.8 m/s, comes down on it
(touching from tick 52). The serial core's seed 7 is body 20 at tick 63 (0.52 m/s, 5.31 rad/s); Box3D's is body 140
at tick 92 (3.09 m/s, 0.40 rad/s). The serial core's own worst, seed 5's (body 10, tick 47, 4.41 m/s, 15.9 rad/s,
the same in both cores), is the same kind of event: a fast-turning box's corner driven into a static within a tick,
which 2c's box sweeps against statics address. Seed 2's 3.33 cm under the coloured solve is a transient, not a
resting overlap: at tick 189 body 147 lands on body 77 at 1.6 m/s and 4.8 rad/s from a free fall of about 0.25 m
(vy grows by g / 60 a tick from tick 183 to 188, its horizontal speed constant), and the pair is apart by tick 250.
No creep on any seed in any of the three (largest rise over the windows: coloured, pit seed 5, 0.095 mm; Box3D box
seed 6, 0.002 mm). Peak speeds after tick 150, seed 2 (each pile is its own: the solve order changes where the boxes
come to lie):

| seed 2, after tick 150 | body 147 | the fastest body |
|---|---|---|
| core, coloured | 1.63 m/s, 4.77 rad/s | 2.68 m/s |
| core, serial (53d386a) | 0.12 m/s, 0.56 rad/s | 1.97 m/s |
| Box3D | 0.03 m/s, 0.13 rad/s | 3.52 m/s |

The tick by which all 200 sleep (recorded, not gated): coloured 227-286 and seed 2 at 428; serial 215-259; Box3D
236-325.

**The push, and the squeeze it must not inherit.** Box3D's soft step adds the overlap bias (up to 3 m/s a point) to
real velocities and takes most of it back in the relax; with the keeper merge's overlap at a split, what stays
launches a light body at 20-58 m/s (roadmap, "A block squeezed out from under a collapse": five recorded cases). The
core keeps the soft step and takes the squeeze's fuel away:
- a manifold born with a body (split, spawn, thaw) or with a changed shape records its deepest separation at birth;
  its bias targets `min( 0, s0 + 0.5 m/s t )` (the birth allowance), kept through feature churn (per manifold, not per
  feature id), in the image and the hash;
- the overlap bias is capped at 1 m/s a point (Box3D's contact speed is 3);
- last tick's impulses are carried by feature id (Box3D's warm start), and boxes recycle contacts (Box3D's b3Collide).

**The experiment (2a, done 2026-12-02; graveyard research/2026-12-02-m12-push).** Two arms on box reproductions of
the recorded cases, run beside Box3D in the same program (`check/ictwin.h`): the split impulse (the velocity rows
without bias, overlap pushed out on a per-body pseudo-velocity with its own accumulators, dropped after each
substep; the plan's candidate) and the soft step with the allowance and the cap; each with carry on, off, and a
filter (the lesser of a point's last two impulses). The squeezes (a block on a piece split under a 29 t section, a
0.78 kg ball under a 941 kg box at 4.4 m/s, chips born 5-11 cm in a block) passed on every arm: the light body no
faster than its partners' approach plus 1 m/s (pinched ball 4.53 m/s against 5.4, Box3D 2.79), and 0 J added.
stack10 (sleep off, 3,600 ticks) stood on the soft step with carry and recycling as on Box3D (top drift 5.25 mm
against 5.22, sink 26.03 mm on both, 0.005 mm/s; the toy's bars) and collapsed without carry; the split impulse
collapsed it in every carry mode and never let pile200 sleep (soft 204-287 ticks over 8 seeds, Box3D 236-325). The
soft step is the core's.

The bar that no step add kinetic energy beyond gravity's work fails on a block born under a falling slab for every
configuration that stands a stack, Box3D's included: the rise comes from carried impulses after the slab stops (with
carry off the split impulse added 0 J, and both arms dropped the stack). Rise in J, carry on / filtered / off:

| arm | slab 2.5 m/s | 3.3 m/s | 5.3 m/s |
|---|---|---|---|
| Box3D | 5,043 | 7,456 | 24,965 |
| soft | 8,720 / 7,477 / 874 | 12,659 / 11,000 / 1,080 | 40,298 / 15,628 / 3,233 |
| soft, allowance | 3,280 / 3,954 / 1,007 | 6,634 / 7,093 / 1,387 | 19,660 / 9,416 / 2,374 |
| soft, allowance, cap (the core) | 3,294 / 3,112 / 336 | 6,007 / 4,408 / 333 | 13,005 / 8,011 / 520 |
| split impulse | 1,064 / 0 / 0 | 2,069 / 197 / 0 | 0 / 2,808 / 0 |

The bar stays written, open in §14; the gates are: the squeezes add 0 J, and the slab cases add no more than Box3D in
the same run (`lpf_test icore TestIworldBornUnderSlab`, both backends live, never pinned numbers).

Joints: weld, hinge, ball, rope (phys.h:230-251), not Box3D's others. n, C and R are tick inputs set by count from the
last tick's load (the fidelity ladder), never by time; capacity is counted (64 rows a body, high-water marks).

### 5. Colouring and deferred reaction (R2)

**Rows and colours.** A row is a contact manifold or a joint, keyed by its pair key. Jones-Plassmann over rows that
share a written (non-static) body, priority `lpMix64( key )` with ties by key, first fit, at most C = 16 colours in at
most R = 24 rounds; joints first. A row's colour depends only on the rows reachable from it through written bodies,
which is its island. Rows not coloured within the caps form the remainder, solved by Jacobi with mass splitting (each
body's inverse mass and inertia multiplied, in the row's effective mass, by its count of remainder rows; impulses
applied with the true inverse mass and inertia, Tonge 2012 §4).

**Static rows last (2c step 2).** A row with a static body takes the highest colour free for its dynamic body,
counting down from C - 1 to 1, never colour 0; none free, the remainder. Rows between dynamic bodies, deferred hub
rows among them, keep first fit from colour 0, so a body's static rows are solved after its dynamic ones as a rule:
the ground has the last word in each iteration, as in Box3D (constraint_graph.c:77-140: dynamic pairs first fit in
colours 0-19, a static pair from colour 22 down to 1, 23 the overflow). The differences: Box3D reserves 20-22 for
static pairs, the core reserves none, so neither guarantees the order (a static row lands below a dynamic one when
its body's higher colours are taken). Measured on pile200 seed 6, ticks 50-70, the share of bodies with both kinds
whose static rows all come after their dynamic ones: 38.7% first fit, 100% now, Box3D 100%. Colours a tick (8
seeds, 300 ticks): mean 8.26 -> 9.88, max 11 -> 13. Side effects: the wedged chips' launch 0.242 -> 0.063 m/s, the
deck's sag 1.1845 -> 1.3547 mm (bar 2), the slab's 3.0065 -> 3.1114 mm; slab launch, C7b's energy, stack10, the
gauge's line and the chips unchanged; moved too: the split's launch 0.023 -> 0.008 m/s, the pinched ball's 4.530 ->
4.558 m/s (bar 5.40), stack10 without sleep 0.00254 -> 0.00526 (now Box3D's), stack10 without carry asleep at 167 ->
175 and its drift 5.36 / 5.24 -> 6.70 / 6.67 (the hash at 8 workers the same), the wreck's sag 6.7350 -> 6.8617 mm.
Why it matters: §4's pit (seed 6's body 28). pile200 seed 1 at one worker takes
0.369-0.371 s (the sweep 0.339-0.344, step 1 0.370-0.373): the pile sleeps later, 9.4% more points at a flat cost a
point; the deck 1% and the slab 2% faster (timed.py, best of 3).

**Deferred reaction.** A row of a pair with R_c > 0 is deferred when its heavier body H has more than C rows this tick
and at least R_c times the mass of its partner L. It is coloured on L alone, so H's many rows no longer constrain the
colours. Exactly:
1. *Inputs.* At the start of colour c, a kernel copies the velocity of every hub with deferred rows in c. Those rows
   read only the copy. H's own coloured rows in c (it may have up to one) read and write H live, as always; their
   effect reaches c's deferred rows at colour c + 1. Every input of the colour is thus fixed before it
   runs, on any split of the list and on the GPU.
2. *The row.* With N_c the number of H's deferred rows in c, the effective mass uses N_c times H's inverse mass and
   inverse world inertia (mass splitting, so N_c rows acting at once cannot overshoot); the impulse is clamped and
   accumulated as any row's, and applied to L with L's true inverse mass and inertia, rounded half away as any row.
3. *The gather.* At its end a deferred row recomputes the impulse it applied this pass from its accumulated impulses
   less those it started with (`lpkImpulseOf`): the normal impulses' change summed exactly and times n, one product a
   component rounded half away from zero; the friction's two changes times t1 and t2, each rounded, the same products
   the row applied; H's angular impulse from the points' changes times their levers (rounded a point), crossed with n,
   plus the friction centre crossed with the friction and the twist's change taken to e_P - e_r (each rounded once).
   Warm start applies one impulse built this way and gathers that same impulse. H's share, in H's own velocity units
   with 16 more fraction bits and H's true mass and inertia, is `-m_H^-1 P` (one product a component) and
   `-I_H^-1 L_H` (three products, summed exactly in int64), each floored once at that scale and clamped to
   ±(2^47 - 1) (counted; §2, §8). A gather kernel sums each hub's terms (integers, so in any order), and H's velocity
   takes the sum rounded once, half away from zero, when colour c ends.
4. *What is not conserved exactly.* Three roundings. L's velocity rounds at each impulse it takes: at most half a
   velocity unit of L each, five a pass (four points and the friction). The recomputed linear impulse differs from
   the sum of the applied ones by the normal part's roundings, at most (points + 1) / 2 = 2.5 units of P a component a
   row a pass. A unit of P is 2^-e_P N s with e_P = 51 - e_M of the lighter body, between 2 and 4 m_L u. And the
   gather floors each term at 2^-16 of H's unit and rounds the sum once. Per colour, momentum is off by at most
   `m_H ( 1/2 + N_c 2^-16 ) u + N_c m_L u ( 5/2 + 10 )`, with u = 2^-22 m/s. For the heaviest body seen (1,265 t)
   with 2,837 rows and partners of 100 kg that is about 1.0 N s a colour (0.16 from H, 0.85 from the partners),
   against the 51,700 N s its weight gives a substep: 2e-5. (Summing the applied impulses in the row loops removes the
   middle term; in 2b it cost more than it saved, §11.) Gauss-Seidel rows round H at every impulse instead, so the
   gather errs less than the solve it replaces.
5. *Caps.* At most 4,096 deferred rows a hub a colour (the gather's bound, §2); past that, counted, the rest go to the
   remainder.

With the soft step (§4) there is no push velocity: the biased rows and the relax rows are both velocity rows, and each
pass's colours copy the hub, solve and gather as above. Deferred reaction holds unchanged, with one input fewer.

**The hub tests (the design's gate).** Serial first: in 2a the core solves rows one at a time in key order (no colours,
no deferral); in 2b the same tests run with Jones-Plassmann and deferral. 2a has only spheres and boxes, so 2a's tests
are reproductions built by one scene function for both backends, Box3D running them as boxes and spheres too:
- *the deck:* a 1,008 t box with the overpass deck's footprint on about 2,800 boxes and balls with the rubble's mass
  spread, a 1.7 t box resting on it 10 m off-centre, 600 ticks;
- *the slab:* a 1,000 t box on about 2,000 stones (boxes), 600 ticks;
- *the pinched ball:* a 0.78 kg ball between the road and a 941 kg box arriving at 4.4 m/s;
- *the wreck:* a 1.2 t box pinned between the deck box and boxes on the road, 900 ticks.
The real versions are later gate items: the deck and the slab on hull rubble in 2d, the pinched ball and the wreck on
wheels in step 3.

**The bars are written into the test file from Box3D's runs before the core runs them**, and no tolerance is ever set
from the core's own result:
- the deck and the slab: sag and tilt after 600 ticks at most 1.5 times Box3D's (with floors of 2 mm and 0.05 degrees
  where Box3D's are smaller), and the net vertical contact impulse on the deck from tick 60 to 600 within 1% of its
  integrated weight (no net upward push, no sinking);
- the pinched ball: its speed after the step at most the box's approach plus 1 m/s, 5.4 m/s. Box3D's 13.6 m/s on the
  overpass is the bug, not the bar;
- the wreck: its largest vertical speed after tick 300 no larger than Box3D's, floored at 1 mm/s (the toy's floor for
  a resting stack's speed; Box3D's reproduction settles to 1.55e-5 m/s).

**Serial, measured (2a, `test/test_ihub.c`):** the rubble's masses were read under the overpass's fallen deck at tick
62 (the 759 bodies touching it: 37 kg to 4.8 t, half of them 75-150 kg); Box3D's numbers were committed first. On the
core, no saturation, and every bar met:

| hub | Box3D sag / tilt | core sag / tilt | net impulse, core | Box3D / core time |
|---|---|---|---|---|
| the deck (2,802 bodies) | 0.9573 mm / 0.00067° | 0.9576 mm / 0.00068° | -0.00004% | 2.0 / 9.8 s |
| the slab (2,001 bodies) | 2.8999 mm / 0.00003° | 2.9001 mm / 0.00004° | +0.0003% | 1.6 / 7.5 s |

The wreck's largest vertical speed after tick 300: 1.16e-4 m/s on the core, 1.55e-5 on Box3D (bar 1 mm/s); the deck
box over it sags 6.6145 mm against Box3D's 6.6142. (The deck as first committed drew two halves inside one call's
arguments, so its rubble differed by compiler; re-recorded with one draw a declarator.) Timed in §11.

**Coloured with deferral (2b, `test/test_ihub.c`):** the same tests on Jones-Plassmann with deferral, every bar met
with no fallback: the deck sags 1.1845 mm, tilts 0.000197 degrees, net impulse +0.00001% (2,801 of its 5,612 rows
deferred, 4 colours in 5 rounds, no remainder); the slab 3.0065 mm and 0.000030 degrees, +0.00004%; the wreck 2.96e-5
m/s after tick 300. No saturation; the hashes at tick 120 are the same at 1 and 8 workers. The coloured deck rests
about a hundred times calmer than the serial one (the rubble's mean speed from tick 60 4.1e-6 m/s against 5.4e-4),
with the same recycling (96.8% of pairs).

**The range gauge (2a, `lpf_test icore TestIworldDrops`).** The toy's bounce (one 0.5 m box from 2 m) was judged at one
height, and one height mostly measures the recycling's phase: Box3D's own spin on a flat catch goes from 0.02 to 0.78
rad/s centimetre by centimetre. So the gauge drops a cube (half extents 0.25 m), a slab (0.5 x 0.1 x 0.5) and a column
(0.1 x 0.5 x 0.1, on end) flat from 3 to 30 cm by 1 cm and from 0.4, 0.8 and 1.75 m, at restitution 0, 0.1 and 0.5:
|w| on the catch tick (the first whose fall slows), the largest |w| from release to the later of the two engines'
catch ticks plus one (the same ticks in both), and the first apex. Rows Box3D sweeps (motion a tick above half the
inner radius, solver.c:778: the slab and column from 0.8 m, 12 rows) are recorded, not gated: 2c's, with the chip and
the pit. It has two parts:
- *Equivalence, gated (267 rows):* like with like, recycling off in both engines (`lpPhys_SetContactCaches`,
  phys_extra.h) and the core's push at Box3D's 3 m/s (its 1 m/s cap is its own departure, measured above). |w| at
  the catch within 0.02 rad/s both ways (a fifth of the spin bars' 0.1 floor; mean difference core - Box3D -0.00013),
  the largest |w| no more than Box3D's + 0.02, and the apex within 1e-3 m at restitution 0.5 only. Below 0.5 the
  "apex" of a near-zero hop ends on vy's sign at about 1e-6 m/s (the cube from 1.75 m at e 0.1: 0.2476 against
  0.2499 m with positions within 0.07 mm on every tick), so it is printed, not gated. The window ends at the catch
  plus one because after a near-zero hop the box lands again on the tick's phase (the cube from 15 cm at e 0.1 settles
  at 0.103 rad/s against 0.055 a tick after the apex, the bounce itself equal to 1e-5).
- *No exception (2c step 1).* 2a's excepted row (the cube from 9 cm at e 0.1, 0.110 against Box3D's 0.011 rad/s,
  carried impulses meeting Box3D's other point order) is gone on hull boxes: 0.0106 against 0.0106. The gate is met
  by a mechanical rule with no hand list, and exactly one row passes only under it.
- *Tie rows (2c step 1).* The core keeps Box3D's `>` (face A only when its separation is greater), as the SIMD path
  Box3D compiles does (convex_manifold.c:2279); Box3D's scalar path (:2788) prefers face A within half the linear
  slop, so Box3D itself has no single tie convention. A slab lying flat ties face A with face B exactly in integers,
  where Box3D's floats break the tie by rounding (face A at a positive gap, B in overlap). A row is a tie row when, on
  some tick of its window, the core's reference (face A, face B or the edge) differs from Box3D's base run and the
  core's comparison was an exact tie, or kept from one by the cache (`lpkContactOut.tie`, unhashed; a rebuild that is
  not a tie clears it, `TestIworldTieFlag`). Box3D's number there is one sample of its rounding: the bars are taken
  over its base run and the corpus's 18 jitters on the dropped body's start (§4), the largest |w| at most the 19's
  largest + 0.02, the catch and the apex within their range widened by 0.02 and 1e-3. A reference that differs
  without a tie fails. 63 rows are marked, all the slab's (the cube and the column none); 0 ticks differ untied; the
  12 swept rows are not checked (§4). One row is rescued (over Box3D's base + 0.02, within the tie bar): the slab from
  6 cm at e 0.1, 0.0847 rad/s against Box3D's base 0.0458 (bar 0.0658) and its jitters' 0.0458 sixteen times and
  0.0692 twice (bar 0.0892). On tick 7, its first contact (7.9 mm apart), Box3D's w is (-0.0037, 0, -0.0152) rad/s on
  face A, the core's (0.0156, 0, 0.0038) on face B: the same four points in another order, solved in another order.
  With `>=` (face A on the tie) the core's tick 7 is (-0.0038, 0, -0.0156) and the row 0.0641, under the base bar by
  0.0017: not adopted, a convention picked to pass. Six tie rows lie above the 19's largest, by 0.0001-0.0155 (the
  slab at 3, 6, 10 cm and e 0; 6 cm at e 0.1; 6 and 10 cm at e 0.5); of the other five, three are over Box3D's base
  (3, 6 and 10 cm at e 0: by 0.0028, 0.0034, 0.0052, each within base + 0.02). Tripwires in the
  test: a second rescued row, a tie row on another shape, or a tick differing untied fails it (each goes to the lead).
- *Recorded, not gated (the owner's A, 2026-12-02, permanently):* recycling on, the rows where either engine's |w| moves
  by more than 1e-3 when its own recycling is turned off are phase rows, the drops from 4 to 9 cm in every cell (the
  slab at 5 cm, e 0.1: 0.197 rad/s on the core against Box3D's 0.012); the slab's 3, 10 and 12 cm rows are not phase
  rows (they differ by 0.003-0.012 rad/s with recycling off too). Median / max |w| (rad/s), rows Box3D does not sweep,
  the core before the two Box3D fidelity changes (8d96456) and after (two restitution passes, margins grown only for
  fast pairs), against Box3D:

| shape, e | 8d96456 | after | Box3D |
|---|---|---|---|
| cube, 0 | 0.547 / 1.803 | 0.311 / 0.776 | 0.289 / 0.896 |
| cube, 0.1 | 0.081 / 1.075 | 0.006 / 0.276 | 0.006 / 0.276 |
| cube, 0.5 | 0.551 / 1.699 | 0.057 / 0.276 | 0.054 / 0.276 |
| slab, 0 | 0.522 / 1.508 | 0.173 / 0.813 | 0.137 / 0.779 |
| slab, 0.1 | 0.229 / 1.392 | 0.028 / 0.197 | 0.025 / 0.150 |
| slab, 0.5 | 0.832 / 1.998 | 0.124 / 0.197 | 0.114 / 0.179 |
| column, 0 | 0.459 / 0.733 | 0.316 / 0.639 | 0.305 / 0.639 |
| column, 0.1 | 0.529 / 1.656 | 0.308 / 0.709 | 0.302 / 0.709 |
| column, 0.5 | 1.278 / 2.991 | 0.651 / 1.452 | 0.651 / 1.452 |

The apex error's median over the rows from 20 cm at e 0.5: cube 4.57% before, 2.12% after (Box3D 2.12%), slab 23.62%
and 7.55% (7.55%), column 1.81% and 2.15% (2.15%). Without the phase rows every cell's median and max are within 1e-4
rad/s of Box3D's or below them, but the slab's median at e 0 (0.143 against 0.142). The full sweep is
`build/hub/gauge.c` (not in the repo).

**Carry stands the stack** (`TestIworldScenes`): without last tick's impulses stack10's top drifts 4.2 m (5.25 mm
with them, Box3D 5.22) and the stack sleeps at tick 176 (41, Box3D 41); the toy's other scenes, the ramp and the
chip, meet accept.py's bars against Box3D's run of the same scene, and stack10 hashes the same at 1 and 8 workers.

If the deck does not stand on the serial solve, the formats or the push are wrong (2a's stop); if it stands serially
but not with deferral, the fallback is chosen by measurement among: (a) serial hub rows: after the colours, one worker
solves a hub's deferred rows one at a time in key order on the twin (exact Gauss-Seidel for the hub; milestone 13
prices it on the GPU, one thread per hub); (b) hub-local extra Jacobi passes, two to four; (c) more substeps for the
hub's island (a per-island tick input). If none holds the deck, the plan comes back to the lead. Raising R_c is not a
fallback: 2,837 rows cannot return to 16 colours.

**Compounds against Box3D (2c step 3).** Until the core has Box3D's gyroscopic term (§14; plan row 3), a body turning
off its principal axes drifts from Box3D's, so compounds are compared without spin: `TestIworldCompounds` drops a T
of three boxes (one turned 23 degrees, one twice as dense) from 1.5 m at seven tilts (0.3 to 2.6 rad); it topples and
rests on Box3D's face at its height (0.00 mm, the up axis within 1e-4), the masses equal. An L of two boxes is not in
the test: from 3 of 7 tilts it balances on a narrow edge and either side falls (Box3D's too). A body of two halves of
friction 0.1 and 1 slides from 6 m/s 3.570 and 3.483 m (the halves swapped) against Box3D's 3.465 and 3.605, between
0.1 alone (7.34) and 1 alone (2.31); the bar is 5%. Swapping the halves swaps which stops sooner, on both: the order
of a body's two static rows, Jones-Plassmann's priority on the core and the contacts' creation order in Box3D
(colours 22 then 21), decides which row takes the landing's load first (equal halves agree to 0.03 mm).

**On hulls (2d).** 2c's gates rerun on real hulls, off-repo (the graveyard's `research/2026-12-02-m12-2d-*`, each with
its command and bars; rerun at every later step's close and on any change to the rock pile's hash, §14):
- *the gauge's drops as hulls* (`gauge-hulls`): 267 rows, 12 swept, no tie row, none rescued, no tick differing
  untied; the catch's mean difference -0.00014 rad/s. With the hull's numbering both engines take the same reference
  on every tick; the same harness on boxes gives the in-repo 63 tie rows and one rescued.
- *the T as rocks* (`rock-t-rows`): mass, centre and inverse inertia within 0.764 FLT_EPSILON of Box3D's; at each of
  the seven tilts the base and 18 jitters on both engines, all 19 core runs on Box3D's face at its height. At tilt
  -0.5 that held with the grown margin off, the one knob that flipped it alone, until 3a's gyro (§14).
- *the deck and the slab on rocks* (`hubs-hulls`): sag 1.15 mm (bar 2.0) and 2.47 mm (bar 3.39), tilt under 0.0002
  degrees, the impulse within 0.0001%, no saturation, the same hash at 8 workers.
- *a seam merged (2e):* a body on two statics that meet flat has one row there, the earlier static's, of up to four
  points from both (§4); the later pair makes no row. Rows over the seam drop from two to one, colouring and hubs are
  untouched (statics are never written), and a point that moves from one pair to the other starts cold (its id is
  tagged, so it never takes another point's impulse). Pairs with such a static are collided every tick (no
  recycling).

**The recount (2b)** counts the graph the core colours, not Box3D's contacts: joints, wheel rows, class eligibility,
speculative and grown rows; the remainder as one disjoint set at the cutoff (the probe's worst-tick column summed two
overlapping counts, so it is an upper bound); points and hub gathers. On Kepler 4 x ( 3C + 3 ) dispatches plus 48
colouring rounds cost about 10 ms at 40 us each, so colouring stays on the host or is fused in milestone 13.

### 6. Islands, units, keys and images

**Islands (R3)** are components over the tick's rows (manifolds with a point within their margin, grown ones
included) and joints, joined only through non-static bodies: a shared static floor never joins two stacks. Bodies
interact within a step only through rows and joints (sweeps reach only bodies a row joins, §4), so an island stepped
alone gives the world's bits:
- its lists are built per island and sorted by key; colours and Jones-Plassmann rounds depend only on rows reachable
  through written bodies; the remainder and the gathers are per body and integer;
- every cap in the step is per body, per hub or per island (§4, §5);
- the world-wide quantities the step reads (n, C, R) are tick inputs fixed at the tick's start.

**Units under the integer backend** are computed from the core's own pair graph: units.c's joins (links, vehicles,
rigs, ground under wheels and feet, bounces, detonators, pools) joined with the core's islands, so a unit is exactly a
union of islands. Measured on the ladder with Box3D's rows as the proxy (§11), that union equals units.c's units on all
14 rungs (largest, body-weighted mean and the avatar's), while islands over broadphase pairs would have grown the mean
unit 1.1 to 15 times and put the overpass's avatar in a 2,594-body unit against 417. The grown rows of continuous
collision add some joins for fast bodies; 2a measures them, and they are reported, not narrowed.

**A set smaller than its unit** (roadmap §12, the bubble) is stepped with the bodies touching it held kinematic at
their given motion: their rows write only the stepped side. Its tests: `TestIntIslandAlone` (six rungs, every tick,
each island stepped alone equals the world's bits); `TestIntHeldBoundary` (a set stepped with held neighbours gives
the same bits in permuted slots, and equals the world's step when the held bodies are kinematic in the world too).

**Keys (R12).** Collision-free by construction where they can be:
- an object's key is its creator's (peer, sequence) or the scene's build ordinal, packed, not hashed;
- an authored piece's is (object key, part index), packed in 64 bits (object 40, part 24);
- a fracture cell's is `lpMix64( parent piece key, cell ordinal )`, hashed; ties sort by (key, birth tick, parent key,
  ordinal), so an order never reaches slots, and a full duplicate (two ancestors colliding too) is counted as an error;
- a body's key is (its founding piece's key, birth tick), 96 bits, unique while piece keys are (a piece founds at most
  one body a tick);
- a link's and its joint's key is its creation's (object key, link ordinal), so parallel joints between the same
  pieces differ; a link to the world has the world's reserved key 0 at its end.

Collisions are counted either way. The index with its generation stays the API's handle.

**Images.** A unit's image is its bodies' records, manifolds by pair key, joints' warm starts, still counters and
birth allowances: integers, restored by key into any slots. Manifolds stay in it: 2a's experiment found carried
impulses load-bearing (stack10 collapses without them, pile200 sleeps 4 to 8 times later).

**Per-unit rates and the out-of-sight pause stay in 12** (the observers ruling): a held unit is not stepped and keeps
its velocities; catch-up steps it k times, count-capped, from its own state. The ring of the last 8 ticks of images
is repair's (milestone 16) and moves to 15: the pause needs only the unit's state, not its history.

### 7. The hash and determinism

On the integer backend a body's physics state is words, hashed as they are: position, rotation, velocities, push
allowance, still counter, sleep and class flags, key and generation, one element per body from a kernel, summed per
category as today (order-free). Manifolds are elements by pair key, joints by key, pending commands by their place in
the queue. hash.c's physics reads (the motion at hash.c:168, the sleep time and awake flag at :373-374, joints at
:417, contacts at :606) become backend calls at the same points, Box3D's writing today's bytes. session.c adds the
backend, lag, the core's parameters (formats version, n, C, R, the class table) and the battery's hash.

**The battery:** on the first integer world of a process, every helper over the toy's 4,096 fixed vectors (its
battery reader, reused) and the narrowphase over 1,000 fixed hull pairs, hashed against `LP_ICORE_BATTERY_HASH`; a
mismatch refuses the world and names the helper. A CPU twin needs one too: MSVC ARM64 miscompiled `(int32_t)( x % D )`
in a test (887eead). Every CI leg runs the battery and the integer rungs at 1 and 8 workers against an `integer` set in
`bench/hashes.json`, scalar and vectorised builds both; the Kepler card compares each new kernel family once (step 1's
row, then 2a, 2b, 2c, 3).

**The families on the GPUs** (lab/gpu/icore/families.c, d01845e and 0f25f4b; `lpIw_labHook`, iworld.h, 5c706e9, NULL
outside the lab): each of the 13 SPIR-V entries runs on every Vulkan GPU over a copy of a real dispatch's buffers.
That is the 12 families, with the split push as `lpkSplitMass` in prepare. Every writable buffer and the saturation
count must equal the C twin's byte for byte, on every dispatch of the chosen ticks:
- the rock pile (seed 1): ticks 43, 164, 44 and 202, which are first contact, peak, the first TOI and settled (43,
  159, 44 and 197 until 3a's gyro moved the pile: 94ae9f4, then 05adecd);
- the deck on rubble: ticks 0 and 239, with split rows, deferral and 56 hub gathers and copies;
- the joints (iscene's fifth, 3b's four joint families too): ticks 33, 36 and 133.
A wild pass reruns up to 4 dispatches a family with value fields drawn inside their contracts (PCG32, fixed seed):
- int32s within +-(2^30 - 1), lpkMas' operands (test/icore/prove.c:47);
- the integrations and the store over the whole int32: one product (lpnum.h:116), or two with unit tangents
  (contact.c:816), at a time;
- positions moved by up to 2^23 m, below ProvePosDelta's 2^29 m (prove.c:169);
- gathered shares within 2^47 - 1, lpkShare's clamp (contact.c:218);
- the sweep's q1 as lpkQuatNormalize of four draws (prove.c:155).
Every family with a saturating op saturates there and compares equal. Copy hubs has none: a plain copy
(contact.c:916).

The result: bit-equal on the 780 Ti, the GB10 and llvmpipe. The digests of the compared dispatches are the same on
all three (at 2078604, 3b's close):
- rock pile: real 52e165fc0e0f2f97, wild 500b61aec207766c;
- deck: real 61b58542d219c948, wild 5d16a7a33e2e9921;
- joints: real 81884d9dec7e42a0, wild d44641078e6272a8.
At 2e (1ed34a4) they were c584e9cf3b3237ba / 304f56e438e68b9d and ae3c8fc74e763415 / c58d6b87318a973d. 3a moved
them twice: the gyro (94ae9f4: the pile's trajectory, and integrate v's kernel; rock 5aee02b9897c1419 /
0deaf009440d0c8b, deck wild 75aea971920693ad) and J's format (05adecd: integrate v's kernel and the pile again).
5a2's R moved them all by the row's layout (lpkManifold 480 to 496 bytes; the digests hash whole buffers): with the
rolling words masked every digest before it comes back (real: rock b1eaffffa36b105f, deck f0d1c93cb1b6a74b, joints
32d6b3d4ea2f8bfd, board 5e097ee74428382c, car 7801db1c07c19d7b; wild 4 and 32 as w's guard left them, 9dba543).
Today's, real / wild 4 / wild 32: rock c20fbd7cda47ba63 / 7e03d526c93f60e6 / 2341f9626a96d0df; deck ec2bb3d0d1b18b61
/ 31c37bccc6f5937a / 72bedae5063598d5; joints a7087f4dc12e85b1 / 44bcc47fb8b8f764 / 1a0ef5001eddda54; board
fb767026a50b2cbe / dda7cfa0a42ed8f3 / b5a63042a43ed6c0; car 7801db1c07c19d7b / 76427e4c48e56f0f / f62ad42ad40233a9
(no rows: unmoved).
The contact rows likewise (masked: as before): tame 2ebca42e9c44509a, wild ee70bb5f509e865a, the battery's rows
d6fbe6b5c34e775d (was 07ae858aeabc54fd), the saturations 187,310.
`icore_families` reruns the comparison; give it a step's new kernels as they come.

### 8. Verification

- **Compilers** (§1): conversion warnings as errors and the C++ check build, on every leg; slangc with spirv-val and
  the SPIR-V audit on the Spark only, by `tools/kernels.py` (slangc fetched into `tools/bin`, pinned by sha256). CI
  legs build only the C twin. Decided (2a's first commit): `tools/kernels.py --check` in CI compares each kernel
  file's sha256 with `src/icore/kernels.lock`, written by the Spark's last slangc pass, so a kernel edited without a
  fresh SPIR-V check fails, as `shaders.py --check` does for shaders: about 40 lines, under a second a leg, and one
  more file to commit with each kernel change.
- **UBSan** (`undefined`, `shift`, `signed-integer-overflow`) on the asan presets, where UB fails the test; the core
  runs under it in `lpf_test` and on four rungs.
- **CBMC** on each helper (`lpMul64` and its rounding, `lpSat*`, `lpAddSat`, `lpDivQ31`, `lpRsqrtQ31`, `isqrt64`, the
  integer atan2, quaternion normalisation): no UB on any input and the stated property; and on one contact row and one
  gather under their input contracts as `__CPROVER_assume`. `tools/kernels.py --prove`, on the Spark, not in CI.
  The gate's solver is Kissat (`--prove --sat kissat`); with MiniSat, `--prove`'s default, neither `ProveLeverMass`
  nor `ProveNarrow` finishes in 2 hours (Kissat: 7 s and 95 to 97 s, at b29627c and d87136e), so every "CBMC 30"
  gate of milestone 12 ran with Kissat, and the times below are Kissat's.
  The 20 proofs (`test/icore/prove.c`, about 10 minutes on six threads) state less than this where CBMC cannot
  afford a product compared with another product (the stated property needs one; none finished in 6 to 9 minutes):
  `lpkDivQ31` is shown exact only for divisors that are powers of two, `isqrt64` only below 2^30, and `lpkDiscScale`
  and `lpkQuatNormalize` only free of UB (quatNormalize on components below sqrt(2), a box around its contract).
  Step 1 left the vector and quaternion helpers unproved; UBSan, not CBMC, then found `t + t` overflowing in
  `lpkRotate` (fixed in da21d9f). Five more proofs close that debt: `lpkQuatMul` on unit quaternions, the vector
  helpers on components below 2^30, and the small ones (clamps, `lpkMsb`, `lpkShiftOf`, `lpkRecip`, positions, the
  grid, hashing) on any input are free of UB. Two more are weaker (none finished in 25 minutes): `lpkRotate` and
  `lpkInvRotate` are free of UB only turning the unit axes (Bound's use, where it overflowed), not any |v| <= 2^30,
  and `lpkUnit3` and `lpkLen3` are exact only on axes at powers of two, not free of UB on any vector. The
  battery's rotate takes the near-180-degree turn that overflowed as its first vector. The weak rotate proof covers
  only Bound's call (iworld.c, the unit axes); 2a's slow proofs below cover the rest but a margin. The pair's offsets
  (narrow.c's `dw` and the sphere's `dball`, iworld.c's sweep) are not always within 2^29: the broadphase bounds
  them per axis by the two reaches (under 32 m x 2^e_r each, 2^29 at e_p), the speculative margin and both bodies'
  travel in the tick. That keeps |dw| within 2^30 while each axis stays under
  148 m x 2^e_r, but neither the reach nor the travel is capped: a shape of 512 m reach or more (e_r stops at 4),
  or a large body spinning fast (|w| r / hz past about 80 m x 2^e_r, near 150 rad/s at the class's 32 m reach),
  exceeds it. So a pair 2^29 P units apart on an axis (128 m x 2^e_r, 4 times the class's reach) has no contact and
  counts a saturation (narrow.c; iworld.c's sweep skips it alike): never UB. The largest static in our scenes, the
  hubs' ground (40 x 40 m, reach 56.6 m, e_r 1), reaches 256 m before it; the range test's 512 m plate (reach
  362 m, e_r 4) 2,048 m.
  The battery covers each gap on every leg: divQ31 and divClamp against C's division on 32,768 vectors, isqrt64
  against its definition on 16,384 (squares and their neighbours among them), discScale's and the quaternions'
  outputs pinned by hash. Under CBMC `lpkMulWide` multiplies in unsigned arithmetic (the same bits; CBMC's check of
  the signed product needs a 128-bit multiplier, minutes a product), so that a product of two int32 stays in int64
  is shown by UBSan and the battery, not by CBMC. The row and gather proofs come with 2a and 2b.
- **Slow proofs (2a), with Kissat:** `tools/kernels.py --prove --slow --sat kissat` fetches Kissat rel-4.0.4 (its
  source, pinned by sha256) and builds it into `tools/bin`; without it, MiniSat proves, said so. The proofs marked
  slow run only by name or with `--slow`, and the 18 above are unchanged. Each one's precondition:
  - `ProveRotate60`, proved: no UB in `lpkRotate` and `lpkInvRotate` for a unit quaternion (each component within
    2^30 + 1024, |q|^2 within 2^-26 of 1, as `lpkQuatNormalize` leaves it) and any v with |v|^2 <= 2^60 (in any
    format). Kissat 3,461 s, CaDiCaL 2.1.3 4,653 s (on spark2, the second Spark, one proof a core).
  - `ProveRotate61`, unproved: the same at |v|^2 <= 2^61. Kissat and CaDiCaL each ran out of 2 hours with no
    answer (no counterexample either).
  - `ProveRotateOut`, unproved: under the same quaternion, |v|^2 <= 2^60 + 2^36 turns to |r|^2 <= 2^61, both ways.
    Kissat ran out of 2 hours with no answer. Sampled instead: 20 million random unit vectors from `lpkUnit3`
    turned by normalised quaternions reach 2^60 + 2^35 at most.
  - `ProveUnit3Free`: no UB in `lpkUnit3` on any vector (components above -2^31). Kissat: 7 s, against more than
    25 minutes with MiniSat.
  - `test/icore/unit3bound.c` (run by `--slow`, 12 s; `unsigned __int128`, so gcc or clang, which is all `--prove`
    runs on): |lpkUnit3( a )|^2 < 2^60 + 2^36 for every a, exhaustive over D, not sampled. Unit3 rounds the dot of
    the shifted vector to D in [2^26, 3 2^28] and its rsqrt depends on D alone, so every D is tried (worst
    2^60 + 2^33.6). It replaces a CBMC proof of the output
    range: Kissat ran out of its 2 hours without an answer on spark2.
- **The gather (2b):** `ProveFloorTerm`: a share's term (`lpkFloorTerm`, the floor of a b + c d + e f by its shift)
  is free of UB for any int64 sum and any shift, and lies within ±(2^47 - 1) (the clamp, counted; no run has
  reached it). The sum before it stays in int64 when |a| + |c| + |e| < 2^32, since each |x y| <= |x| 2^31: so
  |sum| < 2^63. `ProveFloorSum` (slow) states the whole of `lpkFloorSum` under that contract: proved (2b, Kissat, about
  20 minutes).
  `ProveGatherSum`: by induction, k terms within k (2^47 - 1) and one more within (k + 1) (2^47 - 1), so the
  wrapping sum never wraps and 4,096 terms stay below 2^59; `lpkGatherHubs` sums at most `LPK_GATHER_MAX` terms (its
  loop's bound), and `iworld.c:813` moves a hub's rows past 4,096 in a colour to the remainder. The contract on a, c,
  e is argued, not proved: a linear term has one product, a mass mantissa below 2^31 (`iworld.c:269-274`); an angular
  term's a, c, e are a row of invIw = R S R^T (`lpkPrepareBodies`), S diagonal with entries at most 2^30
  (`iworld.c:276`, `ExpFor( rowMax, 30 )` rounded), R built from a quaternion with |q|^2 within 2^-26 of 1 (the
  contract ProveRotate60 rests on), so its rows' norms are within 2^-24 of 1. Each entry is a sum over k of
  S_k r_ik r_jk, at most max S |r_i| |r_j| (Cauchy-Schwarz), plus the two roundings and R's: below 2^30 + 2^8, and a
  row's three below 2^32. CBMC would need products of free quaternion components (the rotate proofs' hours); the
  battery's quaternions and UBSan run it on every leg. A build trapping on any invIw entry at or past 2^30 + 2^8 and on
  any |a| + |c| + |e| >= 2^32 in `lpkFloorSum` ran `lpf_test` icore, iworld, ihub and iccd, `--iscene` and
  `--battery` without a trap (2b, not committed).
  Every call site, with its bound. Those within 2^60 rest on ProveRotate60; the normals, up to 2^60 + 2^33.6 (proved,
  unit3bound) and 2^60 + 2^35 once turned (sampled), lie just past it. **Open limit:** that margin above 2^60 is
  shown by sampling, by the battery's rotate under UBSan on every leg, and by the CI's runs, not proved. The
  arithmetic has room (the components stay near 2^30, the int32 limit is 2^31), but CBMC did not finish the form
  that would prove it:
  - `iworld.c:351-353` (Bound): `lpkRotate` of the unit axes, exactly 2^60.
  - `narrow.c:569, 591` (`dw`), `614` (`dball`, `dw` or its negation), and `iworld.c:648` (the sweep's centre
    offset): each component below 2^29 by the guard before them (`LPK_SATURATED` and no contact; the sweep skips
    the pair), so |v|^2 < 3 x 2^58.
  - `iworld.c:649` (the sweep's travel): `st->dp` is an int32 in Q5.26, and the rescale shifts it right by
    2 + e_p >= 4. That rests on e_r >= 0: a shape's e_r is set only by `lpIw_AddBody`'s loop (iworld.c), which starts
    at 0 and only grows (to 4), so e_p = max e_r + 2 >= 2. Each component is then below 2^27 whatever dp is
    (lpkRescale saturates only when it shifts left), so |v|^2 < 3 x 2^54. With the speed cap (400 m/s,
    `lpkCapSpeed`) it is smaller still, but the bound does not need it. The `lpkLen3( d )` after it is `lpkUnit3`
    (ProveUnit3Free) and a dot of components below 2^27 with a unit's.
  - `narrow.c:632` (anchors in F's frame, at e_p, where 2^29 P units are 128 m x 2^e_r): a face point is one of the
    incident face's points clipped within the reference face, kept only within the margin and moved half its
    separation. An edge point is the middle of a point on A's edge and one on B's edge, B's within its reach of
    `t`, whose components are below 2^29 by the guard. A sphere point is the box's closest point plus half the
    separation, and a sphere pair's is ra plus half the separation along the normal. Reaches are below
    32 m x 2^e_r (2^27) and the margin is far below 2^27 (the speculative distance plus a tick at 400 m/s), so
    every anchor is below 2^29.2 in length: |v|^2 < 2^58.4.
  - `narrow.c:625` (`r.normal`): `lpkRotate` of the frame's normal. That normal is an exact axis (a face, a sphere
    inside a box, the sphere pair's default; exactly 2^60, ProveRotate60) or `lpkUnit3`'s output (the edge axis, the
    sphere's), below 2^60 + 2^33.6 by unit3bound: in the open margin.
  - `contact.c:406, 407, 452, 453, 533, 534`: `lpkInvRotate` of the manifold's world normal by a body's delta
    rotation, a unit quaternion (`lpkQuatNormalize`, contact.c's integration). That normal is narrow.c:625's,
    kept as it is by a recycled contact: within 2^60 + 2^35 (sampled; ProveRotateOut unproved), in the open
    margin.
- **The hull sweep's lower bound (2c step 2, narrow.c's `lpkSweepGap`, `lpkSweep`).** Claim: at each time t the gap
  it returns is at most the distance between the two hulls in the core's own poses at t, so advancing by it never
  passes the surface. (1) For convex A and B and any direction n, min over B of n.x less max over A of n.x is at most
  |n| times their distance (the closest pair's difference projects to at most its length). (2) `lpkGapAlong` takes
  that min and max over every vertex of both hulls, each projection exact in int64 (`ProveSweep`: a unit-ish axis
  against points below 2^30 projects within 2^62, so the difference never wraps), and floors the shift: rounding
  goes toward the bodies. The axes are the SAT's best face of A, face of B and edge pair; Box3D's culls, its 0.95
  bias and the 17-bit support choice only pick them, never a number (the gap is not the SAT's own separation, which
  takes the support vertex the truncated comparison picks). (3) |n| <= 1 + 2^-24 is checked (|n|^2 against
  2^60 + 2^37), and a positive gap loses 2^-23 of itself and one unit: so the result is at most the distance
  along a unit n. (4) B's vertices in A's frame carry the frame's rounding (the quaternion product, its matrix, the
  turned offset): err = 8 units + 2^-22 of (B's reach + |dw| + |d|) is subtracted, eight times the 2^-25 relative error
  of a matrix from a quaternion within 2^-26 of unit. The approach bound is rounded up: |d| + 2 and the turn
  2 r c (1 + c^2 / 4) + 2, with c = |q1 - q0| rounded up and r B's reach + 2: nlerp's rate is the chord over |q(t)|,
  at least sqrt( 1 - c^2 / 4 ) (q0 on q1's side, c^2 <= 2), and 1 / sqrt( 1 - x ) <= 1 + x on [0, 1/2]; a point at
  r turns by at most 2 r |dq| for a rotation dq. Proved: `ProveSweep` (the projections, the turn's bound within
  2^30), `ProveSweepLerp` (nlerp free of UB); argued, not proved: (1) and (4). A capped sweep stops at the last t whose
  gap was proved above the
  target, so the body is never moved to an unproved time; touching at the start is no impact (§4's pile200 note).
- **Ghost edges (2c step 3, narrow.c's `lpkGhost`, `lpkUnghost`).** Integers only on the kernel's side: a point
  below 2^30 P units against a patch plane's unit-ish normal projects within 2^62, the offset times 2^30 within 2^61,
  so the plane distance never wraps; a refused point only removes a point, the others kept in order. Proved:
  `ProveGhost` (no UB on any patch, any point below 2^30, either frame; no point added; order kept). `lpkReach` (5a2)
  adds two such projections (the other body's point and its frame's offset) and the offset rescaled: `ProveReach`
  (7 s) runs it free of UB and proves the same products' sums never wrap for points below 2^30 (lpkGhost's contract;
  lpkCollide refuses a pair 2^29 apart, narrow.c:1395, inside it), assuming the side's normal in the other body's frame
  unit-ish; its mutant (any int32 point) finds the wrap. That its result equals those sums is not proved (§14).
  `ProveUnghost`: a ball as the other body (a hull's 63 by 128 loops outgrew CBMC). The patches are
  built in doubles from the integers when the statics change (iworld.c's `Ghosts`), as a body's mass is: on every
  machine the same, IEEE operations and `sqrt` only.
- **Lever masses (2c step 3, contact.c's `lpkLeverMass`).** `ProveLeverMass` (7 s): for a lever below 2^29 units
  (512 m at e_r 4) and u below 2^30, the dot, at any shift, is below 2^30 and unsaturated whenever its exact value is
  below 2^(sh + 30) less half a unit. Argued, not proved: with a row of the inverse inertia summing below 2^30
  (iworld.c takes e_I from the largest row sum), u = invI r >> 29 is below 2^30, unsaturated: at most
  (2^30 - 1)(2^29 - 1), rounded, is 2^30 - 3 (Kissat on it: graveyard `research/2026-12-02-m12-2c-lever-row`). The
  host keeps the dot's bound: e_L puts the lever mass under 2^(7 + e_L) inverse masses and the inverse mass under
  2^(23 - e_L) at e_K, so a lever mass stays below 2^30 at e_K with a factor 2 to spare for anchors past the vertices
  (the margin). The bound on the doubles' side (§2) is argued.
- **Eva, not used:** CBMC on the helpers and rows, UBSan on real runs and saturating narrows cover it more cheaply.
  Reopened if UBSan finds an overflow in a kernel twice.
- **Against the toy, once:** the helpers on its battery and the narrowphase on its 10,000-pair corpus, read from the
  toy's own files in a one-off check; no corpus enters the repo. Step 1 (rerun at 3e468ae): the 21 helpers in the
  core other than posDelta equal the toy's on its battery word for word and saturation for saturation (186,472
  vectors). posDelta differs on 7 of its 4,096, all at the +-128 m saturation edge: CBMC found the toy's form not
  antisymmetric there (a difference just inside -128 m saturated while its negation did not), and the core now
  saturates the rounded value (lpkSat32), 8 saturations to the toy's 15.

### 9. The catalogue and the ladder on the integer core

**One switch:** `--physics integer` (and `--lag 1`) for `lpf_test`, `lpf_bench`, the sandbox and `coop.py`. CI runs
`lpf_test` on both backends on every leg from step 5.

**"Passes with tolerances"** is the catalogue's own rule: each outcome and determinism test passes as written at lag 0,
or, where it fails while its words hold, its tolerance is re-judged in the entry after the perturbed-neighbours check,
never quietly in the test. Mechanism tests that pin Box3D's internals get integer counterparts. Rows expected to move:
settling and rest (F23, sleep timing), S15 (the ghost edge fixed), the tyre and servo rows, S4 and S5 (S5 re-run from
its 108 perturbed runs), and every determinism row. The lead decides re-judgements; the owner hears of changed words.

**The ladder:** `bench/hashes.json` keeps Box3D's 28 hashes and gains the integer backend's; `check.py --full` runs
both from step 5. **`moon` at 2^14 (R13):** a new scene and rung, the town block under 16,384 sleeping bodies (90%
balls of 5-10 cm, 10% hulls instanced from a few hundred exact cells), breached at tick 60, 600 ticks on the integer
backend. It is timed on the emulated legs (box64, prism) before it becomes a CI must; if a leg cannot run it within
its job's budget, that leg runs 120 ticks and the native legs the 600. 2^20 is timed on the twin on spark2 (under 1 s
a tick at 8 workers is a target, not a gate), with the host records visited on an all-asleep tick counted.

### 10. Performance (R9)

**Box3D now** (§11): physics is 56-83% of the step at one worker on the Spark; inside Box3D the solver takes 47-61%
on the big rungs, narrowphase 29-39%, pairs 8-15%.

**The gap.** E11's V4 twin costs 1.87 times its own float twin at one Grace thread (m11-gpu-lab.md "Costs"); Box3D's
solver is 4-wide SIMD, so a scalar integer solve is about 4-5 times Box3D's, the integer SAT about 1.2-1.5 times:
about 3 times overall. And per-tick Jones-Plassmann is CPU work Box3D does not do (it colours incrementally): rows x
rounds x degree, about 3,000 x 3 x 10 checks on town, measured in 2b at 0.17-0.60 ms at the worst tick of town,
siege and the overpass (the overpass the high end; §11), its remainder at most 111 rows. What could close 3 to 2.5,
none of it shown yet:
- vectorised rows: SoA blocks of four bodies and rows from the first commit, compiler-vectorised. The rounding costs
  more there: AVX2 has no 64-bit arithmetic right shift and `vpmuldq` gives four 64-bit products a 256-bit register,
  so a rounded product is about six operations against three scalar; NEON's `vrshr` rounds half up, so half away is
  written out (abs, add, shift, sign). Priced in 2a on one row kernel;
- fewer row passes: a hub's deferred rows apply to it once a colour, not once a row;
- a hub's shares summed per hub in one common format, its inverse mass and inertia applied once a colour rather than
  floored per row: set aside in 2b (it departs from §5's per-row terms), untested; it would save the per-row share
  products, about 3% of the deck's samples at one worker;
- 2b's costs at one worker, as shares of the deck's samples (§11). Each is a step-8 item:
  - the row-end share recompute, 10% of the deck. The in-loop sum costs inlining: gcc stops inlining the row helpers,
    and forcing it slows the head (deck 11.70 -> 12.16 s, slab 9.07 -> 9.52);
  - colouring, 2.7%: 0.17 to 0.60 ms a tick at the worst ticks of town, siege and the overpass;
  - the split masses in prepare, 1.5%;
  - the row kernels' copy loads, 2.5%;
  - the gathers, 0.6%;
- 2c's costs (§11, pile200 at one worker), each a step-8 item:
  - the row kernels' cost a contact point (prepare, solve, push): the port's manifolds keep Box3D's four points where
    b0ce9d6's box clip kept fewer (164,747 -> 295,645 points over 300 ticks, +79%, rows 80,110 -> 77,736; samples
    push 1,265 -> 1,951, prepare 2,817 -> 3,406, solve 1,769 -> 2,074, the narrowphase 1,505 -> 1,244). Step 8 may
    cut what a point costs, never how many there are: the manifolds stay Box3D's, which the corpus gate compares. So
    b0ce9d6's 5.9 times Box3D understated the core and 6.85 is the like-for-like figure;
  - the full culls on boxes: at most 3.7% (`lpkSat` itself 1.7%, `lpkFaceAxis` 0.9%);
- deferral at 0.84 us a row, priced at one worker: the overpass's 2.38 ms at tick 64. Candidate remedies: a parallel
  gather across workers; a vectorised gather;
- Box3D's narrowphase savings kept, and reads at the seam from a float snapshot written once per moved body.
Intrinsics come only if the compiler-vectorised rows miss the gate (step 8).

**The vectorised rounding, priced (2a, on a probe, not on the core).** The rounded product (`lpkMul`: 64-bit product,
half away from zero, saturated and counted) on 16,384 lanes at shift 30, SoA, compiler-vectorised against the core's
scalar `lpkMul` with the vectoriser off. The outputs are the same over the battery's `lpkMul` inputs at every shift
0-62, saturation counts included. Then the normal row of `lpkSolveContacts` (verbatim: separation, rigid impulse,
both bodies' updates) on `check/icrows.h`'s rows (4,096 bodies, 16 colours, 4 passes), scalar and as a loop over four
manifolds of a colour left to the vectoriser. Best and median of 3, the Spark under the timing lock, potato-pc by
`remote.py run`:

| ns | Spark, NEON (gcc 13.3 -O3) | potato-pc i5-4670, AVX2 (clang-cl 18 /O2 /arch:AVX2) |
|---|---|---|
| rounded product, scalar | 0.568 / 0.569 | 1.121 / 1.125 |
| rounded product, vectorised | 0.410 / 0.410 (2 lanes of 64 bits) | 1.076 / 1.083 (width 8, emulated 64-bit shifts) |
| normal row a manifold, scalar | 110.4 / 111.8 | 549.0 / 565.0 |
| the same, four lanes | not vectorised: 110.4 / 111.3 | not vectorised: 537.6 / 540.2 |

Both compilers vectorise the product loop (gcc: "loop vectorized using 16 byte vectors"; clang: "vectorized loop
(vectorization width: 8, interleaved count: 2)"), but it gains 1.39 times on NEON and 1.04 times on AVX2, where the
64-bit arithmetic shift and the saturation compares are emulated. Neither vectorises the row across manifolds as the
core writes it (gcc: "loop nest containing two or more consecutive inner loops cannot be vectorized"; clang: the
transformation failed). The rows hash the same both ways and on both machines (6fd03186d7f26ba1, 22 saturations).
What it does to the estimate: §10's "about 3 times overall" assumed vectorised rows would recover most of Box3D's
4-wide advantage. On x64 the rounded products, a row's main cost, gain almost nothing from the vectoriser. So the
gate's 1.5 times vectorised is not reachable by compiler vectorisation of the current row form. The measured 4.9 and
5.0 times on the hubs (scalar, serial, §11) stand, and the 2.5 times scalar gate rests on the scalar work (fewer
passes, the manifold copies at 5.9%, step 8's layouts). The row in SoA form, intrinsics, and products narrowed to 32
bits where a format allows are step 8's, not priced. Sources and outputs: the graveyard's
`research/2026-12-01-m12-vector-rounding/`.

**Gates, accounted alike** (Box3D's tyre solve and servo driving counted with its physics): town, the overpass and siege
at 1 and 4 workers, the integer backend within 2.5 times Box3D scalar and 1.5 vectorised (potato-pc's AVX2, the Spark's
NEON). Breadth is held at that gate, not a looser one: 2a's slice is timed against Box3D on the same scenes, and over
2.5 times the lead hears, with the profile, before 2b.

**Potato siege's worst tick** (28.0 ms at 4 workers, perf-log.md:157) **moves** to time dilation and milestone 13,
stated: the twin is slower than Box3D by design, so 12 cannot shrink it on the CPU; 12 gives them the fidelity ladder
as tick inputs (n, C, R by counted load).

**The default at the end:** Box3D, unless the integer core meets the floor machine (siege's p95 step within 16.7 ms at
four workers on potato-pc). Box3D's siege p95 there is 16.64 ms with physics about 44% of it, so the core at 1.5
times would be near 20 ms: not expected. If the twin misses 2.5 times at the end, the owner hears (the rulings' one
owner question).

### 11. Measurements

**Colouring** (2026-12-01, bc51b56, the Spark, gcc-release; raw, the probe's patch and source in the graveyard's
research/2026-12-02-m12-probes: `raw/<rung>.txt` a line a tick, `m12probe.patch`, `m12probe.inc`; the ladder in
`timing2.txt`). An uncommitted probe in the bench colours Box3D's awake touching contacts every
tick, 600 ticks a rung, one worker. "Past 16": rows whose first-fit colour is 16 or more.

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

Lumber, ruins, yard, mech and cuts: at most 239 contacts, degree 39. The overpass's 2,837 is the fallen deck. With hub
rows deferred past 16 rows at a ratio of 100, then Jones-Plassmann with C = 16:

| rung | rows deferred | left after 16 / 24 / 32 rounds | coloured past 16 | worst tick, upper bound (R = 24) |
|---|---|---|---|---|
| walls | 1.62% | 1.12 / 0.17 / 0.00% | 0.43% | 5.0% |
| town | 1.34% | 1.95 / 0.19 / 0.02% | 0.49% | 7.1% |
| tower | 5.59% | 6.28 / 1.34 / 0.13% | 1.95% | 16.3% |
| keep | 0.27% | 4.31 / 1.81 / 0.90% | 1.05% | 10.8% |
| barrage | 0.70% | 6.03 / 2.56 / 1.37% | 1.94% | 13.0% |
| siege | 0 | 2.36 / 0.40 / 0.02% | 0.31% | 3.3% |
| overpass | 45.25% | 3.07 / 0.19 / 0.00% | 0.14% | 6.2% |

The other rungs: at most 0.8% a tick. Mass ratios per dynamic pair reach 1.0e8 (overpass), 1.8e5 (barrage), 1.4e5
(tower). The share of their contact impulse that heavy bodies take from partners under 1/100 of their mass, which a
one-way cut would drop: overpass 91%, walls 59%, yard 32%, others 0-3%; for 40-200 kg bodies at most 0.31% (track).

**Units** (2026-12-02, the same place, `units/`). Every 5 ticks of
the ladder at one worker: units.c's units; the same joined with islands over Box3D's rows (touching contacts, which
include its speculative points, between two non-static bodies); and joined instead with islands over broadphase pairs
(AABBs grown by 2 cm and a tick's travel). Largest unit (max over the run) / body-weighted mean size (average):

| rung | units.c | with row islands | with broadphase islands |
|---|---|---|---|
| walls | 93 / 5.7 | 93 / 5.7 | 706 / 86.8 |
| town | 241 / 15.0 | 241 / 15.0 | 555 / 101.5 |
| pile | 384 / 116.4 | 384 / 116.4 | 849 / 469.5 |
| tower | 259 / 37.6 | 259 / 37.6 | 929 / 242.6 |
| keep | 476 / 176.2 | 476 / 176.2 | 687 / 329.9 |
| barrage | 140 / 12.5 | 140 / 12.5 | 841 / 150.4 |
| siege | 1,090 / 420.4 | 1,090 / 420.4 | 1,576 / 1,154.1 |
| track | 42 / 1.7 | 42 / 1.7 | 195 / 24.2 |
| overpass | 961 / 43.0 | 961 / 43.0 | 2,594 / 487.7 |

Lumber, ruins, yard, mech and cuts the same way (row islands equal units.c's). The avatar's unit (vehicle 0 or rig 0):
track 32, mech 19, overpass 417 in units.c's and with row islands; 138, 21 and 2,594 with broadphase islands. So the
bubble's numbers (debris-at-scale.md §1) stand under row islands.

**The ladder** at 1 / 4 workers, best of 3, ms a step, physics in brackets (all hashes `same`; the machine ran 30-100%
slower than spark-d683's stored baseline that day, so only shares are used above):

| rung | 1 worker | 4 workers | rung | 1 worker | 4 workers |
|---|---|---|---|---|---|
| walls | 1.03 (0.80) | 0.76 (0.51) | keep | 3.72 (2.13) | 2.78 (1.20) |
| town | 3.02 (2.00) | 1.91 (0.97) | barrage | 7.09 (3.98) | 4.43 (2.07) |
| pile | 1.31 (1.08) | 0.89 (0.69) | siege | 9.63 (6.16) | 6.20 (2.73) |
| tower | 1.40 (1.16) | 0.88 (0.64) | track | 0.28 (0.22) | 0.24 (0.17) |
| overpass | 2.62 (2.03) | 1.87 (1.30) | others | under 0.2 | |

**The hubs timed (2a, serial, scalar, unoptimised).** `tools/timed.py`, one thread, the step loop only, best of 3:
the deck 9.8 s on the core against 2.0 on Box3D (4.9 times; 16.3 against 3.3 ms a tick), the slab 7.5 against 1.5 s
(5.0 times). §10's estimate put a scalar integer solve at 4 to 5 times Box3D's 4-wide one; these scenes are solver
bound. The core's profile on the deck, self time: `lpkPrepareContacts` 21.8%, `lpkSolveContacts` 18.5%,
`lpkPushContacts` 15.2%, `lpkWarmStart` 6.7%, `memcpy` 5.9% (each row kernel copies its manifold in and out, the
subset's form: no pointers), then `lpkMulSym` 5.6%, `FindPairs` 3.8%; the narrowphase 2.1%. Not the 2a timing item.
At 2a's close (aae8d0e: two restitution passes, Box3D's fast-pair margins, the compaction) against 8d96456,
interleaved 3 + 3 at load below 2.5: the deck 9.92 s against 9.85 on the mean (+0.7%), the slab 7.62 against 7.57
(+0.7%); best to best +2.1% and +1.9%, within the +5% the lead set.

**2b timed** (wall time of the step loop, `tools/timed.py`, best of 3, pile200 seed 1 over 300 ticks, the deck and
the slab over 600; serial is 53d386a; profiles pinned to core 5, the cluster `timed.py` uses, PMU armv8_pmuv3_1):

| s | serial, 1 worker | 2b, 1 worker | 2b, 8 workers | Box3D, 1 worker | Box3D, 8 workers |
|---|---|---|---|---|---|
| the deck | 9.950 | 11.939 (+20.0%) | 5.500 | 2.050 | 1.440 |
| the slab | 7.487 | 8.871 (+18.5%) | 4.028 | 1.562 | 1.180 |
| pile200 | 0.330 | 0.317 (-4%) | 0.240 | 0.053 | 0.053 |

At 8 workers 2b is 3.8 (deck), 3.4 (slab) and 4.5 (pile200) times Box3D at 8; at 1 worker the deck is 5.8 times
(serial 4.85). The deck's extra 19.8% of samples: deferred rows' shares (each row's impulses recomputed at its end,
the manifold copied) 13.8%, the split masses in prepare 1.6%, the row kernels' copy loads 1.3%, colouring 2.1% (about
0.33 ms a tick for 5,612 rows), the gathers 0.5%, the remainder none. Two plain costs were removed before these
numbers: manifolds passed by value to the gather (13.35 s) and a pool dispatch per colour per kernel even when empty
(pile200 at 8 workers 1.39 s); a kernel over fewer than 256 indices now runs on the caller.

**After items 2 and 3**, each against the commit before it in one script under the same lock. Item 2 (the gather's
lever read from the stored row, bit-identical): at 1 worker the deck 11.956 -> 11.826 s, the slab 9.109 -> 8.976
(-1.1%, -1.5%). Rerun beside item 3 the same binary gave 11.520 and 8.966, so a run moves by up to 2.7%. Against
serial 53d386a (9.993 and 7.650 in the first script) that is +15 to +18% on the deck and +17% on the slab: still over
the +10% bar. Item 3 (the copied sides' impulses summed inside the row loops) is bit-identical on these scenes: the
deck, slab, pile200 and iscene hashes are unchanged, because the shares round to the same hub velocities. It is
slower: deck 11.520 -> 11.937 (+3.6%), slab 8.966 -> 9.111 (+1.6%), pile200 0.312 -> 0.324 (+3.8%, with no copied
row). The larger row kernels stop gcc inlining `lpkMulSym`, `lpkAddSat3` and `lpkInvRotate`. Forcing those three
inline (`always_inline`, C only), one interleaved script, 1 worker: the head (c7b4dfa and the clamp) went from 11.698
to 12.156 s on the deck, 9.069 to 9.523 on the slab and 0.321 to 0.323 on pile200. Item 3 with it ran 11.991, 9.395
and 0.331 against c7b4dfa's 11.809, 8.960 and 0.317 (+1.5%, +4.9%, +4.4%), every hash the same; clang-release
(once each, a record) is unmoved by the inline (12.056 -> 12.028, 9.321 -> 9.323, 0.287 -> 0.287) and item 3 adds
0.1-0.7%. Both are dropped (the graveyard's `research/2026-12-02-m12-2b-item3`). After item 2, at 8 workers: the deck
5.1-5.7 s, the slab 3.8-4.3 s, pile200 0.24-0.25 s, which is 3.6-4.0, 3.2-3.6 and 4.6-4.7 times Box3D at 8. At 1
worker the deck is 5.6-5.8 times Box3D (serial 4.85).

**2b's cost** on the deck at 1 worker, samples at 4 kHz pinned to core 5, serial 53d386a against c7b4dfa:

| part | samples | of serial's 39,741 |
|---|---|---|
| the row-end share recompute (`lpkImpulseOf`, `lpkFinish`, its copies, less warm start's own) | +3,985 | 10.0% |
| colouring (Jones-Plassmann, the rows' items and their sort, the step's bookkeeping) | +1,058 | 2.7% |
| the push and relax kernels (copied bodies' loads) | +976 | 2.5% |
| the split masses in prepare | +600 | 1.5% |
| the gathers | +257 | 0.6% |
| the remainder | 0 | 0 |
| in all (46,767) | +7,026 | 17.7% |

The lead waived the +10% bar at 1 worker for 2b, once: item 2 removed the plain waste bit-identically; what remains
is the design's own price, paid on the hubs only (pile200, without hubs, is 4% faster than serial); 2b is for the
parallel solve (the deck at 8 workers is 3.6-4.0 times Box3D, against serial's 4.85 at 1); and the 2.5 times gate is
judged at step 8. Each cost is on §10's step-8 list.

**The recount (2b).** This reruns the planning probe at ee6cec0 with the core's rule (the graveyard's
`research/2026-12-02-m12-probes`, `recount-2b/`):
- The rows are Box3D's awake touching contacts. The core cannot run hulls until 2c, so it cannot count its own.
- A row is deferred when its heavier body has more than 16 rows and 100 times the other's mass.
- Then Jones-Plassmann first fit with C = 16. The remainder is what 24 rounds leave or colour past 16.
- Each rung runs 600 ticks at 1 worker under `tools/timed.py`, with the colouring timed every tick. The probe runs every
  round to the end, but the core stops at 24, so the time is an upper bound.
- **Deferral is priced, not measured:** 0.84 us a deferred row, the deck's (12.1% of its 19.5 ms tick for 2,801
  rows). It stays priced, and 2b's recount on Box3D's rows stays the planning figure, until step 5's close measures
  the overpass on the core's own contacts (§13 [e]): the fallen deck is one body of 408 pieces whose pairs Box3D
  filters, neither of which the core has before step 5. 2d's bridged run is void
  (`research/2026-12-02-m12-2d-overpass`).

| rung | rows p50 / max | colours | rounds p50 (24 cap) / to finish max | remainder p50 / max |
|---|---|---|---|---|
| town | 1,738 / 2,966 | 16 | 23 / 47 | 4 / 100 |
| siege | 3,258 / 4,080 | 16 | 24 / 48 | 10 / 83 |
| overpass | 865 / 5,247 | 16 | 16 / 38 | 0 / 111 |

| rung | hubs max | deferred max | per hub a colour max | colouring ms p50 / max | deferral ms max (priced) |
|---|---|---|---|---|---|
| town | 6 | 71 | 23 | 0.108 / 0.168 | 0.06 |
| siege | 1 | 4 | 2 | 0.224 / 0.328 | 0.003 |
| overpass | 5 | 2,837 | 517 | 0.063 / 0.596 | 2.38 |

**Worst ticks.** Town's worst tick costs 0.20 ms (colouring and deferral together), siege's 0.33 ms.

The overpass's worst is tick 64: 2.95 ms, of which colouring is 0.56 (measured) and deferral 2.38 (priced). That tick
has 5,202 rows, and 2,837 of them are deferred on one hub, at most 507 in one colour. The cap is 4,096 a hub a colour.

The overpass is over 1 ms on 57 ticks, 42 to 98, while the fallen deck lies on its rubble. That is a transient of the
fall, not a steady state.

**Against Box3D.** Box3D's own step over those ticks has a median of 10.2 ms and a worst of 14.2 ms, and 13.8 ms on
tick 64 itself. A timed rerun gives 9.0, 13.2 and 12.5. So the core's added cost at tick 64 is 0.21 to 0.24 times
Box3D's step on that tick.

**At 8 workers (an estimate).** The deck's own kernels were timed at 1 and 8 workers (`recount-2b/k1.txt`, `k8.txt`):
- Colouring is serial on the host: 94.7 against 94.4 ms a run, so it does not scale.
- The row passes, which hold the deferred rows' share recompute, scale 1.79 times (6,455 to 3,616 ms).
- The gathers slow from 64 to 136 ms, too few hubs to split.

Scaled the same way, tick 64 would cost 0.56 + 2.38 / 1.79, about 1.9 ms, at 8 workers.

**Against §10's guess.** §10 guessed 0.1-0.3 ms for colouring. Measured, it is 0.17-0.60 ms at the worst tick, and the
overpass is the high end. The remainder peaks at 111 rows.

**2c step 1 timed** (the hull port; wall time of the step loop, `tools/timed.py`, best of 3, the deck and the slab
600 ticks, pile200 seed 1 300 ticks; b0ce9d6 against the port, in one script under the same lock):

| scene | core 1 worker, b0ce9d6 -> port | Box3D 1 worker | ratio | core 8 workers, b0ce9d6 -> port | Box3D 8 |
|---|---|---|---|---|---|
| deck | 11.643 -> 11.733 s (+0.8%) | 2.077 s | 5.65 | 5.113 -> 4.944 s | 2.053 s |
| slab | 8.899 -> 8.917 s (+0.2%) | 1.577 s | 5.65 | 3.788 -> 3.793 s | 1.564 s |
| pile200 | 0.317 -> 0.370 s (+16.7%) | 0.054 s | 6.85 | 0.247 -> 0.286 s | 0.055 s |

The repeat at 1 worker: deck 11.797 -> 11.753, slab 8.962 -> 8.944, pile200 0.322 -> 0.373. Pile200's rise is boxes
taking the full hull path, as the port means them to. The narrowphase itself got cheaper: pinned perf samples of
pile200 alone (core 5, 10 runs), b0ce9d6's box clip (`lpkBoxBox`, `lpkFaceClip`, `lpkCollide`) 1,505, the port's
1,244. The rise is in the row kernels (push 1,265 -> 1,951, prepare 2,817 -> 3,406, solve 1,769 -> 2,074): over the
300 ticks the rows are about the same (80,110 -> 77,736), the points 164,747 -> 295,645, Box3D's reduce keeping four
where the box clip kept fewer. Shares of the port's pile200 step: `lpkCollide` with what it calls 14.7%, `lpkSat` 3.7%
(the edge query inside it, under §13's 10%), the face contact and clip 3.4%, the recycle test 3.0%. The hull limits'
per-call buffers (128 faces, 256 half-edges, 64 clip points) are not worth an item: sized for boxes in a probe, the
hashes are the same and pile200 is about 0.5% faster (0.364 / 0.368 s against 0.366 / 0.369).

The work behind the ratio (pile200 seed 1, 300 ticks; probes in the graveyard's `research/2026-12-02-m12-2c-corpus`):

| pile200, 300 ticks | touching contacts | points | points a contact | awake bodies at ticks 25, ..., 225 / 250-300 |
|---|---|---|---|---|
| Box3D | 99,748 | 380,606 | 3.82 | 197 ... 190 / 190 |
| core | 77,736 | 295,645 | 3.80 | 197 ... 193 / 0 |

The manifolds are Box3D's: either engine's pile at ticks 100, 200 and 299, put into a fresh world of each and stepped
once, gives the same contacts and points in both, all six poses exactly (Box3D's tick 299: 456 and 1,759). The totals
differ because the piles develop differently (to tick 225 the core counts 271,005 points to Box3D's 247,955) and
because the core's whole pile sleeps at about tick 226 while Box3D has 190 bodies awake at tick 300. So the wall-clock
6.85 flatters the core: per touching point it is about 8.8 times Box3D at one worker (6.85 / 0.777). Both figures go
to the owner at step 8; the 7.5 tripwire is on wall-clock time. The early whole-pile sleep is a difference from Box3D,
recorded, not gated, and a caution for any per-tick comparison on pile200 past tick 225.

### 12. Scope moves and cuts (R11, the accepted cuts)

Moved out of 12, each with its reason:
- **Colour-free ball rows** (the moon's ask) to 13: on the twin a ball row is coloured like any other at no extra
  cost; colour-free rows save GPU dispatches, which only milestone 13 can measure. One canonical contact a pair across
  classes, swept promotion and the wake inside the substep stay in 12 (§4).
- **The bond over a bent contact** to the stress model's work, unscheduled: it is a stress question, not the core's.
- **The world-wide budgets as tick inputs** to 15, where the bubble first steps a unit with them. So gate 6's isolated
  step is physics-only. What reads them today, and so couples units unseen: fracture jobs per step (impact.c), the
  stress share (stress.c), debris ranks and freezes (debris.c), the finer splits' moving count (step.c:205-208), and
  the free lists (world.c's slot reuse).
- **The ring of images** to 15 (§6): the out-of-sight pause works without it, so the pause stays in 12.

Cut: GJK distance (phys_extra stays on Box3D for tests and the weld census); the "event only" class mode; the toy
corpus in the repo (a one-off check instead); AVX2 and NEON intrinsics unless the compiler-vectorised rows miss the
gate; and the toy's work reused as a direction (its battery vectors and corpus reader, one GJK support and simplex
shared by casts, sweeps and sphere features: 500-1,000 lines saved). Not built here either: the Vulkan runtime, fused
colouring, the device-side hash and anonymous rubble (13); the snapshot to bytes (14); the bubble and repair over the
wire (15, 16); breaking inside the step, merging bodies that move together, an analytic ground, AVBD.

### 13. Steps (R7)

Each step is a set of commits, each leaving `python3 tools/check.py --full` green with Box3D's 28 hashes unchanged.
Lines: core + tests (callers where marked). Days: agent-days, re-estimated after 2a from its timings.

| step | work | lines | days |
|---|---|---|---|
| 1 | shim, helpers, battery, compiler checks, CBMC; one contact row by Slang on the 780 Ti and twin | 1,100 + 500 | 6 |
| N | the seam's neutral half on Box3D: keys, cast skip lists, the class table (beside 1-2) | 600 | 5 |
| 2a | spheres and boxes on static ground; serial solve, push, CCD, sleep, hash; experiments | 2,600 + 1,200 | 14 |
| 2b | Jones-Plassmann, deferral, remainder; the recount; the hub tests again | 900 + 500 | 7 |
| 2c | SAT cache, cull, recycling, clipping, ghost edges, sweeps, compounds; closed on boxes [a] | 2,000 + 600 | 10 |
| 2d | hull bodies: hulls from given faces, polyhedron mass; 2c's hull gates on real hulls [c] | 300 + 250 | 6 |
| 2e | seams on hull pieces: a seam's coplanar statics' manifolds merged, reduced to four [d] | 115 + 10; 132 + 19 | 2 |
| 3 | joints (weld, hinge with servo, ball, rope), joint loads, the wheel row, gyroscopic [b] | 1,800 + 750 | 9 |
| 3a | helpers (3x3 inverse and solve, hinge angle, vector clamp), the gyroscopic term [b] | 205 + 165 | |
| 3b | joints: kernels, weld, rope, ball, hinge with servo, loads, host API, dispatch, twin [b] | 1,130 + 495 | |
| 3c | the wheel row, its bars sent to the lead before any code [b] | 250 + 90 | |
| 4 | queries: ray, rounded shape cast, overlap [f] | 515 + 60 | 5 |
| 5 | the dispatch table; commands, reads after writes, overlay, lag setting, hash, switches [e] | 1,000 + 1,500 | 14 |
| 6 | islands and units, sets with held boundaries, images, per-unit rates and catch-up | 800 + 500 | 8 |
| 7 | the catalogue at lag 0, the lag-1 list, S15, `moon` 2^14 timed and in CI, the integer ladder | 500 + tuning | 14 |
| 8 | (M12.1) profile, layouts, manifold copies (5.9%), intrinsics if needed; siege at 1, 4 workers | 300-700 | 8 |
| 9 | close: docs, perf-log, the simplicity review | docs | 4 |

Lines: the owner's ruling, 2026-12-03: every line cap and stop is report-only to M12's close (raw counts still
reported); the cut follows the milestone. The lab cap (families.c, 720) and `--full` at 210 s stay.
Milestones, the owner, 2026-12-03: M12 closes at steps 5-7 and 9, with what is unmet named. Step 8 (the twin at 2.5
times, the tyre cast and the ray at 3 times Box3D, the cost tripwires), ghosts at scale, lag 1 and the overpass recount
move to M12.1, a performance milestone where redesigns are allowed; after M12, development pauses for the owner's cut.
Row 8 stayed in M12 and is met (efb79ec, 4f25659); the core's reaction on a moving ground (the rear tyre's kick, 0.0032
against Box3D's 1.54 m/s) goes to M12.1 as a record, unjudged.

[a] 1,800 until 2c step 3; 2,000 by the lead's ruling, ghost edges having come 40% past their estimate. 2c closed
at the lever bits (1,928 + 590) on boxes and compounds of boxes; what needs a body that is not a box moved to 2d.
[b] Step 3 (the lead's rulings on its estimate: core 1,585 and tests 850 itemised; graveyard 94ee44a's probe). Step 3
is split into three sub-steps, each closing on its own report to the lead.
- *Caps.* Core: 1,800 hard over the step. 3a reports at 205, stop at 240; 3b at 1,130, stop at 1,300; 3c at 250,
  stop at 290. Tests: 750 hard (3a 165, 3b 495, 3c 110: 3a's stop moved from 150 to 154 for the creep gate and to
  165 for the J proof, both taken from 3b's 510). Lab: report at 700, stop at 720. Past a stop the work stops, with
  no trimming to fit. 3c's tests are what 3b leaves (the lead's ruling): 750 - 165 - 3b's final count, 90 if 3b
  lands on 495. In repo each gate's outcome is checked against recorded constants; the per-tick and per-0.25 s
  range tables are the off-repo harness's rows, rerun at each sub-step close and on every hash move.
- *The harness.* Every Box3D gate of the step shares one table-driven harness of 19 runs, in the gauge's pattern: a
  scene builder per row, one measured quantity, one compare against a widened range. The 19 runs are Box3D's base
  and 18 jitters, each 1e-5 along one axis one way: a turn in rad, w in rad/s or a move in m.
  - It is off-repo, as the gauge and the 40-seed rock pile are: the graveyard's
    `research/2026-12-03-m12-step3-harness` (`h3.c`). It runs at each sub-step's close and whenever a hash of a scene
    it covers moves; its output is committed beside it.
  - The repo checks the core alone against the ranges it recorded: constants in `lpf_test`, each citing its
    graveyard commit, with Box3D never run in the tests (3a: `TestIworldGyro`).
- *Commits.* The helpers come in their own commit, the battery's only move (its new hash recorded); the gyroscopic
  term in its own; the joints in hash-neutral commits.
- *Tripwires, each commit.* `--full` at most 5 s slower per sub-step, pile200's or the deck's time at most 10%
  slower, a hull at most 7.5 times Box3D's; any of them goes to the lead.

*3a, the gyroscopic term:* Box3D's `b3IntegrateVelocities` (solver.c:104-140: one Newton iteration,
`B3_GYROSCOPIC_ITERATIONS`), which the core lacks (§14). It goes first, so that the joints are judged against Box3D
with the same integrator.
- *Form.* It is applied as a delta in the world frame, never by turning w into the body's frame and back, so a body
  whose term is zero keeps its w bit for bit (stack10's cubes). A zero determinant applies no correction, as Box3D's
  `b3Solve3` does. The 3x3 solve is proved free of UB on any input by CBMC, and `kernels.lock` is updated.
- *Gates.*
  - The free L, spun (3, 1, 5) rad/s for 2 s without gravity: within Box3D's 19-run range widened by 0.02 rad/s per
    component (the gauge's tie bar). Box3D ends at (2.2550, 2.6556, 4.7190), the 19 within 1.31e-4.
  - A slab (halves 0.5, 0.05, 0.25 m) spun (0.01, 0.01, 5) rad/s near its intermediate axis for 6 s: the core must
    flip as often as Box3D in the window, the first flip within Box3D's 19-run range plus or minus 3 ticks. Box3D
    flips at 109 in all 19, then at 322-344. The 3-tick slack is the lead's, new at this step.
  - *The slab's bar was changed after a failure.*
    - The original bar held every flip within Box3D's 19-run range ±3, so the second flip had to come by tick 347.
      The core's came at 357 and failed it (graveyard 6fd75d6), though the core was nearer the exact flip than
      Box3D: RK4 on Euler's equations flips at 363.2.
    - The second flip follows a pass near the unstable axis, where its tick depends on rounding. Box3D's scheme
      run in doubles (probe X: the same Newton step and rotation integration, 2ffa23a) flips at 363-364 on all 19
      jitters, and the same port in floats at 321-361. Box3D's 19 runs therefore contain neither the exact flip nor
      its own scheme's: the early flip is float rounding.
    - The new bar, fixed before X's numbers were seen: each later flip within E = [min R - 3, max R + 3], R being
      Box3D's 19 ticks and the doubles port's 19 together; here E = [319, 367].
    - In repo the core's base run is judged against E; the harness judges the median of the core's 19. The core
      gives 357, and 341-386 over its 19, with a median of 357.
    - The harness and its outputs: graveyard `research/2026-12-03-m12-step3-harness` (`h3.c`, `slabd.c`: the
      doubles port; `slabe.c`: the RK4 reference).
  - The L dropped spinning from 7 tilts: judged only where all 19 Box3D runs rest on one face (tilts 0.300, 1.449,
    1.832, 2.215, 2.598). The core rests on it at all five, on all 19 jitters.
  - A needle at the worst inertia ratio fracture makes, spun about a skew axis for 2 s: no saturation, no UB, and
    kinetic energy at most 1% above its start. Box3D's run is recorded beside it.
- *Hashes at its commit.* Only iscene's second, third and fourth values may move. iscene's first, the battery, the
  rows, the 187,310 saturations and the 28 bench hashes may not; anything else stops it. It must equal itself at 1
  and 8 workers.
- *After its commit.* The off-repo set reruns, each judged at its bar, not by identity; any failure stops it, with
  no tuning:
  - the rock pile's 40 seeds: Mann-Whitney U at least 971, or past 1.5 times the worst, stops it;
  - the gauge's 267 rows, the chips 0 of 16, settled at most 5.9986, box on box (the pit: B40, below);
  - the seam (2e's (a)-(f), hop at most 0.2), the deck and the slab at §5's bars;
  - the rock T 19 of 19 (tilt -0.5 recorded only: its row 7).
  The lab reruns too (integrate velocities changes): bit-equal on the 780 Ti, the GB10 and llvmpipe.
- *The pit's bar was changed after a failure.* pile200's pit at most Box3D's worst of 8 (3.0326 cm, 2c's) failed on
  the gyro at 3.9398 (seed 1); probe H had put that seed at 3.6694 with no gyro, and the boxes' random halves make
  the term real physics that Box3D runs too. A worst of 8 is the ill-posed bar withdrawn for the rocks, so the boxes
  take the rocks' rule, B40, off-repo (graveyard 571189a), rerun at each sub-step's close and whenever a pile hash
  moves: seeds 1-40, Box3D as shipped against the core, one-sided Mann-Whitney U below 971 (core deeper) and the
  core's worst at most 1.5 times Box3D's, on four measures. In repo the pit is printed only.

  | measure, cm | U | core median, worst | Box3D median, worst | no gyro (75423de) median, worst |
  |---|---|---|---|---|
  | pit, over the run | 797 | 1.8670, 3.9398 | 1.8270, 3.0533 | 1.8599, 2.9579 |
  | box on box, over the run | 1 | 10.0386, 14.5565 | 18.4286, 23.3583 | 10.3704, 21.9868 |
  | pit, settled | 555 | 0.2418, 0.8259 | 0.2879, 3.0533 | 0.2169, 1.2677 |
  | box on box, settled | 597 | 2.9424, 6.7176 | 3.2435, 5.9986 | 3.1299, 5.8248 |

- *The creep gate counts pairs at rest.* With J fixed (below) seed 3 crept +0.2731 cm, past the 1 mm bar. Diagnosis
  C (571189a): one late event, box 157 tumbling until tick 205 and landing, then still; Box3D shows the same on seed
  38; no rounding bias in the term's delta on bodies at rest (its rounding's signed sum within 0.007 of its absolute
  sum per axis). Over 40 seeds the creep passed 1 mm on 1 seed (pit) and 1 (box on box) for the core, 0 and 4 for
  Box3D. Now a pair counts in either window only while both its bodies have been at rest since tick 150 (|v| + |w| r
  under 5 cm/s, r the half diagonal; statics always), some must touch at the end, and the bar and windows stand. On
  seeds 1-40 no seed passes 1 mm on 94ae9f4, the candidate or Box3D (the fewest pairs at rest: 2, Box3D's seed 17).
- *J's format, and the step rate.* J was built in Q2.29, which holds to about 960 rad/s, with plain adds: gcc-asan
  found the overflow on TestCcdCore's fast balls. It is now `lpkGyroColumn`'s, in Q5.26 with saturating adds, and
  CBMC proves that nothing saturates for any w, h in (0, 1/240 s] and off-diagonals within 2^29 + 64. That premise
  is measured on every body the core's tests, the iscenes and pile200's 40 seeds make (graveyard 35c29f7: at most
  0.566 of half a diagonal). The contract: `lpIw_Create` asserts hz times substeps at least 240; a lower step rate
  needs J scaled by h, and B40 rerun.
- *w's guard (5a2):* a 2 mm ball crushed in TestYardCart's cart spun w past 2^30 in Q11.20 (Box3D's floats: 5,506
  rad/s, sign flipping each substep), and lpkInvRotate overflowed; `lpkGuardW` clamps each axis to 2^29 (512 rad/s)
  first, counted, bit-identical below (`ProveGuardW`: |w|^2 <= 2^60 for any w; `TestIworldGuardW`).

*3b, the joints* (the estimate and the bars, fixed before any 3b code or number; the lead's GO at 3a's close).
Box3D's weld, revolute, spherical and distance joints (weld_joint.c, revolute_joint.c, spherical_joint.c,
distance_joint.c; joint.c's prepare, softness and dispatch), only what phys.h:230-272 and link.c use: no springs but
the weld's, no twist limit, no prismatic, motor or wheel joint. Row 4 deviates from Box3D only where named.
- *Core, itemised (report at 1,130, stop at 1,300):*

  | item | lines |
  |---|---|
  | records and buffers: the def as data, carried impulses, keys, the softness (hertz to a quarter of 1/h) | 70 |
  | shared prepare: frames and anchors to the world, the null body (static, asleep), impulses rescaled | 120 |
  | weld: the point block (lpkSolve3) and the angular block (lpkInvSym3), rigid or soft (hertz, damping) | 130 |
  | hinge: the point block, the 2x2 axis block, the angle (lpkTwist), speculative soft limits, motor with a cap | 220 |
  | the servo in the substep: target, gain, feed-forward, top speed, jam, as link.c's lpDriveMotors | 40 |
  | ball: the point block, the cone limit (speculative), the 3D motor capped by length (lpkClampLen3) | 160 |
  | rope: the upper length limit (speculative), slack pushes nothing (Box3D's distance with hertz 0) | 70 |
  | loads and reads: force and torque on B, motor torques, the hinge angle, the impulses for the hash | 40 |
  | host: create, destroy, wake, setters; joints in islands, sleep and the colouring (joints first); the three | 220 |
  | families dispatched per substep; the hash category (absent when no joint, so jointless hashes keep their bits) | |
  | the limb chain's row scaling, only if it saturates (the lead hears first) | 0 (60) |
  | total | 1,070 (1,130) |

- *Tests, itemised (495; step 3 750 hard with 165 used, core 1,800 hard with 166 used):* the twin's Box3D joints
  (check/ictwin.c) 80; weld 50; hinge and servo 70; ball 45; rope 40; loads 25; the limb chain 60 and its stance 30;
  determinism (1 and 8 workers, a body with 20 welds, a jointless scene bit-identical) 30; CBMC on the new helpers
  (the servo's speed, the cone, the limits' speculative distance) 40; total 470, 25 spare. No battery row.
- *Gates.* Each in-repo row judges the core alone against Box3D's recorded range (constants citing their graveyard
  commit); the 19 runs live in the step 3 harness (`h3.c`), Box3D's base and 18 jitters of 1e-5 as in 3a. Widened
  by the gauge's slack: 0.02 rad, 0.02 rad/s, 1 mm. Every scene 60 Hz, 4 substeps, gravity 10, sleep off, no
  contact between the joined bodies (collideConnected false), 0 saturations required in each.
  1. *Weld, rigid:* a 1 x 0.1 x 0.1 m beam of 1,000 kg/m^3 welded at one end to a static, 2 s: the free end's sag
     and its tilt at 2 s within the 19's range +-1 mm and +-0.02 rad.
  2. *Weld, soft:* the same beam at hertz 2, damping 0.1, released 0.2 rad down: its angle at 0.5, 1, 1.5 and 2 s
     within the 19's range +-0.02 rad, and each zero crossing within the 19's ticks +-3 (3a's slack).
  3. *Hinge, free:* a 0.5 m arm of 2 kg on a horizontal hinge to a static (angle 0 hanging), released at 1 rad: its
     angle each 0.25 s to 2 s within the 19's range +-0.02 rad. *Limited* to +-0.5 rad, started at 0.45 rad with
     3 rad/s toward -0.5: from its first touch of a limit on, the overshoot past it at most 0.01 rad (absolute);
     the anchors' gap at most 1 mm (absolute) every tick.
  4. *Hinge servo:* the same arm, limited to +-1.4 rad, with an lpMotorDef of maxTorque 150 N m, maxSpeed 4 rad/s,
     gain 4 /s (the hexapod's speed and gain), targets 0.4, -0.3 and 0 rad, 3 s each: the angle each 0.25 s within
     the 19's range +-0.02 rad (row 3's form); over each target's last 1 s the error at most 1 mrad every tick (no
     limit cycle); the gap at most 1 mm and limit overshoot at most 0.01 rad every tick. *Stall:* a 50 kg cube
     welded at the arm's end (52 kg hung, the arm's 2 kg included) and the target 1.2 rad, 3 s: the motor torque at
     most the cap + 1% (1.5 N m) every tick from tick 1, and within 1% of the cap from the first peak above the
     balance point on; the swing's centre (the mean of each max and min, from that peak) within 0.02 rad of the
     balance asin( cap / the load's torque at 90 degrees ), from the scene's masses (0.6289; the lead's 0.6435 left
     out the arm); every peak at most the first + 0.005 rad; each extreme's angle within the 19's range +-0.02 rad
     and each turning tick within the 19's ticks +-3 (row 2's form); the gap at most max( 1 mm, the 19's worst +
     0.25 mm ) every tick (4.77 mm in both engines, the 26:1 mass ratio). Before the first peak the motor brakes on
     the upswing in both engines (to -24 N m in Box3D, -25 in the core), the arm outrunning the servo's speed; the
     torque there is judged against the 19 per tick +-1.5 N m by the harness's per-tick arm (below). The lead's
     rulings after the hinge's probe replaced the first bars (1.5 s a target, the arm stopping at the stall), which
     Box3D failed too: gain 4 /s takes about 1.64 s to bring 0.7 rad within 1 mrad (Box3D's speed set once a tick:
     1.41 mrad off at 1.5 s), and a velocity motor held at its cap is a constant torque, so the stalled arm swings
     undamped (0.32 to 0.96 rad in both engines) about its balance point. The per-tick arm: a graveyard patch sets
     the core's servo speed once a tick from the step's starting angle, as Box3D's path does, and the harness judges
     the stall's torque before its first peak against the 19 +-1.5 N m (worst 0.0016 N m; the core as built differs
     by up to 25.5 N m there, the scheme's difference); it runs at each sub-step close and on every hash move, a
     failure a stop.
  5. *Ball chain:* five links of 0.4 x 0.05 x 0.05 m, 1 kg, joined by balls with a 0.5 rad cone, hung from a static
     and released level, 4 s: every tick the cone overshoot at most max( 0.01 rad, the 19's worst + 0.02 rad ) and
     every anchor gap at most max( 1 mm, the 19's worst + 0.25 mm ) (one-sided, the stall gap's form: the absolute
     0.01 rad and 1 mm, which Box3D failed too at 0.146-0.213 rad and 9.6-9.7 mm, replaced by the lead's ruling);
     the last link's centre within the 19's range +-1 mm to 0.5 s (later it is chaotic). The 19 are Box3D's with
     the chain's joints made in the core's priority order (§5's keys: Box3D colours greedily in creation order, the
     core's Jones-Plassmann is the greedy colouring in its priority order, so the two colour alike, both printed);
     the cone and gap must also hold against Box3D's 19 made in index order.
  6. *Rope:* a 1 kg ball on a 2 m rope from a static, dropped 1 m from beside the anchor: the catch tick within the
     19's ticks +-3; the largest stretch past 2 m at most the 19's largest + 1 mm; two bodies on a slack rope pushed
     together: the rope's impulse exactly 0 every tick.
  7. *Loads:* a 5 kg box hanging still for 1 s on each type (weld, hinge, ball, rope): the load on B within 1% of
     its weight (50 N) and within the 19's range +-1%.
  8. *The chaotic one, 40 seeds (the rocks' rule):* the ball chain of 5 dropped from 3 m onto pile200's rubble,
     seeds 1-40, both engines: per measure (the worst anchor gap, the worst cone overshoot) one-sided Mann-Whitney
     U below 971 (core worse) and the core's worst at most 1.5 times Box3D's; off repo, rerun with the set.
  9. *The mech's limbs (gate 3's back clause):* the hexapod's heaviest leg (block, femur, tibia; masses, inertias,
     frames, limits, caps and gains from `lpAddHexapod`, scenes.c:1281) hanging from a static, then through a full
     servo swing of each hinge: 0 saturations, the servo's bars of row 4. *Stance:* the leg standing on its foot on
     a static, carrying a third of the mech's mass as in a tripod stance (lpAddHexapod's torso with legs 0, 2 and 4,
     the other three legs' mass added to the torso), the servos holding the stance pose for 2 s (the femur and knee
     near 15 kN m, scenes.c:1351): 0 saturations, every hinge's gap at most max( 1 mm, the 19's worst + 0.25 mm )
     (rows 4 and 5's form: the 1 mm alone Box3D failed too, about 10 mm in both, the lead's ruling). Any saturation
     goes to the lead with a row-scaling estimate, before any of the 60 held lines is written. A target the leg's own
     bodies block (the knee's lower swing, the tibia on its hip block, both engines about 11 mrad short) is kept;
     where Box3D's 19 rest with the leg's own bodies touching, its rest bar is: the core's rest angle within the
     19's range +-1 mrad, the same pair touching in the core at rest, no limit cycle (every other target's 1 mrad,
     and row 4's approach bars, unchanged); a target blocked in one engine only is a stop. The legs' inertia padding
     (lpObjectDef.inertiaRadius, m r^2 on the diagonal) is ported as lpPhys_UpdateMass adds it (lpIwBodyDef); split's
     copy of it is step 4's.
  10. *Determinism:* every scene above 1 and 8 workers the same; a body with 20 welds; gcc and clang. Done as
     iscene's fifth scene (bench/iscene.c's `Joints`: rows 5 and 6's chain and rope, a servoed hinge, 16 hubs of
     20 welds, one soft each); `--iscene` runs all five at 8 workers too and exits 2 when one differs.
- *Hashes.* No hash may move: the 28 bench hashes, iscene's four, the battery 1c219bde96e50001, the rows
  07ae858aeabc54fd and the saturations 187,310 (no scene among them has a joint, and a jointless world takes no joint
  category). Row 10's jointed scene becomes iscene's fifth hash (the lead's ruling), printed by `lpf_bench --iscene`
  and checked on every CI leg from 3b's close, as 2d's rock hash was; no test lines.
- *The lab (700, stop 720; 617 used).* Three families (prepare, warm start, solve joints) in families.c, about 60
  lines; one real scene with all four types (row 9's leg plus a weld, a ball and a rope); bit-equal on the 780 Ti, the
  GB10 and llvmpipe, and an empty family stops it.
- *Commits.* Hash-neutral commits: the records and host first (no joint solved), then weld, hinge with the servo,
  ball, rope, loads; the harness's rows rerun at each, the off-repo set at 3b's close.
- *Risks.*
  - The point block on the leg's mass ratios (a steel block on a hull) may saturate: row 9 decides, 60 lines held.
  - Box3D recomputes the blocks' masses from the current anchors in every solve; the toy computed them once a step.
    The core follows Box3D (more work per solve); a gate missed by the toy's way is not a reason to switch.
  - The servo is in the substep (§3), Box3D's per tick: rows 1-3 and 5-8 run without a servo, so only row 4's
    absolute bars and row 9 judge it.
  - Joints coloured first change a jointed scene's colouring against contacts only: no jointless hash moves.
  - The hinge angle near +-pi (lpkTwist's doubled atan2) and the cone at 0 (an axis of zero length): proved by CBMC.
  - Lines: the hinge with the servo (260) is the largest item and the least certain; past 1,130 the lead hears first.
- *At its close* (20be7fc ... 2078604; core 1,049 net, tests 495, lab 659, bench +119 -44): rows 1-10 met at their
  bars, 0 saturations in every row; iscene's fifth hash 97de07fce8e567ee at 1 and 8 workers on every CI leg; the lab's
  joint families bit-equal on the 780 Ti, the GB10 and llvmpipe (joints 81884d9dec7e42a0, wild d44641078e6272a8);
  the off-repo set rerun at 2078604, every item passing and each jointless one as at 3a's close. Proved off repo
  (graveyard step3-proofs, each with a mutant): lpkTwist, the servo's speed, the cone and its zero axis, lpkLimit
  (P1-P3), lpkMas's rounding; lpkPrepareBodies' rotation diagonal (step3-rotdiag).

*3c, the wheel row* (the estimate and the bars, fixed before any 3c code or number; the lead's GO at 3b's close). A
joint type (no families of its own) between a chassis and its ground body, made from wheel.c's tyre solve
(`lpSolveTyres`, wheel.c:404-583) as §3 lists it: the cast's hit plane (point, normal, the ground's friction and
body) given by the host each tick, the compression recomputed in every substep from that plane against the live
mount (§3's reason for the servo's place); the suspension a soft row that only pushes, k (rest - length) + c closing as
an implicit spring (Box3D's soft step with w^2 = k / m and 2 z w = c / m from the row's own mass each prepare, so a
resting wheel carries exactly k x); the bottom-out stop a rigid one-sided row (lpkLimit); along and across the tyre two
rows in the circle grip mu (spring + stop impulse) (slidingGrip while sliding, handbrakeGrip across when locked), the
along row a capped motor: locked, braked (cap brake h), driven toward +-maxSpeed (cap drive h) or rolling (cap
rollingResistance times the normal impulse); the side impulse at the point raised by rollFactor; on a dynamic ground
the reaction capped as `lpGroundReaction` caps it (LP_WHEEL_KICK). Steering, supply and the controls stay host data,
set each tick as the servo's target is. The reference is wheel.c's path on Box3D as shipped: one cast and four float
iterations a tick on the chassis alone, applied as forces Box3D integrates over its substeps; the core solves the
same laws inside the substep with the contacts. Equilibria must agree; transients may differ by the method, and
their bars say how far.
- *Lines (core 250, report there, stop 290; held lines from 3b stay held):* records and host API (lpIwWheelDef,
  lpIw_AddWheel, the per-tick contact and control, the state read: load, impulses, sliding, length) 70; prepare (frame,
  three effective masses, the soft coefficients) 45; the solve (live compression, spring and stop, the two friction
  rows, the circle, the motor's four cases, the raised side point) 75; the reaction cap 15; warm start, sliding and
  loads 20; hash, colouring and dispatch of the type (named fields, §5) 10; comments 20. **255, over 250**: reported,
  not trimmed; range 230-285. The lead's ruling: 255 accepted, no new report line, 290 a hard stop, the close reports
  the actual against 255; step 3 then 166 + 1,049 + 255 = 1,470 of 1,800; the 60 held (the dispatch) stay step 5's.
  *Commit 1 (records, host API, plane cast), trimmed by the lead's ruling after a first count of 143:* 114. The
  tick carries the tyre's frame (the host's, from wheel.c's steer: the cast and the core get the same one; the core
  maps throttle, brake, handbrake and supply itself, with its own sliding of the last tick), and the wheel reuses
  fields a wheel leaves idle (lpkJoint stays 444 bytes: no lab digest moves). Commit 1 is 114 against its estimate of
  70. The rest re-estimated bottom-up: prepare 35, solve 65, reaction cap 20, warm start 8, dispatch and flags 6,
  about 145 (120-180). *The lead's ruling on the lines:* commit 1's miss came from records and API, which have no
  Box3D original to port line by line, while 3a's and 3b's ports landed under their estimates (166 against 205,
  1,049 against 1,070). So the bottom-up 145 is the estimate, and its top (114 + 180 = 294) is the risk. 3c's hard
  stop moves from 290 to 320, once; 290 becomes a report line (passed: said in the next report, no stop). At 320 the
  default is a scope cut, not another raise. Step 3 is then at most 166 + 1,049 + 320 = 1,535 of 1,800. Each commit
  reports the running net and re-projects the rest; a projection past 320 stops before that code is written.
- *The circle's length (the lead's ruling):* lpkClampLen3 with z = 0 (lpkUnit3's lpkRsqrt); the row never reaches
  lpkIsqrt64 (the GB10's miscompile, §14), and any other square root is a new helper, asked first.
- *Tests (90; 750 hard):* the plane cast in check/ictwin.c (lpCastWheel's disc on a plane: the lowest of the 8 rim
  points rounded by half the width, along the chassis's down, fraction clamped, at the stop at 0) 25; `TestIworldWheels`
  63: rest (each compression m_share g / k for a symmetric box, 0.5 mm), braking from 20 m/s (stopping distance
  against Box3D's 19 as recorded constants), 0 saturations. **88**; if past 90, braking leaves the test for the
  harness (rest stays in repo), at 0 net. *The lead's ruling after commit 1:* the cast is 40 (check/ictwin.c and .h);
  braking goes to the harness; `TestIworldWheels` a mechanism test within the rest (50): rest, a drive, the airborne
  band if cheap, 0 saturations, analytic or pinned numbers (Box3D's bars live off repo; row 11's hash guards the bits).
- *The harness (off repo, graveyard step3c):* the reference is lpAddCar's car (style 0) on a flat static ground in an
  lpWorld on Box3D (wheel.c's path whole); the core's car the same 19 boxes as one compound body (same densities, so
  the same mass, centre and inertia to rounding), the four wheels with the same defs (k from 1.4 Hz on the sprung
  mass, z 0.5, radius 0.36, maxLength 0.5), the plane cast above, rubber on the ground's material. Box3D's 19 runs
  jitter the chassis's start by up to 0.1 mm and 0.1 mrad (h3's way); 60 Hz x 4. The controls are the host's: the
  core is given, tick by tick, the steering angle wheel.c's ramp made in Box3D's base run and the same throttle, brake
  and handbrake, supply 1 (row 7 compares tyres, not ramps). Cast parity, before any bar's number: in Box3D's runs the
  plane cast is evaluated on the same chassis each tick beside Box3D's own cast, the worst difference in compression
  and normal logged for rows 1-9; past 0.1 mm of compression on the flat plane it goes to the lead first. Row 10's box
  is large enough that the cast sees only its top face over the window measured; an edge the plane cast cannot see is
  reported, never fixed by a cast in the core (step 4's). *The cast's slop (the lead's ruling on the parity):* the
  plane cast reproduces Box3D's cast, slop included. b3ShapeCast stops at the radii less B3_LINEAR_SLOP
  (distance.c:1053), so wheel.c's tyre ends 5 mm into the ground, its length 5 mm / |down . n| longer, and a hit that
  close to full droop misses (the airborne band: 12 and 104 wheel-ticks of rows 3 and 4 against the geometric cast
  first logged). The rows compare tyres, not casts: the 5 mm is what wheel.c sees and every car is tuned on, and a
  geometric cast would turn the band into a launch and top-speed difference no rest bar covers. `LP_IC_CAST_SLOP`
  lives in check/ictwin.c only; the core takes what the host gives. The host's length carries it (the core's spring
  zero folds the length in), the point stays on the surface as Box3D's: it is the lever arm (spring, along, across,
  the raised side point), the first suspect if a later bar fails. Measured (graveyard df189f9, step3c-wheel), every
  wheel-tick wheel.c cast from tick 0 (a parked chassis casts none, wheel.c:647, its stale length not compared): the
  length within 0.16 µm on the ground (rows 1-9), 6.7 µm on row 10's plank top; the normal exact; airborne and
  grounded the same on every wheel-tick; the point within 0.03 mm (0.4 mm before the slop). Row 10's plank edge is
  under the front left tyre at the launch's ticks 22-57 (27 wheel-ticks, not compared): the top face alone is seen
  over its first 21. Bars, the core against Box3D's 19 range widened as written, all one run of the core unless said:
  1. *Rest:* dropped 5 cm, read at 3 s, against Box3D runs kept awake (a harness setting, the lead's ruling: Box3D's
     sleep parks the car about 1.2 mm high before it settles; that is Box3D's sleeping height, not a target; a core
     that sleeps the car early is reported): each wheel's compression within +-max( 0.5 mm, 1% ); pitch and roll within
     +-0.5 mrad; drift no more than Box3D's worst + 1 mm.
  2. *Settling:* from the same drop, the heave's overshoot within +-max( 2 mm, 15% ), its bounces (sign changes past
     1 mm) within +-1.
  3. *Launch:* throttle 1 from rest: speed at 0.5, 1, 2 and 3 s within +-max( 0.05 m/s, 2% ); distance at 3 s within
     +-max( 5 cm, 2% ); squat (the peak pitch) within +-max( 1 mrad, 20% ).
  4. *Top speed:* throttle 1 for 10 s: the speed within +-1%, never past maxSpeed + 0.05 m/s.
  5. *Braking:* settled, set to 20 m/s, brake 1: stopping distance within +-max( 0.1 m, 2% ), the time within
     +-max( 1 tick, 2% ), the dive within +-max( 1 mrad, 20% ); held (re-posed in row 1's one-sided form, the
     lead's ruling (e): Box3D's car moves 35 mm after its first tick under 1 cm/s): the drift from the stop tick at
     most Box3D's worst + 1 mm, |v| below 1 cm/s at the run's end.
  6. *Grip (the circle):* launch with maxDriveForce 40,000 N (grip-limited): speed at 1 s within +-2%; each wheel's
     sliding the same as Box3D's base run on 95% of ticks; handbrake from 15 m/s: stopping distance within +-2%.
  7. *Across:* at 15 m/s, steer 1 held 2 s: the yaw rate at 0.5, 1 and 2 s within +-max( 0.02 rad/s, 5% ); sliding as
     in 6 on wheels 0, 2 and 3, wheel 1 (the outer rear) recorded only (the tyre scheme, §14); the path (added at
     commit 3, stricter): the chassis's position at 1 and 2 s within Box3D's 19 range +-max( 5 cm, 2% of the
     distance travelled), its heading within the yaw bar.
  8. *Rolling:* coasting from 10 m/s for 5 s: the speed lost within +-max( 0.02 m/s, 5% ).
  9. *Bottom-out:* dropped 1 m: the stop reached in both or neither; the chassis's lowest point no lower than Box3D's
     worst - 5 mm (one-sided); then row 1's rest.
  10. *Reaction cap (redefined by the lead's ruling after commit 1):* lpGroundReaction caps the force the wheel puts
      on the ground body, not the board's speed (a board on the ground is held by its own contact: its speed on
      top-face ticks shows nothing). So the row measures the reaction itself. On each compared wheel-tick (the tyre
      on the board's top face; edge ticks counted, not compared) the impulse the core gives the ground body over the
      tick against the one Box3D's lpGroundReaction applied that step (logged in the harness only): whether the cap
      binds agrees on every compared tick, and the magnitude is inside Box3D's 19-run range widened by 1% of its
      value. A bind transition a tick off is a miss: it goes to the lead with the arbiter's answer beside it, never
      widened. The board keeps the tyre on its top face and makes Box3D's cap bind on at least 10 compared
      wheel-ticks: the 10 kg board if it binds, else a lighter one; its size, material and mass recorded at the
      probe. The harness keeps rubble unfrozen for this row (a settled board is otherwise frozen static, and wheel.c
      gives static ground no reaction). If no reasonable board makes the cap bind on top-face ticks, the cap and
      row 10 move to step 4 with the edge cast, and 3c's projection drops by 20. The board's peak speed (1.5 times
      Box3D's worst) and the roll-off kick go to step 4, which owns the edge cast. Kept here: every tick, the core's
      own impulse within the cap (the change of velocity at the contact at most the wheel's speed + 5 m/s).
      Re-posed after commit 4's probe (the lead's L1; the magnitude bar against Box3D was ill-posed, §14): against
      Box3D's 19, the bind flag on every clear compared tick and the floor (9 clear bound, 1 clear free); the kick
      bound on every tick (the board's speed change at the contact at most most + rounding); and the cap's lockstep,
      off repo and rerun at each close: lpGroundReaction in doubles on the core's own tick-start state (its tick sum,
      the contact, the board's mass, inertia and centre, the chassis's speed there), the flag the same on every tick
      outside [0.99, 1.01], the capped magnitude within 0.5%, and what B was given over the tick equal to the core's
      capped sum, in integers. The magnitudes against Box3D's 19 are recorded with commit 4.
  11. *Determinism:* iscene's sixth scene (bench/iscene.c: the car launched, turned and braked on the plane), the same
      at 1 and 8 workers, gcc and clang; the lab runs it (the joint families) bit-equal on the 780 Ti, the GB10 and
      llvmpipe.
  Every row with 0 saturations. If Box3D's own 19 miss an absolute part (rows 5 and 10), the row goes to the lead as
  row 4's servo did (not a stop). If a transient bar (2, 3's squat, 5's dive) fails, a doubles port of the core's row
  per substep arbitrates: committed to the graveyard before the core's first number (as the slab's E was; its commit
  named here), it goes to the lead with both, never widened.
- *The arbiter (graveyard e5bcc53, `w3c arbiter ROW`; a706569 its first form):* the core's wheel row in doubles per
  substep, committed before the core's first number. Its one correction before any core number: the lever arm is the
  contact from A's centre taken at the tick's prepare and turned with A each substep, never a point fixed in the
  ground (at 20 m/s the chassis moves 0.33 m a tick; a fixed point left the springs' forces behind the tyres, row 5
  4.8% long and its dive 18% deep; turned with A, +1.5% and -51.8 against -49.9 mrad). The ground's plane gives the
  gap only.
- *Row 10's board and its bind rule (the lead's ruling, before any core runs row 10; graveyard d932995):* the 10 kg
  board (wood, half extents 0.25 x 0.012 x 0.7 m, 10.074 kg, at (0.78, 0.012, 1.35) under the front left wheel;
  rubble unfrozen for the row). Box3D's reaction is recomputed in the harness (lpGroundReaction's expressions, the
  state before the step, the link's uncapped force). Over the launch, 25 top-face wheel-ticks in each of the 19
  runs. A tick is marginal when Box3D's change / most over the 19 reaches into [0.99, 1.01]: its magnitude is
  compared (the 19's range widened by 1%), its bind flag recorded, not compared; on every other compared tick the
  flag agrees, a disagreement a miss for the lead with the arbiter's answer. The floor: at least 9 clear bound and 1
  clear free tick (the cap acts); a board below it goes to the lead. Measured: bound wheel 3 ticks 0-4 (change /
  most 1.4934 to 1.0866) and wheel 1 ticks 56-59 (1.9342-1.9355 to 1.2101-1.2104), 9; marginal only wheel 3 tick 5
  (1.0061-1.0063); free wheel 3 ticks 6-20 (0.9327 to 0.6464), 15.
- *Commit 2 (the suspension and the stop; rows 1, 2, 9):* `lpkSolveWheel` in joint.c, 68 lines (the core at 182
  against 290 / 320); `TestIworldWheels` 40 (the tests at 80 of 90): an 857 kg box on four wheels dropped 1.5 m
  (k 10 kN/m): no load in the air, the stop reached and held (the hub 4.2 mm into the ground against the cast's
  5 mm; without the stop 124 mm), at rest the mean compression m g / 4 k within 17 um, no saturation. Row 1 against
  Box3D kept awake (the core's sleep off too, the same setting): each compression within 5 um of Box3D's 19. Box3D's
  sleep parks the car 1.2 mm high, the core's at about tick 45, 0.9 mm high (vy 0.018 m/s at tick 40: its 30 still
  ticks): reported, not a bar. Row 9's 1 m drop never reaches the stop, in Box3D's 19 or the core (the shortest
  length 0.1755 and 0.1768 m): the bar's "both or neither" is neither, so the stop is exercised by the test alone.
  Rows 2 and 9 (core; arbiter; Box3D's 19 kept awake): the overshoot 6.17; 6.17; 7.54-7.58 mm (bar +-2 mm), bounces
  1; 1; 2 (+-1); row 9's lowest 0.5334; 0.5334; 0.5321 m (no lower than 0.5271), its overshoot 0.1924; 0.1924;
  0.1936-0.1937 m, its rest as row 1's. Every row 0 saturations.
- *Commit 3 (friction, drive and brakes; rows 3-8):* lpkSolveWheel's tyre, the arbiter's: across at the point raised
  by (1 - rollFactor) (velocity read at the contact, the two-lever mass), along by the motor (driven or braked: its
  cap over the substep; else feed N), the circle by lpkClampLen3; the tyre rows from zero each tick (wheel.c:440-442,
  lpIw_SetWheel), carried between substeps; the wheels solved in index order (iworld.c's Before: on the static
  ground they colour from the top down). Each axle is a null mode (below), so the order and the tick's start decide
  its split: in the keys' order (3, 1, 2, 0) with the warm start carried across ticks, the core pumped row 6's front
  pair to 0.994 of the smaller limit and latched wheel 3; the arbiter run in that order reproduces it to three
  digits (graveyard 5989d62 and the lockstep after it). In index order from zero: the front pair at most 0.057 (row
  6), the core with its arbiter. Rows (the core; Box3D's 19, kept awake):
  3: 2.6599 / 5.4519 / 11.0343 / 16.6167 against 2.6565 / 5.4476 / 11.0309 / 16.6182 m/s, 24.810 against 24.797 m,
  squat 49.1 against 50.3 mrad. 4: 30.000 m/s. 5: 32.237 against 31.810 m (+1.34%), dive -51.8 against -49.9 mrad,
  held 7.4 mm (Box3D 35.1) and 0.0020 m/s; the time 226 against 193 ticks a miss: the spring scheme (the
  explicit-spring arbiter 193, 31.814 m, -49.87 mrad, held 35.3 mm; §14). 6: 5.5975 against 5.6293 m/s at 1 s, the
  handbrake 37.852 against 37.392 m (+1.23%). 7: yaw -0.4015 / -0.4744 / -0.5627 against -0.3945 / -0.4712 / -0.5627
  rad/s; the path at 1 s 4.9 cm outside the range (27 cm allowed), at 2 s 17.5 cm (49), heading -4.1% and -2.1%;
  wheel 1 slides 0 ticks against Box3D's 110 (the tyre scheme, §14). 8: 0.7495 against 0.7497 m/s lost. Sliding per
  wheel at least 98.3% of ticks on rows 3-6, 61 and 8 and on row 7's wheels 0, 2 and 3. Every row 0 saturations;
  rows 1, 2, 9 and 9b within 0.1 mm of the tyre's first commit. 9b (the lead's ruling (a), outcome 2): at a 3 m drop
  the core's stop, solved every substep, holds the chassis 0.35676 m low against Box3D's 0.33175-0.33189 and
  overshoots 0.36901 against 0.39388-0.39401 m (bars: at least 0.32675, at most 0.39601), every wheel at its stop.
- *Commit 4 (the reaction cap; row 10):* lpkWheelReact (joint.c). A takes the wheel's impulses in full; a dynamic
  ground B is given, at each call, the tick's sum S (the impulses on A) clamped to most / K_B( S / |S| ) (B's lever
  as it is then), less R, what it was given before, so that B's total over the tick is the capped sum exactly; most
  is the chassis's speed at the contact at the prepare + 5 m/s. S, R and most are the tick's own, cleared at the
  prepare (a stale most rescaled onto a new exponent saturated once). The first form recomputed what B had been
  given from the old sum on the current lever: B's total missed the capped sum by up to 10,156 units on bound ticks;
  now 0. Off repo (graveyard step3c-wheel, `w3c core 10` with W3C_CAPLOCK and joint.c's copy traced): the flag the
  same on all 38 board wheel-ticks, the capped magnitude within 0.021% on the 25 compared ticks (0.42% at tick 52,
  where the board turns most in the tick), B's total exact; the board's speed change at the contact at most 0.035
  of most. The x1000 board, both sides cast by lpIw_CastWheel, free throughout: within +0.7285% of the static-board
  arbiter (wheel 1, t57) on the cast's friction (W3C_HITFRICTION: the board's 0.6, as wheel.c's), unchanged by row 8;
  pre-registered, a miss: wheel 1 t56-59 +17.9 to +20.3% (the core on the ground's 0.8). Against Box3D's 19
  (recorded, §14): the flag on all 24 clear ticks (9 bound, 15 free); tick 5 marginal (wheel 3: the core bound at
  55.324 against 55.880-55.885 N s); the magnitudes outside the 1% band on 17 of 25 ticks (wheel 3 ticks 6-12 +1.8
  to +4.3%, ticks 15-20 to -5.7%; wheel 1 ticks 56-59 +3.4 to +15%). Rows 1-9 bit-identical to commit 3; 0
  saturations. The core at 276 of 290 / 320 (commit 4 +43 against 20 estimated: R kept apart for the exact total,
  the most at the prepare); tests 80.
  These used ground friction on the board. At wood's (step 4): 12 of 25 outside 1% on this cast (wheel 3, 7-12,
  15-20), 15 on the core's (the F1'' build, graveyard 37b166a, before the step fix and the pick: wheel 1 57-59 too);
  flags as above; the lockstep's worst 0.38% (tick 52); the heavy board within 0.033%; no verdict flipped.
- *Commit 5 (row 11):* iscene's sixth scene, the car (bench/iscene.c's `Car`): an 857 kg box on four wheels (the
  rear driven at 2.5 kN each and held by the handbrake, brakes 4 kN, grip 1, sliding 0.8, friction 0.6) on a ground
  200 m wide for 240 ticks: settled 30, launched 80 (the rear slides: 2.5 kN against about 1.6 kN of grip), turned 60
  (the front at 0.2 rad, throttle 0.4: 0.40 rad/s of yaw at 5.3 m/s), braked from 170, the handbrake from 200 (0.4
  m/s at the end); 0 saturations. Its hash 72aa7e91038f5a10, the same at 8 workers, protected from this commit;
  `lpf_bench --iscene` prints six, ladder.sh's row takes six, summarize.py compares them. The other hashes still.
  No core or test line.
  The contraction control's car differs (1f28cab351b2a649, ictwin.c's float cast fuses): unjudged until step 4.
- *Proofs (CBMC, off repo by the lead's ruling, rerun on every kernels.lock change):* the circle's scaling (no
  saturation, |result| within the limit, exact when inside); the soft coefficients over k, c, m and h in their
  formats (240-960 substeps a second); the motor's cap. Each with a mutant.
- *Hashes.* No hash may move: the 28 bench hashes (wheel.c is not touched in 3c: its dispatch is step 5's), iscene's
  five, the battery 1c219bde96e50001, the rows 07ae858aeabc54fd and the saturations 187,310, the 26 helpers (no scene
  among them has a wheel, and the joint category hashes named fields). New: iscene's sixth hash (row 11), printed by
  `lpf_bench --iscene`, compared by ladder.sh and summarize.py, protected from the commit that adds it, the same at 1
  and 8 workers on every CI leg (exit 2 when not). The lab: rock and deck digests never move; the joints' only in the
  one commit that grows lpkJoint and only as layout (that commit names the old and new digests and sizeof( lpkJoint )
  before and after, every other hash still, GB10 and llvmpipe bit-equal to the twin, the 780 Ti at the close); growth
  past 64 bytes is asked first (every joint pays it).
- *The lab (700, stop 720; 659 used):* the sixth scene, about 10 lines.
- *Commits.* Hash-neutral: records, host API and the plane cast (no wheel solved); the suspension and the stop (rows
  1, 2, 9); friction, drive and brakes (3-8); the reaction cap and loads (10); iscene's sixth and the CI ladder (11);
  the lab; the close (the off-repo set rerun, the 780 Ti). Per commit 3b's gate: `--full` at most 171.6 s, asan,
  kernels --check, CBMC rerun on any kernels.lock change, -Wpedantic and the one-void-arm grep; tests 90 hard.
- *Sent back (stop):* a bar missed with Box3D's 19 inside theirs; any protected hash moving; a saturation in any row;
  core past 290, a test line past 90, lab past 720, `--full` past 171.6 s; a proof's counterexample or timeout; a new
  numeric helper in lpnum.h or a mechanism beyond the list above (asked first).
- *Moves to step 4 and 5:* the real shape cast (step 4: `lpPhys_CastShape`'s rounded disc against hulls, the hit's
  material and piece; it must reproduce b3ShapeCast's slop, parity at most 0.1 mm against it: departing from it moves
  every car's ride by 5 mm and flips wheels in the last 5 mm of travel, a behaviour change that goes to the lead, not a
  cleanup); to step 5 the cast budget (`maxWheelCastsPerStep`, round robin), parked chassis and the ground's
  waking, supply's scale, the steering ramp, the tyre's spin and pose, wheels torn off and lost wheels, the stress
  loads (`lpAddWheelLoads`, `lpRecheckGround`, the landing's check), the dispatch in wheel.c and link.c (60), the
  vehicles suite, the track, the pinched ball and the wreck on wheels (gate 5), and lag 1's replanted compression.
- *At its close* (0f5e037 ... 555429a; core 277 net, tests 80, lab 675): rows 1-11 met at their bars (row 10 as
  re-posed), 0 saturations; iscene's sixth hash 72aa7e91038f5a10 at 1 and 8 workers on every CI leg (the control's
  unjudged until step 4); the lab bit-equal on the 780 Ti, the GB10 and llvmpipe on a car tick of each phase (0, 20,
  60, 140, 185, 220: f177cbfc5ccfdc08, wild 298cfcfc29b274eb; tick 0 alone before aca90ba) after lpkDivQ31's GB10
  fix (9b68c26, §14). Lines 277 against 215 estimated (70 + 145): commit 1 114, then 68, 51, 43 (the reaction cap, 20
  estimated), 0, 1, 0 and 0, under the risk's 294. The off-repo set rerun at c88299e, every item as at 3b's close but
  its timings, row 10's cap lockstep byte-equal to 1682d3d's.
  - *Shifts.* G K's shift (joint.c:610) went to lpkMul unguarded: it passes lpkShiftOf since 2f28866 (the scenes 34,
    the harness's rows 27-34). The warm start's shP (contact.c:336, joint.c:193) is clamped to [-30, 62] since
    555429a (from 32 on lpkRescale gives 0 uncounted, so no value changed; the scenes -1..0); below -30 it would
    shift a unit to 2^30 where an exact shift saturates, unreachable. A sweep of every computed shift in src/icore
    found the rest guarded or bounded by construction (graveyard step3c-proofs/sweep).
  - *Proofs* (off repo, graveyard step3c-proofs 67772ea; every mutant fails). Planned (the proofs above): the
    circle's scaling (no saturation, within the limit, exact inside), the soft coefficients, the motor's cap. v1
    asserted no saturation on any input and failed where one is counted (|f| near 2^31.5 with a limit of 0; G K
    saturated): a wrong assert, not a defect. v2's circle failed by the unit's rounding (a component 2 units past its
    own). Proved, as "a saturation is counted, or it holds": the cap and the tyre's shares (cap, limit, side >= 0, the
    tyre within them; 20 s). Not proved: the circle (three bands, d = 2, 2^-28 m + 2 and 2^-24 m + 2) and the soft
    spring each timed out (EXIT 124 at 7200 s); C sweeps stand in for them, rerun like a proof (§14). The assumes
    left: limit >= 0 and old >= 0 (proved of their producers); G in [0, 2^30], K >= 0, the host's forces and grips >=
    0 and top in [0, 1] (unproven: a def's values are not checked; the car's in range, §14). The eight joint proofs
    and their mutants rerun on 555429a.
[c] 2d (the lead's split at 2c's close; report at 250 core lines, a hard stop at 300): hull bodies from given faces
(`lpPhys_CreateHullFromFaces`'s contract, Box3D's numbering), polyhedron mass and inertia, compounds of hulls, the
twin's Box3D hulls. Its gates, 2c's met on box stand-ins and re-run on real hulls, none dropped: the chips at 10, 30
and 68 m/s as fracture hulls (0 of 16 through, the hit reported); pile200 with hulls at the sinking bound; the range
gauge's drops as hulls; S15's seam on hull pieces and a partly covered face; a hull of 128 edges in a world; the deck
and the slab on hull rubble at §5's bars; the overpass recount on the core's own contacts, its deferral measured in
place of §11's estimate, and `Ghosts`' rebuild on it (§14). At its close (2157d7f, 1e88db3; core 224, tests 283) met:
the chips as rocks (0 of 16 through), the rock pile per commit and by the 40-seed gate, the prism of 126 edges, the
gauge, the T, the deck and the slab on rocks (§4, §5). Unmet, carried to 2e: the seam. Moved to step 5 [e]: the
overpass recount and `Ghosts`' fixes (`Ghosts` measured, §14).
[d] 2e (the lead's GO after 2d's docs; core: a report at 150 lines, a stop at 180; tests a stop at 20). A1 merges two
statics' reduced manifolds and reduces once more; A2, merging the clipped polygons before one reduction, is allowed
only if A1's only failures are a dropped corner shown by a point trace, and replaces A1's code. It passes only if:
(a) every seamhulls row (four crate and slab kinds by seam, turned 30 degrees, step and the 20 m wide seam) is within
along 0.02 m, aside 0.05 m and hop 0.2 m/s; (b) the hull crate passes in 8 numberings: HullOf's, the box's own on
HullOf's grid corners (0.399994 m), and each face's loop turned by an offset drawn per face by PCG32 seeds 1-6, stream
0, the built vertices, mass and inertia bit-equal across all 8 (else void); (c) `TestIworldGhostEdges` passes at its
bars; (d) one-slab runs are bit-identical; (e) only iscene's third value moves; (f) the box and rock piles, the chips
and the 40-seed gate pass. Any failure is a stop, with no tuning and no third arm. Met by A1 (core 132, tests 19;
2e closed): (a)-(f) all pass, iscene's third value 7c9a4ea968a78ccc -> 246e4143285e78db; the rock pile's 40 seeds
are unchanged line for line, and gauge-hulls, rock-t-rows and hubs-hulls give 2d's results.
[e] Step 5 also takes three items from 2d, their lines and bars set at its GO from estimates:
- *compounds past 64 shapes* (`LP_IW_MAX_SHAPES`, iworld.h): the engine makes physics bodies of up to 3,123 pieces on
  the 28 rungs (siege's structure; the overpass 1,920 as structure and 1,921 moving) and up to 2,411 (structure) and
  1,921 (moving) in the catalogue's tests (`lpf_test --contract`; all tests 2,733 and 1,921), counted each step by a
  local build (2d, not kept); a cap below what the engine makes goes to the lead then.
- *the overpass recount* on the core's own contacts, its deferral measured in place of §11's price: a gate of step
  5's close, ahead of step 7's overpass guard.
- *`Ghosts` at scale* (§14): pairs by the shapes' bounds and work in proportion to the statics that changed; the
  lead's starting bar, the worst tick at 1 worker within 10% of Box3D's step on that tick.

[f] Step 4, the queries (the estimate and the bars, fixed before any step 4 code or number; the lead's GO after 3c's
close). `lpPhys_CastRay`, `lpPhys_CastShape` and `lpPhys_OverlapBox` (phys.h:322-353) on the core's integers, on the
CPU (§4's item 10), as iworld.h calls; phys.h's dispatch is step 5's. The reference is Box3D as phys_box3d.c calls it:
b3RayCastHull (hull.c:2893: the planes clipped, the entering face's normal; a ray starting inside hits at 0 with no
normal), the sphere's ray, b3ShapeCast (distance.c:1048: conservative advancement on GJK's distance, 20 iterations,
the target max( slop, radii - slop ), the tolerance a quarter slop, a miss when not approaching, a start within the
target a hit at 0 with no normal; canEncroach off), the world's cast keeping the least fraction and at equal ones the
lower piece (lpCastFcn), the overlap on fattened bounds. Its uses: the tyre (8 rim points rounded by half the width),
the gait's sole and a light body's bounce (one point rounded), rays (the blower's shields, ghosts' landing chords,
lpWorld's), boxes (debris, lpWorld's). The design:
- *Where.* The shape tests in a new subset file, src/icore/query.c (no kernel: the C build and the C++ check, scanned
  and locked by kernels.py, CPU only, so lpkIsqrt64's GB10 fault (§14) does not reach it); the walk, filter, skips
  and ties in iworld.c. Each test runs in the target's frame at a scale that puts the query's reach (origin, sweep
  and radius) within 2^28 units, as lpkSweep frames its pair: a query that does not fit is refused and counted.
- *Ray.* The hull's planes clipped as b3RayCastHull, each plane's fraction a floored Q1.30 quotient (lpkDivClamp) of
  64-bit exact terms; the sphere's by its root (lpkIsqrt64). The fraction is Q1.30 of the translation (2^-30 of it).
- *Shape cast.* b3ShapeCast's loop, its constants and exits, on a distance computed exactly by features instead of
  GJK (cut in §12): the cast's points (1 or 8; the disc is flat) against the hull's faces (the point's projection
  inside the face), edges (point and segment) and vertices, the hull's vertices against the cast's polygon, the
  cast's edges against the hull's edges (segment and segment); the least, with its normal and points, a lower bound
  within 2 units of the true distance (the bound the sweep checks; segment and segment, by the exact cross: at most it
  and within 9 + (|ea| + |eb|) 2^-21 + |w| 2^-19 units below, infinity norms, from the formats: lpkSegments' bias and
  the cost of a pair inside by less than its parameter error, 64 + 2^(msb(w x e) - msb(n) + 7) units of 2^-30, sent
  to the clamped path, at most 2 e |ea| sin(theta); B's point within 3/2 + |eb| 2^-23 units of segment B: the axes
  rounded, sqrt(3)/2, and |v| < 2^30 + 31 (§8) taken twice, by lpkLen3 and by the point: 63 |eb| 2^-30).
  Off the inside path the least of the ends' distances to the other segment (each end decided exactly in 64 bits) less
  K = 2 + ceil( (6 (|ea| + |eb|) + 25 |w|) 2^-24 ): a boundary point within 2 e |e| sin(theta) <= 2^-22 |e| + 3 2^-21
  |w| of a pair the margin sent (2-norms 3^(1/2) of these), lpkLen3 (|u| within 2^30 +-32) and l rounded 5 units: at
  most 1.37 + 2^-24 (|e| + |w|) + 2^-26 |e| more, 1.37 + 2^-24 (|e| + |w|) less; K and that under 9 + the band's terms.
  That least is the distance only for disjoint
  shapes, so an exact overlap test runs first (a hit at 0, as GJK's 0): a cast point inside the hull (every plane
  <= 0), a hull edge through the cast's polygon, or a polygon edge through a hull face; one point, the first alone.
  The proxy is 1 point with a radius >= 0 (lpIw_CastShape) or the tyre's 8 coplanar rim points (lpIw_CastWheel):
  the calls take no other, so step 5's dispatch refuses and counts any other phys.h proxy.
  Spheres as targets by the point's distance to the
  cast's polygon. No integer GJK, no simplex: every case is a closed form on at most 8 x 128 feature pairs.
  The disc's step (row 4's probe: a near tie's normal does not separate, so the plane's step overshot): the step is
  taken from sep = min(least, gap - 2), where gap is the rim points' least along the normal less the hull's vertices'
  most (a sphere: its centre). The shapes cannot come closer along the normal than gap, so the plane's step keeps
  the distance >= target for any normal; the 2 units are the two rounded dots. With sep <= target only the
  1-Lipschitz step is taken: the distance falls at most |d| a unit of alpha, so the step is (least - target) / |d|,
  with |d| rounded up by 2 + |d| 2^-27 (lpkUnit3 within 2^-27 of 1). The disc takes the larger of the two (both
  conservative, never negative). Moving away is a miss only when sep > target. Points and spheres are unchanged:
  their normal is the closest pair's (one point to a convex shape), so the window judge on q4's rows 3 and 6 is the
  evidence (24,337 and 16,998 stops, 0 over).
  The disc's normal (row 4's normal misses; the lead's ruling: a near tie decided by K's bias, an end pair's value K
  under beating the true feature's, closer by less than K): the distance, the steps and the fraction do not change.
  The pass that hits runs again at the same alpha and picks, among the features whose value is within T of the
  least, the one whose gap along its own normal (the rim points' least less the hull's vertices' most, the step's) is
  the largest, the first of equals in feature order; the normal and the point are that feature's (the point on the
  hull: its value back along the normal). T is the largest downward error of a feature's value plus the largest
  upward: the segments' band 9 + ceil( (|ea| + |eb| + 4 |w|) 2^-21 ) down (never over), its largest over the pass's
  pairs; any other e_d / 2 each way (rows 3, 4 and 6's: 3 at e_r, 18 at e_p, the unit's 2^-25 d, each rounded up);
  T = band + e_d. The true closest feature's value is then within T of the least, so it is a candidate, and for
  convex shapes the closest pair's direction maximises the gap: the larger gap is never the worse normal. Points and
  spheres have one feature, so their normal is unchanged.
- *Overlap.* The bounds the step leaves (each collider's at its pose after the step, grown by Box3D's speculative
  distance, 2 cm, made lazily once a step), sorted by key, unique. Box3D's fat bounds depend on history (a proxy is
  re-inserted when it leaves its fat box): the core's set is canonical, sandwiched by the bar.
- *Walk.* Every collider's bounds against the query's swept box, in key order (linear: a tree or the sort-and-sweep
  reused is step 8's, if the cost tripwire says so); Box3D's filter (category and mask, new on the body def, read by
  queries only); the skip list as phys.h states it (bodies, only, staticOnly, startInside); the least fraction, ties
  to the lower key. A shape's key is the host's (lpIwShapeDef gains one: step 5 gives it the piece index, so the
  tie is Box3D's lower piece); the hit gives the body, the key, the friction, the point and the normal.
- *The wheel's cast.* `lpIw_CastWheel( w, wheel, frame )`: the tyre's 8 rim points made in integers when the wheel is
  added (wheel.c's lpCastWheel: radius - width / 2 at its cosines, rounded by width / 2, from the mount along the
  chassis's down for maxLength), turned by the core's own chassis pose and the tick's frame, cast, and the tick's
  contact set from the hit (ground, length, point, normal, friction), slop as wheel.c sees it: no host arithmetic on
  floats, so the contraction control has nothing to fuse. bench/iscene.c's car and `TestIworldWheels` call it;
  `lpIcPlaneCast` and `LP_IC_CAST_SLOP` leave check/ictwin.c.
- *Lines (core 515, report at 560, stop at 640; range 420-640; the table's 700 came before the feature distance):*
  iworld.h (the hit, the skip, the filter and key fields, four calls) 35; iworld.c (lazy bounds 20, walk, filter, skips
  and ties 45, framing and refusal 20, the wheel's cast 30, overlap 20) 135; query.h 15; query.c (the hull's ray 35, the
  sphere's 25, point and hull 50, segment and segment 40, point and polygon 30, the overlap at the start 30, the least
  over features with its normal and points 30, spheres as targets 15, the cast's loop 45) 300; comments 30. The
  commit that passes 560 says so; a projection past 640 stops before that code is written, the default a scope cut
  named to the lead.
- *Tests (net 60: report at 90, stop at 110):* `TestIworldQueries` 100: a ray into a box's face, edge and from inside
  (fraction within 1 unit of the analytic, 0 and no normal inside), a sphere's ray, a point cast onto a face, an edge
  and a vertex (stopping at radius - slop, within 2 units), the disc over a box's edge, a disc a hull's edge pierces
  (no vertex inside either: a hit at 0), the overlap's set, every skip
  rule, the tie (two shapes at one fraction: the lower key), a world queried every tick hashing as one not queried;
  `TestIworldWheels` on lpIw_CastWheel 0; check/ictwin.c's plane cast gone, -40.
- *The harness (off repo, graveyard step4-queries, `q4.c`):* both worlds from the twin (lpIcTwin: the same boxes,
  hulls and spheres; Box3D's queries through phys_box3d.c), corpora drawn by PCG32 from a named seed: the rock hulls of
  pile200 (iscene's fourth), S15's slabs and crates, the deck's planks, boxes and spheres of 0.05-1 m, at their poses
  after 0, 60 and 240 ticks. A query is *grazing* when Box3D's own answer turns within the band (below): its closest
  approach to the target, or its final distance to the cast's stop, within 0.05 mm for a ray, 0.1 mm for a cast;
  grazing queries are counted and recorded, never compared, and more than 1% of a row's grazing goes to the lead.
  Box3D's cast failures (20 iterations; a normal not unit) are counted apart, not compared; more than 0.1% to the lead.
  Bars, the core against Box3D on the same geometry, every query:
  1. *Rays and hulls (and boxes):* 40,000 rays (10% starting inside, 10% along a face within 1 mm): the hit and the
     body and key the same outside grazing; the point within 0.05 mm (fraction times length); the normal the same face
     (exact plane) unless two faces' fractions are within 0.05 mm (a corner: either); inside, 0 and no normal on both.
  2. *Rays and spheres:* 10,000: the hit the same outside grazing, the point within 0.05 mm, the normal within 1e-4 rad.
  3. *Rounded points (the sole, the bounce):* 40,000 casts of radius 0.02-0.3 m (half below 2 slop, where the target is
     slop) against hulls, boxes and spheres: the hit, body and key the same outside grazing; the fraction times the
     sweep within 0.1 mm; the point within 0.1 mm; the normal within 1e-3 rad outside a feature change (two features
     within 0.1 mm: either); a start within the target the same on both, over at least 200 starts that interpenetrate
     with no vertex of either shape inside the other (rows 3 and 4 each).
  4. *The tyre:* every wheel-tick of 3c's rows 1-10, the core's cast on Box3D's chassis pose beside Box3D's own (3c's
     parity, now with row 10's edge ticks 22-57): grounded the same on every wheel-tick, the length within 0.1 mm, the
     point within 0.1 mm, the normal within 1e-3 rad; and 10,000 drawn discs over box edges and corners (steered 0-0.5
     rad, tilted to 0.3 rad, radius 0.3-0.5 m, width 0.15-0.3 m) at row 3's bars. Judged (commit 3, before the run)
     against the exact distance D of the octagon and box (long double, by features): at the core's stop D within
     [target - e_d, target + slop/4 + e_d] and never below target - e_d before it; a miss only where D stays above
     target - e_d; the point within e_d of the box and of D from the octagon, the normal within e_d / D rad of the
     closest pair's (e_d row 3's); Box3D's stops judged the same, reported; faults caught (a stop 0.5 mm past, one
     advance short); each length off Box3D's by at most (slop/4 + e_d) / |cos| + 0.1 mm (cos: normal and sweep).
     The accounting (the lead's ruling, before the fresh seed): a short stop may use e_d plus the band of the feature
     the core stopped on (lpkSegments' F1''' band; the safe side, an accepted under-estimate); an over gets e_d only.
     A normal past e_d / D must be a feature tie within e_d (commit 2's narrowed either rule), else a stop; a point
     past e_d is within e_d plus the segments' band.
     The normal's fix (commit 3; written before its runs; any miss a STOP): (i) on every judged hit, rows 3, 4 and 6
     (disc and hull, point and hull, point and sphere), the whole shapes' exact gap along the core's normal at least
     D - e_s, e_s = e_d + 4 units + (e_d / D + 2^-25) X: the points' rounding against the exact shapes (e_d: e_d / 2
     on the gap and on D), the two gaps' rounded dots (2 units each, compared), the normal's angle (its Q1.30, 2^-25;
     its point's rounding over D, the normal bar's e_d / D) levered over X, D plus the two shapes' diameters (the
     disc's or the point's 2 r, the box's diagonal, the sphere's 2 r); (ii) the normal bar as it stands; (iii) the
     point bar on the chosen feature's point; (iv) every judged disc's fraction bit-identical to the step fix's, the
     hits whose normal changed counted. Sets: the 2,000 (its 7 to 0), a fresh 10,000 at seed 2026120412 (never run),
     q4's rows 1-6, the 7 named (disc4's list and a test). Mutants, each must fail: T = 0, the pass's own normal
     kept, the smallest gap; and sep = the least against the 6 overs before the step fix. Seed +20261203's 10,000
     (seen) is diagnostic: 22 normal misses before the fix. Not a judge: the core's own cast beside the plane-cast
     arbiter on 3c's heavy board (wheel 1, ticks 56-59, -13% to -15%): a different cast against the arbiter's plane.
     Report only: lengths off Box3D's past 0.1 mm, the 2,000's 5 to 9 (309, an over, gone; five new), all short (the
     conservative step), inside the window's 1.25 mm; the 10,000's 48, in the 358 rule. Box3D's normal fails (i) 3x.
  5. *Overlap:* 10,000 boxes (0.01-5 m) over the corpora: every shape whose exact bounds (its vertices', in doubles)
     overlap the box is in the core's set, and every shape in it has exact bounds within 2 cm and 2 units of the box;
     sorted and unique; Box3D's set (fat bounds: history) recorded beside it.
  6. *Skips, filter and ties:* rows 1-4's queries again with drawn skip lists and filters: 0 differences from
     phys_box3d.c's lpCastSkips and lpCastFcn, the ties included (each corpus carries 100 twin shapes, so ties occur).
  Re-posed by the lead after commit 1's first run (the bar error was the lead's: at grazing incidence both answers are
  off by up to kappa = 1 / |cos| times a quantum). Rows 1 and 6's point: within 0.05 mm of Box3D's, or within 0.05 mm +
  kappa e of the exact (doubles on the defs' planes), the worst |core - exact| / (kappa e) at most 1; e = 3 2^(e_r-24) +
  19 2^(e_p-24) m: the face within a unit at e_r (half its offset's and its Q1.30 normal over a reach below 2^(e_r+5)
  m), the pose's Q1.30 rotation within 2^-28 rad over that reach (two), the frame within 19 at e_p (origin and
  translation narrowed, 0.87 each, turned by lpkInvRotate, 5.2 each; the plane's rescale 0.5 and lpkRayPlane's 5 units
  of 2^-30 over |d| < sqrt 3 2^28, 2.2; a sphere's t, c, root, length and quotient instead, 6.4). Grazing (more than 1%:
  the corpus) judged against the exact: only robust shapes (still hit shrunk by 0.05 mm, the origin not inside them
  grown by it, unless startInside) set the least, the core's fraction within 0.05 mm + kappa e of it, a miss only where
  none is, a hit on another within 0.05 mm + e of its surface. Row 5: each member within 2 cm and 2 units by the core's
  own bounds (a hull's local box turned, as Box3D's b3AABB_Transform), recomputed in doubles.
  Rows 3, 4 and 6's casts (the lead's ruling on commit 2): where two features' exact distances differ by at most e_d =
  2 (3 2^(e_r-24) + 18 2^(e_p-24) m + 2^-25 d), the point may be either's closest within 0.1 mm (a feature's distance:
  the shape 3 at e_r, as e; the point 13.1 at e_p, origin and translation narrowed and turned, the advance 0.87; the
  feature 4.2, a vertex rescaled 0.87, an edge's point 0.87 and axis 2 over its length, lpkLen3's dot 0.5; its unit
  2^-25 d, unit3bound). Grazing casts as rays' (band 0.1 mm), each shape's stop at its target and +-0.1 mm.
  7. *The car on its own cast:* 3c's rows 1-9 with the core's car cast by lpIw_CastWheel: each at its 3c bar, every
     number's move from 3c's close reported; 0 saturations.
  8. *Row 10's edge (moved from 3c):* the board's edge now seen: the board's peak speed at most 1.5 times the worst
     of Box3D's 19 runs; on every tick the kick bound (the board's speed change at the contact at most the cap's most
     plus rounding, L1's); the bind flag as L1 on the clear ticks, the edge ticks included, marginal ones recorded;
     the cap's lockstep rerun.
  9. *Determinism:* iscene's sixth hash moves once, in the commit that casts the car in the core (72aa7e91038f5a10 to
     the one named there), then protected: the same at 1 and 8 workers, gcc and clang, every CI leg, the contraction
     control strict on all six again (`differs`' exception out of summarize.py, determinism-rules.md's line with it).
     The lab's car digests move in that commit only (named, the three GPUs bit-equal to the twin); rock, deck and
     joints never move. Nothing else moves: the 28 bench hashes, iscene's first five, the battery 1c219bde96e50001,
     the rows 07ae858aeabc54fd, the saturations 187,310; no new helper in lpnum.h (one found needed is asked first).
     Contraction measured: in the contract build objdump finds 0 fmadd and fmsub in query.c.o and in lpIw_CastWheel
     and each iworld.c function it calls on a tick (`--disassemble=<sym>`); the frame (the steering) enters the
     integers once, JointFrame's Q32 per component (iworld.c:785; Q is ldexp and a rounding), no float before it.
  10. *Cost (a tripwire to the lead, not a stop):* the tyre's cast and a ray at most 3 times Box3D's (timed.py, best of
      3, the harness's corpora at 1 worker); the step's times unchanged (queries run outside it). Reported, not
      judged: one ray and one tyre cast against the overpass's statics (about 2,837 bodies) at 1 worker beside
      Box3D's, the number step 8 decides the walk on.
      Commit 3's tyre cast (timed.py, best of 3, 150 drawn discs x 20, the cast alone on one box, 1 worker): the step
      fix alone 430-477 times Box3D's (190.7 us against 0.400 us), with the pick on every hit 600-605 times (243.2
      against 0.402). The cause is the feature distance: about 96 lpkSegments a pass, 5 lpkUnit3 in each; perf's top
      lpkUnit3, then lpkSegments and lpkPointSeg. The tripwire fired; step 8's candidates, unfunded: a bounds cull of
      edge and side pairs against the running least, values compared squared (no unit) off the pick's candidates, a
      pick triggered by a near tie.
      The ray 3.6 times (0.28 us against 0.08). The overpass at tick 64 (2,787 bodies, 3 static: every body cast, 1
      worker): the ray 32-36 times, the tyre 4,086-4,116 (9.7-9.9 ms against 2.4 us); the walk tests every collider's
      bounds against the swept box (Box3D: its tree). Four tyres at 9.8 ms are about 39 ms a tick: step 5's clause
      (the speed comes forward) is likely to fire. Iterations at most 4 on the 150, 6 once on the 10,000; none at 20.
  Every row with 0 saturations and 0 refusals on the corpora. Gate 4's floor (10,000 casts, the same piece outside
  ties, fractions within 1 mm of travel) is met by rows 1-4 together, at tighter bands.
- *Proofs (CBMC off repo, graveyard step4-proofs; each with a mutant that must fail; rerun on every kernels.lock
  change with 3c's sweeps).* Each property reads "a saturation or a refusal is counted, or it holds". Kissat's budget
  is 30 minutes; the sweep standing in for a proof is written and run before the proof (its seed, edges and mutant),
  so a timeout is reported as not proved, the sweep its evidence, with no second run. A timeout of ProveRayPlane,
  ProveCastStep or any full-width form of no undefined behaviour goes to the lead before the next commit (no stop).
  - *ProveRayPlane* (one plane's clip: the fraction the floor of the exact quotient within 1 unit, lower and upper
    kept ordered, an empty interval a miss): the reach within 2^28 units, (a): refused and counted by the framing;
    |n|^2 <= 2^60 + 2^37, (a): the clip refuses a plane past it, as lpkSweepGap does. Linear: expected to prove;
    it timed out (EXIT 124 at 1800 s): not proved, sweepray its evidence (§14).
  - *ProveCastStep* (the loop's advance: from a lower bound g >= target and an approach, alpha grows and stops short of
    the true crossing, at most 20 steps, a miss when not approaching): g a lower bound, (c) until the distance's
    sweep below; the rest integers in range, (b) of the framing. Expected to prove; the old advance proved (1751 s,
    6df4eb0), the step fix's timed out (1800 s): not proved (§14), the sweeps its evidence. The gap (lo - hi) is
    (b): Frame puts the origin's offset, the translation, the rim's reach and the shape's box each below 2^28 units
    per component, then turns them, so the cast's point is within 2 sqrt 3 2^28, a rim point within 2^28 of it,
    a hull vertex within sqrt 3 2^28 of the origin; with n's components within 2^30 (|n| < 2^30 + 31, §8) the dots
    are within (1 + 2^-27) of the lengths: |lo - hi| and the least below 6.21 2^28 < 13 2^27 (the rerun's ASSUME;
    2^30 assumed before was narrower than this, so the 2 h rerun assumes the derived bound). The 2 h rerun on the
    derived gap timed out too: not proved, class (c), final.
  - *ProveSegments*, *ProvePointHull*, *ProveRaySphere* (the distance within 2 units below the true one, segments' band
    above; the root
    within 1 unit): products of products and a root, the class 3c's circle timed out on. Each is written twice:
    no undefined behaviour and the parameters in [0, 1] over the full width (expected to prove; ProveSegments and
    ProveSegmentsSafe timed out at 1800 s, not proved, §14), and the value bound
    on a reduced model (coordinates below 2^12 units: proved there or not), the full width swept (100M drawn and the
    edges: 0, 1, 2^27, 2^28 - 1, parallel and crossing segments, faces seen edge on). The docs name what is proved
    at which width.
  - Assumes left, each classed: the hull's normals and offsets as iworld.c makes them from a body's doubles, (c)
    (unproven, a host conversion: the corpora's largest |n|^2 recorded beside it); the cast's points within the
    framing, (a); the radius >= 0, (b) (LP_ASSERT at the call).
- *Commits.* Hash-neutral: the rays, the walk, skips, ties and overlap (rows 1, 2, 5, 6); the distance and the shape
  cast (rows 3, 4, 6); the wheel's cast and the car on it (rows 7-9: iscene's sixth, the lab's car digests and the
  control's rule move together, nothing else); the close (the off-repo set, the 780 Ti). Per commit 3c's gate:
  `--full` at most 171.6 s on an incremental build (a cold build's stage reported beside it, never judged), asan,
  kernels --check, CBMC's 30, the joint proofs and 3c's sweeps on any kernels.lock change, -Wpedantic and the
  one-void-arm grep, lines at most 120.
- *Sent back (stop):* a bar missed outside grazing; a protected hash moving, or the sixth moving outside its commit or
  differing across workers or legs; a saturation or refusal on a corpus; core past 640, tests past 110, `--full` past
  171.6 s; a proof's counterexample at any width (a timeout is reported as not proved, never a stop: the sweep
  decides, a count differing on rerun a stop); a new lpnum.h helper or a mechanism beyond this list (asked first).
- *Moves to step 5:* phys.h's three calls on the integer backend (the dispatch, lpPhysFilter's categories, noPieces,
  pieces' indices as keys and their materials), their callers (wheel.c, gait.c, debris.c, blow.c, world.c), the
  overlay of a tick's topology edits (§3: casts see new bodies, not destroyed ones), lag 1's casts, the cast budget
  and the vehicles and rigs suites on the core (gate 5); the walk's speed to step 8 if row 10's tripwire fires.
- *At its close* (243d383, eaa042e, 6df4eb0, c331956; core 630 net since ccd8444, past 560, tests 90): rows 1-9 met at
  their bars (row 4 after the step fix and the pick, 0 of every bar on the 2,000 and a fresh 10,000; rows 7-9 50 of
  51 at 3c's, row 5's stop tick as 3c's); row 8 (the board's peak) unmet, §14; row 10's tripwire fired (step 8's
  bar). Hashes: iscene's sixth b39e51a5a3959c79 at 1 and 8 workers, the rest unmoved; the lab's car b13678aef8064713
  (wild db48496891e4fae0), bit-equal on the 780 Ti, the GB10 and llvmpipe. -Wpedantic: query.c and test_iworld.c 0,
  iworld.c 1 (2138, step 2's, a qualified array pointer, not undefined). On c331956's lock change only query.c's row
  moved: CBMC's 30, the 8 joint proofs, provewheel and sweepcircle and sweepsoft compile none of its files and were
  not rerun; the query rows' gate was run.sh's ubsan and sweep (sweepseg 1M and q4 clean, sweepray and sweepcast).

[h] Step 5 (the plan, graveyard step5-plan; the lead's rulings on its draft; docs only, no step 5 code before this is
pushed): phys.h on the integer backend behind a table of two, commands and reads after writes, the suites on the
core, [e] and lag 1. Projection first (graveyard step5-plan/measure: each suite's casts counted by kind, Box3D's tree
leaves as candidates, perf's Box3D share; the core's step taken at 6 times Box3D's, §11): the vehicles suite 0.27 s
on Box3D, about 38 s on the core, 37 s of it the tyre (153,517 candidates at row 10's 243 us); rigs 4.4 s, links
0.2 s (points and rays: 1.2-2.2 and 0.18-0.33 us a candidate); debris 52, world 75, stress 98, fracture 27 s, the
step's share most of it. So §13 gate 8's "asked first" fired and the speed comes forward:
- *5s, the tyre's speed (first, before 5a; funded from step 8's budget, brought forward: report 60, stop 80 raw net;
  tests 0, the harness off repo):* step 4's three candidates (the bounds cull of edge and side pairs against the
  running least, the squared compare off the pick's candidates, the pick triggered by a near tie) as a pure
  refactor, bit-identical or a stop: q4's digests, disc4's A/B on the 2,000 and the fresh 10,000 (fraction, normal,
  point, piece), sweepcast's corpus, iscene's six (b39e51a5a3959c79), the battery, the 28, the lab's car
  b13678aef8064713 on the GPUs; nothing rides along. A mutant per change, too aggressive, each caught by the A/B
  corpora (the cull without its tie margin or strict where it must not be, the squared compare in a form that
  overflows, the pick triggered at 0), else the case added or a stop; UBSan on the A/B runs 0; query.c's proofs
  rerun (CBMC's 30, ProveCastStep as recorded; a timeout not proved, its class as now). Bar: at most 20 us a
  candidate on row 10's one box (timed.py, best of 3, 1 worker); reported: the overpass at tick 64 and the tyre
  against one 128-edge fracture hull. A miss is a report with the profile, not a stop. Step 8's 3 times stays.
- *`--full`:* gcc-release and clang-release run every suite on both backends; gcc-asan runs the integer backend on
  icore, ihub, iccd, links, vehicles, rigs and systems; gcc-portable and gcc-assert stay Box3D's. 171.6 s holds
  through 5s and until 5a's commit that wires it, which measures `--full` (warm, incremental, best of 2): the bar
  becomes that x 1.1, at most 210 s; past 191 s goes to the lead before a bar is set. The integer backend's whole
  lpf_test under gcc-asan runs at each sub-step's close (the lead's verify job): 0 reports, else a stop.
- *CI (projected, measured at 5a before CI is wired; reported):* the native legs run lpf_test whole and serial in
  a 15-minute step: Box3D's about 116 s here, the integer suites about 300 s more here, 1.5-2 times that on a
  hosted runner: inside 15 minutes on the native legs, not under Rosetta (macos-x64-rosetta, 2-3 times slower
  again). The emulated legs (box64 default and strict, Prism) run the ladder, not lpf_test: the integer rungs at
  about 6 times Box3D's step under a 120-minute job. Proposal, as moon's: a leg whose job cannot fit runs the seam's
  suites (icore, ihub, iccd, links, vehicles, rigs, systems) on the integer backend and the integer rungs at 120
  ticks and compares its hashes across legs; the rest run all. Only a leg 5a's measurement shows cannot fit; a
  native leg projected past 12 of its 15 minutes, or Rosetta's subset not fitting, goes to the lead with the
  numbers before CI is wired (reports).
- *Sub-steps,* each closing on a report to the lead; 5b-5d's numbers sent before their code. 5a, the seam (650:
  report 600, stop 720): `lpWorldDef.physics` and `lag` in the def and the session; src/phys.c's table of two for
  phys.h's 80 calls; src/phys_int.c on iworld.h (dispatch 160, phys_int.c 330, iworld.c's missing reads and setters
  160); `--physics integer` on lpf_test, lpf_bench, the sandbox and coop.py; writes at once on both in 5a. 5b,
  commands and reads after writes (300, stop 360): §3's R5 on the core. 5c, vehicles, links and rigs (core 150,
  callers 60: report 200, stop 240): 3c's moves (the dispatch in wheel.c and link.c, the cast budget, parked
  chassis, wheels torn off, the stress loads, the steering ramp, the tyre's spin and pose), the pinched ball and
  the wreck on wheels. 5d, [e] and lag 1 (report 380, stop 450). Step 5: 1,500 lines, tests 600; the targets
  sum to 1,530: past 1,500 is a report, not a stop (each sub-step's stop stands; 5s is step 8's). Measured (l.1279),
  `git diff --numstat`, docs, kernels.lock and lab apart: 5a1 code 1,367 net, tests 1,106 (the plan's error: phys_int
  at 330, 4 lines a call, and hits put in 5a2); 5a2 holds the class table, spheres, joints, custom filters, rolling
  resistance and SetAwake(false), refused by name, always on, until it lands. Re-projected at 2.1 times: 5a2 about
  480 (230 ruled), 5b 630, 5c 440; with 5d′ as drafted (69), step 5's code comes to about 3,300 (1,714 on the books)
  against 1,500, tests 1,527 on the books against 600.
  phys_int refuses by name any step but 1/60 s in 4 substeps (5a1; rigs TestKitStands' 8): not funded in M12.
- *Row 8 (the board under driven wheels):* met before step 5 (below); step 5 remeasures it once through phys.h.

Rows (bars here, before any step 5 code or number; a miss a stop unless reported):
1. *Box3D unchanged:* its 28 hashes, iscene's six, the battery and q4's digests in every commit; Box3D's ladder
   through the table within 2% of 544c574's (timed.py, best of 3; a miss rerun at --repeat 5 before it stops).
2. *Each call on the core (5a):* a table test per call family on the twin's scenes: a body made this tick answers
   its def (mass, centre, inertia within 2^-24 relative), poses and velocities bit-equal to lpIw_Get*, the touching
   sets equal Box3D's on a resting stack and pile200 outside ties, hits and moves in the same order and count on
   the drop scenes outside ties, the queries as step 4's rows through phys.h. A tie, fixed here: a pair whose least
   separation on either engine lies within 0.1 mm + e_d of the speculative distance that decides touching, a hit
   whose approach speed on either lies within 1 mm/s of the threshold, or two reports at equal keys; ties counted
   per table and reported, a table past 5% ties to the lead before it is judged (a report). A fault injected per
   call family (a pose off by one unit, a touching pair dropped, two hits swapped), caught outside ties, as step
   4's: one escaping adds the case, or a stop. The centre's bar is half a unit of the body's grid (2^(e_r-24) m), not
   2^-24 relative: the core stores it on that grid, so correct rounding is the most it can meet (worst 0.4998).
3. *Reads after writes (5b):* §3's tests on both backends (split, cast and destroy in one tick; slot reuse across
   a step; a moving car's and a limb's hits); impact.c:1019-1041 and split.c:102-106 unchanged.
4. *The suites at lag 0 (gate 5):* every outcome and determinism test of links, vehicles, rigs, systems, world,
   debris, stress and fracture as written on the integer backend; a failure to the lead with its numbers (judged
   by the catalogue's rules, never in the test); mechanism tests pinning Box3D's internals get counterparts, listed.
5. *Lag 1 (reported):* the fixed list runs (stress, links, vehicles, systems, rigs, world, debris); failures listed.
6. *Determinism:* the integer hashes the same at 1 and 8 workers, gcc and clang, on every leg; the session names
   backend and lag; `--check-hash` (the kept hash against a full one every tick) on the integer backend on town,
   track and mech (structures and debris, wheels, limbs).
7. *[e] (5d):* compounds past 64 shapes (the cap at or above the engine's 3,123, else asked), the overpass recount
   on the core's own contacts (deferral measured, §11's price replaced), `Ghosts` at scale (the worst tick at 1
   worker within 10% of Box3D's step on it).
8. *Cost (a tripwire to the lead):* each suite's time on the integer backend beside its projection; past 3 times
   it, to the lead. No per-suite time bar; a test's timeout kills only a hang past 10 times.
9. *Row 8 (reported):* remeasured through phys.h, per engine, beside 4f25659's peaks (bar 0.029712377); a miss
   comes to the lead.
- *Hashes.* Box3D's never move; the integer ladder (bench/hashes.json) recorded at 5a's close, protected from
  then, each later move named in its commit.
- *Sent back (stop):* a Box3D hash moving; a 5s answer not bit-identical; a saturation or refusal uncounted; an
  integer hash differing across workers, compilers or legs; a sub-step past its stop; `--full` past its bar; an
  asan report; a suite failure without a named cause; a new lpnum.h helper or mechanism beyond this list.
- *Moves on:* islands, units and images (6); the catalogue's re-judgements and moon (7); the step's speed and the
  tyre's 3 times Box3D (8).

Box recycling moved from 2c to 2a (the toy's stack bars were reached with it, so 2a's boxes cannot be judged without
it), within 2a's cap. Step 1 came to 2,557 lines (3e468ae; core about 1,190, harness about 1,370: battery, row
generator, proofs, the GPU runner, `tools/kernels.py`), over its 1,600 with the lead's waiver: all 22 helpers kept
under gate 1. The later caps stand.

About 12,200 lines of core and seam, 1,500 of callers and 4,100 of tests; 104 agent-days, about 94 on the critical
path (N beside 1 and 2a; 3 and 4 beside each other after 2c).

Gates, and what sends the design back:

1. slangc's aarch64 release checked in the first hour (done in the probe; else the source build); the battery
   identical on all 15 legs and equal to the toy's (posDelta excepted at its saturation edge, §8); CBMC clean on
   every helper (six with weaker properties, §8); the compiler checks in force; and one
   real contact row compiled by Slang, run on the 780 Ti (potato-pc) and the twin, bit-equal. *Back:* a helper the
   subset cannot express is rewritten; if the subset needs more than the shim, §1 is reopened. N: the 28 hashes
   unchanged.
2. 2a, in this order: the push experiment (§4; done: the soft step); the range tests (§2; done); the hub tests on the
   serial solve (§5; done, the deck stands); the tunnelling and sinking tests (§4); stack10, the ramp, bounce and the
   chip at the toy's bars; settling with and without carried pair state; hashes equal at 1 and 8 workers, gcc and
   clang, x64 under box64; timed against Box3D on the same scenes (over 2.5 times: the lead hears first), the
   vectorised rounding priced. *Back:* if the deck does not stand on the serial solve, the plan comes back to the lead.
   - 2b: the hub tests with deferral against the serial bars, or a fallback chosen by measurement (§5); colouring
     priced; the recount. *Back:* no fallback holds the deck.
   - 2c: the narrowphase on the toy's corpus once (axis, ids, points outside ties); ghost-edge tests; hull chips at
     68 m/s, the box chip into the wall included (0 of 16 through, the hit reported, as in 2a); pile200 against the
     pit no deeper than Box3D's worst (§4's (c)). Met on boxes; the rest, and the chips and the seam again on real
     hulls, are 2d's.
   - 2d: pile200 with hulls at the sinking bound; the deck and the slab on hull rubble at §5's bars; the overpass
     recount rerun on the core's own contacts, its deferral measured in place of §11's estimate; the rest of [c].
     The recount moved to step 5 [e].
   - 2e: S15's seam on hull pieces by [d]'s rules. Met by A1 ([d]).
3. The twin reproductions of [b] at their bars: the gyroscopic term's (3a), the joints' and the mech's limb chain at
   0 saturations (3b), and the wheel row's (3c). The links, vehicles and rigs suites on the core, the pinched ball
   and the wreck on wheels move to step 5 (gate 5 runs every suite on the core). *Back:* a joint block that
   saturates on the mech's limbs gets row scaling, then a rethink.
4. 10,000 casts against Box3D: the same piece outside ties, fractions within 1 mm of travel ([f]'s rows 1-4, at
   tighter bands). The core's cast replaces `lpIcPlaneCast` in the car scene; the control is strict on all six iscene
   hashes again.
5. Box3D's hashes unchanged; every suite runs on the integer backend at lag 0, the links, vehicles and rigs suites
   among them, with the pinched ball and the wreck on wheels at §5's bars (from gate 3); the lag-1 list runs and its
   failures are listed; the reads-after-writes tests (§3) pass; the overpass recount and `Ghosts` at their bars [e].
6. `TestIntIslandAlone` and `TestIntHeldBoundary` (§6); an image restored into shuffled slots and re-stepped equals;
   unit growth against units.c's reported on the ladder. *Back:* nothing proceeds until a leaking list or sum is found.
7. Every outcome and determinism test passes at lag 0 (re-judged by the catalogue's rules); the squeeze seeds re-run
   (S5's 108 neighbours, C6b's seed 83, the track); integer hashes equal on the 15 legs at both worker counts; `moon`
   2^14 in CI as timed. *Back:* a row needing words the owner set goes to the owner.
8. Town, the overpass and siege at 1 and 4 workers within 2.5 times Box3D scalar and 1.5 vectorised; SIMD and scalar
   bits equal. *Back:* a miss goes to the lead with the profile; missing 2.5 at the end goes to the owner.
   The tyre cast and the ray at most 3 times Box3D (row 10's corpora, 1 worker) is a step 8 bar, judged, not a
   tripwire; M12 does not close with it missed. Its corpora: the one box and the overpass at tick 64 (every body, 1
   worker), the tyre and the ray each; if step 8's plan finds that unreachable it asks the lead first. If step 5's
   vehicles and rigs suites or `--full` cannot meet their caps because of the cast's cost, the speed work comes
   forward and is asked first.
9. The exit; the reviewers' proposals adjudicated.

### 14. Risks not priced

- *The servo's scheme (3b):* the core's servo makes its speed each substep and Box3D's path once a tick, so on an
  overloaded upswing the motors brake up to about 25 N m apart (row 4's stall); the harness's per-tick arm keeps the
  joint solve itself checked against Box3D.
- *The wheel's spring and tyre schemes (3c; rows 2, 5, 7 and 9b):* the core solves the spring implicitly and soft
  each substep, the stop every substep through lpkLimit, and the tyre per substep; wheel.c sets the spring's force
  explicitly from the tick's start, its stop at the tick's start (wheel.c:305), and its tyre once a tick on its own
  copy of the velocity, handed to Box3D as forces (across at the raised point). Row 2: the explicit spring alone
  lands inside Box3D's 19 (7.558 against 7.544-7.576 mm), so the core's -1.4 mm and its bounces (1 against 2) are
  the implicit spring. Row 5: the explicit-spring arbiter stops at 193 ticks, 31.814 m (Box3D 193, 31.810), the core
  at 226 (+1.34%). Row 9b, partly explained: at 3 m Box3D passes the stop by about 25 mm and rebounds about 25 mm
  higher; the late stop plus the explicit spring sit 7.3 mm past Box3D on each side (lowest 0.33914 against
  0.33175-0.33189, overshoot 0.38662 against 0.39388-0.39401); untested: a velocity-only stop with no bias in the
  tyre's iterations, the tyre's whole force over the tick. Row 7 (graveyard 5989d62): wheel.c's tyre verbatim in the
  arbiter slides Box3D's outer rear on every tick and carries its rear sum (-4117 / -5547 / -4954 N at ticks 9, 20,
  119 against -4128 / -5604 / -4962; the core -1053 / -1786 / -1269), so the core's rear axle carries a quarter of
  the side force and its outer rear does not slide; its path stays within 4.9 and 17.5 cm. A game moving backends
  sees less bounce on hard landings, a longer stopping tail and a rear that slides less in a turn.
- *An axle is a null mode (3c):* two wheels on one normal whose offset lies along dS (an unsteered axle) have
  r1 x dS = r0 x dS, so their across rows are one Jacobian (to the suspensions' heights): their difference is
  exactly null on the rear, near null on the steered front (the yaw parts differ by about s sin(delta)). No velocity
  sets an axle's split: the solve order, the circles and what the rows carry do, and only the axle's sum and the
  car's path are physical. Which wheel of an axle latches its sliding is partly the solver's path.
- *Wheels on dynamic ground (3c):* the index order holds on static ground only. A wheel on a dynamic body takes the
  lowest free colour, so it is solved first: row 10 in the core with the board (off repo, graveyard step3c-wheel)
  solves 3, 0, 1, 2 while wheel 3 is on it, 1, 0, 2, 3 while wheel 1 is, 0, 1, 2, 3 between. There the colours
  decide an axle's split; only the axle's sum and the path are physical. Measured there: the pairs at most 0.049 of
  the smaller limit (front, ticks 0-20) and 0.046 (rear, ticks 56-59; Box3D's 0.021 and 0.035); wheel 1 slides 15
  ticks against Box3D's 20 (85%; it does not slide on its board ticks 56-59, Box3D's does), recorded only: row
  10's bars are the reaction cap's (commit 4).
- *A dynamic ground's reaction (3c):* on a bound tick lpGroundReaction gives most / K_B( u ), set by the chassis's
  speed at the contact, the force's direction and the board's pose, not by the force's size; free, the tick's sum.
  wheel.c holds the ground's velocity at the tick's start through its tyre (wheel.c:452); the core moves B inside the
  tick (B's lever in the rows' mass), and its board's path differs with the spring, the order and the sliding
  (above). The cap is ported exactly (commit 4's lockstep) and on a near-static board the rows match the arbiter
  within 0.18%, yet the reaction misses Box3D's 19 by more than 1% on 17 of 25 ticks: up to +15% on wheel 1's
  ticks 56-59, which Box3D slides (total / limit 1.0, load 6.3-6.5 kN) and the core does not (0.47-0.52, load
  10.0-11.0 kN). Those used ground friction under the tyre on the board; at wood's (step 4) 12 of 25 miss, wheel 3's,
  on 3c's plane cast, and 15 on the core's cast (the F1'' build, graveyard 37b166a, before the step fix and the
  pick; wheel 1's ticks 57-59 too).
  A game moving backends sees boards kicked by the same cap and moved faster: the next item.
- *Boards under driven wheels (step 4; met, m12 row 8):* the core front-loaded the capped tick sum into the first
  substeps (the 10 kg board -2.47 m/s at tick 51's first); B now takes each substep's capped share (most / n), as Box3D
  integrates wheel.c's force h F a substep (wheel.c:568-569, solver.c:98-102), woken that tick (body.c:1380-1382).
  The tyre's rows are the chassis's alone, masses and exponents (wheel.c:456), the ground's velocity read at the
  prepare (wheel.c:441-442); B's mass only in its reaction's cap: a 0.216 kg board saturated 272 times, now 0 (0.216
  to 10 kg). Peak 0.00078 m/s sleep on, 0.0064 awake (bar 0.0297; Box3D's 19 0.0198 at t32, wheel 3 leaving it).
  Unexplained, given to row 5's spring: wheel 1 lands at 10.7 kN (Box3D 7.1), ~5% under after. Observed, unjudged:
  past row 8's window the rear tyre leaving the board kicks it (Box3D 1.54 m/s, the core 0.0032).
- *A wheel's reach (3c):* the contact is anchored on the ground body at Q8.24 x 2^e_r from its centre (128 m x
  2^e_r), as a joint's anchor: the host names the ground body under the wheel (the harness's tile: row 4 past
  z = 128 m on the first tile saturated 11,540 times before it did).
- *The joints' order (3b):* the core solves joints in its keys' priority order (§5), Box3D in their creation order;
  the chain of row 5 as built is 1.33 mm off Box3D's index order at tick 30, and Box3D itself moves 1.34 mm between
  the two orders (to 0.5 s). Row 5 is judged in the matched order (within 3e-6 m); index order in the core was
  refused (a Jones-Plassmann round a link).
- *The mass-ratio gap (3b):* a heavy body on light jointed ones opens the joints' anchors in both engines alike: row
  4's stall 4.77 mm (26:1), row 9's stance about 10 mm (the torso of 2247 kg on legs of 47-58 kg segments); judged
  against Box3D's 19 + 0.25 mm.
- *The rotation's diagonal (3b):* lpkPrepareBodies' 1 - 2 (a^2 + b^2), 1 less a rounded lpkSum2, reaches 2^31 in
  Q30 when |q|^2 rounds just above 1 or q lies on an axis (2 y^2 = 2.0), clamped by 1 LSB and counted (every pile,
  row 8's chain, row 9's stance). Not lpkShare's clamp: the lead's ruling, fixed, 0 saturations kept as a gate.
  Rounded once now (lpkMas with 1 as a product, below 2^62): it never saturates, and no scene's state moved.
- *The speculative limit (3b):* lpkLimit's gap c / h left the rate's format past 512 h m of rope slack or 2048 h rad
  of angle (a rope 3 m slack at 240 substeps a second; a hinge more than 4 rad from a limit), counted although both
  engines push nothing there. The gap and bias are int64 now and clamped, counted only where the clamp could change
  the impulse (an impulse left); proved off repo (provejoints.c: ProveLimit, ProveLimitSame, ProveLimitClamp,
  ProveRoundMonotone), no hash moved.
- *The contacts' speculative bias (3b, unchanged):* contact.c:536, 584 and 667 put s / h into Q9.22 (512 m/s); s is
  at most the grown margin, 2 cm + V / hz, so it leaves the format from a closing speed of 512 / substeps - 0.02 hz
  m/s (126.8 at 60 Hz x 4), below Box3D's 400 m/s cap and 1.9 times the fastest pair yet seen (68 m/s). Measured
  (graveyard step3-limit): 0 counts to 130 m/s, counted from 150, at :536 and :584 only; counted, never silent.
- *Energy from carried impulses (open):* a block born under a falling slab gains kinetic energy beyond gravity's work
  on every configuration that stands a stack, Box3D's included (3,294-13,005 J on the core, 5,043-24,965 on Box3D,
  §4); the bar that no step adds energy is not met, and the gate is Box3D's own rise. A fix would be a third
  mechanism in the warm start, not funded now. Box3D's time loss on a time of impact (§4) is kept on both sweeps
  (2c): it adds no energy of its own.
- *Launches faster than Box3D's:* the block born under the slab leaves at 1.10, 1.29 and 2.22 m/s against Box3D's
  0.28, 0.44 and 1.15 (§4's three speeds), inside the bar (the approach plus 1 m/s); the chip and ramp scenes report
  their launches against Box3D's.
- *Sinking at the floor:* in pile200 the soft step's deepest corners in the floor reach 2.4-4.9 cm (2.2-5.2 over 8
  seeds with the core's arm) against Box3D's 1.3-3.0 cm; the sinking bar (§4, 3 cm) is measured later in 2a, floor and
  box on box apart, Box3D beside them.
- *The remainder's convergence:* up to 16% of rows (an upper bound) in Jacobi on the tower's worst tick. Measured in
  2b; if it bites, R rises or the remainder takes two passes.
- *Grown margins:* false speculative contacts at speed (bumps sliding past corners), more rows and wider islands for
  fast bodies; grown now only for a pair fast by Box3D's test (§4).
  From step 5 never on a swept pair (§4). B40 after it: pit worst 3.4840 cm (seed 21) against the guard 4.5800.
- *Pairs born later than Box3D's:* Box3D's enlarged boxes (the hull's extent around each shape) make a contact ticks
  before the core's tight bounds do, so recycling's full collides fall on other ticks: a flat drop that Box3D catches
  from a recycled empty manifold (no points, then 2 mm in and pushed out softly) the core catches a tick early on four
  speculative points, and the other way round. Phase only, no bias found (§5's gauge, recycling off: equal); the phase
  rows are the drops from 4 to 9 cm (the slab at 5 cm: 0.197 rad/s against Box3D's 0.012). The owner chose (2026-12-02)
  not to match: recorded, judged by the equivalence. 2c's gate: the gauge reruns on hull boxes, every row gated, no
  exception, the swept rows included once the hull sweep is in. Step 1 met it but the swept rows by §5's mechanical tie
  rule, no hand list: exactly one row (the slab from 6 cm at e 0.1) passes only under it.
- *The pile's settled box on box:* not met at the sweep's commit (7a8bca3: against the pit 3.2100, seed 6, and 3.1790,
  seed 4, against 3.0326), met once static rows are coloured last (worst 2.2966, §4's tables). The settled box on box
  went 3.3285 (b0ce9d6) -> 4.1775 (step 1) -> 4.8135 (the sweep) -> 5.8248 (statics last, seed 4): 1.8 mm under its
  bar of 5.9986, rising at each step; box on box in flight 17.13 cm (seed 5), inside Box3D's worst of 23.36.
- *A fast box's arrival spin, an arm not adopted:* the arrival spin below is equal to Box3D's (18.0 / 12.3 / 47.1 in
  every phase) only with no grown margin against statics, which tunnels a grazing 5 cm ball at 68 m/s in 4 of 16
  phases (graveyard `research/2026-12-02-m12-2c-pit-arms`).
- *A fast box arrives spinning:* a turned 5 cm chip's grown row, a tick ahead of the wall, turns it: its largest
  angular speed up to the wall is 32 and 93 rad/s at 10 and 30 m/s on the core against Box3D's 16 and 12 (at 68 m/s
  the face's points now stop it at the wall, 1,324 rad/s on that tick against Box3D's 47 over the shot). 2c's hull
  sweep must act before the margin's row does, or the chip still arrives spinning. Not met at 2c step 2: with the
  hull sweep (2c step 2) the chip into the wall, its largest |w| from launch to the tick it is stopped, median / max
  over 16 phases, is 12.6 / 25.0, 7.7 / 30.9 and 60.6 / 703.7 rad/s at 10, 30 and 68 m/s, against Box3D's 18.0, 12.3
  and 47.1 in every phase; unchanged by the sweep, since the grown row stops and turns the chip before it runs (a risk,
  not a 2c gate: 0 of 16 through and the hit reported are R1's).
- *Ghost patches at scale (to step 5, [e]):* one rebuild at one worker on the overpass (2d, graveyard
  `research/2026-12-02-m12-2d-overpass`) takes 951 ms at tick 1 (227 static shapes, 927 patches) and 123-179 ms at
  ticks 40, 64 and 90 (45-53 shapes), against Box3D's whole step of 13-25 ms there. Two causes, both algorithmic:
  the reach is the sum of the bodies' extents, so every shape of a 224-piece static body pairs with every other
  (51,302 pairs at tick 1, 36 face pairs each), and every static is rebuilt when any one changes. Step 8 keeps only
  constant factors.
- *The hull seam (met at 2e):* §4. One slab's hop depends on the crate's numbering (0.0002-0.1150 m/s over 14):
  where a face's loop starts orders the clipped points that Box3D's reduction, with its pecking order, takes from.
  Box3D depends on it as much: over [d]'s 8 numberings one slab's spread is hop 0.114977 m/s on Box3D, 0.114969 on
  the core. Box3D catches on the same seam in every numbering (along 5.10-5.13 m, hop 2.06-2.44 m/s against one
  slab, 8 of 8; `research/2026-12-03-m12-2e-a1`): S15's known defect in Box3D, not the core's reference.
- *The rock pile's settled rock on rock:* the worst of 40 seeds is 11.44 cm against its bar of 12.1977 (94%), the
  tightest of 2d's margins; a later step that goes past it stops.
- *Asserting builds run one rock seed:* asan, assert and portable run the rock pile's seed 1 only (said in the test's
  output); every CI leg is Release and runs seeds 1-8, so the one-seed path runs only in a local `--full`.
- *Reruns owed:* at every later step's close and on any commit that moves the rock pile's hash, the 40-seed gate
  (0445df2) and 2d's off-repo runs (gauge-hulls, rock-t-rows, hubs-hulls, seam-hulls), cited in the commit or the
  close list; a fail is a stop, with no tuning.
- *The rock T at tilt -0.5 parts from Box3D at its second impact:* the core rests on its stem, Box3D on its side,
  19 of 19 each. Before 3a's gyro the grown margin turned off alone made the core match (graveyard 053291e); with
  the gyro it does not (eff7acb). The core follows Box3D to 4 digits through the first impact and the flight after
  it (to tick 34). At tick 35 its rock-ground contact pushes a tick early (height 0.26935 m and speed 3.3580 m/s
  against Box3D's 0.26849 and 3.3606, w the same), so the second impact differs: w (-0.97, -0.09, 1.96) after it
  against Box3D's (-2.28, -0.03, 2.50). Box3D's side does not depend on its gyroscopic term (19 of 19 at 0
  iterations). Its row is 7 (rock-t-rows records it only); the row's first item, at tick 35 on both engines: each
  manifold point's separation, the speculative threshold, the normal speed and the impulse, and the exact
  separation in doubles, to tell a defect (fixed in row 7) from rounding at a threshold (recorded).
- *Kernel families on the 780 Ti, paid (d01845e, 0f25f4b; §7):* the families are compared on the GPUs. Every
  family is bit-equal to the twin on potato-pc's 780 Ti, the Spark's GB10 and llvmpipe, on real dispatches of the
  rock pile and the deck on rubble and on in-contract wild draws, and from 3b the joints scene. The digests agree on
  all three (§7 has today's and why they moved at 3a: 94ae9f4, 05adecd):
  - rock pile: real 52e165fc0e0f2f97, wild 500b61aec207766c;
  - deck: real 61b58542d219c948, wild 5d16a7a33e2e9921;
  - joints: real 81884d9dec7e42a0, wild d44641078e6272a8.
  The contact push's own runner (lab/gpu/icore/rows.c) stays bit-equal too (tame fb6d6da14d341afa, wild
  8116dcbdc50e6d7a, at 1e88db3).
- *The GB10 miscompiles lpkIsqrt64 at x >= 2^62 (driver 68.328; graveyard e76976b):* there the result is
  floor( sqrt( x + 2^62 ) ). The second step of the loop drops r's bit 62, which the first step sets only when
  x >= 2^62.
  - Each op alone is right; the SPIR-V is plain ulong compare, add, subtract and shift. The 780 Ti and llvmpipe agree
    with the C.
  - No input below 2^62 differs out of 4.2 million sampled, among them 2^62 - 1.
  - The one caller (narrow.c:1229) passes c2 = |q1 - q0|^2. q0 is flipped to q1's side, and both come from
    lpkQuatNormalize, with |q|^2 within 2^60 +- 2^34 (prove.c:189). So c2 <= 2^61 + 2^35, out of the range's reach.
  - Only an out-of-contract (non-unit) q1 shows it: `icore_families --raw-q1`.
  - The lab harness is the guard against this class: `icore_families` reruns on the three GPUs whenever the GB10's
    driver changes.
- *The GB10 loses lpkDivQ31's dividend when n and k are both constants (driver 580.82.09; graveyard 40418f7):* a
  constant r = |n| 2^k >= 2^32 seeding the loop gives a wrong quotient, mostly 0. With n or k at run time it is right,
  and the 780 Ti and llvmpipe agree with the C. lpkRecip's one call, the wheel's spring (joint.c:611), was the only
  such call, and the car's lab showed it. r takes `| ( ud >> 32 )`, 0 in contract: the C is unchanged.
  Possibly the same class of fault as lpkIsqrt64's above (a 64-bit loop value lost), unproven.
- *The GB10 miscompiles a 64-bit select of a constant whose high word is not 0 or -1 (580.82.09; graveyard b8788f1):*
  lpkFloorTerm's clamp ends (contact.h:211) come back as their low word; only the lab's wild draws reach them. The
  lab runs a probe on each GPU (lab/gpu/icore/select64.c): a device that fails it is a known-bad driver, its
  differences printed and excused; it counts again when its driver passes. The 780 Ti and llvmpipe pass.
- *The grip circle, not proved (3c):* lpkClampLen3( (fy, fz, 0), m ). With |f| >= 2^31 a saturation is counted
  (857,964 of 857,964 drawn), the limit 2^31 - 1 among them: f comes back unchanged, counted (13,259 of 13,259).
  Below, the contract is the rounding's: a component grows by at most 2^-24 m + 2, the result lies within the limit
  to 2^-16 m + 2, and inside the circle it is f unless f lies within a band of the limit. CBMC proved neither part:
  the band as d = 2, 2^-28 m + 2 and 2^-24 m + 2 each timed out (EXIT 124 at 7200 s; d = 2 is expected false, an f
  5.07 units inside moving). The evidence is a C sweep alone (graveyard step3c-proofs, `run.sh sweep`): 20M draws
  of |f| < 2^31 over every limit, none uncounted outside the rounding; 16.6M just inside, 2576 moved, the deepest
  5.07 units or 0.878 of 2^-28 m inside. The car reaches |f| <= 37,141 and limits 3,432-15,679. A decomposed proof
  (by m's exponent, or a narrower model) is step 9's or the owner's formal work.
- *The soft spring, not proved (3c):* is = 2^54 / (2^24 + G K) exact in [0, 1] and the impulse push-only, or a
  saturation counted, for G in [0, 2^30], K >= 0 (both unproven: the car's G 582,542,222, K 21,550,054-23,441,244),
  any x, old >= 0 and any shift: CBMC timed out (EXIT 124 at 7200 s). A C sweep of 40,081,920 cases (the edges
  crossed, then random) finds each counted or holding, none neither; its mutant (the bound one unit lower) fails.
- *The queries' proofs, not proved (step 4; Kissat, 30 minutes; each class (c), the sweeps the evidence):*
  ProveRayPlane (|t den - num 2^30| <= 3 |den| + 2 |num|) timed out; sweepray 41,301,516 cases, 0 fail, its mutant
  fails. ProveSegments (never over, the band below) and ProveSegmentsSafe (no undefined behaviour, s and t in [0, 1])
  timed out, their mutants too; sweepseg 139,315,991 cases under UBSan, every bar 0, its mutants fail; sweeppt 10M.
  ProveCastStep proved on the old advance (1751 s) and timed out on the step fix's; the 2 h rerun on the derived
  gap (13 2^27) timed out too, final; it assumes the distance a lower
  bound (lpkSegments' never-over: the sweeps), lpkRayPlane's contract (sweepray) and the gap's bound (derived, [f]);
  q4's rows 3 and 6 (24,337 and 16,998 stops), the 2,000 and the 10,000 0 over, sweepcast the same.
- *The sweeps as proofs:* a kernels.lock change reruns `run.sh sweep` beside the proofs: the same counts, else stop.
- *A hull pivots on its manifold:* in the rock pile a rock rocking on a pit corner sinks a vertex outside its
  manifold, 7.03 cm on the core and 4.65 cm on Box3D (diagnosis D), inside the 40-seed gate.
- *No gyroscopic term (to plan row 3):* Box3D always runs one Newton iteration of `I (w2 - w1) + h w2 x I w2 = 0`
  (solver.c:104-140); the core integrates w unchanged. Every body with unequal principal inertias turning off its axes
  drifts from Box3D's (slabs, chips, every fracture hull in free flight, compounds): a free L spun at (3, 1, 5) rad/s
  keeps it on the core, Box3D's turns to (2.26, 2.66, 4.72) in 2 s. Its centre moves as Box3D's.
- *A sphere in a compound* is refused by an assertion in `lpIw_AddBody` (with anything, or a second sphere): the
  engine never makes one (world.c:729-740).
- *Reports by collider:* the core has no hit events, filters or piece indices yet; when the backend gives them (step
  5), they hang on the collider, which already keys pair state and carries its own material. The core samples a point's
  approach speed at every prepare (+0.0% a step), Box3D only for restitution or hit events (contact_solver.c:146-148);
  the solve reads it only above 0, and the reports are gated per shape: a drop on restitution 0 hits (`TestIworldHits`).
- *Manifold copies:* each row kernel copies its manifold in and out (the subset has no pointers), 5.9% of the deck's
  time (§11); step 8 prices it.
- *Hull size:* a physics hull may have 128 edges (phys.h:180), the toy's at most 24; the edge query is quadratic.
- *V4 at large ratios:* the toy's ratio scene lost 1.43e-4 m at tick 1 under 2,000:1, untraced; the overpass has 1e8.
- *The lag and stress loads after a snap* ("the mechanism is not pinned down", the lag verdict): at lag 1 only, listed.
- *Key collisions* in fracture cells are counted, not prevented; slangc is pinned to a release.
- *Fixed (5b-2, a joint on built bodies):* `lpPi_CreateJoint` made both ends again (`lpIw_Remake`), so the core did not
  recycle their pairs the tick after, where `b3CreateJoint` leaves them; it now builds only an end not built yet (a
  shapeless anchor, empty). `TestIphysJointRecycle`; row (d)'s joint moves neither hash.
- *Fixed (5b-2, a body made again in the hash):* a row whose body carries `LP_IW_REMADE` hashes one word more
  (`lpPiRowHash`, only when set), as Box3D's contact flags carry `b3UpdateBodyMassData`'s cleared
  `b3_relativeTransformValid` (body.c:1043): a mass update alone (a promote, debris.c:435) moved Box3D's hash only.
- *Unguarded (5b-2):* a phys.h shape added or removed with no `UpdateMass` before the step stops the core recycling
  the body's other pairs that tick, where Box3D keeps them (its shapes are made with `updateBodyMass` false,
  phys_box3d.c:943, 981); every engine caller updates the mass first (`lpApplyMass`), and rubble, the one that does
  not, is static (never `LP_IW_REMADE`). Row (d)'s "shape gone 0x12/0x10": the core's bodies category moves too (its
  mass at the destroy, Box3D's at `UpdateMass`).
- *Fixed (5b-2, pre-5b): a recreated shape.* Box3D's `b3DestroyShape` destroys the shape's contacts (shape.c:511), so
  a piece whose shape is made again (a tier change, `lpRecreateShapes`) starts its pairs bare, a touching one's bodies
  woken (contact.c:475); the core's Rekey carried them by piece, and a sleeping stack whose middle box went Light hung
  in the air. It drops them now (`fresh`); `TestIphysRecreate`. A mass update alone keeps both, as Box3D's.
- *Fixed (5a2, the wake):* a sleeping ball touched by a rolling ball woke two ticks before Box3D's: the core's
  sphere pair kept a speculative point within the margin, Box3D's b3CollideSpheres (convex_manifold.c:445) only on
  overlap. The pair now touches on overlap only; TestIphysRolling's row (h) meets its bars (at rest 75 on both).
- *Fixed (5a2, the ball as A):* a ball that was collider A against a hull drifted from Box3D (0.885 mm at tick 40):
  Box3D recycles a hull-sphere pair with the hull as A (contact.c:132, 159), the core now tests it so (narrow.c's
  swap); TestIphysRolling's row (j) meets (b)'s bars.
- *Fixed (5a2, the ghost rule):* debris TestBallsLand failed on the core (25 bodies awake at 5 s, 2-5 cm into the
  ground): fragments born in the stone wall had their contacts on its covered faces refused and sank. A point is now
  refused only while the body is at the seam's outer surface (§4); it passes, 0 awake, 6 frozen below 0 at the wall's
  front foot (lowest -0.0258 m, Box3D 10 there, lowest -0.0075): rubble frozen at rest where Box3D leaves 9 of its 10,
  on the ground's patch under the footprint, which has no flat side: their points are always kept, the rule never
  decides them (at 2 bands the run differs elsewhere: 8 below, lowest -0.0137).
- *Not proved (5a2, the ghost rule):* ProveReachEqual, lpkReach's result equal to ProveReach's sums floored and
  saturated, timed out (> 20 min; the kernel reads its side at a symbolic index); it rests on review,
  `TestIworldGhostReach` and its four mutants, in the class of ProveRayPlane and ProveCastStep.
- *The proofs' assumptions, unit-ish vectors (each component within 2^30 + 1024):* ProveSweep's axis, ProveGhost's
  normal, ProveReach's side normal in the other body's frame (lpkMulTV of the frame's matrix, any unit-ish columns).
- *M12.1 (step 8), the wedge's order:* a body wedged between two statics is pushed by their two rows in the reverse of
  Box3D's order (hash priority, 3b row 5): its first ticks swing the other way (a ball in a seam 8.1 mm down, Box3D up).
- *M12.1, 2e's seam handling in the wedge:* order-dependent: with the ground added after the wall, a 1 cm ball at its
  foot settles out of it at (0.0199, z 0.3200) against (0, 0.2900) without patches (`TestIworldGhostWedge`).

### 15. Open questions for the owner

None now. The rulings that must not break hold: small debris two-way (deferred reaction keeps every impulse, balls
solve against every class), own hits at once and inputs never delayed (lag 0 by default). The one that may: the twin
missing 2.5 times at the end, which goes to the owner when step 8 measures it.
