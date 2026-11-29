# Roadmap

Principle for every milestone: **buy performance headroom first, then spend it.** A full game means a large map,
several destructible cars, and containers of sloshing volatile reagents, all at once. Every milestone logs its
before/after numbers in [perf-log.md](perf-log.md).

The direction since milestone 7 (agreed 2026-09-30, [multiplayer-research.md](multiplayer-research.md),
[goals.md](goals.md) "North star"): lockstep multiplayer on a simulation that is deterministic from the ground up, and
Box3D replaced by a block-scaled integer rigid-body core that runs on the GPU with a bit-identical CPU twin.

The owner's aims (2026-11-27, [goals.md](goals.md) "The aims"): large-scale destruction, in co-op, on low-end GPUs,
feeling instant. Determinism is for multiplayer sync: lossy tricks that change behaviour are welcome as long as every
machine takes them identically.

Standing practices:
- the lead agent decides and proceeds within those aims, with a lot of autonomy (the owner, 2026-11-27). The owner is
  asked about spending money, hardware and changes of direction;
- development happens on Linux (`spark-d683`, aarch64) since 2026-11-27. Windows machines are test targets, reached
  over ssh with binaries cross-built here: `potato-pc`, the floor machine (an i5-4670 with a GTX 780 Ti), and the
  owner's NVIDIA gaming laptop;
- every milestone ends with a short simplicity pass by an independent reviewer (seams first: a subsystem behind a clean
  boundary with its own outcome tests can be swapped whole). Currently that means Claude Fable 5.2 for the hardest
  reviews and design work, and GPT-6.2 Sol through the Codex CLI as the second opinion. Cheap mechanical checks go to
  flash models (DeepSeek v4.1 Flash, GLM-5.3 Flash) through pi;
- performance is measured at 1, 2 and 8 workers here and on the floor machine (4 cores, Kepler GPU);
- the `determinism` CI runs on every push to `sandbox`; `master` is fast-forwarded to `sandbox` after each milestone;
- every push range is checked for game names first (the games live in their own private repository).

Order (one at a time):
1. Chunky fracture + debris tiers (done)
2. Toppling and stress points (done)
3. Breakable links and assemblies (done)
4. Stress at scale (done, but for step 6 if measurements ask for it)
5. Articulated objects and systems (vehicles first) (done)
6. Creatures and mechs (done)
7. Deep research: destruction engine architecture (done), closed by determinism hardening
8. The physics seam
9. The outcome catalogue, the engine surface and a seams-first review (done)
10. Commands, hashes and the first co-op (done)
11. The arithmetic decision (a spike)
11a. Exact fracture geometry
11b. Cutting and chopping
12. The core with its CPU twin
13. The core on the GPU
14. The snapshot
15. The character controller and the bubble
16. Networking
17. Profiling and a performance review
18. Large-map physics zones and persistence
19. Creatures, part 2
20. Dents (cars and armor)
21. Art polish and demo views

## 1. Chunky fracture + debris tiers

"Cooking the books": the fracture detail is real, but most fragments become cheap objects. A log shot through leaves
cosmetic splinters and two rough ends of a handful of triangles each.

Done: the tiers (puff, ghost, light, full), rest states, shoving and the budget ladder are described
in [architecture.md](architecture.md) ("Debris tiers"); numbers are in [perf-log.md](perf-log.md).

Grabbing or launching a piece promotes it to full. Over budget, debris is demoted down the ladder instead of
popping.

## 2. Toppling and stress points

Done: a quasi-static stress solve on each structure's bond graph (`stress.c`, see architecture.md), joints (mortar,
dry, nails, solid) with their own strengths, strain so joints creak before they give, and toppling that emerges from
no-tension joints (the tower felling test). Also done: slender pieces snapping mid-span, resting loads, and the
masonry pattern (brick walls are one solid piece until hit, then break along their mortar). The ruins scene shows
structures failing where they are weak: a dry arch falls without its keystone, a colonnade drops the two lintels on a
lost column, and a balcony near its limit breaks off after one round at its root (`scripts/ruins_demo.txt`).

Structures solve in parallel, each within its own share of the step's budget (perf-log, "parallel stress solves"),
so big events (buildings falling onto buildings, barrages) keep collapses prompt without stretching the step.

Open, taken up when measurements call for them:
- one very large structure (1000+ pieces) still solves on one thread within its share: the k-hop patch (re-solve only
  near the damage; milestone 10 makes it stress's finite speed of propagation) or a parallel K·x with fixed partitions;
- ground joints, so whole walls can overturn off their foundations;
- slump (a structure that sags into a new rest pose instead of cracking), mortar relief, creak sounds.

The earlier notes below shaped it.

The idea is snapshotted stress that is checked only where things break.

- **Local re-check.** After a break, re-check a neighbourhood only (k bond hops or radius R around broken bonds).
  Skip sleeping and frozen pieces.
- **Moment check at a cut.** For the part above a damaged layer, compare the weight N and the offset e of its
  centre of mass with the support polygon of the bonds crossing the cut. Masonry rule: once e leaves the polygon,
  break the tension-side bonds first. The upper block becomes a dynamic body resting on a hinge edge, and Box3D does
  the toppling.
- **Snapshots, recomputed lazily when topology changes near damage:**
  - a bridge / articulation-point index (Tarjan, O(V+E)); breaking a bond that is not a bridge can never split a
    body, so the flood fill is skipped
  - per-bond supported mass (dominators rooted at the ground), for O(1) load checks
- **Persistence.** A bond must stay overloaded for a few steps before it breaks. This reads as creaking and spreads
  the cost, as in Red Faction: Guerrilla (a layer fails when its strength is less than the weight above it), NVIDIA
  Blast (iterative solver carried across frames) and vox3D (strided analysis).
- **Sudden loads** (landing debris, a truck on a bridge) come from hit-event impulses.
- **Upgrade path:** a Blast-style iterative solver (compression, tension and shear per bond) on a reduced support
  graph.
- **Context:** Dennis Gustafsson has been prototyping "stress analysis" for Tuxedo Labs' new engine (Aug–Sep 2026,
  "one building at 60 fps", algorithm undisclosed; the solver is "inspired by Erin's work").
  https://x.com/voxagonlabs/status/2092992959507570923

## 3. Breakable links and assemblies

Done: links (`link.c`, see architecture.md; "links" because `lpJoint*` already names bond joints) are Box3D welds,
hinges, ball joints and ropes between objects.
- They tear under load, creaking first. Loads are polled after each step, not taken from Box3D's joint events, which
  miss overflow-coloured and sleeping joints.
- Blasts damage them; the rifle can cut a rope.
- They outlive their pieces: through a split, the joint is rebuilt on the new body; through a fracture, the end
  moves to the cell holding its anchor; if that cell is blown out, the link breaks.
- Structures carry what hangs on them in their stress solve.
- "Fairy dust" (`gravityScale`) survives breaking.
- Linked bodies never freeze or count against the debris budgets, and neither does what rests on them.
- The yard scene (`scripts/yard_demo.txt`): a cart of volatile crates rolls into a wall when its rope is cut; a sign
  swings on its last rope; a drawbridge falls open; a door is blown off its hinge; a porter's rack of flasks is there
  to carry.

Open:
- wheel and slider links, and driving (vehicles milestone; Box3D's wheel reaction force is marked "probably wrong");
- segmented ropes and chains (one distance constraint per rope for now), buoyancy, link sounds;
- a grab that follows its piece through a fracture (the sandbox's grab drops then).

## 4. Stress at scale

Why: the per-structure stress budget (10k bond-iterations per step) caps practical building size. The keep (1973
pieces, 6296 bonds) gets one iteration per step: a hole in its wall takes about 1600 steps to settle, and every
solving step rebuilds the whole system. The goal is that a big building decides a local hit in about 8 to 15 steps
and degrades gracefully under a barrage, deterministically.

The idea (reviewed by GPT-6-Astra and Fable): reduce a structure to its load-bearing skeleton. Plausibility beats
causal consistency: fidelity may vary with load, as long as the engine stays deterministic.
- **Rigid clusters as super-nodes:** groups of lightly loaded pieces move as one; assembling their bonds gives
  exactly `PᵀKP`, so the existing kernels, preconditioner and conjugate gradient run unchanged.
- **Solve for the change, not the state (the Δ-form):** keep the last exact solution and solve only for the
  correction, so rigid clusters bias the redistribution, never the far field.
- **One residual pass as the meter and trigger:** after a reduced solve, one pass over all bonds gives each
  cluster's leak; a cluster that leaks too much dissolves and the solve reruns.
- **Who stays fine:** changed pieces and their neighbours, anchored and slender pieces, and both ends of any bond
  near its limit (so a lintel is never swallowed).
- **A fidelity ladder** chosen per structure from counts (L0 graph only, L1 local patch, L2 patch plus clusters,
  L3 exact), with an **audit queue** that re-solves provisional structures exactly once things calm down, and an
  age cap so chaos cannot starve it.

Steps (each measured in [perf-log.md](perf-log.md)):
0. The keep scene, settling at load, sweep bonding, the solver hash (done).
1. Split the solver out of `stress.c`, cache each body's system while it solves, the slender check over incident
   edges (behaviour-preserving: hashes identical; done).
2. Change tracking per piece, warm starts for fracture children, liveness (a request never drops a solve in progress,
   patience counts across restarts), a per-node convergence test, weakened joints judged from stored forces (done).
3. The reduced assembly and the Δ-form (done: behind a partition; nothing clusters yet).
4. Large structures take L2; clustering from exact results; drift tests against the fine solve (done: a local hit on
   the keep is decided in 12 steps instead of 41; a breach or cannon hole redistributes widely, dissolves most
   clusters and falls back to a fine solve, which the budget still starves).
5. The ladder and audits under pressure (done: the budget shared by the structures that want it, provisional judgements
   audited exactly when calm; a patch level with the far field pinned was tried and dropped, the oracle showed it
   breaking joints it should not).
6. If settling or audits dominate: a nested-iteration settle and a two-level preconditioner (not needed yet: settling
   the keep takes 65 to 75 ms; moved to the profiling milestone with the cost of an iteration itself).

## 5. Articulated objects and systems (vehicles first)

Why: vehicles, cranes, mechs and monsters are one problem. Each is pieces and links whose function depends on which
parts are still attached and still fed: a car stops when its engine or fuel line goes, a mech limps when a knee
loses power, a troll hobbles on a stump. This milestone builds the shared foundation and proves it on cars; the next
one puts creatures on it.

Three layers:
- **The body:** pieces and links, as today. Muscles are capped motorised joints (a velocity servo on Box3D's hinge
  and ball motors: it holds up to its cap and sags past it, which is the limp). Stress on moving bodies ("inertia
  relief": loads balanced against the body's own acceleration) so a crash tears an engine off its mounts.
- **Systems:** parts carry up to 8 channels (fuel, power, steering; later blood, nerve, hydraulics), some parts are
  their sources. Supply is reachability from the sources over intact carrier bonds and links: a flood fill, run only
  when a carrier's topology changes, integer and deterministic. A source is live only if what it needs is supplied
  (fuel feeds the engine, the engine powers the steering). Vitals fall out of it: a vital part is a source (engine,
  heart, power core) or a carrier on every path (a spine). Detonators belong to parts, so a fuel tank blows alone.
- **Capability:** a summary each client reads (for a car: which wheels are attached, grounded, driven, steerable, and
  the engine's power), recomputed on change. Physics does the rest.

Decisions:
- **A wheel is a link** with one end on its mount piece and no Box3D joint, so it follows fractures and splits, takes
  blast damage, strains and tears off like any link. Suspension is a shape cast (a rounded disc), the tyres a small
  impulse solve per body (friction circle, fixed iteration count, link order). No wheel bodies, so no mass ratios
  across joints. A wheel that comes off spawns a physical wheel. Box3D's wheel joint is the fallback.
- **Controls are persistent, hashed state** (`lpWorld_SetVehicleControl`, `lpWorld_SetLinkTarget`), recorded only when
  they change.
- **Identity lives on each piece:** the object's user id, its part index and tag, its channel masks; fracture
  children inherit them. The core never interprets tags.

Steps (each measured in [perf-log.md](perf-log.md)):
0. This reshape.
1. Wheels and vehicles in the core: the wheel link, the cast, the tyre solve, wheels spawned when lost; stability
   tests at 40 m/s, full lock, kerbs, slopes and hard landings (done: about 3 us per wheel per step).
2. A track scene, a drive mode in the sandbox (chase camera, recorded controls), scripted drivers for the bench
   (done: three box cars lap a ring road with kerbs, crates, a hump and a plank bridge in 22 s; the 'track' rung).
3. Part identity and part detonators (done: a fuel tank goes off alone; objects' detonators and every hash as before).
4. Channels and supply (done: a cut line goes dry in the same step, an engine without fuel makes no power, half an
   engine gives half, a hose carries fuel between objects, a car coasts once its engine is knocked off).
5. A car kit (frame, sheet-metal panels on bolts, glass, engine, fuel tank, steering box) and crash calibration (done:
   with step 7's stress on moving bodies, into a brick wall at 10, 20 and 30 m/s the car keeps 96, 79 and 75% of
   itself, and its power only at 10 m/s).
6. Muscles (motorised links, with a patch for Box3D's revolute torque getter) and a crane on the structure stress path
   (done: servos hold to their cap and sag past it, go limp unfed or brake, survive a rebuild; the track's crane loads
   its tower's footing three times harder with a 2 t load than a 400 kg one).
7. Inertia relief: stress on moving bodies, triggered by load spikes (done: measured acceleration, pinned where struck;
   a car into a wall at 30 m/s loses its engine and front wheels and keeps its cabin, at 10 m/s only a bumper).

8. Wrap-up: docs, the agent map, the memory note (done).

Deferred: pools (blood, fuel, hydraulic fluid) to milestone 6; crumpling to dents (now milestone 20).

Open:
- car-on-car crashes: Box3D sweeps only against static bodies, so two fast cars could pass through each other; not
  measured yet (an `isBullet` flag per vehicle if they do);
- Box3D's wheel joint stays unused (the fallback if the shape-cast suspension ever fails a case); its force getters
  are wrong (PATCHES.md);
- the track's box scenery is placeholder art; a real track and AI drivers belong to the game.

## 6. Creatures and mechs

The hexapod mech first: statically stable, so losing a leg means planning a new gait, and a procedural gait looks
right on a machine. It is car-sized (a 2.5 x 1 x 3 m torso, about 3 t, 2 m legs, 2 to 3 m/s) and its front legs double
as arms: they stomp, and a claw grabs what it touches. Everything it does adapts to damage by itself.

- **Rigs, in the core like vehicles:** a rig creates no physics. The kit makes the leg segments and joins them with
  motorised hinges; `lpCreateRig` takes limbs, each an ordered chain of 1 to 3 of those links from the torso outward
  and a foot point. It never names a body (the torso is the body holding most root links). Controls go in as
  persistent hashed state (`lpWorld_SetRigControl`, `lpWorld_SetLimbTarget`), a capability summary comes out.
- **Kinematics:** from the links' end frames and measured angles, so it survives splits and joint rebuilds. IK is
  damped least squares on the chain as it is (fixed iterations, warm-started, limits clamped): stumps and strikes need
  nothing special. The servos get a feedforward speed from the next step's pose, so a clamped leg does not drag the
  others.
- **Capability per limb:** attached, the intact chain, its strength (the weakest link's cap over its maximum), its foot
  (after a break, the far end of the last segment left: a stump walks as a peg), its reach.
- **Gait:** stance feet stay where they actually are (slip is accepted, never fought) and the torso is pushed toward
  its pose a step ahead, level, at a height that drops as strength does and as the shortest leg requires. A free gait:
  the most stretched leg lifts if its neighbours are planted and the centre of mass stays over the other feet with a
  margin, which makes a tripod on six legs, a ripple on five and a wave on four with no replanning. Below that every
  lift fails the check, the body drops onto its belly skid and crawls. Footholds are cast like wheels. A standing mech
  sleeps.
- **Impairment:** pools (hydraulic fluid, blood, fuel) on source parts, drained by leaks in proportion to the carrier
  volume lost (chips shot out of a line leak a little, a severed leg a lot), feed their channels in proportion; nerves
  are a channel a motor needs (unfed, limp); damage at a joint jams it (slower, and it sticks).
- **Maimed attacks:** a limb target takes a limb out of the gait only while the rest keeps it balanced, so a maimed
  mech loses its strikes on its own; a weak swing hits softer on its own, since impacts take their damage from
  impulse. A grab is a weld: lose the claw and the load drops.
- **Bones:** the legs solve their stress; a cracked femur snaps on landing.
- **Not doing:** collision groups (a mech's own debris would pass through it), phase tables, analytic IK.
- **Later:** bipeds (a capped upright assist whose cap shrinks with capability; hopping), a repertoire of gaits
  searched offline in our own deterministic sim, learned policies trained with random damage.

Steps (each measured in [perf-log.md](perf-log.md)):
0. This reshape.
1. Kit physics and the rig core: the kit's bodies and servos standing (a substep sweep first), kinematics, IK,
   capability, feedforward and a tear ratio per link (done: it stands on 4 substeps with its servos at gain 4, sags
   1.5 cm and sleeps after 3 s; IK to 0.03 mm; a crouch lands within a millimetre; 11 us a step).
2. Gait: footholds, stance and swing, the free gait, the idle latch; walking straight, turning, slopes, steps, stopping
   (done: a tripod at 2.27 m/s with 1 cm of drift over 23 m, 82% of that up 15 degrees, 0.4 m steps; legs padded with
   inertia (`lpObjectDef.inertiaRadius`) so Box3D holds their joints; 13 us a step).
3. The mech scene, driving a rig in the sandbox (walk events; reach and grab come with strikes), the 'mech' rung
   (done: the patrol goes round its yard, over a step, rubble and a hump, in 58 s; V takes the mech, WASD/QE/C).
4. Damage adaptation: lost legs, pegs, weak legs, crawling (done: on five legs 41% of its pace, on four 11%, on three
   or one leg left on a side it crawls; a peg walks level; a weak leg lowers the body; the kit gets its systems and an
   armored hull, `lp_armor`).
5. Pools, nerves, jam (done: a cut line leaks its share of the pool a second until its seal closes, following the model
   to 0.01%; the mech loses a fifth of its fluid with a leg, and bleeds dry and collapses with its valves stuck open;
   a jammed joint turns at half speed at half health and holds unfed).
6. Strikes and grabs (done: a reaching limb leaves the gait only when the rest keep it balanced, reaches within 7 mm,
   stomps 4 times harder whole than at half health; a claw grabs and lifts 200 kg; F and G in the sandbox, reach and
   grab events).
7. Bones and landings (done: the kit solves its stress; femurs are welded halves (`lp_jointWeld`) a blast cracks and a
   landing snaps; hard hits jolt the bodies linked to them; the torso is solved twice a second walking; a falling rig
   follows its torso down instead of springing back up).
8. Wrap-up: docs, the agent map, the memory note (done).

Deferred: cosmetic drips where a carrier link broke.

Open:
- a hard landing rebounds at up to Box3D's `contactSpeed` (3 m/s), which pushes sunken soles back out of the ground; a
  lower world setting would change every scene's hashes, so it waits for a reason beyond the mech;
- the damaged gaits move by about 5% with small changes to the kit (a sole's mass, its shape): their tests keep a
  margin under what the gait asks (five legs make 70% of the half pace asked);
- the sandbox's strike aims from the chase camera's fixed view, so a leg strikes the ground ahead of it or what the
  crosshair is on; aiming belongs to the game;
- the kit is placeholder art; bipeds, hopping and learned gaits are under "Later" above.

## 7. Deep research: destruction engine architecture

**Done (2026-09-30):** [multiplayer-research.md](multiplayer-research.md) is the decision record, with the evidence in
[research/](research/) (ten tracks, a synthesis, a red team).
- **The model:** convergent lockstep. Every machine runs the whole simulation from one command log; the host relays
  inputs and keeps the clock; the local character is predicted outside the deterministic world; per-object hashes
  localise a divergence and the host repairs that object.
- **Determinism on the CPU** holds across Windows, Linux and macOS, x64 and ARM64, five compilers and three x64
  emulators, once three hazards of ours were fixed.
- **The GPU can join the simulation in block-scaled 32-bit integers,** bit-exact on NVIDIA, Intel and a CPU twin, at
  1.16 to 1.35 times the float solve's cost; replays survived an NVIDIA driver update.

**Closing step: determinism hardening (L0).**
- the cross-platform CI (14 legs, per-tick hashes), on every push to `sandbox` and `master`;
- portable maths only: `lpCbrt` and Box3D's trig instead of the C library's `cbrtf`, `sinf`, `atan2f`, in the core
  and the scenes; gcc gets `-ffp-contract=off`;
- what the physics engine reports is acted on in our own total order (freeze candidates, hit events, contact loads,
  cast ties);
- the hash covers the ghosts' landing plans, detonators' armed flags, wheel spin and the limbs' depth and tip cache;
- the floating-point control word is guarded (`lpFpGuard`, a Box3D scheduler patch) and the arithmetic self-tested
  (`lpDeterminismSelfTest`);
- float-to-int through a clamp where unbounded; no NaN in state (asserted); no random draws inside one call's
  arguments or one initializer;
- the sandbox records exact floats (`%.9g`) and can delay walk and drive events (`--input-delay N`) for the owner's
  feel test of a predicted first-person body; the bench writes per-tick times (`--tick-log`) and counts ticks over
  16.7 and 33 ms;
- rules 12 to 18 in [determinism-rules.md](determinism-rules.md).

## 8. The physics seam

Every Box3D call (about 266 sites in 12 core files, 83 functions) goes through one internal interface, so the integer
core can replace Box3D behind it, and so the rules about report order live in one place.
- **Own the maths:** Box3D's maths helpers (MIT) become our `lp` types in `src/`, renamed mechanically (about 2,000
  uses), hash-neutral.
- **The interface:** `src/phys.h` with a Box3D backend (`src/phys_box3d.c`): bodies, hulls, the four joints, motors,
  hit and move events, contact data, queries and casts, all returning results in our own order. No Box3D call outside
  the backend.
- **Exact wakes:** wake and shove queries test the pieces' real bounds instead of the tree's fat ones (T0 #4).
- **The lag experiment** (red team R16): a flag that makes the core read physics results one tick late, as the GPU
  pipeline will; the nine suites and the track and mech rungs decide whether the tyres, the servos and the gait
  tolerate it.

Steps (each committed with the bench and solver hashes unchanged unless noted; numbers in [perf-log.md](perf-log.md)):
0. **Inventory.** Group the 83 Box3D functions our code calls (the map is in
   [research/m7-state-audit.md](research/m7-state-audit.md) and the brief's surface list: bodies, hull shapes, weld,
   revolute, spherical and distance joints, motors, force getters, hit and move events, contact data, AABB overlap,
   ray and shape casts, GJK distance, quickhull) into the operations the interface will offer, about 40.
1. **Own the maths.** `include/lpf/lpmath.h` and `src/lpmath.c` (public, since the API's types are vectors; MIT, from
   Box3D's `math_functions.h`, same operations in the same order) with `lp` names for the types and helpers we use
   (`lpVec3`, `lpPos`, `lpQuat`, `lpTransform`, `lpAABB`, `lpCosSin`, `lpAtan2`, ...), renamed mechanically across
   `src/`, `scenes/`, `test/`, `bench/` and the sandbox (about 2,200 uses). The functions are our own copies at once;
   the types stay aliases of Box3D's until step 3 has routed every call, then become standalone, with Box3D's maths
   kept for Box3D alone. Hash-neutral by construction. **Done:** hashes and solver hashes identical, the self-test
   hash too; an interleaved A/B (town, tower, 1 worker) shows no cost.
2. **The interface.** `src/phys.h` declares the operations on opaque handles (`lpPhysBody`, `lpPhysShape`,
   `lpPhysJoint`); `src/phys_box3d.c` implements them on Box3D and is the only file that includes Box3D. Reports
   (hit and move events, contact lists, query and cast results) come back already in our total order (rule 12), so the
   sorts move out of the callers. The custom filter and user data are set behind it. **Done:** about 50 operations;
   reports in piece and body indices; casts return the closest accepted hit (an accept callback, ties to the lower
   piece); quickhull and GJK are geometry services of the backend; the lpf world owns its physics world
   (`lpWorldDef.gravity` replaces a caller-made Box3D world; the physics counters moved into `lpStats`).
3. **Route the calls,** one module per commit, smallest first: `split.c`, `poly.c` (hulls, GJK), `gait.c`, `step.c`,
   `rig.c`, `stress.c`, `impact.c`, `world.c`, `debris.c`, `wheel.c`, `link.c`; then the scenes, tests and bench. A
   lint (`tools/`, run by `build.ps1 -Test` and CI) fails if any file but the backend includes a Box3D header.
   **Done,** each commit hash-neutral (1 and 8 workers, the solver's hashes too): the handles were aliases of Box3D's
   ids while routing, then opaque, and `lpmath.h`'s types our own. The lint is the build: the core compiles as an
   object library that never links Box3D, so a Box3D include outside the backend fails to compile on every CI leg.
   The seam costs about 1% a step at 1 worker once the move events are radix-sorted (qsort made it 3%).
4. **Exact wakes** (T0 #4): impact, split and shove wakes test each piece's transformed bounds, not the tree's fat
   AABBs. Changes hashes: one re-baseline, a perf-log entry. **Done** in `lpQueryPieces` (so bond damage and blast
   forces too): every hash but the mech's changed; over 16 bombardment periods per scene the outcomes are the same
   on average (pieces within 1%), the steps 2.5% (town) to 6.5% (tower) dearer through more awake contacts.
5. **The lag experiment:** `lpWorldDef.physicsLag` (0 or 1, default 0): with 1, every physics read the core makes
   (transforms, velocities, contacts, joint forces, events, casts) returns the previous tick's result, captured by the
   backend at the end of each step. Run the nine suites and the track and mech rungs both ways; record which outcomes
   hold, what breaks (tyre grip, servo stability, the gait, stress loads, link tearing) and what a fix would cost.

   **Verdict (2026-10-01).** Built as a capture as each step begins (bodies, contacts, joints, the last step's hits
   and moves); casts and overlap queries stay live. Run with `lpf_test --lag`, `lpf_bench --physics-lag 1`,
   `sandbox --physics-lag 1` (commit 0b013bd; the simplicity pass removed the code once the verdict was in). Fracture, wakes, ghosts, debris and most stress checks hold: the poly, fracture,
   world and debris suites pass, and 99 of the 109 stress, link, vehicle, system and rig tests. What breaks, each found
   by reading one kind of result live again:
   - **The servos** (the kit standing still, walking straight, losing legs, landing whole): a motor driven toward its
     target from a joint angle a step old overshoots. With joint angles and motor torques live, all pass; the gait
     itself tolerates a torso pose and events a step old.
   - **The tyres** (the track lap, a car coasting): the grip solve's impulses come from the chassis's velocity and
     inertia a step old. With body state live, both pass.
   - **Freezing** (a link surviving a split): a body the last step woke still reads asleep and is frozen in motion.
   - **Stress loads after a snap** (a stone on a beam): contact loads a step old misload the solve; with contacts live,
     both beam tests pass (the mechanism is not pinned down).
   - **Consistency:** lagging only the hits and moves breaks a test the full lag passes (a landing body's stress check
     sees a hit a step old beside contacts of now). One snapshot per tick, for every read.

   What it costs milestone 12: the loops that close through the solver every step run inside the step, as the core's
   own constraints (a motor with a position target, a wheel constraint), not as logic reading results back; decisions
   on the physics state (freeze if still asleep) become commands the step checks when it applies them; and every read
   in a tick comes from one snapshot. The rest of the core takes a step of lag as it is. The capture itself is the
   experiment's cost, not a pipeline's (the town's physics +48%); off, the flag changes nothing (hashes identical).
6. **The simplicity pass** (standing practice): an independent reviewer (Fable or the Codex reviewer) reads
   the milestone's diff and the seam; proposals adjudicated as in milestone 9. **Done** with Fable and GPT-5.6 Sol
   (the Codex reviewer; the Kimi reviewer could not run: its CLI wants a login). Neither found a determinism or
   lifetime bug. Taken, hash-neutral (every rung `same`, the solver's too; ASan and clang clean), 368 lines fewer:
   - the lag experiment's code removed (its verdict is above);
   - gravity read from `lpWorldDef` instead of a backend call;
   - contact normals given as the push on the body's own piece, so Box3D's A-to-B convention leaves the seam
     (`pieceIsA` gone; the negation is exact);
   - the contact sort's engine-index tie and the overlap query's dedupe removed (neither can decide anything: one
     shape per piece, one contact per pair of shapes; asserted instead);
   - `userData` renamed `body` and `piece`; a hit's contact centroid asked for by the hit's index, the engine's token
     kept in the backend;
   - MSVC ignores unused parameters as gcc and clang already did (28 `(void)p;` gone);
   - asserts on the point arrays and on the move sort's one-move-per-body premise;
   - `phys.h` states the thread contract (only the hull operations run in parallel jobs), that handles are
     generation-checked, and what a second backend can and cannot match bit for bit;
   - a configure-time scan rejects a Box3D include by any path outside the backend (the include path alone missed
     relative paths).

   Not taken: casting point arrays across the boundary instead of copying them (C's aliasing rules; the copies cost
   nothing beside quickhull); sorting the points within a contact (a hash change for cross-backend bit-identity the
   outcome catalogue does not ask for). Moved to later milestones: collision classes and cast filters as data, a
   backend switch per world, and one snapshot per tick with buffered commands (milestone 12); quickhull and GJK into a
   geometry module of our own (milestone 11a, with exact fracture).

Exit: hash-neutral but for steps 4 and 5; no Box3D include outside `src/phys_box3d.c` (the lint passes); the 14-leg CI
green; the lag verdict recorded here.

## 9. The outcome catalogue, the engine surface and a seams-first review

The catalogue is the contract the integer core must meet, so it comes before the core is replaced.
0. **An outcome catalogue:** every behaviour we like, each pinned by a test with a tolerance or by a scripted scene with
   reference screenshots; the gaps found and filled first. The contract is the outcomes, not the bench hashes (a
   simpler design, or a new physics core, changes the numerics). The first draft, with the goals and the feel it
   serves, is in [goals.md](goals.md).
   - **A reference corpus** (the owner's idea, 2026-10-02): an entry may cite the behaviour it aspires to, a clip from
     another game or real footage, with timestamps and what to match (how a slice separates, how a chopped tree goes
     over, how a wall gives). Links only, in `docs/references.md`; frames grabbed for comparison stay in `refs/`
     (personal reference, never committed). Agents cannot watch video, but they can set a sandbox frame sequence
     (`--frames`, `--screenshot`) beside the reference frames and say what differs. Behaviour references serve the
     catalogue; look and animation references wait for milestone 21.

   **Done (2026-10-02):**
   - **The catalogue:** [catalogue.md](catalogue.md), 108 contract tests (outcome and determinism) under outcomes in
     words with their tolerances. Every test has a kind; `lpf_test --contract` runs the contract, and
     `--check-catalogue` (CTest and CI) keeps the catalogue and the tests in step. Contact sheets for the visual
     entries are in `docs/catalogue/` (`tools/catalogue-shots.ps1`). The references are links in
     [references.md](references.md), candidates for the owner to vet; `tools/ref-frames.ps1` sets a clip's frames
     beside a sheet, in `refs/`.
   - **CI:** the tests gate every leg; on the contraction leg the self-test must fail.
   - **Headless:** the sandbox's replay scripts and tools moved to `scenes/script.c`. `lpf_bench --script` replays
     them with the sandbox's hashes, tick for tick, and `--dump tick:path` writes a world's state as JSON from new
     inspection queries (bodies, bonds, contacts). Brought forward from step 1, since the gaps needed them.
   - **Contract tolerances:** three exact pins were loosened to their outcome (the keep's break count, a torn end's
     two steps, a femur's five), and one wall-clock assert dropped.
   - **The gaps, each now pinned:**
     - a struck tower goes over toward its cut and comes down;
     - fragments in the object's colours;
     - a building goes quiet;
     - rubble lingers;
     - a contraption goes off on time: a new `contraption` scene of giant dominoes, about 50 s;
     - the gait and a crawl as contact sheets.
   - **A bug the catalogue found:** pieces broken or split off a spinning body got the spin's velocity twice, about
     the parent's frame origin. Chips flew at up to 400 m/s, and so did the struck tower's. Fixed, with every rung
     re-baselined; the numbers are in [perf-log.md](perf-log.md).
   - **What the run of dominoes showed:** frozen rubble wakes only when struck at 1.5 m/s and keeps none of the
     strike's momentum. A domino run is pushed over one frozen domino at a time, from rest (slow), and small
     dominoes stall: a gap for milestone 18's wake work ("wake storms") and for the hauling game's gentle contacts.
1. **The engine surface.** The core holds mechanisms and data-driven definitions; the kits in `scenes/` (the car, the
   crane, the hexapod) are example content, kept because the tests and the bench need realistic loads and because
   building them finds the engine's gaps. Where game policy leaked into the core:
   - materials and joints per world (the joint table was fixed; `lpSetMaterial`, a global setter, had been pruned as
     dead API): `lpWorldDef.materials` and `.joints`, each material's default joint in its def;
   - the gait as one replaceable walking policy: `rig.c` keeps the mechanism (the model, IK, capability, balance
     checks, foothold casts, per-foot targets a game can drive itself), `gait.c` is the statically stable many-legged
     walker, its tuning in a def instead of constants;
   - other constants that are game policy move into defs (a pool's leak rate, the strike speed);
   - diagnostics for agents and tests (numbers, not pictures): queries for bonds and contacts, and a sandbox `--dump`
     of the state at a tick as JSON.

   **Done (2026-10-02), each step hash-neutral but where a test sets something new:**
   - **Materials and joints per world:** `lpWorldDef.materials` and `.joints`, read back with `lpWorld_GetMaterial`
     and `lpWorld_GetJoint`; each material names its default joint, and bad tables are refused.
   - **The gait as a replaceable policy:**
     - its 31 tunings and the walking fields of `lpRigDef` are now `lpRigDef.gait` (`lpGaitDef`), the strike speed
       among them;
     - `rig.c` holds the mechanism walkers share (centre of mass, support margin, the stress re-check of what a foot
       stands on);
     - `lpRigDef.walker = lp_walkerNone` hands a rig to the game, which drives each foot (`lpWorld_SetFootTarget`)
       from a pose (`lpWorld_SetRigPose`), pinned by `TestRigNoWalker`. Not done: splitting the walker's state out of
       `lpLimb`/`lpRig` (no outcome needs it); the review may take it up.
   - **Policy into defs:**
     - a pool's leak rate and pressure (`lpPartSystem`);
     - a wheel's sliding and handbrake grip and tear ratio (`lpWheelDef`);
     - a motor's jam knock (`lpMotorDef`);
     - the pull's spring (`lpWorldDef.pull*`).

     Zero means today's value. Left as they are for the review: the collision-damage calibration, push caps, shove,
     blow, the light-debris freeze age, and the rig's thresholds.
   - **The diagnostics** were brought forward into step 0 (above).
   - **A fuse** (`lpDetonatorDef.delay`): a charge set off inside the simulation goes off that long after, wherever
     its pieces have gone, from the first piece still carrying it, or fizzles. It is in the core because the core
     already tracks a charge through fracture; a purely timed charge is a tick-stamped command from milestone 10.
     Pinned by `TestDetonatorDelay`.
2. **A seams-first review:** independent reviewers (Fable; GPT-6 Astra in Codex; the Codex reviewer), each
   given the goals, the catalogue and the code, read-only, propose clean boundaries and simpler ways to reach the same
   outcomes per subsystem: fracture, stress, links, wheels and rigs, the debris tiers, supply. One of them prunes,
   having read [How Complex Systems Fail](https://how.complexsystems.fail/) first. The physics plumbing that milestone
   12 replaces is out of scope.
3. **Adjudication:** each proposal is built on its own; it stays if the catalogue passes, the code shrinks, and the
   bench does not regress beyond noise. The size of the core (tokens) is logged before and after.

   **Done (2026-10-02).** The reviewers:
   - Fable (who also pruned, after How Complex Systems Fail);
   - GPT-5.6 Sol through the Codex reviewer;
   - GPT-6 Astra through the Codex CLI.

   Each read the goals, the catalogue and the six subsystems read-only. Their reports agreed on the seams. The rule
   was hash-neutrality or a measured change; seams were taken even where they do not shrink the code.

   **Taken**, one commit each, every world hash `same`:
   - **A determinism fix (Astra).** Random draws inside one initializer, whose order C leaves open: in
     `lpRandomInBox` and twelve places in the scenes.
   - **Prunes (Fable).**
     - A branch whose arms were the same call.
     - Three fields written every step and read nowhere.
     - Two collision categories no shape had.
   - **The stress solver builds only what is read (Astra).** No incidence lists for reduced systems, and blocks only
     for factored ones.
   - **The fracture job behind the fracture seam (all three).** `lpFracture_RunJob`, world-free, in fracture.c;
     impact.c chooses pieces and integrates.
   - **One `lpDriveFoot` for every walker (all three).**
   - **The debris budget ranks its candidates once (Sol, Astra).**
   - **The per-piece copies of the solver's residual and search direction go (Fable).** That is 48 bytes a piece. A
     probe showed the only read was unreachable. Solver hashes change in composition only.
   - **Calibration as definitions, one freeze path (all three).**
     - The collision-damage calibration, the push cap and the freeze ages are `lpWorldDef` fields.
     - One freeze path in debris.c, both triggers kept.
   - **One rule for what a loose volume becomes, and for the velocity of a body made at its parent's frame (Fable,
     Sol).** The velocity rule is where the fragment bug lived, twice.

   **Not taken, and why:**
   - **Grouping the stress state into its own records (Fable, Sol).** A rename across a dozen files. Worth it, but
     milestones 12 and 14 (the integer core's snapshot) restructure that state anyway; do it there.
   - **One load watch for links, wheels and feet (all three).** The three rules differ on purpose (thresholds and
     cadence; R19 pins the feet's). Belongs with the stress state above.
   - **One push over physics and loose bodies (Fable).** Hash-sensitive on every rung's blasts, for about 50 lines.
     Left for milestone 18's wake work, which will rebuild the push.
   - **Dropping the hash's compatibility gates (Fable).** Milestone 10 redesigns the hash (incremental, by causal
     unit).
   - **Splitting the walker's state out of `lpLimb`/`lpRig` (Fable, Astra).** Sol argues against it, and no outcome
     needs it. The shared `lpDriveFoot` gave the useful seam.
   - **Performance-only proposals** go to milestone 17's profiling:
     - the tyre solve's per-iteration lookups and its scratch;
     - fracture scratch reuse;
     - one motor-capability evaluation;
     - the impact, supply and wheel-load adapters.
   - **The rig's thresholds into `lpRigDef` (Sol).** Small; with the creatures milestone.
   - **The leaf blower** (Fable: it serves no catalogue outcome) was pruned after the close, at the owner's word: a
     convenience a game can script, not an engine feature.

## 10. Commands, hashes and the first co-op

The multiplayer primitive's first half (L1a in the research), and two machines playing together on today's Box3D.
- **A command queue in the core:** every input (impacts, pulls, controls, limb targets, grabs, spawns)
  tick-stamped, with exact floats and keyed references, applied in `(peer, sequence)` order before the step; the
  sandbox's tools and claw become commands (T0 #18, #19).
- **Stable ids:** generations for bonds, wheels and bodies; global keys for runtime objects (T0 #13, #14).
- **The incremental hash:** a digest per piece at creation, per-object hashes grouped under a small Merkle tree,
  covering the stress solver's state and Box3D's contact state; `lpWorld_Hash` stays as the full check (T0 #20).
- **Session settings and a handshake:** the counts, the build, the content hash and the self-test hash agreed before
  play.
- **Causal units:** islands (bodies joined by contacts and joints), structures (a bond graph, coupled by its stress
  solve), linked assemblies and supply networks: the groups whose members affect each other and nothing outside within
  a tick. Hashes are grouped by unit and include each unit's hidden state (warm starts, contact caches, sleep timers,
  solver progress).
- **A finite speed of propagation on the non-local channels** (the owner's idea, 2026-10-01). Between islands, cause
  and effect already travels no faster than matter moves. The channels that reach across space within a tick get a
  speed too, a few metres per tick, tunable and perhaps per material:
  - the stress solve (the k-hop patch, growing from a change a few hops per tick);
  - supply (a pressure drop running down a line);
  - queries (a bounded range, or the path counted in the cone).

  Then a cause's reach after d ticks is bounded, so repair regions, rollback regions and zone boundaries are bounded
  too. A collapse becomes a cascade spread over ticks, which also smooths the spikes. The catalogue (milestone 9)
  judges what it does to stress outcomes, and the speed is tuned so stiff things stay stiff.
- **Repair by causal unit:** a mismatched object's whole unit is replaced, plus every unit it touched since the last
  tick all machines agreed on, hidden state included. Every machine, host included, restores those units to the host's
  image of tick T and re-simulates only them from T to now; that is exact when the units were causally closed over that
  span, and cheap because they are small.
- **A two-world harness** in `lpf_test`: two worlds step the same commands; an injected desync is named by object and
  tick; repair by causal unit is tried and its reconvergence measured (red team R3); how fast real causal cones grow in
  the bench scenes is measured.
- **The first co-op:** a two-process lockstep smoke test over a plain socket (start together, the host keeps the
  clock), with the `--input-delay` feel test's verdict applied to the walking body.

Exit: two processes stay in sync on a scripted session; an injected desync is named.

**Done (2026-10-03).** The plan's owner choices: build the speed of propagation now; repair by causal unit in the lab
only (real repair waits for the snapshot, milestone 14); co-op headless and in the sandbox.
- **Commands** (`src/command.c`): every input is an `lpCommand`, applied as its tick's step begins in `(peer, seq)`
  order; the scene's drivers and bombardment submit as `LP_PEER_SCENE`; the claw is a command; spawns use templates;
  a stale reference is dropped and counted. Scripts, the sandbox and the bench all submit; recordings write what the
  world applied. Global keys were deferred to milestone 12: under full lockstep an index with its generation names an
  object on every machine.
- **The state hash** (`src/hash.c`): eleven categories, each the wrapping sum of per-element hashes seeded with slot
  and generation, covering what the old one missed (the queues carried across ticks, the stress solver's state, Box3D's
  warm starts and sleep timers). It is kept per slot and rehashed where marked (determinism rule 19); `--check-hash`
  and `TestHashIncremental` hold it to a full recompute. Cost at the barrage: 0.54 ms on 1 worker, 0.35 on 8 (the old
  one 2.3); the plan's 0.3 ms gate on 1 worker was missed (perf-log).
- **Sessions** (`src/session.c`): every simulation setting, a digest per material, joint and template, the self-test
  (now also printing and reading floats back) and the hash, as lines; a peer is refused by the key that differs.
- **Causal units** (`src/units.c`) and **the two-world lab** (`src/lab.c`, `lpf_bench --twin`, contract D12). E3's
  verdicts (perf-log): a repair must ship the warm starts with the motion, and come within a few ticks (16 ticks late,
  the worlds hold different contacts and a state-only copy cannot catch up), so real repair is the host's image of the
  tick plus a re-simulation; most desyncs stay in one or two units for hundreds of ticks, but piles and collapses turn
  one ulp into a different outcome within seconds.
- **The speed of propagation:** stress region solves growing `stressHopsPerTick` (16) bonds a step, clusters kept (spike
  S1: an iteration cap was the wrong clock; the region grows when its held boundary is not quiet); creaking per joint;
  the supply wave (`supplyHopsPerTick`, 16); caps on impact radius and ray range. `TestStressCone` and
  `TestSupplyCone` show the bound and that it is tight. At 16 the speed rarely binds on today's scenes (a keep in
  groups is covered in one step); it changes outcomes under fire only chaotically. A removed support still needs the
  whole structure before it is judged: the quasi-static answer is global, and the speed spreads it over steps.
- **The first co-op** (`app/net`, outside the core): TCP lines, the session handshake, the host's clock (it closes T
  once everyone has stepped T - delay), one packet a tick, a hash report a tick, and a mismatch followed down over the
  wire (contract D13; a CI leg runs a pair in sync and one with an injected desync). Its first run found a real
  nondeterminism (the stress solver's vectors were hashed uninitialized past a region). The sandbox plays it:
  `--host` / `--join`, V takes a free car or mech, and two windows' hash logs match.
- **The simplicity pass:** Fable and GPT-5.6 Sol (the Codex reviewer), read-only, on the milestone's diff. Neither
  found a broken outcome; both found state the hash missed and edges of the lockstep protocol.

  **Taken**, each checked with the catalogue, `--check-hash` and the strict bench:
  - **The hash takes the engine's joint warm starts** (Sol: a Box3D patch, `b3Joint_GetImpulses`) **and sleeping
    contacts** (both: they wake with their warm starts). The simulation is unchanged, the hashes change.
  - **The stress region is the hashed `inFront`** (both): the per-piece depth and the body's edge count, carried
    outside the hash, are gone; the solver's lists are a documented cache, checked in assert builds.
  - **One supply wave per pool and tick** (both): two leaks due together tied in the sort, which C libraries break
    differently.
  - **The lockstep codec** (both): a command travels as its script line and the sender applies what it reads back
    (the host applied its own structs, and kinds with no line broke the packets' framing); ray lines carry
    `piecesOnly`. **Its edges** (Sol, Fable): a peer refused or gone before its welcome no longer leaves the host
    waiting, a late joiner is refused as `late`, a half line no longer hides a closed connection, a command for a tick
    already sent stops the session with a report.
  - **Another player's command of a vehicle or rig someone controls is dropped** (Fable: the documented rule).
  - **The lab's own header** (both): units and the lab moved from `lpf.h` to `include/lpf/lplab.h`;
    `lpWorld_HashUnits` deleted. Also the lab's nudge marks both bodies of the contact (Sol), one table of the
    categories' names, `lpBondOther`, the hash's conditionals for the speeds being off, stale comments (Fable).

  **Not taken:**
  - **Rebuilding the solver's region lists every step a solve continues** (Sol): a pass over every node and edge per
    step; they are a cache of the hashed region, and assert builds check that they agree.
  - **One routine for the hash's two full walks** (Fable): the check's full recompute shares the element functions but
    deliberately not the cache's filling.
  - **One breadth-first search for units, the stress region and the supply wave** (Fable weighed it and advised
    against it): different graphs, neighbour rules and outputs.

**Follow-up (2026-10-04): agent-driven co-op tests**, so that agents test multiplayer through the sandbox's windows
instead of a person with two of them (architecture, "Agent-driven co-op tests"). The owner's choices were:
- a command line plus a Python library, with an MCP server or a heavier harness later and probably in its own
  repository;
- one director agent, plus turns so several agents can each play one player;
- the windowed scenarios run locally, and CI runs the network faults headless.

Landed:
- **The sandbox's control port** (`control.h`): held time, keys through the person's own handler, screenshots with or
  without the panel, state as JSON, and an injected desync.
- **`tools/coop.py`** and seven scenarios in `test/coop`.
- **Faults in app/net:** a delayed or stalled link, and a machine leaving. CI's pair step now runs a slow link, a
  stall, and three machines with one leaving.
- **The fixes the scenarios called for:**
  - a claim waits for the world's answer;
  - getting out releases the car;
  - every machine is told why the session stopped;
  - a late joiner is told it was late;
  - held keys are read once per tick.

**The agent trial.** Two agents (Sonnet), one per player, played through turns with nothing but `coop.py help`: take a
car and drive it to within 10 m of the field's centre in 16 half-second turns.
- p1 got there (3.5 m). p0 ended 10.1 m off. p1's first claim lost to p0, and the new notice told it so.
- Neither found a multiplayer bug. Both had to work out steering, headings and V's reach from the camera.
- The help now says these, and `pK brief` gives a player's view in a few lines.

A director agent then tested freely: three players on the track, two in the mech yard. Contested claims, 300 ms of
delay with jitter, a 4 s stall, a cannon fired at another player's car, an injected desync, and a player quitting
all stayed in sync or stopped as designed.

It found rough edges, all fixed:
- a negative delay was accepted;
- a Python traceback on a bad step count;
- a V that found nothing said nothing;
- notices carried no tick;
- the help did not say that one agent playing several players must take their turns at once.

Left as they are:
- A car stays "driven" once wrecked, until V.
- A released car coasts for ever at throttle 0: the vehicles have no rolling resistance, which is a vehicle matter
  and not co-op.
- One player leaving ends the session for all, until milestone 16's host migration and catch-up.

**The simplicity pass** (Fable, and GPT-5.6 Sol through the Codex reviewer) found nothing that could split a session.

Taken:
- launches that fail part way clean up after themselves;
- a refused peer's slot is reused;
- screenshots get their own list;
- verbs reply with their usage when misused;
- peers refuse `pause` and `run`;
- loopback is used only for 127.0.0.1 or localhost;
- sokol's patches are listed.

Rerunning CI's pair step found a host closing past `--ticks`, which is now fixed.

Not taken: a process creation time beside each pid (Sol); removing the session file on stop covers it.

## 11. The arithmetic decision (a spike)

Replanned 2026-10-04 (multiplayer-research.md §10). Milestone 7 committed to a block-scaled int32 core on one GPU
measurement (E11). The owner reopened the question, float dialect or integers, with Astra and Fable; it is decided on
evidence here, before the core is built. The netcode inversion was adopted at the same time, and the old milestone's
exact fracture geometry became milestone 11a.

**What it builds:**
- **The GPU lab** (`lab/gpu`, research code outside the engine and its CI): E11 moved into the repository and ported
  to Linux and macOS, with one tool (`lab.py`: generate on Windows, build per compiler, run, check against E11's
  hashes, run remotely over ssh).
- **E11 on new hardware:** the DGX Spark (GB10, llvmpipe, aarch64 twins), the GPU fast-math positive control, then
  the MacBook (Apple's GPU through MoltenVK).
- **The dual-dialect toy** (`lab/gpu/toy`, its DESIGN.md): one Slang source in the float dialect F, block-scaled V4 and
  a double reference D. A real narrowphase (SAT with its cache as data, clipping, feature ids), persistent warm starts,
  sleep, stacks and piles, a revolute joint with a motor, every per-tick numeric stage a GPU kernel with its CPU twin,
  the combinatorial stages integer C. Decision point 1: outcomes on the twins against Box3D. Decision point 2:
  bit-exact on every device in both dialects.
- **The decision record:** multiplayer-research.md §10, research/m11-gpu-lab.md.

Exit: the arithmetic chosen by the rule in multiplayer-research.md §10, provisional on the gate below.

**The gate before milestone 12:** E11's binaries and the toy on a Pascal GPU (GTX 1060: no full-rate int32
multiply) and an AMD GPU, when the owner's low-end box exists. Since 2026-11-27 the floor machine `potato-pc` has a
GTX 780 Ti (Kepler, whose int32 multiply is reduced-rate too): early evidence, not the gate. The owner's gaming laptop
has an NVIDIA GPU (its generation is to be checked). The AMD half still needs hardware.

**Status (2026-10-04, overnight):** the lab, E11 on the Spark and the toy's seven steps are done; both decision
points passed for both dialects on every device to hand (research/m11-gpu-lab.md), and the reviews (Fable and the
Codex reviewer) are applied. The MacBook's runs are in (the Apple M5 through MoltenVK, and x64 under Rosetta 2:
bit-exact in both dialects). **The verdict: block-scaled integers** (the owner, 2026-10-04; multiplayer-research.md
§10), provisional on the Pascal and AMD gate; the tree with both dialects is tagged `m11-dual-dialect`.

## 11a. Exact fracture geometry

**Done 2026-11-28** (the record, step by step with its measurements: `docs/research/m11a-exact-fracture.md`). As
planned, the old milestone 11's L2 item: integer sites and bisector planes, exact classification, hulls from exact
topology; removes the plane-shift hack and every tolerance flip in fracture; quickhull and GJK, physics-backend
services since milestone 8, out of the engine's own code.

What was built: every piece carries its exact form on a grid of 2^-16 m in its body's frame (integer planes,
vertices as three planes; an object spans +-128 m in its own frame, and a part that cannot be made exact is refused
when its object is made); every cut of every pattern is an exact clip, the keeper merge works on exact hulls, and
the float fracture path with its plane shift is deleted. A piece's physics hull is its own faces with the vertices
of a corner welded, with no quickhull. Which cells are siblings, which pieces weld (neither one's faces pushed out 3
cm separate the two) and which kept cells stay anchored are decided on integers. The engine's own code asks neither
quickhull nor GJK (Box3D uses its own inside the step; tests and the bench reach them through `src/phys_extra.h`),
so the geometry module of our own turned out to be no module.

What it left: one float tolerance, in bonding and not in fracture: the face test between former neighbours
(`lpShape_Contact` in `lpTryBond`), kept by the faces a keeper merge bridges over a neighbour; it goes with an
answer to the merge's overlap at birth, an owner question. Mass and inertia are still Box3D's from the hulls (within
2.2e-5 of the exact cells'; milestone 12 weighs the cells). On the way the milestone also took fracture under load
(the first 16 jobs of a step in full, the rest by cheap rules), the masonry fix and a bound on merged pieces.

Exit: recorded blasts fracture exactly. Met: `tools/check.py --fractures --all --strict` (the twelve rungs, S5's
script and blocks broken for ten generations in five materials, at 1 and 8 workers: no violation, every hull from
its cell's faces), recorded jobs replaying to their digests across compilers and machines, and the four-rung check
in the CI.

Reviewed 2026-11-28 by two independent reviewers (the record's "The review"): six faults fixed, each with its test
(the radial pattern lost slivers, holes in the exactness check, four faults at the edges of the range, the weld's
bounds filter, the face test measured at the frame's origin, and, older than 11a, a pair of pieces bonded once per
copy), two of the fixes changing hashes; and the checks, the weld census and dead code taken out of the core (31,908
lines to 29,315; the checks are `check/`, which the engine does not link). The exit check has glass in it since.
Refused: retuning, a convergence test in Box3D's GJK, and anything on the owner's open questions.

## 11b. Cutting and chopping

The owner's idea (2026-10-02): a third way to break things besides crushing and blasting. A blade slices an object
cleanly in the stylised manner of Metal Gear Rising: Revengeance, until it meets something too hard for its edge (the
bone in an arm); an axe bites a notch into a trunk, an idealised low-poly chop, until the tree goes over. With bodies
taken down by impairment (goals.md), a cut is how a limb is lost.

**What exists.** A plane clip (`lpPoly_Clip`), and a snap that cuts one piece in two along one plane through the
fracture pipeline (`lpFractureSnap`, used by the stress solve for overloaded slender pieces). Pieces re-bond and bodies
split by connectivity; supply is recomputed when carriers go, pools leak, links follow or lose their pieces; rigs adapt
to a lost limb; slender pieces snap under load. Ropes are hit by rays already.

**What is missing:**
- **A blade:** `lpWorld_Slice` with the edge as a segment swept along a direction, so the cut is a bounded patch of a
  plane, not an infinite plane; an edge (sharpness: cut energy per area it can spend) and a hardness.
- **Resistance:** a cut resistance (J/m^2) and a hardness per material. The pieces the patch crosses are cut in the
  order the edge reaches them, each costing its section's area times its resistance; the cut stops at the first piece
  harder than the edge or beyond the energy left, and the blade is reported embedded there (a game can make it stick).
  An arm cut to the bone hangs by the bone.
- **Clean cuts:** each crossed piece clipped in two exactly along the plane (no Voronoi, no chips, no random tilt), cut
  faces in the interior colour; bonds and links the patch crosses break (a rope parts).
- **Chops:** an axe is a short, heavy, blunt blade. A blow takes out a wedge (two planes, a V) to a depth its energy
  and the material allow; the wedge flies as a chip, and the remainder is three convex pieces (the core behind the
  notch, the flanks above and below it) bonded where the wood goes on. A blow near an existing notch deepens it. The
  stress solve and the slender-piece snap fell the tree once the core cannot hold, away from the notch.
- **Determinism:** pure geometry on pieces in their bodies' frames, in piece order, as fracture jobs are; a swing is
  one tick-stamped command (milestone 10). The exact integer geometry of milestone 11a makes cuts exact too.
- **A sandbox tool** (a sword stroke and an axe blow on the mouse), and outcomes for the catalogue: a log sliced into
  two halves whose cut faces match; a sword stopped by a bone with the arm hanging; a rope cut; a tree felled in a
  set number of blows, falling away from the notch; a moving body sliced in flight; a structure cut through whose top
  then falls (the stress check).

**Size and slot:** about a milestone (600 to 900 lines with its tests). Placed by the owner (2026-10-02) right after
the integer groundwork (now 11a): cuts are the simplest fracture (one plane), so they are built once, on milestone 11a's
exact geometry, and the integer core (milestone 12) is designed knowing what they ask of the physics (bodies split mid-swing,
a swept blade, perhaps a blade stuck in a body as a joint). The catalogue gains its outcomes, and a swing is a command
(milestone 10). It comes before the character controller and the creatures that will swing and lose limbs.

## 12. The core with its CPU twin

In block-scaled integers, milestone 11's verdict (V4: the toy in `lab/gpu/toy` is the reference for its formats,
rounding and helpers). The design in [research/m7-gpu-integer.md](research/m7-gpu-integer.md): block-scaled 32-bit fixed point with 64-bit
products, 64-bit world positions, per-body exponents; Box3D's graph-coloured soft step transcribed, coloured per tick
from state; bodies, hulls, a sorted broadphase, SAT, the four joints with motors and limits, islands and sleep, GJK and
casts; the one-tick pipeline lag as deterministic semantics. It runs behind the seam beside Box3D, switchable per world,
with overflow freedom checked (lint rules, UBSan, Frama-C or CBMC on the kernels). Two requirements from milestone 10's
design:
- it can step a chosen set of causal units in isolation, with the same bits as inside the world (repair re-simulates
  only those; the netcode's bubble is stepped this way ahead of the world, multiplayer-research.md §10);
- a unit's image, hidden state included, can be taken and restored (the bubble is restored from the confirmed world
  when a prediction was wrong); a short ring buffer of each changed unit's state for the last few ticks, written
  incrementally, serves repair;
- kernels take index lists, never "the world" (the toy's rule), so one unit's lists can be stepped alone.
- A body's mass, centre and inertia come from its pieces' exact cells from the first day, not from the collision
  hulls (milestone 11a's C8 measured Box3D's hull masses within 2.2e-5 of the cells' and left them: a hull's weld
  should never touch mass, and the new core has no reason to start that way).
- Contacts know the seams between static pieces. What slides on its hull across the seam of two static hulls that
  share a face (two parts of a floor, two ground objects end to end: an object spans +-128 m) catches on it in a
  large share of slides, the ghost edge: Box3D collides a hull with each static hull apart, so a leading edge meets
  the next hull's side face, and the body stops short, hops and spins (catalogue S15: 115 of 264 slides of a crate
  and a stone chunk at 3 and 8 m/s, up to 4.4 m short of a 4.6 m slide, up at 2.2 m/s). The core owns contacts, so
  the fix is its own. Two candidates: one collision hull for a static body's hulls that share a plane (pieces bonded
  face to face on one exact plane are known since 11a), or ghost-edge handling between static hulls (a contact
  normal against a face that a neighbour's face covers is refused, which the exact planes decide without a
  tolerance). `TestSeamLikeParts` measures it.
- A bond over a bent contact. Two pieces hold one bond (milestone 11a's review), and where a keeper merge gave one
  of them several facets against the other the bond is one patch with the facets' areas summed and the largest
  facet's normal. Measured on 5,500 such bonds the area vectors sum to 93% of the areas, and to under 70% for 3%
  of them. A question for the new core's stress model, not built: a bond that carries each facet's normal, or its
  area as a vector.
- Global keys for runtime objects (deferred from milestone 10): an index with its generation names an object only while
  every machine steps every unit; stepping units in isolation needs keys that do not depend on allocation order.
- The world-wide budgets that couple units unseen today (milestone 10's E3): fracture jobs per step, the stress share,
  the debris ranks and freezes, the free lists. A unit stepped alone must not read them, or they must become per unit.
  The owner (2026-11-27) accepts such coupling outright: fidelity may depend on unrelated load elsewhere. So a unit
  stepped alone takes the world-wide quantities it reads (the load rung, its budget shares) as inputs fixed at the
  start of the tick. Repair then gets the same bits. The bubble, which cannot know them ahead, mispredicts a little more
  often under load, which is when the feel bar is relaxed anyway.

And from milestone 8 (the lag verdict and the simplicity pass), for a backend that runs on the GPU:
- the servos and the tyres run inside the step, as the core's own constraints (a motor with a position target, a
  wheel constraint), not as core logic reading results back;
- every read in a tick comes from one snapshot, and the core's writes are commands the step applies (a decision on
  the physics state, such as freezing a body that is still asleep, is checked when it is applied);
- collision filtering and cast filters are data (collision classes, bodies to skip), not callbacks into the core;
- the seam gains a backend switch per world (today `phys_box3d.c` defines every `lpPhys_` symbol).

Exit: the catalogue passes with tolerances on the integer core; the twin at 1 worker within 2.5 times Box3D (1.5 with
AVX2); identical hashes across the CI matrix.

## 13. The core on the GPU

A Vulkan runtime (one command buffer per tick, timeline semaphores, readback), every kernel from the core's shared
C-and-HLSL sources, differential tests against the twin on every GPU to hand, the startup self-test battery in the
handshake with the twin as the fallback, and the GPU or the twin chosen per tick by body count (they give the same
bits). Box3D and its patches are deleted at the end if the gate passes; if it does not, Box3D stays.

Exit: 5,000 awake bodies under 16.7 ms on the low-end box; 20,000 under 8 ms of GPU time on the 3060; hashes
identical after a driver update.

## 14. The snapshot

The primitive's second half (L1b): serialise and rebuild the world bit-exactly on the integer core (plain integers,
written once): saves, late join, host migration, repair images, zone persistence, replays with seek.

Exit: the round trip exact on every rung; a join measured at the town's peak.

## 15. The character controller and the bubble

The player as a destructible body (pools, vitals, knockout), predicted by the netcode inversion
(multiplayer-research.md §10): the avatar, what it holds and the vehicle it drives form a bubble that the core's CPU
twin steps d ticks ahead of the confirmed world, with the player's own pending inputs. When nothing crosses the
bubble's boundary the prediction is exact; when something does, the bubble is restored from the confirmed image
(milestone 14's snapshot, per unit) and re-stepped. Here the bubble is built and measured: its membership (the avatar's
unit plus every unit whose swept bounds over d ticks reach it, structures under stress excluded, a body-count cap with
a fallback), reconciliation by unit hash, and how often and how far corrections move the view at 4, 8 and 12 ticks of
delay. The owner's feel tests: a walked mech at 100 ms of unpredicted delay "doesn't feel too bad" (2026-10-01); co-op
at 12 ticks without prediction (`coop.py launch --delay 12 --running --allow-input`) is the baseline the bubble must
beat.

Exit: a predicted avatar and vehicle at 12 ticks of delay whose corrections are rare and eased; the bubble's cost per
tick measured. The owner's bar (2026-11-27): walking or driving through woods or a town has no latency a person can
perceive, on a client as on the host and on the floor machine. During large-scale destruction the bar relaxes. Also measured here, for the deferred decision (§16): a player's own hits predicted inside their bubble
(the struck pieces' fracture jobs stepped ahead), against hits that wait for the round trip. The feel test wants a
third-person humanoid stand-in to run around as (the owner, 2026-10-04: a first-person fly camera was confusing).

## 16. Networking

Lockstep over the snapshot and the command log: transport (Steam sockets with a direct fallback, the send rate raised
above its default), server-timed ticks with a late-input tolerance, the bubble (milestone 15), join with a pause or a
catch-up, host migration, repair by causal unit, desync reports that replay headless.

- **Previews of others' actions:** other players' shots, swings and effects go out unreliably on a separate channel
  as cosmetic previews, each with an id, so the confirmed event does not duplicate its effects. Hitscan is resolved on
  the shooter's machine and enters as a tick-stamped command.
- **Adaptive delay** (the owner's idea): each player stamps their own inputs a few ticks ahead, so the delay can differ
  per player and per kind of input and change during play without global agreement. It follows measured arrival
  jitter and deadline misses, raised at once and lowered a tick at a time. Explicit rules: a tick whose input is
  missing gets a host-finalised repeat that every peer applies; when a player's delay changes, inputs stamped for the
  same tick merge with the last one winning.
- **Deferred, not dropped** (the owner, 2026-10-04; multiplayer-research.md §10): other players' actions shown on
  time (the old causally scoped rollback: predict their inputs, re-simulate the cone of a wrong guess), a player's own
  destruction inside their bubble (a sledgehammer blow that breaks the wall at once, not a round trip later), and
  their union. Revisited after the bubble is measured: which destruction effects join a bubble, under what caps, and
  how a wrong prediction feels.

Exit: a 4-player session across machines, two of them far apart (the owner plays with a friend in Finland).

## 17. Profiling and a performance review

Performance-maxxing with instruments instead of guesses, on the architecture that ships: a per-phase profiler
(fracture, split, stress build and solve, physics, links, debris), a heavy-load bench rung per kind of game with a frame
budget each, a synthetic 20,000-body rung (the CPU side of a GPU core: freezing, wakes, tiers, hashing, rendering sync),
then the hottest paths first.

Outcomes may change here, as long as the feel holds:
- **The feel goals,** written down in [goals.md](goals.md), so a taste reviewer can judge against them.
- **The research's survey again, against profiles:** which of the tricks it tagged pay off where the time goes.
- **The cosmetic layer as a lever:** determinism binds only what feeds back into play. Anything that never does (dust,
  sparks, far-off mess) may use what the simulation may not: camera distance, time budgets, the GPU, and a different
  result on each machine. It is not a priority.
- **Reviews:** independent reviewers propose changes that trade fidelity for speed; before-and-after footage of the
  same scripts goes to a taste reviewer against the feel goals; what is kept is logged with its numbers.

Candidates logged so far:
- the stress system: the cost of an iteration (65 ns per bond: a structure of arrays for the 6-vectors, precomputed
  bond blocks instead of `lpAddBlock` per build), a parallel K·x for the biggest structures, a two-level
  preconditioner reusing the rigid clusters as its coarse space, a nested-iteration settle;
- the creak loop over stored overloads only; budget units calibrated to time;
- a spinning barrier in the task pool;
- the sandbox's renderer: `Renderer_Sync` walks every piece and body transform each frame; a change feed from the
  core (pieces whose mesh changed, bodies that moved) would make it O(changes), and static scrap could be merged into
  render chunks per grid cell;
- memory on the floor machine: 432-byte bodies and 296-byte pieces carrying stress and ghost fields everywhere, hulls
  held twice, the fracture scratch (T0 #22); vehicles and rigs that never die (T0 #23);
- fracture's fidelity under load (from milestone 11a). The owner accepts a break that looks different when the engine
  is busy, as long as it stays plausible, and wants such shortcuts weighed here. They must be chosen from counts
  (fracture jobs this tick, cells, pieces), never from time, so every machine takes the same one. Measured in 11a's C0
  (docs/research/m11a-exact-fracture.md): a fracture job's time is 50-73% the keeper merge (a convex hull per pair of
  cells tried), 13-22% the pattern (cutting the cells) and 13-22% the physics hulls, and a third to half of all jobs
  split nothing yet pay for the attempt. Knobs, roughly by what they would save: fewer sites per job; a cheaper merge
  or none (more, smaller pieces); no ghost chips (a cleaner spray); an early out for jobs that will not split; a
  coarser site lattice for wood (geom.h, `lpIMetric`: sites snap to it, so a coarser one makes breaks more regular).
  One shortcut was considered and found worthless: wood's grain axis is stored as an integer vector with components up
  to 16 (within 2.5 degrees of the true axis) where 8 would do (within 5 degrees) and cost less to choose, but the
  choice is made once per piece when its object is created and fragments inherit it, so the coarser axis would save
  nothing per fracture; only objects spawned mid-game pay for the choice (about 1 µs with the fast search).

## 18. Large-map physics zones and persistence

- **Active cells** along the track, around "observers": players, AI cars, and flagged "chunk loaders" (armed
  contraptions, timers, detonators; anything the player sets up deliberately), like Minecraft's simulation distance.
  In lockstep every peer simulates the union of active cells: measure it for 8 to 12 spread-out players on the floor
  machine (the research's flip condition for a hybrid).
- **Outside the active cells:** resting islands sleep; loose debris is resolved by tier (snapped down and frozen, or
  removed); unstable structures are settled with the stress check; flagged Rube Goldberg setups keep simulating.
  Their test is the catalogue's E1: the `contraption` scene, run far from every observer, still sets off its vial
  within 10% of its full-rate tick.
- **Persistence:** zones snapshot alone; a piece lives awake, asleep, frozen, then baked into its zone's static
  geometry, and may be forgotten; the engine offers freeze, bake, wake, delete, restore-to-authored and budgets, the
  games choose the policy. Identity is opt-in, so anonymous rubble bakes and only tagged props persist as bodies (the
  "10,000 cabbages" problem).
- **Wake storms:** a grenade among thousands of sleeping props wakes them in a graceful, counted wave.
- **Zones that lag:** with a finite speed of propagation (milestone 10), a zone whose causal cone cannot reach any
  observer in time may be simulated lazily or at a lower rate and caught up deterministically when it can; the union of
  active zones then costs less than every zone at full rate.
- **Determinism:** activity is derived from shared simulation state (player and car positions), never the camera.
- **Streaming:** add bodies in batches. Rendering LOD is a separate track.

## 19. Creatures, part 2

Bipeds and organic creatures whose locomotion adapts to damage, informed by the adaptive-locomotion deep dive in the
research queue below: generated or searched gait catalogues snapped to a maimed body, or learned controllers in
integer arithmetic; hopping; a capped upright assist that shrinks with capability.

## 20. Dents (cars and armor)

- a cage lattice in object space (about 4×3×6 nodes for a car) is dented by impacts, capped per node
- render vertices interpolate from the lattice (per-vertex crush weight, like GTA's vertex-colour deformation)
- the hull is rebuilt from the lattice only occasionally (on the physics core that ships)
- dented armor around a joint narrows its limits

## 21. Art polish and demo views

Shaders, palette, sky, ambient occlusion, character pipeline (RetroDiffusion low-poly GLB with auto-rigging, Meshy
with target poly count, Blender cleanup via its MCP), point-filtered character textures. Essential for any public
demo; deliberately last. The cosmetic GPU layer (upload-only debris, dust and mess) lands here if it is wanted.

Demo views that make the forces legible, for short videos (the sandbox's L already colours links by load):
- a stress heat map on the pieces, and the load paths drawn along the bond graph;
- contact forces as arrows;
- a rig's support polygon, centre of mass, foot targets and swing arcs;
- supply and pools flowing, and draining through a cut.

Effects and mess, noted while tuning debris:

- **Dirt where debris lands:** decals or vertex-colour darkening on the ground and on walls around scrap and rubble,
  so a fight leaves the place dirty even after the pieces are cleared or sunk.
- **Smoke and fire:** particle smoke and volumetric fire (Teardown-style). Fire ties into material flammability
  ([materials.md](materials.md)).
- **Dust:** soft, fading dust clouds instead of solid motes once a transparent particle pass exists.
- **Toaster profile:** one switch that lowers caps (debris, ghosts, scrap), raises the fragment scale and render
  scale, and turns off shadows, so low-end machines still get the destruction.

## Research queue

Deep dives that need no code and can run whenever agents are free, placed before the milestone they inform.

### Adaptive locomotion: generated and learned gaits for damaged bodies

Informs the creatures milestone that follows the physics-core swap and the character controller (bipeds, organic
creatures, the player as a body).

**Why.** Bodies should adapt to damage on their own (goals.md, "North star"). The hexapod's procedural free gait already
does this for statically stable machines. Bipeds, organic creatures and a believable hobble need more, and procedural
gaits read as mechanical on organic bodies.

**Leads.** From a cursory look on 2026-09-30:
- **UniMate**
  - Sources: Mou et al., "One Unified Model to Animate Diverse Skeletons", https://arxiv.org/abs/2609.05415; code at
    https://github.com/Friedrich-M/UniMate under MIT.
  - What it is: text-to-motion for arbitrary skeleton topologies (bipeds, quadrupeds, birds, fish, insects, snakes),
    zero-shot, with no per-skeleton retraining. It is a flow-matching diffusion transformer that also does
    in-betweening and text-guided edits.
  - Limits:
    - Its output is kinematic (joint rotations over time), not a physics controller.
    - It animates a given skeleton; it does not build one. Building skeletons is the art pipeline's auto-rigging track.
    - It was trained on 13k clips from Mixamo, Objaverse-XL and Truebones Zoo, whose licences govern use in a
      commercial game.
- **Repertoire search** (Cully et al., "Robots that can adapt like animals", Nature 2015): thousands of gaits
  precomputed offline (MAP-Elites), then searched in a few trials after damage. This is the owner's catalogue idea with
  a published recipe.
- **Morphology-agnostic learned policies** (shared modular policies, 2020; MetaMorph, 2022, and successors): one
  physics-based controller for many bodies, zero-shot on new ones.

**Questions:**
1. Can a usable gait for a newly maimed body be produced in a second or two, or must gaits be precomputed? UniMate
   claims real-time generation, but its motion is kinematic: our servos and IK must track it, and it knows nothing of
   balance.
2. **The catalogue.** For each entity, precompute the skeletons damage can produce (each limb lost or shortened).
   Generate or search a gait for each one offline, in our deterministic sim. At run time, snap a damaged body to the
   nearest entry, treating extra limbs as dead weight.
   - How large is a catalogue per entity?
   - How are topologies matched?
   - How is a gait retargeted to the true proportions?
3. **Determinism.** A generated motion is data, so it is safe in lockstep if it is precomputed, or generated once by the
   host and sent as a command. A learned policy evaluated every tick must run in integer arithmetic (quantised
   inference) to be bit-exact across machines; that fits the integer core.
4. Which reads better as limping, hobbling and crawling, and which survives the integer core: a kinematic reference
   tracked by our IK and servos, or a learned physics controller?
5. The licences of the models and their datasets for a commercial game.

**The test it must pass (the owner's worry).** Our destruction can produce far more skeletons than any catalogue
covers, so the catalogue is judged empirically:
1. Build one for a single monster.
2. Subject the monster to many largely random torments: blasts, cuts, lost and shortened limbs, in combination.
3. Measure how well "snap to the nearest catalogued skeleton" performs: how often it finds a usable gait, how far the
   chosen gait sits from the body's true one, and how the gait looks.

A scripted, seeded headless run, so the score is repeatable.

**Output:** a report in the style of milestone 7's (`docs/research/`), with a recommendation and a prototype plan for
the creatures milestone.

### The crawl with one leg left on a side

A mech that has lost two legs on one side (catalogue R9: the right front and rear of the hexapod) cannot walk: no
foot lifts without tipping it over. What it does then is not reliable. The gait calls it stuck when it is told to
move and makes under a tenth of the speed asked for 90 steps on end (`lpGaitDef.stallPace`, `stallTicks`), and a
stuck mech crawls on its belly. Until milestone 11a's C6b it stalled, crawled and made 0.09 to 0.20 m/s; since
then (a box's physics hull has its points and planes in another order) one lurch every second or so starts the count
again, it never gets stuck, and it goes crabwise on its feet: 2.0 to 2.6 m sideways in 10 s and no headway, from 16
starting places of 16.

Tried at C6b and not taken, a stall judged over a window: while told to move, the torso's speed along the velocity
asked and the speed asked are each summed over `stallTicks` steps, and at the end of each such window the mech is
stuck if the first sum is no more than `stallPace` of the second (the sums start again with each window, and when
it stands still or its able legs change). That sets the mech on its belly at step 179 in every run, with either
kind of hull. But the crawl is the weak part, not the stall: with one leg on a side it lurches, single seconds from
+0.4 to -0.75 m, and over 10 s it makes over 0.02 m/s in 57 of 64 starting places and goes backward in the rest
(medians 0.07 and 0.11 m/s); over 30 s it gains ground in 63 and 62 of 64 (median 0.20 m/s). And a window is more
eager than a count: a five-legged mech, which stalls for a second or two now and then, was called stuck in 7 of 64
places with quickhull's boxes and crawled at 0.17 to 0.32 m/s where it had walked at 0.5 to 0.96, and the mech on
four legs with two opposite ones off crawled in every run (0.01 to 0.21 m/s) where it had walked in some.

So the work is a crawl that holds its ground between pulls with one leg on a side (which feet pull, what the belly
does while they reach), and only then a stall rule that sends the mech to it; a stall rule alone does not give
headway. For the creatures milestones (6's follow-ups, 19) or whenever the walker is next worked on. Probes that
measured this are not in the repository; the numbers are from 64 starting places within a metre, 10 and 30 s each.

### A tower that falls toward its cut

A dry-laid tower struck with a felling cut comes down, but not reliably toward the cut (catalogue S5; ten blocks to a
ring do not hinge the same way twice). What would make it hinge: a mortared or bonded tower, or a felling rule.

### A block squeezed out from under a collapse

On the felled tower (catalogue S5), one perturbed run in 108 shoots a 44 t arc of six blocks out from under the
falling tower at 31 m/s: born of a split at 0.2 m/s, it gains up to 12.6 m/s a tick for 8 ticks with nothing but
contacts on it, more energy than the fall above it has. A contact-solver defect (Box3D's, with deep overlap right
after a split), recorded and not tuned away; the core of milestone 12 must not inherit it. To see it:
`python3 tools/perturb-script.py scripts/tower_topple.txt 46`, at the commit that removed `lpShove`'s spin term, body
914 from tick 105.

A second one, at milestone 11a's C6b (seed 83 of that commit's 108 runs): a 69 kg block lying at 0.8 m under a 29 t
section of the fallen tower gains 38.6 m/s in one step (tick 179, body 605) when the 285 kg piece it lies on splits
from its body; the contact's four points carry 2900 N s between them, three of them at 8 to 16 cm of separation.
And on the track (the ladder's own run at that commit): a wheel torn off at tick 255 is run over by its own 1.7 t
car and leaves downward at 58.6 m/s (tick 292). The same class: a light body between heavy ones in the step a body
is born or dies. At C7b's 108 runs (seed 24) a 0.1 m^3 block born at tick 154 goes from 4.7 to 27.8 m/s in the step
of tick 168, 2 m up under the falling tower: the same kind, under S5's limit.

Where the deep overlap after a split comes from (measured at C6b, `docs/research/m11a-exact-fracture.md`): not the
physics hull (cells of one fracture job never overlap by more than 2 um at birth without the keeper merge), but
the keeper merge. A merged keeper is the convex hull of its cells and may cover any part of a neighbouring cell
but its centroid, so it reaches into the cells beside it by centimetres to a metre: 6% of the contact points
between one job's cells at birth are deeper than 5 mm. A merge that refused a hull reaching into a cell it does
not take (exactly testable since 11a) would end that; it is a change of look and of every hash, not made.

### Mining NVIDIA Blast for ideas

Informs milestone 11b (cutting) and the fracture work after it; deferred out of milestone 11 by the owner
(2026-10-04). NVIDIA Blast (BSD-3) is pre-authored destruction: chunks and bonds made offline, a stress solver that
spreads forces iteratively with no convergence check, CPU only. It is not a replacement (our fracture is live and
procedural, our stress solve exact on its oracles), but parts of it may be worth taking:
- its damage shaders (how an impact's shape and falloff turn into bond and chunk damage);
- per-mode bond limits (compression, tension, shear, bending separately);
- the low level's design: allocation-free, serialisable, deterministic by construction;
- how it splits actors and generates bonds between authored chunks.

**Output:** a short report in `docs/research/` with what to take, where it would go, and what it would replace.
