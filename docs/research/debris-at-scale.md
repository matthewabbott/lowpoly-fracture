# Debris at scale: many bodies, cheap proxies, bounded influence

Written 2026-11-30, as the output of the roadmap's research item of the same name ("Research queue"). The question:
how the engine carries thousands, at best tens of thousands, of debris bodies in lockstep, and a million on the moon,
while a player's own moves and hits never wait. The owner's rulings (2026-11-30, in that roadmap item):
- large and medium debris keeps its own hull;
- small debris becomes real two-way balls (a baseball, a golf ball), drawn as its own spinning polyhedron: the ghost
  tier turns into balls;
- light debris (20 to 30 cm) meets cars and walkers as an immovable wall in their frame; the heavy body takes only a
  cheap hit event, and drives or steps over ground debris, never stuck;
- the moon: a million bodies, deterministic in lockstep on any GPU, on the floor machine (GTX 780 Ti).

**Sources.** The reports live outside the repo, in the graveyard's `research/2026-11-30-debris/`
(`../lowpoly-fracture-graveyard/`, called G below); this record cites them for detail and does not repeat them.

| report | what it is |
|---|---|
| `G/gustafsson.md` (A) | Dennis Gustafsson's solver talk (BSC 2025), posts and blog |
| `G/engines.md` (B) | shipped GPU and many-core engines: Bullet 3 OpenCL, PhysX, Havok FX, Warp, Box3D |
| `G/frontier.md` (C) | posts and repos of 2026: million-body demos, lockstep GPU sandboxes |
| `G/academic.md` (D) | 30 papers: Tonge, AVBD, Müller 2013, BLAZE-DEM, SPFP |
| `G/kepler.md` (E) | the GTX 780 Ti measured: E11, a probe, an integer sphere toy (code in `G/kepler/`) |
| `G/debris-survey.md` | the first technique survey |
| `G/debris-measure.md` | the debris lab on Box3D (local branch `debris-lab`, never pushed; spark2, best of 2-3) |

## 1. What was measured

### Box3D's cost per body (debris lab, spark2)

`--rain N`: N hull rocks of 0.2-0.45 m thrown onto a 16 m square; ms per step, mean of ticks 60-300.

| N | hulls, 1 worker | hulls, 4 | spheres, 1 | spheres, 4 | today's tiers, 4 |
|---|---|---|---|---|---|
| 2,500 | 3.28 | 1.53 | 1.07 | 0.75 | 0.43 |
| 5,000 | 9.74 | 3.91 | 3.10 | 1.91 | 0.53 |
| 10,000 | 29.2 | 11.2 | 10.1 | 4.93 | 0.67 |
| 20,000 | 83.8 | 26.2 | 28.0 | 12.5 | 3.16 |

- **The knee:** hulls cross 16.7 ms at about 15k awake bodies on 4 workers and 7k on 1. Spheres cost about half
  (2.1-2.3 times cheaper per body). Hull narrowphase grows about 2.9 times per doubling as heaps deepen.
- **Settling buys the most:** today's tiers carry the same 20k rocks in 3.2 ms.
- These are the Spark's cores (Cortex-X925); the floor's i5-4670 was not run on this rung.

### The overpass rung

A 52 m concrete deck on six piers, the crane, four cars, 96 charges. Peak 5,314 pieces and 2,581 bodies; mean step
2.10 ms at 4 workers. During the collapse the step peaks at 11.9 ms (physics 8.4) and its worst tick is 32.7 ms. Four
workers barely help there (physics 8.6 to 8.4 ms) because the collapse is one contact graph.

The fallen deck becomes one body of 1,919 pieces that creeps at 3 cm/s and never sleeps: Box3D's sleep speed is
max(linear, angular times extent), and the extent is 52 m. It costs 3-4 ms a tick and holds the largest unit together.

### Balls and proxies (overpass, 4 workers)

- **The ruled band is today's ghosts.** Pieces under 5 / 10 / 20 / 30 cm are 2.6 / 5.8 / 8.5 / 32% of bodies at
  fragment scale 1; every 5-10 cm piece is a ghost today, and most light debris is 20-30 cm.
- **Per awake body,** a sphere saves 2-6% in the 5-10 cm band and 10-18% if widened to 30 cm.
- **Ghosts as two-way balls at today's budgets:** mean step 2.07 to 2.68 ms (+29%; +40% at 1 worker), peak 16.9 to
  17.0 ms, awake mean 645 to 1,421. The cost is balls still rolling after the collapse. Balls now touch actors (cars,
  crane, hexapod): 224 contacts a second under 10 cm, against none.
- **Look:** at play distance hulls and balls are indistinguishable; close up, 30 cm proxies rest tipped on an edge.
  Radius: the mean of the equal-volume and inscribed radii; rolling resistance 0.2, else balls never sleep.
- **The ground as a boundary is negative:** our plane pass costs more than Box3D's ground contacts save (rain +25%
  at 2.5k bodies, +80% at 20k; serial, and it resets Box3D's contact cache).

### The bubble under a collapse

A hexapod under the deck; the bubble is its unit plus every unit whose swept bounds over d ticks reach it. Before the
charges it is the hexapod's 20 bodies, never crossed.

| config | d | bodies in collapse, p50 / p95 | ticks crossed | bodies after, p50 | crossings after |
|---|---|---|---|---|---|
| today | 4 | 239 / 523 | 66% | 209 | 0.3% of ticks |
| today | 12 | 282 / 858 | 81% | 209 | 0.3% |
| drift freeze | 4 | 239 / 523 | 61% | 20 | none |
| drift freeze | 12 | 282 / 858 | 74% | 20 | none |
| balls | 4 | 533 / 655 | 80% | 505 | 0.6/s |
| balls and drift freeze | 4 | 529 / 655 | 73% | 93 | 16% |

- A light cone of 1 or 4 contact hops a tick bounds nothing: the heap is shallow, four hops reach all of it.
- Re-stepping the bubble in a collapse costs 0.8 (d = 4) to 3.4 (d = 12) times the world's awake work at p50.
- Making light debris and pieces under 1 litre one-way cuts units 6-7 times but bodies only 12%: the rest is the deck
  body and what rests on it.

### The floor GPU (GTX 780 Ti, Vulkan 1.2 over ssh)

E11's solve at 100k contacts, ms per step:

| dialect | 780 Ti | ratio to F | RTX 3060 ratio |
|---|---|---|---|
| F | 33.9 | 1 | 1 |
| I32 | 36.7 | 1.08 | 1.13 |
| V4 | 40.8 | 1.20 | 1.25 |
| I64 | 44.6 | 1.31 | 1.72 |

The integer sphere toy (positions in 2^-20 m, 4 substeps a 60 Hz tick, one Jacobi pass each, integer sums, no
rotation, friction or restitution), bit-identical on the 780 Ti, the GB10 and the aarch64 and x64 CPU twins at every
size, ms a tick:

| spheres | 780 Ti, sorted dense grid | 780 Ti, hashed grid | GB10, sorted |
|---|---|---|---|
| 100k | 4.5 | 17.2 | 0.91 |
| 300k | 12.0 | 62.5 | 2.44 |
| 1M | 38.9 | 254 | 8.95 |

- **At 60 Hz the card fits** about 300k such spheres, or about 40k convex contacts in E11's solve (F; 26k in V4,
  from a fixed 5.3 / 8.0 ms plus 0.29 / 0.33 µs a contact). A million active convex bodies is out by about 20 times.
- **What Kepler punishes, in order:**
  1. scattered memory: sorting by cell into a dense grid gives 6.5 times;
  2. atomics: spread global atomics run at 1.8 G/s (1/14 of the GB10), shared-memory atomics are emulated;
  3. a latency floor of about 40 µs per kernel: E11's 13 colours cost 5-8 ms a step before any work;
  4. Windows' 2 s watchdog: two batched 100k runs reset the driver;
  5. only then 64-bit products (23-29 times fp32 fma, 1.2-1.3 times on the whole step).
- int64 atomics on buffers and in shared memory are exposed.

## 2. A recommendation per tier

"Under way" means the debris agent's branch `debris-ship`, not yet merged.

**Full hull (medium and large debris, pieces of structures).**
- *Before milestone 12, on Box3D:* full debris freezes by the drift rule by default (overpass awake mean 2,225 to
  1,189 with everything two-way); a large slow body sleeps by its speed, not angular speed times extent, so the deck
  sleeps. Both under way, with the overpass rung on the ladder. Caps stay counts.
- *In the integer core:* the soft step as planned, with Box3D's 2026 collision savings carried over (contact
  recycling, the inscribed-sphere cull of SAT); the drift and large-body rules as core rules from state; a mass from
  the exact cell. Later, measured against today: no pair-wise persistent state under substeps (A, card 6), breaking
  inside the step (A, card 12), merging bodies that move together (D, Coevoet 2020).

**Light (20-30 cm).**
- *Before milestone 12:* stays one-way among debris (it touches static bodies only; no light-full contact was ever
  seen), and gains the owner's wall: against a car or a walker the light piece bounces off as if the heavy body were
  infinitely heavy, and the heavy body takes a counted impulse and damage event through the hit path when the hit is
  fast. Wheels and feet pass over it, never stuck. A design note is under way, not built.
- *In the integer core:* the pair is a data rule (one side's inverse mass zero in that pair), so the light piece never
  joins the heavy body's unit and so never its bubble.

**Balls (5-10 cm, today's ghosts).**
- *Before milestone 12:* ghosts become two-way Box3D sphere bodies with the piece's own mass and inertia, drawn as
  their exact cell spinning, rolling resistance 0.2, in the ghosts' count budget, frozen by drift. Price measured:
  +29% mean step on the overpass, peak unchanged. Under way.
- *In the integer core:* a sphere is one more shape of an ordinary body, in the same solver, so two-way costs
  nothing extra; only the shape switches, so the switch is lossless (D, §4.2). Sphere-sphere and sphere-hull contacts
  are exact in integers (a squared distance; plane distances against the cell's exact planes). A separate GPU kernel
  for balls comes only if a feel test shows its one-substep lag on hull bodies is invisible.

**Ghosts and puffs.**
- *Before milestone 12:* puffs stay cosmetic and may differ per machine. Ghost flight survives only as the budget
  ladder's overflow past the ball cap (balls over it fly as ghosts, then end as particles).
- *In the integer core:* a body with nothing in its swept bounds leaves the solver and flies its parabola exactly,
  rejoining when something is near (survey §7); that replaces the ghost as a separate tier.

**Frozen and rubble.**
- *Before milestone 12:* the drift freeze above is the biggest single lever: it is what empties the bubble after a
  collapse (209 bodies to 20). Frozen rubble stays a solid, fragile collider.
- *In the integer core:* sleeping bodies stay colliders. The ground and static world as a boundary for small slow
  bodies (a grid of exact planes, survey §6) pays only once collision is ours; frozen rubble of a tile can bake into
  one static compound.

**The moon's sphere tier (new).**
- *Before milestone 12:* none on Box3D; the sphere toy (`G/kepler/spheres.c`) is its reference.
- *In the integer core and on the GPU:* integer sphere bodies on a dense grid kept sorted by (cell, key) with a stable
  multi-pass radix sort every few ticks, a gather per body and no atomics in the solve. On the 780 Ti: 300k at 60 Hz,
  1M at about 25 Hz (an estimated 20 ms at 2 substeps). Rotation, friction and two-way contacts with hull bodies are
  not yet costed. So the moon on the floor is a million mostly asleep or slow, a few hundred thousand moving, and a few
  tens of thousands of convex contacts in the hull solver.

## 3. The asks of milestones 12, 13 and 15

Each line is a requirement in the roadmap's terms; those not already there are added to its sections.

**Milestone 12, the core:**
- Spheres are a first-class body shape: collision by the sphere, mass, inertia and the drawn shape from the exact
  cell, so switching shape is lossless; rolling resistance with it.
- The per-pair mass ratio is data beside the collision classes: a pair may treat one side as infinitely heavy (light
  debris against a car or walker), and a body that only receives joins no unit of the body that pushes it.
- A set of bodies smaller than its unit can be stepped with the bodies touching it held as kinematic boundaries at
  their confirmed motion (the bubble under a collapse is the avatar, not its 240-330-body unit).
- Sleep and freeze are the core's own rules from state: full debris freezes by drift, a large slow body sleeps by its
  speed, not its angular speed times its extent; sleeping bodies stay colliders.
- Box3D's 2026 collision savings carry over (contact recycling, the inscribed-sphere cull of SAT), or the twin loses
  its 2.5 times.
- Measured before the image format is fixed: stacking and settling with no pair-wise persistent state under substeps;
  if they hold, a unit's image is its bodies.

**Milestone 13, the GPU:**
- Bodies are kept sorted by cell (a dense grid, a stable multi-pass radix sort by (cell, key)); kernels gather, and
  avoid shared-memory atomics and scattered reads (the 780 Ti: 6.5 times, 1/14 the atomic rate).
- Every submission stays far under Windows' 2 s TDR on the floor (0.3 s worked): catch-up and re-steps never batch
  many ticks into one.
- Few, fat dispatches: Kepler's ~40 µs floor a kernel makes m7's ~220 dispatches a tick cost about 9 ms before any
  work, so colours are fused or capped and the overflow is averaged.
- Lists in canonical order: contacts radix-sorted by integer keys after the narrow phase, rows reserved in a fixed
  order, per-body sums gathered in contact order.
- Poses stay on the device; the CPU reads back a count-capped list of events (hits on avatars, vehicles, rigs).
- The sphere tier's kernel comes first: 300k two-way spheres under 16.7 ms on the 780 Ti (the toy: 12.0 ms).

**Milestone 15, the bubble:**
- Hits from light debris and balls reach an avatar, vehicle or rig as events, never as bodies in its bubble.
- Measured on the overpass rung beside a mech at 4 and 12 ticks: the bubble's bodies, crossings and re-step cost
  (today 240-330 bodies, 66-81% of ticks crossed, 0.8-3.4 times the awake work), the count cap set from them.

## 4. Weighed and set aside

- A ground plane of our own on Box3D: +25-80% on the rain; it pays only once collision is ours.
- A ball band of 20-30 cm: 10-29% cheaper per body, but such balls rest tipped on an edge close up.
- Bodies built from particles or shape matching (Flex, Harada's clusters as the body model): they lose the exact hull,
  flat faces and stacking.
- Clumps of many spheres for shards: they give away most of the 25-50 times saving (BLAZE-DEM) and add artefacts.
- One-way cosmetic small debris (Havok FX, Gustafsson's 2026 voxel debris): small debris is two-way by ruling.
- A light cone of k contact hops a tick as the bubble's bound: in a heap it equals the units.
- A sampled distance field of the static world: memory, a rebuild per collapse, and a float gradient where exact
  planes exist.
- Float determinism on the GPU (quantised float impulses, superaccumulators): it fixes sums only and needs a vendor
  list.
- Camera-driven deletion and per-client rubble: they read the camera or differ per machine.
- State sync for motion (Teardown) and state-corrected resimulation (Chaos): lockstep is decided.
- Bullet 3's fixed-direction SAT fallback: inexact.
- PhysX 5, Warp, Newton and MuJoCo Warp as components: vendor-bound, none runs on Kepler.
- A decoupled look-back scan (Onesweep): it needs forward progress between blocks that Vulkan does not promise.

## 5. Open questions for the owner

1. **The moon on the floor:** the 780 Ti steps a million integer spheres at about 25 Hz and 300k at 60 Hz. Is the
   floor's moon a million with most asleep or at a lower rate, or a million in motion at 25-30 Hz?
2. **The moon's place:** an exit of milestone 13 (after the sphere kernel), or a demo after it?
3. **Piece size:** the ball band holds 2-4% of bodies at today's fragment scale; at half scale about 27% are under
   20 cm. Finer fracture with many more balls, or today's piece sizes?
4. **Balls beside hulls on the GPU:** a separate sphere kernel gives hull bodies the balls' push one substep late. If
   a feel test shows it, may the balls stay in the hull solver at its GPU cost?
5. **The floor headless:** compute ran over ssh with the console logged on throughout. May one test log it off, to
   prove the floor machine runs with nobody logged on?
