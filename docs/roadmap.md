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

How the work runs:
- the lead agent decides and proceeds within those aims, with a lot of autonomy (the owner, 2026-11-27). The owner is
  asked about spending money, hardware and changes of direction;
- every milestone ends with a short simplicity pass by independent reviewers (seams first: a subsystem behind a clean
  boundary with its own outcome tests can be swapped whole); a proposal stays if the catalogue passes, the code
  shrinks, and the bench does not regress beyond noise;
- performance is measured on the dev box and on the floor machine (CLAUDE.md names them; [perf-log.md](perf-log.md)
  says how);
- `master` is fast-forwarded to `sandbox` after each milestone; every push range is checked for game names first (the
  games live in their own private repository).

The history of each finished milestone (its steps, measurements and reviews) is in git and in the full roadmap
behind the tag: `git show docs-archive-2026-11:docs/roadmap.md`.

## Order

One at a time. Done: 1 to 10, 11a and 11b; 11 decided, provisional on its gate.

1. Chunky fracture + debris tiers (done)
2. Toppling and stress points (done)
3. Breakable links and assemblies (done)
4. Stress at scale (done)
5. Articulated objects and systems (vehicles first) (done)
6. Creatures and mechs (done)
7. Deep research: destruction engine architecture (done), closed by determinism hardening
8. The physics seam (done)
9. The outcome catalogue, the engine surface and a seams-first review (done)
10. Commands, hashes and the first co-op (done)
11. The arithmetic decision (decided: block-scaled integers; the gate is open)
11a. Exact fracture geometry (done)
11b. Cutting and chopping (done)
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

## Open questions for the owner

Each was measured and left unbuilt; the numbers are in the record named.
- **The default N of fracture under load** (`lpWorldDef.fullFractureJobsPerStep`, 16: a step's first N jobs break in
  full, the rest leave whole what they would throw nothing out of). 16 keeps one blast always in full; at 0 the keep's
  worst tick falls from 14.8 to 9.6 ms, the contract still passes and what a blast throws out is the same to the bit,
  but stone breaks into half as many pieces and the rim round a crater is stronger
  ([the 11a record](research/m11a-exact-fracture.md)).
- **Fracture under load as the only behaviour,** if the cheap rule goes well.
- **Coarser fracture under load** (rule A: a loop of site draws gives up after 32 refused in a row): halves the job
  time for 10 to 57% fewer cells, larger pieces at a blast's rim. Proposed, not built.
- **Welds across a gap:** 2,088 of the step's 7,586 welds on the ladder join pieces more than 0.1 mm apart (up to the 3
  cm margin). A rule "a child welds across a gap only where its parent was welded across one" keeps 29% of them.
- **The keeper merge's overlap at birth, and with it the float face test.** A merged keeper is the hull of its cells and
  reaches into its neighbours by up to a metre (6% of the contact points between one job's cells at birth are deeper
  than 5 mm; it feeds "A block squeezed out from under a collapse" below), and the faces it bridges are why
  `lpTryBond` keeps its one float tolerance (2.6 degrees, 2 mm). A merge that refuses a hull reaching into a cell it
  does not take would end both, at the price of the look and every hash.
- **Corner cuts** that change behaviour for speed: welcome by default since 2026-11-27 (goals.md, "The aims"); the
  early outs measured in 11a are the record's.

## Done

### 1. Chunky fracture + debris tiers

"Cooking the books": the fracture detail is real, but most fragments become cheap objects (puff, ghost, light, full;
rest states, shoving and the budget ladder: [architecture.md](architecture.md), "Debris tiers"). Grabbing or launching
a piece promotes it to full; over budget, debris is demoted down the ladder instead of popping.

### 2. Toppling and stress points

A quasi-static stress solve on each structure's bond graph, joints with their own strengths, strain so joints creak
before they give, toppling from no-tension joints, slender pieces snapping mid-span, resting loads, the masonry pattern;
structures solve in parallel, each within its share of the step's budget. The ruins scene shows structures failing
where they are weak (`scripts/ruins_demo.txt`).

Open, when measurements call for them: ground joints, so whole walls can overturn off their foundations; slump (a
structure that sags into a new rest pose instead of cracking), mortar relief, creak sounds.

### 3. Breakable links and assemblies

Links (`link.c`) are Box3D welds, hinges, ball joints and ropes between objects: they tear under load (polled after
each step, not taken from Box3D's joint events), blasts damage them, they outlive their pieces, structures carry what
hangs on them. The yard scene shows them (`scripts/yard_demo.txt`).

Open: slider links; segmented ropes and chains (one distance constraint per rope for now), buoyancy, link sounds; a
grab that follows its piece through a fracture (the sandbox's grab drops then).

### 4. Stress at scale

A big building decides a local hit in a few steps: rigid clusters as super-nodes (`PᵀKP`), the Δ-form, a fidelity
ladder chosen per structure from counts with audits once calm, the budget shared by the structures that want it
([architecture.md](architecture.md), "Stress"). A patch level with the far field pinned was tried and dropped: the
oracle showed it breaking joints it should not. A nested-iteration settle and a two-level preconditioner were not
needed (settling the keep takes 65 to 75 ms) and wait in milestone 17.

### 5. Articulated objects and systems (vehicles first)

Three layers: the body (pieces and links, capped motorised joints, stress on moving bodies by inertia relief), systems
(channels, sources and supply by reachability over carrier bonds and links; part detonators), and capability (a
summary each client reads). A wheel is a link with no Box3D joint (a shape-cast suspension, an impulse tyre solve per
body); controls are persistent hashed state; identity lives on each piece. The car kit, the track and the crane
showed it.

Open:
- car-on-car crashes: Box3D sweeps only against static bodies, so two fast cars could pass through each other; not
  measured yet (an `isBullet` flag per vehicle if they do);
- Box3D's wheel joint stays unused, the fallback if the shape-cast suspension ever fails a case; its force getters are
  wrong (`extern/box3d/PATCHES.md`);
- the track's box scenery is placeholder art; a real track and AI drivers belong to the game.

### 6. Creatures and mechs

The hexapod mech: rigs in the core (limbs as chains of motorised hinges, kinematics from link frames, IK, capability
per limb), a free gait with a balance check that makes a tripod on six legs, a ripple on five and a wave on four, a
belly crawl below that, pools, nerves and jams, strikes and grabs that wait for balance, bones that crack and snap on
landing ([architecture.md](architecture.md), "Rigs").

Open:
- a hard landing rebounds at up to Box3D's `contactSpeed` (3 m/s), which pushes sunken soles back out of the ground; a
  lower world setting would change every scene's hashes, so it waits for a reason beyond the mech;
- the damaged gaits move by about 5% with small changes to the kit (a sole's mass, its shape): their tests keep a
  margin under what the gait asks;
- the sandbox's strike aims from the chase camera's fixed view; aiming belongs to the game;
- cosmetic drips where a carrier link broke; the kit is placeholder art; bipeds, hopping and learned gaits are
  milestone 19 and the research queue.

### 7. Deep research: destruction engine architecture

[multiplayer-research.md](multiplayer-research.md) is the decision record: convergent lockstep; CPU determinism across
OSes, CPUs, compilers and emulators once three hazards of ours were fixed; the GPU in block-scaled 32-bit integers.
Closed by determinism hardening: the cross-platform CI, portable maths, our own report order, the floating-point guard
and self-test ([determinism-rules.md](determinism-rules.md)).

### 8. The physics seam

Every Box3D call goes through `src/phys.h` (`src/phys_box3d.c` is the only file that sees Box3D; the build enforces it),
the maths is our own (`lpmath.h`), and wakes test the pieces' real bounds. The lag experiment (every physics read a tick
late, as a GPU pipeline would give; commit 0b013bd; its verdict is in this file's milestone 8 at tag
docs-archive-2026-11) found what breaks: the servos, the tyres, freezing, stress loads after a snap, and reads from two
ticks mixed. What it asks of milestone 12 is listed there; the experiment's code is gone.

### 9. The outcome catalogue, the engine surface and a seams-first review

[catalogue.md](catalogue.md) is the contract; contact sheets in `docs/catalogue/`, behaviour references in
[references.md](references.md). Game policy left the core for definitions: materials and joints per world, the gait as
a replaceable policy (`lpGaitDef`, `lp_walkerNone`), calibration in `lpWorldDef`, a fuse (`lpDetonatorDef.delay`).

Open:
- frozen rubble wakes only when struck at 1.5 m/s and keeps none of the strike's momentum, so a domino run is pushed
  over one frozen domino at a time and small dominoes stall: milestone 18's wake work and the hauling game's gentle
  contacts;
- grouping the stress state into its own records, and one load watch for links, wheels and feet: with milestones 12
  and 14, which restructure that state;
- one push over physics and loose bodies (hash-sensitive on every rung's blasts): milestone 18 rebuilds the push;
- the rig's thresholds into `lpRigDef`: with the creatures milestone.

### 10. Commands, hashes and the first co-op

Every input is a tick-stamped command (`src/command.c`); the state hash is kept per slot in eleven categories
(`src/hash.c`); sessions agree on every setting before play (`src/session.c`); causal units and the two-world lab
(`src/units.c`, `src/lab.c`); a finite speed of propagation for stress and supply (`stressHopsPerTick`,
`supplyHopsPerTick`); lockstep co-op headless and in the sandbox (`app/net`), and agents that play it
(`tools/coop.py`, `test/coop`). The lab's verdicts: a repair must ship the warm starts with the motion and come within
a few ticks, so real repair is the host's image of the tick plus a re-simulation (milestone 14).

Open:
- a car stays "driven" once wrecked, until V; a released car coasts for ever at throttle 0 (no rolling resistance:
  a vehicle matter);
- one player leaving ends the session for all, until milestone 16's host migration and catch-up.

### 11a. Exact fracture geometry

Done 2026-11-28; the record is [research/m11a-exact-fracture.md](research/m11a-exact-fracture.md). Every piece
carries its exact form on a 2^-16 m grid (an object spans ±128 m in its own frame), every cut is an exact clip, a
piece's physics hull is its own faces, and which pieces weld and which cells stay anchored are decided on integers;
the engine asks neither quickhull nor GJK. The exit check is `tools/check.py --fractures --all --strict`. Left: the
float face test in `lpTryBond`, with the merge's overlap (open questions above); mass from the exact cells, and the
ghost edge at a seam between static pieces (milestone 12).

### 11b. Cutting and chopping

Done 2026-11-30; the record is [research/m11b-cutting.md](research/m11b-cutting.md) (architecture.md, "Cuts"). The
owner's third way to break things (2026-10-02): a cut (`lpCutDef`, a command) is an edge swept along a direction, an
energy and a hardness; it cuts pieces strictly softer than it, in the order it reaches them, paying each material's
cut resistance per m^2 of section, on one exact plane per body. A slice parts a piece in two (a log, a rope, an arm to
the bone, a lintel whose top then falls); an axe's blow takes a chip out of a V and deepens one notch until the stress
check fells the tree, toward the notch (the roadmap said away: a tree notched on one side falls toward it, as S4's
tower toward its felling cut). The sandbox has a sword and an axe; the bench a `cuts` rung. Left out on purpose: a cut
ending inside a piece, grain in the resistance, blades as bodies, blade wear.

## 11. The arithmetic decision (a spike)

Decided 2026-10-04 by the owner on the GPU lab's evidence: **block-scaled integers (V4)**
([research/m11-gpu-lab.md](research/m11-gpu-lab.md), multiplayer-research.md §10). Both decision points (outcomes on
the twins against Box3D; bit-exact on every device) passed for both dialects on every device to hand; the tree with
both dialects is tagged `m11-dual-dialect`. The lab is `lab/gpu` (its README).

**The gate before milestone 12 passed** (2026-11-30, research/m11-gpu-lab.md): E11 and the toy bit-exact on the floor
machine's GTX 780 Ti, V4 at 1.20 times F. A Pascal-class card and an AMD GPU gate deleting Box3D at the end of
milestone 13, not starting milestone 12 (the owner, 2026-11-28); both need hardware.

## 12. The core with its CPU twin

In block-scaled integers, milestone 11's verdict (V4: the toy in `lab/gpu/toy` is the reference for its formats,
rounding and helpers). The design in [research/m7-gpu-integer.md](research/m7-gpu-integer.md): block-scaled 32-bit fixed
point with 64-bit products, 64-bit world positions, per-body exponents; Box3D's graph-coloured soft step transcribed,
coloured per tick from state; bodies, hulls, a sorted broadphase, SAT, the four joints with motors and limits, islands
and sleep, GJK and casts; the one-tick pipeline lag as deterministic semantics. It runs behind the seam beside Box3D,
switchable per world, with overflow freedom checked (lint rules, UBSan, Frama-C or CBMC on the kernels).
Requirements from milestone 10's design:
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

And from debris at scale ([research/debris-at-scale.md](research/debris-at-scale.md)):
- spheres are a first-class body shape: collision by the sphere, mass, inertia and the drawn shape from the exact
  cell, so switching shape is lossless; rolling resistance with it;
- the per-pair mass ratio is data beside the collision classes: a pair may treat one side as infinitely heavy (light
  debris against a car or walker), and a body that only receives joins no unit of the body that pushes it; one
  table of class pairs (solver contact, one-way, event only, nothing) then replaces debris step 6's bounce pass. The
  solver itself still launches what a much heavier body pinches: after the wheel's reaction cap, the one launch left
  on seven rungs is a 0.78 kg ball pinched between a 941 kg chassis at 4.4 m/s and the road, 1.4 to 13.6 m/s in a
  step (overpass, tick 253; a mass ratio of 1200). And a wreck of 1.2 t pinned between the fallen deck (1,008 t) and
  the stones under its bottomed-out wheels bounces with them at 5 Hz, 0.1-0.2 m/s, for good (overpass, world seed
  2, ticks 300-1200): the same with the wheels' push replaced by a constant force, so it is the solver's, not ours;
- a set of bodies smaller than its unit can be stepped with the bodies touching it held as kinematic boundaries at
  their confirmed motion (under a collapse the bubble is the avatar, not its 240-330-body unit);
- sleep and freeze are the core's own rules from state: full debris freezes by drift, a large slow body sleeps by its
  speed, not its angular speed times its extent; sleeping bodies stay colliders. For full debris the still rule
  (`debris-ship`'s step 2: still by its own velocities for 30 steps counts as asleep) replaces the drift freeze, which
  froze a felled tower mid-topple;
- Box3D's 2026 collision savings carry over (contact recycling, the inscribed-sphere cull of SAT);
- before the image format is fixed, stacking and settling are measured with no pair-wise persistent state under
  substeps: if they hold, a unit's image is its bodies.
- units step at their own rates with count-capped catch-up, and a held unit keeps its velocities (Box3D's wake zeroes
  them): the out-of-sight pause of §18 lives here, not on Box3D.

And from the moon (milestone 13's test in spirit; all three of its panel asked for the first two):
- no host pass over every body a tick: rubble is compact and keyed, on shared immutable exact shapes, with no full
  piece record a small body, and the CPU works per event and per list of the changed and the woken;
- the state hash as order-free integer sums per body, reduced where the bodies live, the same function on the twin,
  sleep and class state in it, and a dump by key;
- balls in the one solver: colour-free ball rows, one canonical contact a pair across classes, a ball's swept
  promotion into a hull's solve and its wake inside the substep;
- substeps and the colour cap as tick inputs from counted load; capacity counted, and run out deterministically and
  visibly (a cap on contacts per body, high-water marks per phase, range proofs at 2^20);
- settling measured before milestone 13: sleep, wake, friction and rolling resistance as rules in the step, a
  return-to-rest test, no forced sleep;
- the rung before the GPU: `moon` at 2^14 on the twin and in CI by this milestone's end (2^20 on the twin under about
  1 s a tick on 8 workers is a target, not a gate).

Exit: the catalogue passes with tolerances on the integer core; the twin at 1 worker within 2.5 times Box3D (1.5 with
AVX2); identical hashes across the CI matrix.

## 13. The core on the GPU

A Vulkan runtime (one command buffer per tick, timeline semaphores, readback), every kernel from the core's shared
C-and-HLSL sources, differential tests against the twin on every GPU to hand, the startup self-test battery in the
handshake with the twin as the fallback, and the GPU or the twin chosen per tick by body count (they give the same
bits). Box3D and its patches are deleted at the end if the gate passes, there and on a Pascal-class card and an AMD GPU
(multiplayer-research.md §4); until then, Box3D stays. The GPU is the default (the owner, 2026-12-01): all of the
rigid-body physics on it, balls and hulls in one solver, so neither feels the other late; if one solver costs too
much, a trick before a compromise (only the balls predicted to reach a larger body join its solve, never ball
against ball).

From debris at scale ([research/debris-at-scale.md](research/debris-at-scale.md); the 780 Ti measured):
- bodies are kept sorted by cell (a dense grid, a stable multi-pass radix sort by cell and key); kernels gather and
  avoid shared-memory atomics and scattered reads;
- every submission stays far under Windows' 2 s TDR on the floor: catch-up and re-steps never batch many ticks;
- few, fat dispatches: Kepler's ~40 µs floor a kernel prices ~220 dispatches a tick at about 9 ms before any work,
  so colours are fused or capped and the overflow averaged;
- lists in canonical order: contacts radix-sorted by integer keys after the narrow phase, rows reserved in a fixed
  order, per-body sums gathered in contact order;
- poses stay on the device; the CPU reads back a count-capped list of events (hits on avatars, vehicles, rigs);
- the sphere tier's kernel comes first: 300k two-way spheres under 16.7 ms on the 780 Ti (the toy: 12.0 ms).

Exit: 5,000 awake bodies under 16.7 ms on the floor machine; 20,000 under 8 ms of GPU time on the 3060; hashes
identical after a driver update. And in spirit (the owner, 2026-12-01: a test that feels frankly unrealistic; missing
it does not fail the milestone, not attempting it does), the moon as a panel of three agents told to be outrageously
ambitious set it (2026-12-01; their two rounds in the graveyard, research/2026-12-01-m13-exit):
- **The scene** (rung `moon`, 3,600 ticks): the town block under a bank of N sleeping bodies (90% balls of 5-10 cm,
  10% hulls, instanced from a few thousand exact cells) behind a bonded wall. At tick 60 charges breach the wall over
  12 m and the bank drains through the choke into the streets; one player drives across the flood, one walks the
  hexapod in and grabs; a paddle only chips can reach hangs in the outflow; at tick 600 buried charges go off. Nothing
  but the engine's own blasts and contacts moves a loose piece.
- **It passes** when every body has moved its own radius and gone over 0.25 m/s; a share of N is over 0.25 m/s at
  once for 30 ticks (N/2 at the top tier, N/3 below); the paddle swings 15 degrees or more, and under 2 in a control
  run with the chips' impulses off (balls that push back, not decoration); the car leaves upright on four wheels and
  the grab completes; no body outruns the fastest one a blast threw by 10 m/s; 99% are asleep or frozen by the end,
  none forced, with the tick back under 16.7 ms; the hash matches every tick across the session's GPUs, against the
  twin and after a driver update; a capacity that runs out is counted and fails the scale (nothing culled or
  replaced).
- **The score:** confirmed ticks a second over the slowest 60-tick window from the breach to the end, unpaced and
  headless, from command intake to the tick's hash fence with the host's work in it; the worst of three runs, the
  run's mean beside it. Slowed, never stuttering: no tick over 1.5 times the mean of the 30 before it, no submission
  over 8 ms on the floor. A paced four-peer replay reports the feel (the p99 display gap, the worst stall).
- **Tiers** (ticks a second on the 780 Ti / the 3060): outrageous, 2^20 bodies at 30 / 60 (a mean of 48 on the
  780 Ti), 5% of N more born by fracture during the run, in one session of the 780 Ti, a 3060, a Pascal card and an
  AMD card (a card nobody has is recorded unverified); the bet, 2^20 at 15 / 45; serious, 2^17 at 20 / 60, the
  780 Ti with one other vendor's GPU. The attempt: the serious tier on the 780 Ti, climbed to the first line missed,
  published with its bottleneck, one measured intervention and the rerun.
- **What should break first** (estimates on the kepler lab's measurements): settling (the toy kept 4% of its spheres
  moving after 120 ticks, the test allows 1%); then hull contacts in the choke (at 2^20 with a third awake, about
  52-54 ms for hulls that are a tenth of the bodies, against 33 ms for the whole tick); at 2^20 the host's per-body
  passes, about 50 ms at 50 ns a body (unmeasured: an all-asleep tick, timed, separates it).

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
beat. From debris at scale ([research/debris-at-scale.md](research/debris-at-scale.md)):
- hits from light debris and balls reach an avatar, vehicle or rig as events, never as bodies in its bubble;
- the overpass rung beside a mech is the bubble's demolition test: bodies, crossings and re-step cost at 4 and 12
  ticks, the count cap set from them.

Exit: a predicted avatar and vehicle at 12 ticks of delay whose corrections are rare and eased; the bubble's cost per
tick measured. The owner's bar (2026-11-27): walking or driving through woods or a town has no latency a person can
perceive, on a client as on the host and on the floor machine. A player's own hits break at once (the owner,
2026-11-30): the struck pieces' fracture jobs are stepped in the bubble, exact when nothing else touches them. During
large-scale destruction your own moves and hits still never wait; what may relax is how often the world from outside
corrects the bubble. The debris lab measured that (overpass collapse beside a mech, 4 and 12 ticks): the bubble's units
swell to 240-330 bodies and something crosses into it on 66-81% of ticks, until full debris freezes by drift (then
about 20 bodies, no crossings); that figure was measured with the drift freeze and has to be measured again here. So
under a collapse the bubble shrinks to the avatar and what it holds (the count cap falls back to a smaller bubble, never
to the delayed world) and takes eased corrections. The feel test wants a third-person humanoid stand-in to run around
as (the owner, 2026-10-04: a first-person fly camera was confusing).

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
- **Others' actions on time** (the owner, 2026-11-30): another player's moves and hits shown when they happen, not a
  round trip late. Their inputs are predicted (the last one held), the units a wrong guess reached are re-stepped from
  the confirmed image, capped by count like the bubble; the previews above cover what the cap leaves out.

Exit: a 4-player session across machines, two of them far apart (the owner plays with a friend in Finland), with
others' actions on time near you.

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
- the full-budget keep under 30 grenades (catalogue S11, measured 2026-11-30): judged 4 to 26 times in the fire's 6 s
  (nine neighbours) where a solve with no budget is judged 140 to 253 times and leaves the keep at 618 m^3, not 1035.
  A judgement of the damaged keep takes about 300 iterations on 4,500 to 7,000 edges, 2 million bond-iterations, where
  a step's budget is 60,000: no schedule closes that, only about ten times the stress work or a faster solver (the
  two-level preconditioner above);
- split cost when a starved keep finally falls: with partial corrections kept across restarts (not built), the keep
  came down in single steps with 13 ms of split in one tick (siege's worst tick 20 to 34 ms), split's cost and not
  stress;
- the creak loop over stored overloads only; budget units calibrated to time;
- a spinning barrier in the task pool;
- from milestone 9's review: the tyre solve's per-iteration lookups and its scratch, one motor-capability evaluation,
  the impact, supply and wheel-load adapters;
- the sandbox's renderer: `Renderer_Sync` walks every piece and body transform each frame; a change feed from the
  core (pieces whose mesh changed, bodies that moved) would make it O(changes), and static scrap could be merged into
  render chunks per grid cell. Done in part (2026-12-01): it reads only the moving bodies (`lpWorld_GetMovingBodies`)
  and each piece's body and generation (`lpWorld_GetPieceBody`), and a freed piece no longer rewrites its page
  (potato-pc, 32k pieces: 7.7 to 1.3 ms a frame); the piece walk (0.7 ms) and chunks are left;
- memory on the floor machine: 432-byte bodies and 296-byte pieces carrying stress and ghost fields everywhere, hulls
  held twice, the fracture scratch; vehicles and rigs that never die;
- fracture's fidelity under load, past what milestone 11a built (`fullFractureJobsPerStep`). The owner accepts a
  break that looks different when the engine is busy, as long as it stays plausible; a shortcut is chosen from counts
  (fracture jobs this tick, cells, pieces), never from time, so every machine takes the same one. Knobs: fewer sites
  per job (rule A, an open question above); a cheaper merge or none (more, smaller pieces); no ghost chips (a cleaner
  spray); a coarser site lattice for wood (`lpIMetric`, geom.h: breaks more regular). Where a job's time goes now:
  `lpf_bench --replay-fractures` times its stages.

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
- **Determinism:** activity is derived from shared simulation state (player and car positions), never a camera read.
- **Views as input** (a bench lab, 2026-12-01; the study and its numbers in the graveyard,
  research/2026-12-01-observers): each player's view sampled every 6 ticks, quantised (1/16 m, 1/4096 turn) and stamped
  like a control is deterministic (one hash at 1 and 4 workers, 15 configurations; with no views everything counts as
  seen). Its lag (4-9 ticks) sets the margin: a cone wider than the screen by turn speed × (delay + 6) ticks, 60° at
  360°/s. Uses: the debris caps demote hidden, then off-screen, then cluttered first (town: 59% of awake debris behind
  houses; a demolition watched head-on: 81-87% clutter); pausing unseen loose debris did not pay on Box3D (siege -22% at
  1 worker, town and the overpass worse: watched debris joins the collapse's unit, paused debris never settles, 1,604
  bodies resume in one pass) and waits for milestone 12's per-unit rates. Proposed defaults, the owner's to change: a
  hearing radius counts as seeing; unseen falling debris may be settled where it would land; at most 0.1 s frozen at a
  fast turn's edge; only loose debris pauses, never structures, charges, vehicles or rigs. Determinism rule 7 changes
  only when views land. The floor's caps bite (floor caps, below: the full and light caps are always over under the
  town's load), so views feed the caps on Box3D once the floor's fixes are in; pausing still waits. Render culling is
  per machine and owes nothing to this (the sandbox draws every page today).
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
- **Seen at the first push** (2026-09-27): glass cracks are invisible until pieces fall (plane-keyed colours hide
  them), and foliage blasts into many small chunks.

The content pipeline: destructible art is authored as convex parts (boxes, prisms, hulls), which low-poly art is
naturally built of; an arbitrary imported mesh needs an offline convex decomposition (CoACD, V-HACD) or stays
non-destructible (characters, props). No tooling to author or decompose it is built yet.

## Research queue

Deep dives that need no code and can run whenever agents are free, placed before the milestone they inform.

### Debris at scale: many bodies, cheap proxies, bounded influence

Informs milestones 12, 13 and 15; started 2026-11-30, beside 11b. The owner (2026-11-30): shortcuts that shed debris
without breaking or damaging anything are welcome, but players will engineer demolitions (charges that bring a crane
or an overpass down onto a road, many things at once), so the engine optimises both ways: it sheds what does not show,
and it carries thousands, at best tens of thousands, of bodies in flight, deterministically. And though the world runs
in lockstep, a player moves at once on their own screen while the world arrives late (the bubble, §15): prediction is
rollback-like, so each body's sphere of causal influence must stay bounded, or every demolition near a player swells
the bubble and its corrections.

**The owner's leads:**
- Small debris as a point or sphere mass at its centre of mass: collision by proximity, the convex shape only drawn
  (it still spins).
- The ground as a boundary, not a body: for pieces too slow or small to damage it, an analytic plane or heightfield
  instead of hull-against-hull contacts.
- Others to find, as shipped destruction games and deterministic rollback engines carry their counts: one-way
  coupling (debris the world moves but which moves nothing that matters), particle-based rigid bodies, cheaper
  flight phases.

**The owner's rulings (2026-11-30):** large and medium debris keeps its own hull; debris small enough for a proxy (a
baseball, a golf ball) keeps full physics, bouncing off debris, objects and players and pushing them, so a proxy is
two-way, never cosmetic or one-way. The moon: a million-body demo, deterministic on any GPU and in lockstep, running
on the floor machine and quiet on a modern one; techniques that look incompatible with our assumptions are wanted,
with what would fuse them in (particles or a sphere where simpler than a hull, and only there). A research wave
gathers them (talks, engines, posts, papers, the 780 Ti measured) for `docs/research/debris-at-scale.md`.

**Later the same day:** most small debris becomes balls (a baseball, a golf ball), physical, drawn as its own spinning
polyhedron: the ghost tier turns into real balls. Light debris (chunks of 20-30 cm) collides with cars and walkers but
barely moves them: across a large mass ratio the small piece meets the heavy body as an immovable wall in that body's
frame, and the heavy body takes only a cheap event, an impulse and damage through the hit path (a cracked windshield)
when the hit is fast. Cars drive and walkers step over or through debris on the ground as if it weighed nothing, never
stuck on it. This keeps light debris out of the heavy body's unit and so out of its bubble.

**Questions:** the cost per body per tier today, and its curve past the caps on a demolition; which proxies still
feel right (rolling, piles, impacts on players); what each trick costs in determinism and in the integer core; how
the tiers cut the causal graph (a body that pushes nothing joins no unit and no bubble); what milestone 12's core must
offer for them and what milestone 13's kernels look like.

**Done** (2026-11-30): the record is [research/debris-at-scale.md](research/debris-at-scale.md); its asks are in
milestones 12, 13 and 15, its questions for the owner in its §5.

**Floor caps** (2026-12-01, the floor machine at 4 workers with the town's load and the render counted; the study in
the graveyard, research/2026-12-01-floor-caps): it carries about 8,000 moving balls (a dense heap 7,000), 20,000
resting rubble and 10,000 scrap at 60 Hz; on 1 worker each halves. Balls cost no less than hulls there: they pack,
touch more and sleep later. Past Box3D's solver the limits are ours: the freeze pass rescans its whole queue for 64
freezes a step (6-14 ms at 20,000 moving, serial); the budget, tracking and ghost passes walk every body, and under
the town's load the full and light caps are always over, so every non-structure body is ranked every step; the
sandbox uploads every transform every frame and culls nothing (0.15 ms of CPU per 1,000 pieces; the 780 Ti itself
idles). Next: the freeze pass stops when the step's freezes are spent, per-tier lists replace the whole-array walks,
the sandbox uploads only what moved and culls to the view; then the caps are set from a remeasure, one default for
every machine.
Left, a behaviour change: a heap of balls costs our passes N squared. Past `LP_MAX_SETTLING_HULLS` (256) the rest are
held, slow and touching, and drain 256 a freeze cycle: 0.57 / 3.44 / 12.2 ms a step at 5,000 / 10,000 / 20,000 balls
(the Spark, 1 worker). The lever: more hulls settling at once, or held balls freezing as balls.
Remeasured together at c175ec4 (4 workers, rain landing): 3,000 balls fit (20,000 rubble + 8,000 scrap: 14.7 ms with
the render; 30,000 + 10,000: 16.66); 4,000 give 17.1 / 20.1, on a render measured before the upload skip. The caps
stay 4,000 / 20,000 / 8,000 until the render with the upload skip is remeasured on the floor machine.

### Time dilation: big scenes slow down instead of stuttering

Informs milestones 16 and 17 (the owner, 2026-12-01, after EVE Online). When a scene costs more than a tick's time on
the slowest machine, the host's clock runs fewer ticks a second, smoothly, so a demolition plays in slow motion
rather than as lag. Every tick stays the same (the step is fixed, nothing in it reads the clock), so determinism is
untouched; the caps stay counts, but may be set for a slowed rate. Questions: how the host measures the slowest peer
and ramps (EVE's floor is 10%); how it feels (camera, own moves, sound); how it meets the bubble and adaptive delay.

Done 2026-12-01 as a prototype outside the core (the record in the graveyard, research/2026-12-01-tidi; branch
`tidi`, local): the host's clock aims at the slowest machine's capacity from every machine's step and render times
(sent with the hashes), falls at up to 4/s, holds 2 s, rises at 0.15/s, floor 10%, waits out a lockstep block rather
than catching up; the rate rides on each packet and peers draw between the last two ticks at it. Hashes as undilated
in every run. On spark2 with one peer slowed 3x (siege): today's clock judders 82% with 118 ms freezes, dilated 0.03%
and none, at 60-76% of today's throughput; the rate never reversed. Left: two 50 ms freezes at sudden onsets, and the
slow machine's own frames (its step runs on the render thread). Asks: milestone 16 sets the input delay in time, not
ticks, recomputed with the rate, keeps the rate and the step and render times in the protocol, and meets onsets with a
deeper buffer or a faster fall; 16 or the app steps on its own thread; milestone 15's bubble, counted in ticks, shrinks
with the rate and its cost enters the capacity.

The owner's answers (2026-12-01). Dilation is a graceful failure that ordinary play should never reach (goals.md);
the engine still aims for as much debris as real time holds. Each game chooses its setting at launch, fixed for the
session and agreed in the handshake: the floor, and whether frames stay even. The engine supports every setting; the
likely defaults, to revisit once games are built on it, are smooth down to 25%, or down to 50% with chugging allowed
(uneven frames, as the prototype's leaner clock). 10% is too low. Smooth is the default and the one tuned for;
chugging is supported gracefully for a game that asks for it. A player's own character slows with the world, but
inputs never feel delayed: a strafe starts at once, only the strafing is slower. A game may leave its player faster
than the slowed world on purpose (a bullet-time power), never by default. Caps never change mid-session: a game sets
its own in its world def at launch (more debris for one built around big collapses), so no new core call.

### Fragment sizes: finer fracture in a stylized distribution

Informs the fracture work after 11b and milestone 13 (the owner, 2026-12-01). More pieces and smaller ones, of sizes
on a sliding scale from the largest to the smallest, stylized from how each material really fragments (the size
laws of glass, stone, concrete, wood and metal) rather than uniform. Questions: the laws, and what our site draws give
today; how a pattern's sites produce a chosen distribution; what each step finer costs in jobs, bodies (balls), the
bubble and the floor.

Done 2026-12-01 (the study, its numbers and the prototype's patch in the graveyard, research/2026-12-01-frag-sizes).
Broken rock and concrete go as mass^-τ with τ 1.6–2.0, glass panes τ 1.5–1.6, finer near the impact. Ours: brick and
glass are already near it; stone, plaster and wood break to one size (loose stone 18–29 cm, no gradient), because the
site draws' spacing (0.7 × fragmentSize) holds at every distance and the break radius holds two or three cells. The
way found: a cascade after the job, each loose cell split in two by one exact plane (`lpXChipCell`) with a chance per
split, down to a floor that grows with distance from the impact, a count of splits per job: stone τ 3.35 → 1.91 at
1x (1.76 at 4x), 0 violations, the same at 1 and 4 workers. It costs physics, not fracture: town +0.13 ms, siege
5.3 → 7.9 ms average and its worst step doubled (11.9 → 24.3 ms; spark2, 4 workers); from 2x the caps delete what it
makes. 1x is on by default for stone, concrete and glass (f0cb34a), with a count of splits per step that falls as
the moving debris grows (`finerSplitsPerStep`); its floor timings are in perf-log.md. Next: 2x waits for milestone
12; plaster and wood after.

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
Finer fragments at 1x (seed 30, tick 499, no shot): hulls asleep 5-11 cm in each other (the base too: 0.66 m at
tick 300) are woken by a chain of shoves (debris.c:710), and 0.03-0.07 m^3 pieces wedged in a block leave at 20-38 m/s.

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
