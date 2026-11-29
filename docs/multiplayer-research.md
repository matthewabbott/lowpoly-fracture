# Multiplayer and determinism: the decision record (milestones 7 and 11)

Milestone 7 (2026-09-30) answered the owner's question: should Box3D be rewritten, whole, in part or not at all, so
that the physics is deterministic across machines, plays well with GPUs, and makes co-op as seamless as possible?
Milestone 11 (§10, 2026-10-04) replaced the model's prediction (the netcode inversion) and decided the arithmetic on
evidence. This file holds the decisions in force and why; the roadmap holds the work.

The track reports are archived. Each line gives a report's conclusion; its full text is
`git show docs-archive-2026-11:docs/research/<report>.md`.

| track | report | conclusion |
|---|---|---|
| T0 | m7-state-audit | Box3D's own snapshot is bit-exact for "restore, then continue" but for state we add; every reactive decision originates in a Box3D float; snapshot sizes at the peaks; 24 hardening items (done in milestones 7 to 10) |
| T1 | m7-model | convergent lockstep first, the Teardown hybrid second; it turns on host upstream, the weakest peer and engineering surface |
| T2 | m7-case-studies | 45 games: nobody ships rigid-body lockstep for real-time 3D destruction; the closest (Teardown, Rainbow Six Siege) send destruction as ordered events applied deterministically; player-hosted physics survives by budgets; every model needs a snapshot or a replayable log |
| T3 | m7-float | IEEE float with pinned flags is the same operation sequence across MSVC, clang and gcc on x64 and ARM64; the hazards were ours; on GPUs only narrow dialects, D3D11 out |
| T4 | m7-fixed-point | fixed3d (Q48.16) costs about 2.24 times Box3D; Q32.32 survives our ranges; exact integer fracture geometry (built in 11a) |
| T5 | m7-gpu | no GPU physics engine claims bit-exactness across GPUs; a cosmetic debris layer is the only float GPU gain; the stress solve stays on the CPU |
| T6 | m7-netcode | 50 techniques with numbers; at 5,000 awake bodies state sync costs about 9.6 Mbit/s per client, lockstep's host upload 0.1 to 0.9 Mbit/s at any count |
| T7 | m7-synthesis | the plan this file condenses: the model, the ladder, the roadmap |
| T8 | m7-experiments | the 14-leg CI: byte-identical per tick across OSes, CPUs, compilers and three emulators once three hazards were fixed; flush-to-zero changes the stress solver |
| T9 | m7-redteam | 25 objections, none fatal; its amendments are in §6 |
| T10 | [m7-gpu-integer](research/m7-gpu-integer.md), kept | the design of an integer-first deterministic GPU core: block-scaled int32 with 64-bit products |
| E11 | m7-gpu-experiments | one contact solve bit-exact on an NVIDIA GPU, an Intel GPU and a CPU twin in float dialect F and block-scaled int32 (V4), at 1.16 to 1.35 times the float solve; Box3D's own float kernel shape is not |

## The answer in one screen

- **Floating point was never the enemy.** IEEE arithmetic is deterministic given the same operations in the same order.
  A 14-leg CI run of this engine is byte-identical per tick on every bench rung across Windows, Linux and macOS, x64 and
  ARM64, five compilers (not pinned) and three x64 emulators on ARM64 (Rosetta 2, Prism, box64), once three hazards of
  ours are fixed: gcc's default FMA contraction, C-library transcendentals (`cbrtf`, `sinf`, `atan2f`), and random draws
  inside one call's argument list. Box3D needed no patch.
- **Model: convergent lockstep.** Every machine runs the whole simulation from one command log; the host relays inputs
  and keeps the clock; per-object hashes localise a divergence and the host repairs that object. The solo requirement
  already puts the whole simulation on the minimum spec, and the north star's body counts make streaming body state
  impossible from a player host, while lockstep's bandwidth does not grow with debris. Each player's own bubble is
  predicted (§10).
- **The one primitive every model needs:** serialise the world and rebuild it bit-exactly, plus a tick-stamped command
  log and per-object hashes that include the stress solver's state. It serves saves, late join, host migration, desync
  repair, zones and persistence, replays, and "every bug a replay".
- **The GPU can be inside the simulation, in integers.** One Box3D-style contact solve was bit-exact on an NVIDIA GPU,
  an Intel GPU and a CPU twin in block-scaled 32-bit fixed point, at 1.16 to 1.35 times the float solve's cost. Exact
  integer semantics are necessary but not sufficient: a startup self-test and a bit-identical CPU twin complete the
  guarantee.
- **Do not rewrite Box3D for determinism; replace it only for the GPU, and only if the GPU pays.** The ladder:
  - harden (L0);
  - build the command log and hashes (L1a) with exact integer fracture geometry beside them (L2);
  - add the snapshot (L1b);
  - then an integer rigid-body core with a CPU twin (L3), and that core on the GPU (L4). Box3D is deleted only if L4
    meets its gates (§4).

## 1. The multiplayer model: convergent lockstep

- **Clock and inputs.** The host is the clock and relays each tick's inputs as one packet (Factorio's scheme), with a
  small input delay and a jitter buffer. A peer whose input is late past a tolerance has its last input repeated
  instead of stalling everyone.
- **Hashes and repair.** A per-object hash that includes the stress solver's state (flush-to-zero changed the solver
  while the world hash stayed equal for 600 ticks). A mismatch names an object and a tick; repair restores that
  object's causal unit from the host's image and re-simulates it (milestone 10's lab: a repair must ship the warm
  starts with the motion).
- **Late join by snapshot, not by replaying the log.** Measured at the rungs' worst ticks: 3.7 MB (town) to 8.6 MB
  (siege) compressed, nothing at load; replaying the log costs 7 to 32 s of CPU per minute of play. Box3D's own image
  works only within one build, so a join across operating systems needs a portable encoding or a canonical rebuild
  (milestone 14 writes the snapshot once, on the integer core).
- **Session-wide settings.** Every count budget, dt and substeps, the build, the content and the self-test hashes are
  agreed in the handshake. Quality is per session, bounded by the weakest peer; worker counts may differ freely.
- **Host migration is free:** every peer holds the whole state.

Why not what shipped games did: their reasons were weak clients, the slowest peer, late join without a snapshot, and
a desync ending the session. Under the owner's decisions each is answered: everyone can play solo (so no thin
clients), budgets are session-wide and the clock tolerates a slow peer, the snapshot is measured, and repair turns a
desync into one object snapping.

**Second choice:** the Teardown hybrid with the host's cell geometry shipped as commands (no client needs any
determinism; roughly 15 to 20 agent-weeks against 26 to 38). It flips only if the union of active zones for 8 to 12
spread-out players exceeds the floor while one player's zones fit, if repairs never settle in the field, or if a
bit-exactness failure appears that CI cannot reproduce.

## 2. Determinism: verdicts

| scope | verdict |
|---|---|
| CPU across compilers, OSes, ISAs | **Confirmed**: byte-identical per tick, compilers unpinned, once gcc gets `-ffp-contract=off`, libm leaves simulation and scene code, and random draws leave argument lists |
| x64 under emulation on ARM64 | **Confirmed** for Rosetta 2, Prism and box64 (with `FASTNAN=0 FASTROUND=0`); FEX untested. Prism and box64 route C-library calls to native ARM64 code, so the simulation must be libm-free or link the C runtime statically |
| Flush-to-zero set by other code | **A real hazard**: it changed the stress solver's results; hence the control-word guard |
| WASM | Open, expected to hold; low priority |
| GPU, float | **Conditional, per driver**: add, sub and mul only, no contraction, no GPU sqrt or division, no reliance on the sign of zero or on float-control modes. D3D11 is out |
| GPU, integer | **Confirmed** for block-scaled 32-bit fixed point with 64-bit products; Q32.32 in 64-bit integers was miscompiled by the Intel driver, so a startup self-test and the CPU twin are part of the guarantee |
| Unproven | Kepler (the floor's GTX 780 Ti), Pascal, AMD, FEX, WASM. Replays survived one NVIDIA driver update; other vendors and future branches are open |

The rules that follow are [determinism-rules.md](determinism-rules.md).

## 3. The GPU, in brief

- **Why integers.** Integer results are specified by the language down to the bit, so bit-exactness across vendors
  becomes something we can prove (overflow freedom with Frama-C or CBMC, lint rules, sanitizers) and test on one
  machine. Integer atomics are exact and order-free, so parallel accumulation needs no colouring tricks.
- **The format** ([m7-gpu-integer.md](research/m7-gpu-integer.md)): 32-bit mantissas with 64-bit products; 64-bit world
  positions; body-relative anchors; per-body exponents for mass and inertia fixed at creation; each cross-body product
  one multiply and one precomputed shift. No 128-bit arithmetic in the solver.
- **Measured cost** (E11, 100k contacts per step): RTX 3060 float 5.4 ms, integer 7.2 ms; Intel UHD 31 to 41 ms; the CPU
  twin 118 ms on one thread and 25 ms on eight. Below a few thousand contacts the GPU is dispatch-bound and slower than
  Box3D on the CPU, but since the twin is bit-identical, each machine may pick the GPU or the CPU per tick.
- **The floor** (a GTX 780 Ti, Kepler: [goals.md](goals.md)). Neither Kepler nor Pascal has a full-rate 32-bit
  integer multiply. Milestone 7 predicted, for Pascal, about 5 times float's issue cost per contact row and 1.5 to 2.5
  ms of GPU time for 5,000 awake bodies on a GTX 1060. Unmeasured on either: the 780 Ti is the gate before milestone
  12 (roadmap §11).
- **What stays on the CPU, in float:** stress (double), links, wheels, rigs, gait, supply. Fracture is exact integer
  plane geometry since milestone 11a.
- **Kernel language and API:** a C-and-HLSL shared subset compiled twice (the twin as plain C that agents read and proof
  tools check); Slang as a differential implementation; Vulkan first, D3D12 and Metal later.

## 4. The ladder and its gates

L0 hardening was milestone 7's close, L1a milestone 10, L2 milestone 11a; L3 is milestone 12, L4 milestone 13 and L1b
milestone 14 (the snapshot waits for the integer core so that it is written once, on plain integers). The gates that
stand: L3, the floor's GTX 780 Ti row first (roadmap §11) and the outcome catalogue passing with tolerances
(the twin costs 2.5 to 3 times Box3D scalar, 1.3 to 1.6 with AVX2: L3 has no standalone performance case, it is L4's
price); L4, 5,000 awake bodies under 16.7 ms on the floor machine and 20,000 under 8 ms of GPU time on the 3060. Since
the 780 Ti is not strictly weaker than a GTX 1060 (goals.md), deleting Box3D at the end of L4 also waits for L4's gate
on a Pascal-class card and on an AMD GPU; until the owner has both, Box3D stays (the owner, 2026-11-28). The effort
estimates are uncalibrated: the binding cost is verification (the catalogue, proofs, GPU machines), not typing.

## 5. Risks

1. **The floor GPU's integer cost is unmeasured,** on the GTX 780 Ti and on Pascal (at 5 times float a GTX 1060
   fits; at 10 times it does not).
2. **The weakest GPU sets the session** once physics is on the GPU: a peer whose GPU fails the self-test or is slow runs
   the twin, and lockstep drops the session to its counts. Accepted as lockstep's price; the handshake sets the counts
   from each peer's measured capacity. If weak peers are common, a per-peer follower path is where the hybrid comes
   back.
3. **AMD is untested.**
4. **Driver compilers are part of the binary:** contained by the startup self-test, the twin, differential tests on
   real GPUs and a re-run after every driver update.
5. **The union of active zones at 8 to 12 spread-out players** may exceed the floor: measured in milestone 18; the
   flip condition for the hybrid.
6. **The CPU side at 20,000 bodies** (freezing, wakes, tiers, the hash, rendering sync): a synthetic rung in
   milestone 17.

## 6. The red team, and what is still open from it

The red team could not break lockstep's flat bandwidth, the CPU determinism evidence, the solver state in the hash,
block-scaled int32's cost, the float GPU verdict, or gating Box3D's deletion on the GPU paying. Of its amendments, the
lag experiment (milestone 8's verdict: roadmap §8, commit 0b013bd), the delayed-body feel test, the split of L1, the
hash over Box3D's contact state, the widened L0, the reconvergence measurement (milestone 10's lab) and the integer toy
(milestone 11) are done; the player as a rig is answered by §10. Still open from it: a character controller (milestone
15), versioning of the save format, field telemetry and desync triage, a determinism rule for game code (AI and scripts
run on the host and emit commands, or follow the rules under a hash CI), and terrain (the integer core has no meshes or
height fields).

## 7. Hypotheses

| hypothesis | verdict |
|---|---|
| H1: float with pinned flags is bit-exact across compilers and CPUs; the hazards are ours | confirmed |
| H2: lockstep for 4 players, acceptable at 12 | confirmed with amendments (server-timed clock, repair by unit) |
| H3: fixed point everywhere costs 2 to 4 times and solves what flags solve | mixed: true on the CPU; false for block-scaled int32 on GPUs (1.16 to 1.35 times); integers are justified by the GPU alone |
| H4: GPU physics stays off the deterministic path | partly falsified: an integer (and a narrow float) GPU solve is deterministic across vendors; the iGPU loss holds |
| H5: a serialisable, command-logged, hashed world matters more than a solver rewrite | confirmed and sharpened |
| H6: x64 under Rosetta 2, Prism and box64 stays bit-exact | confirmed; FEX open |

## 8. Ideas after the research (2026-10-01)

The owner's repair by causal unit and finite speed of propagation (stress, supply, queries) were built in milestone 10.
Causally scoped rollback (predict the other players' inputs and re-simulate a wrong guess's cone) is superseded by §10
and may return as a layer on top of it.

## 10. Milestone 11 decisions (2026-10-04)

(Numbered 10 since milestone 11, which other docs cite.)

The owner relitigated two of milestone 7's choices with two outside reviewers (independent memos) and Claude.

### The netcode inversion (adopted)

**The world runs in delayed lockstep; each player's own bubble is predicted.** Every confirmed tick is applied only
when every input for it has arrived. On top of that, each machine steps its own player's *bubble* ahead of the
confirmed world by the input delay d, with that player's own pending inputs, which are known. The bubble is the
avatar (the real rig, not a capsule), what it holds, and the vehicle it drives, plus every unit whose swept bounds over
d ticks reach them.

- **Its only guess** is "nothing outside my bubble reaches it within d ticks", so a misprediction is a boundary
  crossing, never a wrong input. It supersedes milestone 7's latency state (a kinematic mover rebased on the canonical
  body, wrong every tick for a stumbling rig) and the scoped rollback.
- **Exact when nothing crosses the boundary.** The bubble is stepped by the core itself (the CPU twin, even when the
  world runs on the GPU), in the unit-isolated mode milestone 12 requires. Reconciliation per confirmed tick compares
  the bubble's unit hashes with the confirmed world's: equal means nothing to do; different means restore the bubble
  from the confirmed image, hidden state included, and re-step it d ticks.
- **Vehicles join the bubble from day one.** Driving with 180 ms of steering delay is bad (lateral error grows from 130
  ms, Frontiers in VR 2021); Factorio hides 30 ticks of driving this way (FFF-412).
- **What needs care.** The rest of the world is d ticks stale in prediction: a moving thing is off by v×d (3 m for
  debris at 20 m/s and 10 ticks). Structures under stress are never in the bubble (they are static to it).
  Avatar-avatar contact is softened in prediction. Corrections are eased by the renderer (cosmetic, so free to differ
  per machine). The bubble is capped by body count (a count, never a time) and falls back to the confirmed world
  over the cap. A blast from outside reaches the avatar as a late ragdoll.
- **Others' actions are previewed outside lockstep,** and the delay adapts per player (milestone 16).
- **Determinism requirements are unchanged across machines.** Within a machine the core gains a contract: a unit
  stepped alone gives the same bits as that unit stepped inside the world; a unit's image carries its hidden state;
  prediction emits only commands, never state, into the shared history.
- **Two things are deferred, not dropped** (the owner, 2026-10-04): the world's reaction to a player's own
  destruction (a wall struck with a sledgehammer stays whole for a round trip of ticks), and other players' actions
  shown on time. The owner wants both eventually, and their union. Fracture is deterministic, so a predicted break
  equals the confirmed one when nothing else touches the piece; the open questions are which destruction effects join
  a bubble, what a wrong prediction costs, and how it feels. The wiring stays possible because the core steps and
  restores units in isolation (milestone 12's requirements), fracture jobs included.
- **The exact bubble experiment needs a world clone,** which Box3D does not have: milestone 15, on the snapshot. The
  owner's check without code: co-op at 12 ticks of input delay with no prediction
  (`python tools/coop.py launch --delay 12 --running --allow-input`).

### The arithmetic: block-scaled integers (decided on evidence by milestone 11)

**Catto's rules are CPU rules.** Fast math, FMA contraction and C-library trigonometry are what to avoid on CPUs, and
the 14-leg CI proves them sufficient with our own additions (a control-word guard, the static C runtime, total orders,
no side effects in one call's arguments). On GPUs two carry over and the third becomes "own everything except add,
subtract and multiply":
- sqrt and inversesqrt are 1 ulp off on every NVIDIA GPU measured, in every mode; Vulkan requires only 2.5 ulp for
  division and 2 for inversesqrt;
- there is no control word the program owns: drivers flush fp32 subnormals by default; NVIDIA keeps them only through
  an undocumented side effect of `RoundingModeRTE`, which crashes the GB10's compiler on a real kernel;
- the compiler lives in the driver: selects are rewritten into min/max (±0 and NaN change), llvmpipe folds `0 - a` into
  `-a`, Slang folds `x + 0`;
- NaN bits differ by machine.

**Two candidates, both bit-exact.** The float dialect F (fp32, no contraction, only add, subtract and multiply on the
GPU, software reciprocals, every select written out and snapped, no float-control modes) and block-scaled int32 V4
both matched their CPU twins on five GPUs (RTX 3060, Intel UHD 630, GB10, llvmpipe, Apple M5 through MoltenVK) and
five twin compilers on two ISAs, x64 under Rosetta 2 included ([research/m11-gpu-lab.md](research/m11-gpu-lab.md)),
for E11's solve and then the toy's whole tick, every word of it, for thousands of ticks. V4 costs 1.25 to 1.36 times
F for E11's solve; for the toy's whole tick 1.7 times at one pile (dispatch-bound) and the same as F per body at 64.
Both pass the toy's acceptance table on outcomes; nothing separates them on physics. The asymmetry: an integer driver
bug is deterministic, local and loud (a startup battery catches it); a float driver that returns a legal but different
result fails late, remotely and silently.

**The verdict (the owner, 2026-10-04): block-scaled integers (V4)**, Claude's recommendation, provisional on the gate
before milestone 12 (Pascal and AMD then; since 2026-11-28 the floor's 780 Ti, with Pascal and AMD gating Box3D's
deletion; roadmap §11). The tree before the verdict, with both dialects side by side, is tagged `m11-dual-dialect`. F
is bit-exact because no subnormal ever arises in a step (snapped at every select and store), but nothing a driver
promises keeps an intermediate inside an expression from going subnormal in content nobody tested, and NVIDIA flushes
them by default: that failure would be silent and remote. V4's arithmetic is exact by the spec; its risks (saturation,
formats, a joint block's condition number) are counted where they happen. The strongest case against: F met every bar
V4 met, keeps Box3D's formulas and is cheaper on small scenes; if the floor GPU's rows exceed the gate, F (or a higher
floor) is the answer, and milestone 12's core is built so the dialect is a compile-time choice for as long as that
stays cheap.
