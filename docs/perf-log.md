# Performance log

Machine: i7-10870H (8 cores / 16 threads), RTX 3060 Laptop, 16 GB, Windows 11, MSVC 19.42 Release.
Benchmark: `lpf_bench --scene <s> --workers 8 --ticks 600 --period 12` (headless, 60 Hz, a grenade or cannon blast every
12 ticks = 5 blasts per second, debris cap 1500). Step times in ms: avg / p95 / max.

## 2026-09-27 baseline (commit d4cc8ad, before debris tiers)

| scene | step avg / p95 / max | fracture avg / max | physics avg / p95 | peak pieces | awake contacts avg / max |
|---|---|---|---|---|---|
| town | 4.53 / 10.75 / 43.6 | 0.56 / 25.3 | 3.88 / 9.63 | 10,835 | 17.7k / 38.2k |
| walls | 3.09 / 6.70 / 61.6 | 0.47 / 42.1 | 2.54 / 4.80 | 3,794 | 13.8k / 25.9k |
| pile | 10.32 / 16.68 / 93.3 | 0.55 / 53.7 | 9.67 / 15.27 | 4,938 | 68.8k / 102.5k |

Notes: physics dominates; debris-on-debris contacts are the bulk (the pile averages 46 awake contacts per awake
body). Worst fracture steps are 25 to 54 ms when one blast refractures 100 to 340 pieces; there, Box3D shape
creation and body splitting cost more than the Voronoi cells.

## 2026-09-27 debris tiers (commit 41713e8)

| scene | step avg / p95 / max | awake contacts avg |
|---|---|---|
| town | 0.80 / 1.60 / 3.77 | 2.1k |
| walls | 0.87 / 1.79 / 7.2 | 2.6k |
| pile | 2.39 / 4.09 / 8.4 | 12.5k |

Single-threaded town: 12.5 ms -> 1.95 ms average step. Ghost and puff ejecta have no Box3D body, light debris only
touches static geometry, and resting debris freezes into static rubble, so contacts dropped 5 to 8 times.

## 2026-09-27 chunky ends: grain-true damage radius, anchor sites, keeper merging

| scene | step avg / p95 / max | fracture avg / max | physics avg / p95 | peak pieces | awake contacts avg / max |
|---|---|---|---|---|---|
| town | 0.74 / 1.65 / 5.22 | 0.16 / 4.16 | 0.55 / 0.87 | 4,306 | 1.5k / 3.0k |
| walls | 0.82 / 1.75 / 5.86 | 0.14 / 4.87 | 0.63 / 1.06 | 1,465 | 1.6k / 3.8k |
| pile | 0.95 / 1.81 / 5.07 | 0.10 / 4.01 | 0.76 / 1.07 | 2,064 | 3.1k / 3.7k |

Single-threaded: town 1.88, walls 1.67, pile 2.61 ms average step.

- The damage radius on wood was measured in grain-squashed space, so it reached 3.5 times too far along the grain and
  a hit log shattered along its whole length. Sites now use real-space distance.
- Grained pieces get an anchor site on each side just past the damage radius, so a log end is one cell.
- Cells that stay on the piece merge while their convex hull is within a per-material slack of their true volume
  (wood 30%, stone and brick 8%) and covers no ejecta centroid, so notches stay open. A shot log leaves two ends of
  about 40 triangles each (was 4 pieces and 108 triangles), and the pile's awake contacts fell from 12.5k to 3.1k
  because wooden crates break into fewer, bigger pieces.
- The hull merge runs in the parallel fracture phase; worst fracture steps are 4 to 5 ms at 8 workers (baseline 25
  to 54 ms).

## 2026-09-27 dirtier mess: ejecta chipping, real geometry down to 1.5 cm

Best of 3, 8 workers (1 worker in brackets). Hashes changed on purpose.

| scene | step avg | awake contacts avg | peak pieces (incl. ghosts and scrap) |
|---|---|---|---|
| walls | 0.74 (1.72) ms | 1,963 | 1,839 |
| town | 0.71 (1.71) ms | 1,410 | 5,445 |
| pile | 0.88 (2.42) ms | 3,203 | 2,057 |

- The glass-pane test now throws 140 to 160 ghost chips and leaves about 370 scrap pieces (was 34 and 77); the house
  flask demo leaves a carpet of plaster chips. Step times are within run-to-run noise of the previous baseline.
- A heuristic merge pre-check (reject pairs whose vertices poke out of each other's faces) was tried and dropped:
  it cut merge CPU by 5 to 10 times but also rejected good merges, and the extra pieces cost more in physics than the
  merge saved (pile at the strictest setting: 7.0k contacts and 1.51 ms per step, against 3.2k and 0.94 ms).
  Merging is worth its CPU. What shipped is exact: a lower bound on the hull volume plus skipping repeated tries of
  the same pair, with bit-identical results and about 12% less merge time.
- Contact counts swing by 10 to 20% between any two different simulations of the same bombardment (chaos), so
  small contact deltas need several bombard seeds before they mean anything.

## Backlog (measured 2026-09-27, commit after 7bf0f45)

Where the parallel fracture phase spends CPU time (`lpf_bench`, 600 ticks, sum over all jobs, 1 worker / 8 workers):

| scene | Voronoi cells | keeper merge | Box3D hulls |
|---|---|---|---|
| walls | 14 / 19 ms | 46 / 92 ms | 15 / 30 ms |
| town | 22 / 30 ms | 70 / 120 ms | 21 / 38 ms |
| pile | 26 / 39 ms | 51 / 160 ms | 14 / 41 ms |

Findings and candidate wins, biggest first:

- **Keeper merge is about 60% of fracture job time.** Every candidate pair runs a quickhull (`b3CreateHull`) and a
  volume check, and 60 to 90% of pairs fail it. The exact lower bound now rejects about a third of those without a
  hull (see above); the rest need a cheaper exact hull volume, e.g. an incremental hull that inserts one cell's
  vertices into the other (both are convex, so no general quickhull is needed).
- **CPU time roughly doubles at 8 workers.** Hull building and shape creation allocate on every call, so the heap
  lock is contended. Per-job scratch arenas for merge and hull building would remove most of that.
- **Direct hull builder** (deferred): build Box3D hull data straight from our cells, which already have exact
  face topology, instead of re-running quickhull. It needs a Box3D patch (`extern/box3d/PATCHES.md`) and removes at
  most the hull column above: worth it after the two items above.
- **Renderer sync is O(everything) per frame.** `Renderer_Sync` walks every piece and every body transform each
  frame. A change feed from the core (pieces whose mesh changed, bodies that moved) makes it O(changes); scrap and
  rubble never move.
- **Scrap render batching:** scrap is static, so it could be merged into static render chunks per grid cell.
- **Toaster profile:** caps, fragment scale, render scale and shadows behind one switch.

## 2026-09-27 stress solve replaces the weight check

Best of 3, 8 workers (1 worker in brackets); the tower joins the ladder.

| scene | step avg | stress avg / max | awake contacts avg |
|---|---|---|---|
| walls | 0.84 (1.86) ms | 0.12 / 2.9 ms | 1.6k |
| town | 1.35 (2.92) ms | 0.27 / 2.9 ms | 2.1k |
| pile | 0.93 (2.37) ms | 0 | 3.0k |
| tower | 2.20 (4.70) ms | 0.10 / 2.8 ms | 2.9k |

- The solve itself stays inside its work budget (40k bond-iterations, about 3 ms worst step). Cold solves: tower 85
  pieces in 19 iterations, house 48 pieces in 27; a damaged tower of 391 pieces and 1.3k bonds converges over about
  10 steps with warm starts and continuation.
- Town and walls cost more because structures now really come down under bombardment: falling chunks hit, fracture
  and make debris (town fracture avg 0.16 -> 0.49 ms, physics 0.51 -> 0.75 ms, peak pieces 5.4k -> 7.3k). Levers if
  this matters: `stressScale`, joint strengths, hit-impact caps, debris budgets.
- What made the solve converge: continuing conjugate gradient across steps instead of restarting it, a block-Jacobi
  preconditioner (6x6 per piece), and not keeping fracture crumbs on structures (kept cells below the light-debris
  size fall). Before those, a damaged tower needed 60+ steps and the old "judge anyway" fallback broke hundreds of
  joints on garbage forces.

## 2026-09-27 stress, part 2: rocking joints, slender pieces, resting loads

Best of 3, 8 workers (1 worker in brackets).

| scene | step avg | notes |
|---|---|---|
| walls | 0.56 (1.19) ms | 34% faster: rocking joints stop spurious dry-joint breaks, fewer pieces |
| town | 2.67 (5.45) ms | twice the previous step: houses under constant bombardment now also collapse under the rubble on them |
| pile | 0.87 (2.43) ms | unchanged |
| tower | 2.23 (4.93) ms | unchanged average, spikier p95 |

- **Rocking capacity:** a compressed joint holds a moment until its resultant reaches the edge of the patch (masonry
  tips over an edge; it does not crack as soon as the load leaves the middle third).
- **Slender pieces** (beams, planks) check their bending along the axis between supports and snap there with a
  tilted planar cut (a fracture job flagged as a snap: no bond damage around it, and merging never heals the spot
  that was hit).
- **Resting loads:** dynamic bodies pressing on a structure add their contact forces (sampled when a solve starts and
  frozen for it). A hit re-checks a structure at most every 30 ticks, and a check whose loads changed by under 2%
  of the structure's weight ends without a solve.
- **Creaking shortcut:** a converged structure that is only creaking adds strain from stored utilizations with no
  rebuild or solve.
- **Budget:** now 20k bond-iterations per step (measured about 60 ns each).
- **Town's stress share:** 0.74 ms of its 2.67 ms step goes to re-solving houses after each blast. That work is
  real, and houses are independent, so solving structures in parallel is the next lever (roadmap section 2,
  optional step).

## 2026-09-27 masonry pattern

Brick walls are one solid piece until hit, then break along a shared course grid (stair-stepped holes, mortar bonds).
Town got cheaper with it: 2.04 ms per step at 8 workers (was 2.67), because its brick walls are now one piece each.
Walls 0.55 ms, pile, lumber and tower unchanged.

## 2026-09-27 ruins scene

New bench rung: the ruins scene (a dry arch, a colonnade, balconies) under the default bombardment, 0.11 ms per step
at 8 workers (0.13 ms at 1). The other scenes' hashes are unchanged; their timings were within noise of the last
entry (walls 0.54, town 1.97, pile 0.83, lumber 0.20, tower 2.00 ms at 8 workers, best of 2).

Should structures be solved in parallel (milestone 2's optional step)? Measured on town with `--bombard 12`, 600
ticks: 346 ticks finish a solve; 240 of them finish one structure, 78 two, 28 three or more. The heaviest ticks are
one house (about 130 pieces) spending the whole 20k bond-iteration budget. Parallel solves per structure would save
little, so they were not built. Solve time lives inside one structure's conjugate gradient. (Wrong conclusion: the
bench's light bombardment hides the case they are for. See the next entry.)

## 2026-09-28 parallel stress solves

Structures are now checked together after the splits: each reserves its share of the budget before anything is built
(at most `maxStressStructureWork` = 10k bond-iterations for itself, `maxStressWork` = 60k for all), then all reserved
structures build and solve in parallel, and their joints are judged in queue order.

Why: under heavy bombardment (town, a blast every 3 ticks) about 10 structures waited for budget every step, and
each waiting one still sampled its loads and built its whole system before finding the budget spent (336 ms of the
1.17 s of stress time over 600 ticks). Measured on the barrage, 8 workers, 600 ticks:

| | before | after |
|---|---|---|
| stress avg / max | 1.93 / 3.16 ms | 1.00 / 2.26 ms |
| structure-steps waiting for budget | 6204 | 197 |
| structure-steps solved | 972 | 3005 |

On the standard schedule the ladder's single town run is chaotic: a different collapse order brings down a different
amount (its schedule now fractures 1185 pieces instead of 564). Over eight schedules (a blast every 8, 9, 10, 11, 12,
13, 14 and 16 ticks), town's destruction is unchanged on average (9300 vs 9304 peak pieces) and:

| mean over 8 schedules | step avg | stress avg | worst stress step |
|---|---|---|---|
| 8 workers, before | 2.73 ms | 0.92 ms | 3.34 ms |
| 8 workers, after | 2.46 ms | 0.62 ms | 2.15 ms |
| 1 worker, before | 5.06 ms | 0.92 ms | 3.05 ms |
| 1 worker, after | 5.37 ms | 1.04 ms | 5.22 ms |

One core pays for faster collapses with more stress CPU; set `maxStressWork` equal to `maxStressStructureWork` there.
The ladder gains a `barrage` rung (town, a blast every 3 ticks).

New baseline, best of 3, ms per step at 8 workers (1 worker): walls 0.48 (0.82), town 2.47 (5.61; the more destructive
outcome above), pile 0.83 (2.38), lumber 0.20 (0.27), tower 1.94 (4.18), ruins 0.11 (0.13), barrage 4.82 (11.68) with
stress at 0.99 (2.62) ms.

## 2026-09-28 links

Links (joints between objects) cost nothing in a world without them. The pre-milestone build (2dee624) and this one,
run alternately under the same conditions, gave identical hashes and step times within noise, best of 3:

| rung | before | after |
|---|---|---|
| barrage, 8 workers | 6.49 ms | 5.73 ms |
| barrage, 1 worker | 13.59 ms | 13.62 ms |
| walls, 8 workers | 0.66 ms | 0.57 ms |

(The machine was slower than when the baseline was taken, so both sides read above the ladder's numbers.)

The new yard rung (13 links: a cart on four axles, ropes, hinges) runs at about 0.12 ms per step at 8 workers. Per
step, links cost one sync pass (a validity check and two id compares each) and one poll of each awake link (two Box3D
getters). A joint is rebuilt only when an end's body changes.

## 2026-09-28 stress at scale, step 0: the keep, settling at load

The keep (`lp_sceneKeep`, `lpAddKeep`): a 15 m mortared stone keep of 1973 pieces and 6296 bonds (walls in running
bond, a cross wall, four wooden floors on corbels, lintels, merlons). It is the big-building case milestone 4 is for.
Baseline, one worker:

| | today |
|---|---|
| load (build and settle) | 152 ms: build 21 ms, settle 131 ms |
| settle | 189 cold iterations to 1e-3 (1.19M bond-iterations, about 67 ns each), of which about 50 ms is the slender check |
| without settling at load | 98 steps of one iteration each, then a 53 ms step judging it (the O(N·E) slender check) |
| a solving step at one iteration | 1.4 to 1.9 ms, for 0.4 ms of iteration work: the rebuild costs 3 to 4 iterations, the budget charges 2 |
| ground floor of the front knocked out (71 pieces) | decided after 153 steps, settled after 546; 12 joints break, the keep stands |
| a cannon hole in the front wall | decided after 29 steps, settled after 1632 (61 with an unlimited budget); the cells around the hole crumble |

Found while measuring: the relaxed tolerance (1e-2 of the whole structure's load, after `stressPatience` steps) lets
the residual gather on small fracture cells, whose joints then read utilizations of 4000 to 1.5 million and break in
dozens at once. The convergence test needs to be per node (the residual meter's normalization), not global.

Settling at load (`lpWorld_SettleStructures`, called by `lpBuildScene`) solves every new structure to convergence with
no per-step budget, in a few rounds while joints break (town's tower loses 10 dry joints at load). Every scene's first
step now solves nothing (`TestScenesSettle`). Every rung's hash but the barrage's is unchanged: small structures used
to converge in their first step with the same arithmetic, and nothing touches a static structure in between. The
barrage's first shot lands before town's tower had finished its second-round solve.

Object creation pairs parts by a sweep along x instead of testing every pair, and bonds them in the old order: every
rung's hash was unchanged with settling turned off.

## 2026-09-28 stress at scale, step 1: the solver on its own, systems kept while solving

Behaviour-preserving: every rung's simulation and solver hashes are unchanged (`bench.ps1 -StrictSolver`).
- `solve.c` holds the system and its math; `stress.c` builds and judges.
- A structure keeps its system on its body, so a step that continues a solve no longer rebuilds it (edges, stiffness,
  blocks and their factors). It only reloads x through the pieces, keeping the round trip bit for bit.
- The slender check walks each piece's incident edges instead of every edge of the structure (it was O(N·E)).
- Utilizations and slender sections are computed in the parallel phase.
- A split skips its flood fill when the body's topology has not changed since there was nothing to split off.

| keep, one worker | step 0 | step 1 |
|---|---|---|
| a solving step at one iteration | about 3.2 ms | about 0.55 ms (0.4 ms of it the iteration) |
| breach test, stress over 900 steps | 1744 ms | 300 ms |
| cannon hole test, stress over 600 steps | 920 ms | 347 ms |
| settle at load | 135 ms | 73 ms |

Ladder, best of 3 (1 / 8 workers): keep 6.05 / 3.72 → 4.53 / 2.37 ms per step (stress 2.2 → 1.1 ms); barrage 12.66 /
5.18 → 11.85 / 4.69 (stress at 8 workers 1.08 → 0.93); the rest within noise.

## 2026-09-28 stress at scale, step 2: change tracking, liveness, a per-node convergence test

Behaviour changes (hashes rebaselined):
- **A per-node convergence test** beside the global one: every node balances to 5% of its own load plus the forces
  through it (25% after patience).
- **A request for a check** (a hit, a link's pull) resamples loads instead of clearing `solving`: before, a structure
  hit mid-solve whose loads barely changed was dropped with its solve unconverged and never judged. Patience now
  counts across restarts.
- **Fracture:** kept cells start from their parent's solution moved rigidly.
- **Weakened joints:** a blast that weakens joints without breaking them has them judged again from the stored bond
  forces, with no solve. Before, nothing looked at them until the next topology change.
- **Rechecks:** load rechecks compare torques too, link rechecks force and torque vectors.
- **Budget:** a step continuing on its cached system is charged its iterations only.
- **Change stamps:** pieces carry them (seeds for the reduced solves to come; the debug log counts them).

Measured with the step-1 build plus only the new `stressJudged` stat, 8 workers, 600 ticks:

| rung | step avg | stress avg | solves / judged | steps per judgement | waits |
|---|---|---|---|---|---|
| town, before | 2.27 ms | 0.52 ms | 1193 / 569 | 2.1 | 0 |
| town, after | 1.93 ms | 0.57 ms | 1216 / 504 | 2.4 | 1 |
| barrage, before | 4.22 ms | 0.84 ms | 2964 / 1003 | 3.0 | 99 |
| barrage, after | 4.71 ms | 0.81 ms | 2418 / 891 | 2.7 | 25 |
| tower, before | 1.95 ms | 0.08 ms | 228 / 196 | 1.2 | 0 |
| tower, after | 1.87 ms | 0.06 ms | 171 / 139 | 1.2 | 0 |
| keep, before | 2.18 ms | 0.96 ms | 573 / 0 | never | 0 |
| keep, after | 2.31 ms | 1.06 ms | 594 / 0 | never | 0 |

Destruction is chaotic (town now peaks at 9017 pieces instead of 10073), so the smaller rungs are a wash. The keep's
row is the milestone's problem in one line: under a shot every 12 ticks it is never judged at all, because each shot
restarts its solve and at one iteration per step no tolerance is reachable in between. The per-node test makes the
first judgement after a cannon hole honest: 99 steps instead of 29 (the 29 was the global norm hiding the residual
on the new cells). Steps 3 to 5 give it more iterations per step (reduced systems) and a guaranteed judgement
(pressure allocation and audits).

## 2026-09-28 stress at scale, step 3: the reduced assembly and the delta form

Behaviour-preserving for everything that does not cluster, which is everything in play today: every rung's
simulation and solver hashes are unchanged (`-StrictSolver`).
- A partition of a structure's nodes into rigid groups (`lpPiece.cluster`).
- Its reduced system `PᵀKP`: edges between groups keep their stiffness and axes, with arms moved to the groups'
  centres of mass; edges inside a group are dropped.
- The delta form: the right-hand side is `Pᵀ(f − K x_old)`, from one fine pass; each member moves by `P y` on top of
  x_old.

The tests, world-free:
- `TestReducedAssembly`: 40 random nodes in 20 groups; `|K_r y − PᵀKPy|` is 9e-6 of 68. With every node its own
  group, the reduced system equals the fine one bit for bit.
- `TestSolveSystem`: a cantilever chain matches statics, clustered or not. After a load change near its root, the
  delta form with its tip clustered is exact on every edge (2e-4, the tolerance) in 12 iterations, against 33 for a
  fresh solve.

On the keep, a hand-made partition in `TestClusteredBreach` (the back half, one cluster per course) decides the
ground-floor breach in 67 steps instead of 153, and the same 12 joints break. It has not settled 600 steps later.
Only half the keep is clustered, so the reduced system still has about 3000 edges (a few iterations per step), and
each slender plank that snaps restarts the solve. Found on the way, for step 4:
- A structure straining only in slender pieces is re-solved every step instead of creaking from stored values.
- A fresh build of the keep (two fine passes) costs more than the per-structure cap, so its first step gets one
  iteration.

## 2026-09-28 slender pieces creak without a solve

A structure whose only strain was in slender pieces (a sagging plank, a loaded lintel) used to be rebuilt and solved
again every step until the piece snapped: creaking covered joints only. The worst section of each slender piece is now
kept on the piece at every judged solve, and creaking strains it from there. Town and the barrage change outcome
(chaotic: town peaks at 9980 pieces instead of 9017, the barrage at 18067 instead of 16334); the barrage's step
drops from 4.63 to 3.99 ms at 8 workers even with more coming down. The clustered keep breach's stress time drops from
536 to 212 ms.

## 2026-09-28 stress at scale, step 4: clusters in play, checked against an exact solve

Structures past 512 pieces (today only the keep) form rigid clusters after every exact solve and solve changes as
corrections on them. Tuning this took an **oracle**: tests can check every judged correction against an exact fine
solve of the same change (the worst joint utilization error, and how many joints one would strain and the other not).
It showed four things wrong with the first cut, each fixed:

| found | fix |
|---|---|
| The right-hand side `Pᵀ(f − K x_old)` carried the residual the settle was accepted with (up to 5% per node), so every correction chased it across the whole keep | subtract each piece's accepted residual: zero where nothing changed |
| Partial corrections were written back each step; a restart then took a rigid, unbalanced state as its baseline | write back only converged corrections |
| Rigid clusters one bond from a hole carried the arching load stiffly: joints at the rim off by 0.62 | seeds reach 3 bonds out: 0.27 |
| The meter normalized by each member's own load: a plank carrying only itself "changed 300%" and nothing survived | read the change against the joints (could it carry one past 0.5?) and against the cluster's most loaded member (is the cluster carrying a redistribution?) |

Also: slender pieces may cluster while lightly loaded, clusters grew to 128 pieces, and a solve continues only in the
mode (reduced or fine) it started in (a structure whose clusters all dissolved had continued a stale fine solve).

The keep, one worker, under today's budget (10k bond-iterations per structure per step):

| case | exact solves only | clustered | judged corrections vs exact |
|---|---|---|---|
| two stones out of the upper wall | decided after 41 steps | 12 steps | worst joint off by 0.13, no flips |
| the ground floor of the front out | decided 153, settled 592, 12 joints break | decided 207, settled 378, the same 12 break | 0.008, no flips |
| a cannon hole | decided 99, not settled in 600, 118 break | decided 26, settled 306, 122 break | 0.28, 2 of 65k flipped |
| small structures with everything past 4 pieces clustered (arch, colonnade, tower, walls, beam) | | same outcomes | 0.81 on the dry-stacked tower, 4 of 2870 flipped |

A local change is where clusters pay: the reduced system is a few thousand bonds instead of 6300. A breach
redistributes the front wall's weight into the corners: the meter reads it as not local, every cluster dissolves after
one round, and the fine solve that follows starts late. Under the ladder's constant bombardment the keep is never
judged either way, and the corrections' extra fine passes cost 0.16 ms per step (stress 0.99 → 1.15 ms): step 5's
ladder and audits are for that regime, and its budget allocation for the fine solves the budget starves.

## 2026-09-28 stress at scale, step 5: the budget shared, provisional judgements audited

- **The budget is shared by the structures that want to solve**: each gets the step's `maxStressWork` divided among
  them, but at least `maxStressStructureWork`. One solving alone may use all of it: the per-structure cap bounds a
  step's time when many solve in parallel, and is moot then. This is the lever: the keep's fine solves had been
  starved at one iteration per step.
- **Judgements on a reduced system are provisional.** They queue for an audit, an exact solve once things are calm
  (30 steps at most half the budget, nothing waiting) or once they have waited 300 steps. It is judged as usual and
  forms the clusters again.
- **The meter's last round:** if it still objects, every cluster goes and the solve is exact. A third reduced solve
  accepted unmetered had been off by 1.28, with 158 joints flipped.
- **Tried and dropped:** the plan's L1, solving only the patch around a change with the rest of the structure held
  where it was. Under fire the oracle found it flipping 70 to 240 joints per judgement: the held boundary carries what
  should have spread, false strain breaks joints, and the keep crumbled from ten shots (180 m³ against 45 without).
  The budget sharing made it unnecessary. L0 (no solve under extreme pressure) was not needed either.

The keep, one worker:

| case | exact only (step 0) | clusters (step 4) | now |
|---|---|---|---|
| local hit: decided | 41 | 12 | 2 (audited exactly at calm) |
| breach: decided / settled | 153 / 592 | 207 / 378 | 30 / 70, the same 12 joints |
| cannon hole: decided / settled | 99 / never in 600 | 26 / 306 | 7 / 67 |
| a shot every 12 ticks for 120 ticks: judged under fire | 0 | 0 | 10 |

Judged corrections against exact solves: breach 0.008 worst joint error, no flips; cannon hole 0.28, 1 of 58k
joints flipped; small structures all clustered 0.08, none flipped. A new ladder rung, 'siege', is the keep with a
blast every 4 ticks.

The price of deciding sooner is time per step while a big structure solves. One solving alone may now spend the whole
`maxStressWork` (60k bond-iterations, about 4 ms on one core here) where it spent 10k. Ladder, best of 3, 1 / 8
workers, against step 4:

| rung | step avg | stress avg | judged |
|---|---|---|---|
| keep | 4.24 / 2.41 → 6.79 / 4.75 ms | 1.14 → 3.28 ms | 0 → 11 (10 on reduced systems) |
| barrage | 9.92 / 4.03 → 10.65 / 4.75 ms | 0.87 → 1.32 ms (8 workers) | 1026 |
| siege (new: the keep, a blast every 4 ticks) | 19.43 / 10.29 ms | 5.38 ms | 3 |
| town | 4.56 / 2.12 → 3.55 / 1.94 ms | about the same | 502 (less comes down) |

On a slow machine, lower `maxStressWork`. The profiling milestone's first target is the cost of an iteration itself
(65 ns per bond: a structure of arrays for the 6-vectors, precomputed bond blocks, a parallel K·x for the biggest
structures). Step 6 (a nested-iteration settle, a two-level preconditioner) is not needed yet: settling the keep takes
65 to 75 ms at load, and audits finish within a few hundred calm steps.

## 2026-09-28 articulated objects, step 1: wheels and vehicles

A wheel is a link with no joint: a shape cast of the tyre down its suspension, a spring-damper, and an impulse solve
for grip per chassis body (see architecture.md, "Vehicles"). Box car tests (a 4 m wooden slab on four wheels):

| test | result |
|---|---|
| rest | sags 0.130 m (mg/4k = 0.129), asleep at tick 69 |
| 40 m/s for 10 s | 400 m, drift 1 mm, no bounce, speed held |
| full lock at 30 m/s | slides (16.7 m/s sideways at worst), stays upright (0.999) |
| 20 cm kerb at 15 m/s | the chassis rises 0.30 m and settles |
| 15 degree slope | the handbrake holds (no creep); released, it rolls back |
| drops | 1 m holds; 8 m tears all four wheels off, which come off as wheels |
| a plank bridge | a 0.9 t car crosses, a 3 t truck breaks 2 joints |

Cost (casts and the solve): 3.0 us per wheel at 16 wheels, 2.8 us at 256 (64 cars: 0.7 ms per step). Nothing changes
for worlds without vehicles: every ladder hash is the same. The ladder reads 5 to 18% slower than the baseline, but an
interleaved A/B against the previous commit on this machine today gives the same time (town, 1 worker: 3.80 vs 3.81
ms): the machine is slower than when the baseline was taken.

## 2026-09-28 articulated objects, step 2: the track, driving, the 'track' rung

The track scene: a ring road (45 m radius) with two stone kerbs, loose crates, a 0.7 m hump, a plank bridge on two
piers and a brick wall outside the bend, and three box cars (wooden floor pan, cabin, hood and boot on four wheels,
about 2 t). `lpSceneDrive` steers each for a point 12 m ahead on the ring at 14 m/s, from simulation state only. All
three lap in 1300 ticks (22 s), whole and upright. The sandbox drives: V takes the nearest car, keys become `drive`
events recorded when the controls change, a chase camera follows (`--follow` in replays). The track demo under a blast
every 12 ticks is identical at 1, 4 and 8 workers.

New ladder rung 'track' (a blast every 30 ticks at the cars): 0.50 / 0.30 ms per step at 1 / 8 workers, 487 pieces.
Under a blast every 12 ticks the wooden cars are splinters within seven seconds, wheels lying about: crash and blast
calibration is step 5's (sheet metal on bolts). Every other ladder hash is unchanged.

## 2026-09-28 articulated objects, step 3: part identity and part detonators

Pieces remember their object (`userId`), part and the part's system (tag, channels carried, fed and needed, a share of
the object's sources by volume); fracture cells inherit them. Detonators moved from bodies to parts, shared by every
piece made from one: a fuel tank goes off alone and takes only its own pieces, a tank torn off stays volatile and goes
off once. `lpPiece` grows from 264 to 288 bytes. Every ladder hash is the same, the yard's volatile crates included
(their object detonators behave exactly as before).

## 2026-09-28 articulated objects, step 4: channels and supply

Supply per channel is a flood over carrier bonds and links from the sources, recomputed once a step and only when a
carrier's connections changed, walking only carriers. Worlds without carriers never run it: every ladder hash is the
same, and an interleaved A/B on the keep (1 worker) gives 7.08 ms before and 7.27 ms after, within the run-to-run noise
(`lpPiece` grows 8 bytes more, to 296, for the supply). A recompute over 1000 carriers of all 8 channels welded in a
10x10x10 block (10,476 bonds, the worst case: every channel, every piece) costs about 0.6 ms, all of it bond
traversal; a car's twenty-odd carriers cost microseconds. No ladder scene has carriers yet (the car kit, step 5).

## 2026-09-28 articulated objects, step 5: the car kit, sheet metal, crush

New materials: sheet metal (panels as thick stand-ins at a car's density, tearing into big plates) and rubber, and a
bolts joint. A material's `crush` is the share of a collision's energy its crumpling soaks up (sheet metal 0.7,
rubber 0.6), and a crushable hit is centred on its contact face instead of the first corner that touched; without
that the one hit of a crash landed on a bumper corner and reached nothing. Existing materials have no crush: every
ladder hash but the track's is the same.

The kit car (`lpAddCar`): 19 pieces, about 1.7 t, the floor pan carrying fuel, power and steering. Into a brick wall,
coasting:

| speed | car kept | power | brick knocked loose |
|---|---|---|---|
| 10 m/s | 96% (a bumper) | 1.00 | 0.18 m^3 |
| 20 m/s | 93% | 0.67 (the engine's front block torn off) | 0.61 m^3 |
| 30 m/s | 83% | 0.33 | 0.86 m^3 |

A grenade at the tank sets it off and the power goes to 0; a heavy blow to the engine's front block leaves 0.67. The
track rung with kit cars: 0.12 / 0.13 ms per step at 1 / 8 workers (the box cars made 0.48 / 0.29: sturdier cars shed
less debris under the blasts), 612 pieces at most.

## 2026-09-28 articulated objects, step 6: motors, the revolute patch, a crane

Hinges and ball joints take a motor: a velocity servo on Box3D's joint motor, its torque capped by the link's health
and by how well what it needs is fed (plus a brake when unfed). A patch to Box3D's revolute torque getter stops it
counting the axial torque twice: a hinge at its limit now reports its load (480 N*m for an arm of 480 N*m, not 960).
The yard's hash is unchanged by it. The track gains a crane (a concrete footing and a bolted timber mast, a slewing
deck and a luffing jib on motorised hinges, a winch rope to a 400 kg load) swung by `lpSceneDrive`.

- Servos: 0.05 us each per step when nothing changed; 200 servos tracking moving targets call Box3D's setters 35
  times a step.
- The crane's footing joint: 0.11 of its limit with 400 kg, 0.31 with 2 t.
- A determinism scare: the track's per-tick hash differed in about one sandbox run in twenty, always at a tick where
  a drive event changed a car's controls. The simulation was identical; `lpHashVehicles` hashed `lpVehicleControl`
  whole, and a struct copy fills the three bytes of padding after its bool with stack garbage (determinism rule 11).
  It needed the sandbox's stack to show: 120 in-process runs never did. Hashed field by field now: 0 of 29 sandbox runs
  differ.

## 2026-09-29 articulated objects, step 7: stress on moving bodies (inertia relief)

A moving body made with `solveStress` is checked on hard hits, hard landings and changed link loads, pinned where it
was struck (else at its centre of mass), each piece loaded with its weight and sampled loads less m times its rigid
acceleration. The first try computed the acceleration from the sampled loads and saw 5 m/s^2 in a 30 m/s crash: the
impact the hit makes is processed before the stress check and breaks the contact that carried the crash. Measured
from the velocity change over the last step it is 1,950 m/s^2 (200 g, a rigid stop), which tore the roof off; the part
beyond gravity is now spread by the struck material's crush (a crumple zone stops it over several steps).

- The relieved loads balance to 7e-5 of the weight; a falling, turning beam carries 5e-6 of its limit; a beam
  balanced on a ridge and the same beam anchored at its middle read the same peak (0.0240).
- A beam dropped across a ridge snaps from 4 m and holds from 0.3 m.
- The kit car into a brick wall (the engine now on mounts, 1.5 MPa; bolts 3 MPa): at 10 m/s it keeps 96% and its power;
  at 20 m/s 79% and no power (the engine torn off); at 30 m/s 75%, the engine, steering box, hood, front bumper and
  front wheels gone, the cabin whole. 2 to 4 relief solves per crash, identical at 1, 4 and 8 workers.
- Every ladder hash but the track's is unchanged, stress solver hashes included; the track rung is 0.13 / 0.14 ms per
  step at 1 / 8 workers.

## 2026-09-29 creatures and mechs, step 1: the hexapod kit standing, the rig core

The kit: a 1.8 t sheet-metal torso and six legs of a hip block, a femur and a tibia (about 100 kg each) on 18
motorised hinges, 3.6 t in all. The first measurement, every servo holding its pose as built, on the 4 substeps every
scene uses: it carried its weight (1.6 cm sag, 9 mm joint separation, knees at 53% of their cap) but swayed sideways at
6 Hz, growing, and never slept; 8 substeps damped it. Softer joints (30 Hz, damping ratio 5) or half the servo gain
(8 to 4 per second) stopped it at 4 substeps, gain 6 barely. The kit's servos use gain 4 (the rig's feedforward carries
the motion; the gain only corrects), so nothing global changed.

The rig (`rig.c`): capability per limb, kinematics from the links' frames and measured angles, damped least squares
IK, a stance that pushes the torso toward a level pose over its feet, an idle latch.
- IK: 60 random poses found again to 0.03 mm (6 iterations, warm-started); the model's feet are within 2.2 cm of the
  bodies' while standing (the joints give under load).
- Standing, built at rest: 1.5 cm sag, 0.05 degrees of tilt, knees at 26% of their cap, link utilization 0.19, asleep
  after 3.3 s. Dropped 5 cm: knees at 32%, utilization 0.34, asleep after 3.2 s.
- Aiming the stance at where the bodies have the feet (not the model) pushed the feet about (2 cm in a crouch) and
  locked a landing's load between the gripping feet (knees at 67% of their cap); the model's feet at the measured
  angles removed both. Easing that locked load by letting each foot's target drift along its share of it (its
  horizontal reaction less the feet's mean) was tried and dropped: at any rate that eased it, it fed the sway.
- A crouch to half its depth lowers the torso 19.1 cm (19.1 wanted); the feet move 9 mm.
- A leg that loses its tibia stands on its femur's end (found 1.2 cm from it).
- Cost: the rig's step 11 us awake, 2 us asleep; Box3D 0.05 ms a step for the awake mech (a car driving: 0.006 ms).

## 2026-09-29 creatures and mechs, step 2: the gait

A free gait (`gait.c`): a planted foot steps once it has drifted far enough behind its rest point, the most urgent
first, if its nearest able neighbours are down and the centre of mass stays inside the other feet; feet swinging
together are every other able leg around the body, so six legs make the two tripods. Footholds are cast for (a sole-
sized sphere, through the rig's own bodies); a swing is re-aimed across the ground every step from the torso's actual
motion, lifts and comes down on a polynomial arc, and a planted foot is held fixed in the world once it gets there,
easing toward where the legs' geometry has it over 0.3 s. Steps are half the ground the torso covers in a swing on
each side of the rest point, so the tripods take turns of the same length; the controls are capped at what that
cadence keeps up (2.3 m/s for the kit).

What it took, in order:
- The model disagreed with the bodies' feet by up to 24 cm while walking (1 cm floating): Box3D softens a joint by the
  lighter body's inertia and caps its stiffness at a quarter of the substep rate, and a slender leg segment has little
  inertia about its long axis, so the hinges gave 3 degrees each under load. `lpObjectDef.inertiaRadius` pads every
  axis with mass * r^2 (0.5 m on the kit's legs, re-applied wherever Box3D recomputes a mass): the model is now within
  1 to 3 cm.
- Anchors that followed the model's foot slid whenever the joints gave instead of moving the torso (0.55 m/s); anchors
  fixed in the world once a foot arrives push it along.
- The feedforward took the desired pose's motion, and the pose was dragged along by a torso running ahead of it, so
  the torso pushed itself on to 4 m/s; it now carries only the commanded motion, and the pose may run 5 cm ahead but
  30 cm behind.
- Greedy "most stretched first" lifted opposite legs in pairs, which blocked the tripods; swinging legs share a parity
  around the ring of able legs.
- Legs half the mech's weight shoved the torso about as they swung (slimmed to a third: 2.7 t in all).
- A planted foot left carrying nothing when the other tripod lands was dragged (up to 30 cm); feet step at 60% of their
  half-step, as soon as their neighbours are down.

Results (the kit, 4 substeps):
- Straight: 2.27 m/s of 2.30, 1 cm of drift over 22.7 m, tilt 0.31 degrees rms, feet dragging at most 10 cm as their
  load goes, link utilization 0.19.
- Turning in place: 0.78 rad/s of 0.80, 3 cm of wander. A 15 degree slope: 82% of flat speed. A 0.4 m step: up and
  down, the torso at its full height on top, 4.6 degrees of tilt at worst.
- Stopped from full speed: it runs on 0.52 m, tidies its feet and sleeps 3.3 s later. Standing it sags 1 cm and sleeps
  within a second.
- Identical at 1, 4 and 8 workers.
- Cost: 12.7 us of rig per walker per step, 0.23 foothold casts per step; Box3D 0.055 ms per walker (1, 4, 16 walkers:
  0.055, 0.22, 0.81 ms).

## 2026-09-29 creatures and mechs, step 3: the mech yard, walking a rig, the 'mech' rung

A scene (`mech`): the hexapod patrols a loop round a yard, over a 0.4 m step, 14 loose stones and a 15 degree hump,
past loose crates, a brick wall and a parked car, steering for a point 5 m ahead on the loop; its bombardment shoots
at its legs in turn. The sandbox's V takes the nearest car or rig; walk events are recorded and replayed.

- The patrol stalled in the rubble: a foot left ahead of its rest point on a stone (stretched past its stride, but not
  behind along its drift) stopped the torso and never came due. A foot past its stride in any direction is now due
  first. A lap of the yard (about 110 m, all of it) takes 58 s.
- Its demo (`scripts/mech_demo.txt`: walk events, a crouch, shots at the rubble) is identical at 1, 4 and 8 workers,
  and so is the yard under a shot at a leg every 20 ticks.
- The 'mech' rung (a shot every 30 ticks): 0.07 ms a step on 1 worker (p95 0.13, max 0.30), 0.09 on 8; every other
  rung's hash unchanged, solver hashes included.

## 2026-09-29 creatures and mechs, step 4: damage adaptation

The mech kit gets its systems (a reactor feeding power, a hydraulic reservoir and a computer feeding hydraulics and
control, both running on power; the frame, the legs and their hinges carry all three; every servo needs hydraulics and
control) and an armored torso (`lp_armor`, welded plate at ten times sheet metal's strength: grenades take the legs, not
the hull). The gait adapts:
- the torso stands lower as its weakest able leg weakens (by up to 30%) and no higher than its shortest able leg
  reaches; a stump that cannot reach 60% of the stand height is held up out of the way;
- feet that swing together keep to every other able leg only when there is an even number of them (on five, one leg was
  stranded out of turn); fewer legs swing in more turns, so the controls ask half the pace of five legs and a third of
  four;
- with fewer than four able legs, or stuck (asked to move, making under a tenth of that for 1.5 s: one leg left on a
  side can never lift without tipping it over), it drops onto its belly and drags itself a foot at a time.

Results (walking 10 s after the damage; intact 2.27 m/s):
- One leg off: 0.93 m/s, 1.3 m of drift. Both middle legs off: 0.24 m/s. Right front and rear off: stuck, then it
  crawls at 0.20 m/s. Three off: it crawls at 0.11 m/s, tilting 5 degrees at worst.
- A shot through the lower tibia leaves a peg reaching 1.2 m instead of 1.9, still enough: it walks level at full pace.
  A femur without its tibia is held up, and the other five walk at 25%.
- A leg at 40% of its servos' torque: the torso drops 18 cm and it walks at 30%. A leg whose lines are cut goes limp;
  the other five walk at 33%.
- Under a grenade at a leg every 45 ticks the hull holds; after 13 it hobbles on four legs, after 40 it is on its belly.
- Identical at 1, 4 and 8 workers under a shot every 3 ticks.

## 2026-09-29 creatures and mechs, step 5: pools, nerves, jam

Pools (`lpPartSystem.pool`, `seal`): a source part's fluid, shared by the pieces made from it. Each supply update
measures the carrier volume the pool's lowest channel reaches; when that drops, a leak opens draining the share lost
per second, and closes over the seal time. A source feeds fully down to 30% of its pool, then in proportion. Pools
drain before the supply update each step, and ask for one only when they cross a sixteenth (or run dry). Jam
(`lpMotorDef.jam`): damage at a joint slows its servo by jam times the damage and makes it stick, holding with that share
of its torque even unfed; a piece at its end breaking up knocks a quarter off its health. Nerves need nothing new: a
channel its servos need, and unfed they go limp.

- A line of 7 with its last 3 cut off leaks 3/7 of the pool a second, closing over 2 s: the level follows the model to
  0.01% of the pool, with 14 supply updates in 6 s; fuel down the line follows the pool's pressure once it is below 30%.
  A ring cut once still reaches everything and leaks nothing. A heavy round into a stone conduit chips 1.4% of it
  away and the pool loses 1.4%.
- The mech (100 of fluid, valves closing in 3 s): a leg shot off costs 22% of the fluid, and it walks on at 42% of its
  pace. With its valves stuck open it bleeds dry in about 10 s: every servo goes limp and it lies flat.
- A jammed joint at half health turns at 1.00 rad/s where one that does not jam turns at 1.92; unfed it holds the arm
  where the other falls 2.2 rad.
- Identical at 1, 4 and 8 workers (the mech yard under a shot every 3 ticks, the track).

## 2026-09-29 creatures and mechs, step 6: strikes and grabs

`lpWorld_SetLimbTarget` takes a limb out of the gait once the other feet hold the centre of mass by the margin (or the
belly does, crawling); until then the body leans toward them. IK drives the foot at the point with a feedforward of 8/s
times each joint's error, capped by its servo, so a weak leg swings slower and hits softer; damage comes from the
impulses. A reaching limb reports the piece its foot touches (a contact of its tip within 0.35 m of the foot; something
loose before something fixed, then the nearest), and `lpRigGrab` (scenes) welds the claw to it. The sandbox gets F
(strike at the crosshair with the able leg nearest it; out of reach, the ground as far toward it as the leg goes) and G
(grab and lift what the claw touches, G again to let go), recorded as `tick reach rig limb active x y z` and
`tick grab rig limb`.

- A reach 1 m up and out: out of the gait on the first step, the foot 7 mm from the point after 1 s, the torso level.
  The rig step costs 11.8 us while reaching (11.3 standing awake).
- With one right leg left the front leg does not lift (the body leans, 3 feet down, 0.7 degrees of tilt).
- A stomp on a glass pane breaks off 213 pieces with the leg whole, 53 with its servos at half health.
- A 200 kg metal crate: the claw grabs it on touching it, lifts it 0.85 m, and it drops back when the claw's knee goes.
- `scripts/mech_arms.txt`: it stops by the yard's rubble, grabs a stone and lifts it to 0.93 m, lets it drop, stomps
  another. The replay matches the headless run tick for tick; identical at 1, 4 and 8 workers over 1560 ticks, and the
  mech demo under a shot every 3 ticks over 1200.
- Bench: every other rung keeps its simulation and solver hashes. The mech rung's hash changes only because the rig
  hash now takes the reach fields (same pieces and contacts), so the baseline takes the new hash and keeps its timings:
  single-worker timings ran 10 to 15% slow on every rung today, on the previous commit too.

## 2026-09-29 creatures and mechs, step 7: bones and landings

The kit solves its stress: the torso and every leg segment are `solveStress`. A femur is two sheet-metal halves welded
at the middle and the soles are welded on, with a new joint, `lp_jointWeld` (40 MPa: a thin shell's seam, a fifth of
solid steel), which holds more than the servos can put on it. A blow under sheet metal's fracture energy (6 kJ/m^2)
cracks a weld, and a landing snaps it. A sheet-metal femur could not crack instead: any fracture ejects everything
within 1.5 fragment sizes (0.45 m) of the hit, and severs it.
- Moving bodies that solve their stress: the links ask for their checks at most every 30 steps per body (a walker's
  torso holds six legs whose loads swing every stride), and a link held back keeps asking. A hard hit on one jolts the
  moving bodies its links join to it (a foot landing loads the femur through the knee): they are checked at once, and
  for 10 steps their links' loads as they build (the peak comes a step or two after the contact).
- The gait: falling (the torso sinking faster than 1 m/s), the desired pose follows it down. Dropped 1.5 m, it had
  wound its pose a metre above the falling torso, and the servos flung it a metre back up when it landed (4.4 m/s).
  Now it rebounds at 3.1 m/s, which is Box3D pushing the soles back out of the ground (`contactSpeed`, 3 m/s).
- Dropped 1.5 m, landing at 5.6 m/s: nothing breaks, the worst joint at 0.72 of its limit; 228 small solves in 4 s.
- A femur's weld cracked to 6% holds the mech up standing (0.20 of its limit) and snaps on landing, at the landing's
  peak (the checks at the first contact and the peak judge it at 1.21 and 1.49 times its limit), and only that one:
  the mech stands on five legs.
- Walking 10 s: the torso solved 20 times, 260 solves in all (femurs and tibias), the worst joint at 0.44 of its
  limit, stress 0.0007 ms a step.
- The sole was first moulded on as a hull sharing the tibia's end face (the box's bond patch is a sliver, too weak
  bolted); it changed the damaged gaits (a lighter foot; a wider one caught on the slope), so the box sole stays, welded.
  Five legs now make 39 to 40% of the intact pace against half asked: the bar is 35% (it was 40%, against one 41% run).
- Bench: every other rung keeps its simulation and solver hashes (the track's too, whose car solves its stress). The
  mech rung takes new ones: 85 pieces, 20 contacts, 0.086 ms a step on one worker and 0.107 on eight (0.071 and 0.091
  before; the machine ran 10 to 20% slow on every rung today). Only its entry in the baseline was measured again.

## 2026-10-01 milestone 7's close: determinism hardening

What changed: portable maths only (`lpCbrt` and Box3D's trig in the core and the scenes), physics reports acted on in
our own order (freeze candidates, hit events, contact loads, cast ties clipped one float past the best hit), fuller
hashes (landing plans, detonators' armed flags, wheel spin, limbs' depth and tip cache), the floating-point guard per
step, per task (ours and Box3D's scheduler) and at the float-computing API calls, the self-test at world creation, two
random draws out of initializers, clamped float-to-int conversions.
- Merging the cross-platform CI branch first was hash-neutral (`bench.ps1 -StrictSolver`: every rung `same`).
- Then every simulation and solver hash changed, as intended; the baseline is regenerated (best of 3).
- Step times against the old baseline (best of 3, ms, 1 worker / 8 workers): walls 0.63 / 0.40 (-5% / -8%), town
  3.35 / 1.88 (+3% / -2%), keep 6.29 / 4.64 (+3% / +2%), barrage 9.62 / 4.87 (+1% / +8%), siege 16.91 / 9.28 (-1% /
  +1%), track and mech within 5%. The rest moved with what came down (destruction is chaotic: lumber -38% contacts,
  tower +20%, pile +3% and 10 to 15% slower), not with cost per piece. The guard and the sorts cost nothing measurable.
- New bench outputs: `--tick-log path` (per-tick step, fracture, physics and stress times) and `over16ms` /
  `over33ms` per run in the JSON: the spikes a lockstep peer must absorb.

## 2026-10-01 milestone 8: the physics seam

What changed: every Box3D call goes through `src/phys.h` (backend `src/phys_box3d.c`), the maths and its types are
ours (`lpmath.h`), reports come back from the backend in our order, wakes test each piece's own bounds, and the lag
experiment sits behind a flag (off by default).
- Steps 1 to 3 (maths, interface, routing) kept every simulation and solver hash, at 1 and 8 workers.
- The seam's cost, interleaved A/B against the milestone's start (same hashes, 4 rounds, median, 1 worker): pile
  +3.3%, walls +2.6%, tower +1.3%, town +1.2%, all of it in the update after the physics step (pile 0.078 -> 0.147 ms
  a step). The backend sorted every moved body each step with `qsort`; a radix sort on the body index
  (`lpRadixSort64`) brings it to pile +1.0%, walls +1.0%, tower +0.8%, town +0.4%: the wrapper calls, near the noise.
- Exact wakes (step 4) change what comes down, so the rungs' hashes too (the mech's stays). Over 16 bombardment
  periods (8 to 23) per scene against the milestone's start: pieces 74.5k -> 73.5k (tower), 118.5k -> 117.1k (town),
  31.3k -> 31.0k (pile), the same on average; summed step times +6.7% (tower), +7.7% (town), +3.8% (pile), of which
  the seam is 1 to 3%; awake contacts +4% (tower, town). The test itself costs about 7 ns per candidate.
- Found while measuring: `lpQueryPieces` costs about 160 ns per candidate (Box3D's tree query, the callback, the sort),
  24,000 queries and a million candidates over the tower rung: about 0.3 ms of its 3.6 ms step. A target for the
  profiling milestone.
- The new baseline (best of 3, commit e3c3849), step avg ms at 1 / 8 workers: walls 0.65 / 0.42, town 3.28 / 1.87,
  pile 2.29 / 0.90, lumber 0.18 / 0.16, tower 5.00 / 2.47, ruins 0.13 / 0.11, yard 0.14 / 0.13, keep 6.78 / 4.79,
  barrage 10.79 / 5.29, siege 19.08 / 10.46, track 0.14 / 0.15, mech 0.09 / 0.11.
- The lag experiment's capture (every body, contact and joint, each step) cost the town's physics 48%: an
  experiment's cost, not a pipeline's. Off, it changed nothing; the simplicity pass removed it after its verdict.

## 2026-10-02 milestone 9, step 0: fragments keep their parent's motion

What changed: a piece broken or split off a moving, spinning body is made a body at its parent's frame, and was given
the velocity of its own centre; setting its mass then moved its centre there and the physics engine added the spin's
share again. On a tumbling tower (11 to 15 rad/s, cells metres from the frame's origin) chips left at 50 to 400 m/s and
flew kilometres. New bodies now start with the frame origin's velocity (fracture cells, split components, and ghosts
made physics bodies again), so the engine's own centre update gives each its true velocity
(`TestBrokenPiecesKeepMotion`: within 0.2 m/s, against 19.7 before; the felling run's fastest body 17.5 m/s against
390). Found by the outcome catalogue's struck-tower entry (`TestTowerFelled`).
- Every rung's hashes change. Interleaved A/B over 12 bombardment periods (8 to 19), 600 ticks, 1 worker, mean step:
  walls +16% (0.81 -> 0.94 ms: what broke off stays near, so awake contacts +37%), town -25% (4.99 -> 3.73: chips at
  hundreds of m/s no longer set off fracture after fracture, fractures -32%), tower -38% (5.18 -> 3.22, fractures
  -69%), keep the same (6.92). Pieces: walls +4%, town -17%, tower -58%.
- The new baseline (best of 3, commit ddf91f8), step avg ms at 1 / 8 workers: walls 0.69 / 0.47, town 3.42 / 2.03, pile
  2.06 / 0.87, lumber 0.21 / 0.18, tower 3.02 / 1.39, ruins 0.14 / 0.12, yard 0.12 / 0.12, keep 6.39 / 4.61, barrage
  8.41 / 4.41, siege 17.13 / 9.37, track 0.14 / 0.15, mech 0.08 / 0.10.

## 2026-10-02 milestone 9, steps 1 to 3: the engine surface and the seams-first review

What changed: per-world materials and joints, the walker's tuning as `lpGaitDef` with a no-walker mode, policy constants
and the collision calibration as definitions, a fuse; then the review's adjudicated proposals (see roadmap §9).
- Every step hash-neutral on the world (every rung `same`, at 1 and 8 workers), checked one change at a time with the
  strict bench. One exception, in composition only: the per-piece copies of the solver's residual and search
  direction went (48 bytes a piece), so the solver hashes of the four rungs that end mid-solve (town, keep, barrage,
  siege) changed while every world hash stayed.
- Performance-minded changes: the debris budget ranks once instead of up to five scans, allocations and sorts a step
  when over budget; reduced stress systems skip building incidence lists, and only factored systems allocate
  preconditioner blocks; 48 bytes less per piece. None was measured alone (each is small beside a step); the ladder
  shows no regression beyond noise.
- The core's size (`tools/size.ps1`, LF bytes / 4 over src/ and include/lpf/): 140.9k tokens at the milestone's start,
  145.9k after steps 0 and 1 (the queries, the tables, the gait def, the no-walker mode, the fuse), 146.5k after the
  review. The review's deletions (about 120 lines) are outweighed by the seams and the definitions it asked for, each
  documented: the review traded no speed for size, as the priorities say.
- The baseline keeps the timings taken at ddf91f8, with the solver hashes of commit 8e3a349: an interleaved A/B of the
  two binaries (town, walls, tower, keep over 4 bombardment periods, 1 worker) shows town +3%, walls 0%, tower +3%,
  keep -2%, all of it in the physics engine's own time, which none of these changes touch: noise. A best-of-3
  re-baseline taken straight after the ASan run read 4 to 21% slower everywhere (a hot machine), so it was not kept.

## 2026-10-03 milestone 10, spike S1: the stress front

Local branch `m10-spike-stress`, 1 worker, 600 ticks.
- **The plan's design failed: a CG iteration cap as the speed.** Falling debris restarts a structure's solve almost every
  tick, and a judgement needs 50 to 160 iterations (conditioning, not diameter): the felled tower's judgement stretched
  over 110 ticks and it never toppled.
- **What works: a region solve.** The region grows at most H bonds a tick; inside it CG runs to convergence, nodes past
  it are held; it is judged when what the change puts on the held boundary is within tolerance (the step the dropped
  patch of 2026-09-28 lacked).
- **The oracle at H = 16:** breach worst error 0.008 with 0 of 95k joints flipped and the same 12 breaks; the cannon hole
  0.012 and 0 flips; drift on small structures 0.108 and 0 of 5,147 flipped.
- **Stress avg ms; judgements** (today, H 16, H 8): keep/12 2.99; 11, 3.53; 8, 3.53; 7. Siege 4.73; 3, 4.80; 0,
  4.89; 0. Barrage 1.93; 904, 1.79; 940, 1.96; 931. Town/12 0.95; 559, 0.95; 551, 1.00; 546. Small structures are
  unchanged within noise. At H = 4 the felled tower stands.
- **A removed support needs almost the whole keep** before its boundary is quiet, at every H: the quasi-static solve is
  global for any change to a load path, and the speed delays judgement by about diameter / H ticks.
- **Decisions:** H = 16; clusters stay (the region is counted in groups on reduced systems); the iteration budget
  stays a budget, not the clock.

## 2026-10-03 milestone 10, spike S2 and commit C2: the cost of the hash

The legacy hash was one byte-wise chain over every vertex. The new one hashes each element word-wise, keeps the body
and piece categories, and rehashes only what was marked (bodies the physics engine moved, setters, about 40 write
sites in the core), in parallel jobs; the physics engine's contact state is one walk of the awake contacts (a Box3D
patch), split among the workers by slot range and added up in slot order. Hash ms per tick, avg / max, at 1 and 8
workers (C2, `lpf_bench` default rungs; legacy measured in S2 at 1 worker):

| rung | legacy | C2, 1 worker | C2, 8 workers | step avg, 1 worker |
|---|---|---|---|---|
| barrage (town/3) | 2.33 / 5.40 | 0.54 / 1.47 | 0.35 / 0.73 | 8.88 |
| siege (keep/4) | 1.46 / 2.95 | 0.99 / 3.13 | 0.67 / 1.25 | 16.78 |
| keep/12 | | 0.39 / 0.97 | 0.37 / 0.93 | 6.38 |
| town/12 | 0.79 / 2.14 | 0.20 / 0.85 | 0.15 / 0.85 | 3.43 |
| track, mech | | 0.02, 0.01 | 0.02, 0.01 | 0.15, 0.08 |

- The new hash covers more than the legacy one: pieces' supply and links, the queues one step leaves the next, the
  stress solver's state, and the physics engine's sleep timers and contact warm starts.
- **The plan's gate (under 0.3 ms at the barrage peak on 1 worker) is missed:** 0.54 ms avg. What remains is the walk
  of 4 to 7k awake contacts, and big structures whose stress state changes every tick while they solve (the keep's
  4k pieces, rehashed in 256-piece parts). Both are already parallel; at 8 workers the barrage costs 0.35 ms, 7% of its
  4.9 ms step. The fallback if it matters: hash every few ticks (a desync is still caught, a few ticks later).
- Behaviour unchanged: every non-timing bench stat equals C1b's, and `--check-hash` passes on every rung and script at
  1 and 8 workers.

## 2026-10-03 milestone 10, E3: two worlds, an injected desync, repair by unit, cones

`lpf_bench --twin` (bench/twin.c), 4 workers, 600 ticks, the nudge at tick 200; each world runs its own scene logic.
Logs in `build/m10/e3`.

**R3, repair by causal unit** (the barrage; a one-ulp nudge to the warm start of a crate resting on the ground):

| repair | result | repairs | bytes |
|---|---|---|---|
| none | differs to the end (2 to 3 elements) | 0 | 0 |
| motion | never reconverges | 400 | 1.0 M |
| motion, sleep timers | never reconverges | 400 | 1.1 M |
| motion, warm starts | in sync at once | 1 | 29.6 k |
| motion, warm starts, sleep | in sync at once | 1 | 29.7 k |
| the same, 4 ticks late | in sync by tick 206 | 3 | 89 k |
| the same, 16 ticks late | never reconverges | 384 | 13 M |

- **The red team's R3 is confirmed:** a repair that ships only visible state re-diverges every tick; the warm starts
  must go with it. The sleep timers made no difference here.
- **Late repairs fail:** 16 ticks on, the worlds hold different contacts (one touches where the other does not), and a
  state-only repair cannot make or end contacts. Repair needs the host's image of the tick it was found and a
  re-simulation (roadmap §10's plan for milestone 14), not a copy of now.
- **Bytes:** the unit is large (the crate's unit holds what rests around it): 30 kB at once, mostly contact manifolds.
- A one-ulp nudge to a moving crate's velocity (unit 37): unrepaired it differs to the end (2 elements); repaired with
  motion alone it is in sync at once (53 bytes), and 4 or 16 ticks late it still reconverges (2 and 10 repairs, 0.7
  and 1.7 kB). On the siege, the warm nudge was gone within its own step.

**R13, detection without the physics engine's hidden state:** every nudge here showed outside the backend category in
the same tick. One earlier run (a one-ulp nudge to the x of a crate at rest) showed only in the backend for 6 ticks
and then healed: the backend category catches what the visible state shows late, or never.

**Cones** (a one-ulp nudge to the first moving debris body; elements, units and the farthest differing body, at 10,
100 and 399 ticks after):

| rung | +10 | +100 | +399 |
|---|---|---|---|
| walls/12 | 2, 1, 0.9 m | 3, 2, 2.1 m | 5, 2, 4.9 m |
| town/12 | 3, 1, 1.2 m | 3, 2, 5.7 m | 3,298, 992, 52 m |
| pile/12 | 627, 10, 8.5 m | 1,620, 396, 25 m | 3,281, 1,033, 32 m |
| tower/12 | 264, 6, 5.6 m | 1,142, 187, 20 m | 5,420, 1,473, 31 m |
| ruins/12 | 2, 1, 0.5 m | 1, 1, 1.3 m | 145, 61, 21 m |
| yard/12 | 6, 1, 2.5 m | 7, 2, 3.4 m | 6, 2, 3.5 m |
| barrage, siege, track | 1 to 6, 1 | 1 to 7, 1 | 1 to 7, 1 to 2 |
| mech/30 | 56, 1, 2.8 m | 73, 10, 10 m | 123, 21, 20 m |

(Lumber stayed at 2 elements; keep/12's nudge healed within its step.) Most desyncs stay in one or two units for
hundreds of ticks. Where things pile and collapse (the pile, the tower, the town's later bombardment) a one-ulp
difference becomes a different outcome within a few seconds: the cone then grows at the speed of the debris and the
bombardment, which aims from each world's own state. A repair has to come within a few ticks, while the difference
is still one unit.

## 2026-10-03 milestone 10, F1: the stress front (region solves, H = 16)

What changed: S1's region solve, kept with clusters (a hop on a reduced system is a group), audits seeded by the
pieces a reduced judgement left unaudited, and a drift guard (architecture, "The speed of propagation").
- **Off, it is neutral:** with `stressHopsPerTick` 0 every bench hash, solver included, equals the previous commit's.
- **On:** every suite passes. The keep's breach, hole and local hit decide on the same steps with the same breaks and
  volumes as before. The oracle now also checks region solves: breach 13 solves, worst 0.009, 0 of 77k joints flipped;
  hole 11, worst 0.284, 1 of 71k; local hit worst 0.131; small structures 130 solves, worst 0.135, 0 of 6.9k. The S5
  and E1 contact sheets render byte for byte as before. `TestStressCone` (H = 4 on a 60-block bridge held at its
  ends, a joint broken near one end): the farthest differing piece is exactly 4 d bonds away for d = 1 to 12.
- **At 16 hops a step the speed rarely binds** on today's scenes: a keep in groups, and every house, is covered in
  one step. What changes is the region's held boundary (solutions within tolerance, not identical), so outcomes
  under fire diverge chaotically: town at bombardment periods 2 to 6 ends with 9% fewer to 6% more pieces than before,
  in no direction.
- **Stress time, interleaved A/B, 1 worker, best of 3:** keep/12 +2.7%, siege +7.3%, town/12 -1.2%, tower +20% of
  0.08 ms (it judges more solves as it falls). The siege's cost is the region search: debris landing on the keep
  restarts its solve almost every step, and each restart walks the keep's 8k pieces and their bonds (0.27 ms a
  step, 1.6% of its 17 ms). Not done: a search over the cached system's compact graph instead of the pieces.
- A region holding the whole system runs the plain solver (the same steps, without the index lists), and a solve
  continuing on an unchanged region reuses its search: both are bit-identical, and saved most of the first measure's
  +5% on keep/12.

## 2026-10-03 milestone 10, F3 to G2 and the close

- **F3, creaking per joint:** outcomes change where creaking joints meet solves (town, lumber, keep, barrage, siege),
  in no direction; no cost worth measuring (a walk over the solving structure's joints only while it had strained
  ones).
- **F4, the supply wave:** with the setting at 0 every hash is unchanged; at 16 only the mech's (its pools carry a
  source in the hash). The arrivals are a search from the change sites at each supply update, which are rare.
- **F5, query caps:** past every tool and blast in the scenes, so every hash is unchanged.
- **E3's cones again, with the speeds in place** (`build/m10/e3f`): the same picture as before. Desyncs in walls,
  lumber, yard, track, the barrage and the siege stay at 1 to 9 elements in 1 or 2 units for 400 ticks; the pile and
  the tower turn one ulp into thousands of differing elements within a few seconds. Town/12 happened to stay at 5
  elements this time (3,298 before): which body the nudge hits decides it.
- **The lockstep pair:** its first run over TCP found that the stress solver's vectors were hashed uninitialized past a
  region (two processes agreed on every body and piece, not on the stress state). Cleared when a system is sized; the
  values were never read, so behaviour was unchanged.
- **The review's hash changes** (joint warm starts, sleeping contacts): every non-timing bench stat unchanged; the
  hashes change, and the baseline takes them with its timings kept (the machine had run for hours).
- **The core's size** (`tools/size.ps1`): 146.5k tokens at milestone 9's close, 178.4k before the simplicity pass,
  179.0k after it (the review added the joint state and the lockstep's edges, and moved the lab out of `lpf.h`). The
  growth is the milestone's purpose: commands, the hash, sessions, units, the lab, the stress front and the supply
  wave; the network layer lives outside the core.

## 2026-10-04 agent-driven co-op tests

- **A held session steps fast:** a host and a joiner on the track, both held, step 120 ticks in 0.09 s over loopback.
  An occluded window is not held to vsync, so the step runs as fast as the two machines exchange packets.
- **A slow link sets the pace.** The host can run at most delay + 1 ticks ahead of the slowest machine's hash, so a
  held host covers about (delay + 1) ticks per round trip: 60 ticks took 2.5 s at 50 ms and up to 20 more each way,
  with a delay of 4.
- **Idle cost:** an idle controlled window ran at 6,000 fps behind other windows and spun a core. It now sleeps 4 ms
  on frames that step nothing.
- **The scenarios** (`coop.py test`, seven of them) take 25 s together on this machine, launches included.

## 2026-10-04 milestone 11: the GPU lab (E11 on new hardware)

Engine untouched (the lab is outside it). E11's full solve, 60 steps at 100k contacts, ms per step (GPU timestamps;
`lab/gpu/results/*/summary.md`, the record in docs/research/m11-gpu-lab.md):

| | F | I32 | V4 | I64 | V4 / F |
|---|---|---|---|---|---|
| RTX 3060 (610.60) | 5.65 | 6.38 | 7.04 | 9.73 | 1.25 |
| UHD 630 | 34.2 | 41.1 | 42.7 | (miscompiled) | 1.25 |
| GB10 (580.82) | 4.81 | 5.15 | 6.55 | 8.65 | 1.36 |
| llvmpipe, 20 Grace cores | 52.2 | 55.6 | 63.0 | 88.1 | 1.21 |
| CPU twin, Grace, 1 / 8 threads | 67.6 / 17.7 | 108.7 / 19.1 | 126.4 / 22.0 | 301.8 / 42.0 | |

- **Fast math on the GPU** (`slangc -fp-mode fast`, contraction allowed) saves 1.7% of the 100k solve on the GB10
  (4.73 ms), 1-3% on the RTX 3060 (5.57 against 5.65 ms) and the UHD (31.7 against 32.6), and nothing measurable on
  the row benchmark: the float dialect's NoContraction is nearly free.
- **The Grace CPU runs the F twin 1.7 times as fast as the laptop's i7-10870H** at one thread (67.6 against E11's 118
  ms), 1.4 times at eight. The laptop's twin timings in the lab's own Windows run were taken while a build was
  compiling and are not comparable.

## 2026-10-04 milestone 11: the toy's whole tick on the GPUs

The dual-dialect toy (`lab/gpu/toy/results/grid.md`): K copies of pile200, sleep off, ms per tick (wall; the RTX
3060's kernels in brackets), F:

| K (bodies) | RTX 3060 | UHD 630 | twin, 1 thread | twin, 8 threads |
|---|---|---|---|---|
| 1 (205) | 2.36 (1.42) | 10.6 | 4.1 | 2.6 |
| 64 (13,057) | 32 (8.3) | 165 | 275 | 70 |

- **Dispatch-bound at small scale:** about 230 dispatches a tick, 6 µs each with its barrier in F and 13 µs in V4 on
  the 3060 (92% of the kernel time at K = 1, 9% at K = 64). V4's tick is 1.7 times F's at K = 1 and the same per body
  at K = 64.
- **At scale the CPU side dominates:** the single-threaded CPU stages take 15 ms at K = 64 (half the 3060's wall
  time), and the UHD spends 66 ms reading back the stages' inputs one 4-byte region per body and pair. A gather kernel,
  the stages on the twin's pool or the GPU, and fewer dispatches are milestone 13's work.

## 2026-10-04 the ARM64 split: -0 in the twist warm start

Every native ARM64 leg had matched x64 on 2 of 24 ladder rows since milestone 10 (hash only: the motion was
bit-identical, and a contact's twist impulse was +0 on x64 and -0 on ARM64). The two fixes, timed on the Spark
(aarch64 gcc 13, 1 worker, 600 ticks, minimum of 6 interleaved runs; 32abd30 / hash by value / hash and NEON patch):

| rung | hash avg ms | physics avg ms | step avg ms |
|---|---|---|---|
| barrage | 0.288 / 0.271 / 0.263 | 2.726 / 2.722 / 2.762 (+1.5%) | 4.952 / 4.927 / 4.989 (+1.3%) |
| siege | 0.612 / 0.591 / 0.600 | 5.305 / 5.297 / 5.361 (+1.2%) | 9.145 / 9.155 / 9.176 (+0.2%) |
| pile | 0.089 / 0.091 / 0.082 | 0.979 / 0.978 / 0.996 (+1.8%) | 1.148 / 1.148 / 1.165 (+1.5%) |

Hashing the engine's floats by value costs nothing measurable. The NEON min and max with SSE's rule (two instructions
each in the wide contact solver) cost 1.2 to 1.8% of physics time on ARM64; x64 compiles the same code as before.

## 2026-10-07 milestone 11a C0: fracture's before-numbers

The float engine as it stands, measured by `tools/check-fractures.ps1` (`lpf_bench --check-fractures`; the detail is
in [research/m11a-exact-fracture.md](research/m11a-exact-fracture.md)). Hashes unchanged; counts the same at 1 and 8
workers. Job CPU ms: each recorded job replayed alone (`--replay-fractures --repeat 3`), best of 3, summed, MSVC
(clang-cl in brackets); provisional, taken while the laptop may have been busy:

| rung | jobs | plane shifts (share of clips) | exactness violations | pattern | merge | hulls | bonds + chips | total |
|---|---|---|---|---|---|---|---|---|
| keep | 626 | 4 (0.011%) | 29,665 | 20.7 | 115.1 | 21.3 | 1.3 | 158.4 (137.7) |
| barrage | 2,853 | 23 (0.019%) | 84,700 | 64.1 | 166.1 | 59.7 | 13.2 | 303.1 (256.4) |
| siege | 2,427 | 31 (0.031%) | 80,807 | 68.6 | 348.3 | 62.4 | 3.8 | 483.1 (417.5) |
| town | 1,040 | 22 (0.042%) | 35,651 | 26.8 | 62.6 | 27.8 | 7.1 | 124.4 (105.2) |

- Plane shifts are rare (never past 0.04 mm), yet almost no sibling face is exact: twins reach their vertices through
  different clips and round differently, by up to 0.48 mm at shallow corners. Every rung violates in thousands.
- The merge is 50 to 73% of job time (a quickhull per tried pair), the pattern 13 to 22%: C2's go/no-go compares the
  exact Voronoi against the pattern column.
- Instrumentation costs nothing measurable when off: the ladder (best of 3) is within noise of the unmodified build
  (barrage 10.54 / 5.26 ms at 1 / 8 workers against 10.95 / 5.27, then 11.28 / 5.43 against 11.92 / 5.80 in a second
  pair; town 4.07 / 2.44 against 4.03 / 2.29). Validating every job costs 0.2 to 0.7 s a run.

## 2026-10-07 milestone 11a C2b: pure wins before the switch

Hashes, recorded jobs' digests and the exact stages' digests unchanged (detail in
[research/m11a-exact-fracture.md](research/m11a-exact-fracture.md)). Each recorded job's best of 3, summed over keep,
barrage, siege and town, quiet laptop, MSVC (clang-cl in brackets), before and after:

| | before | after |
|---|---|---|
| exact Voronoi stage (C5's pattern) | 214.3 (178.5) | 194.8 (167.8) |
| exact merge (C5's merge) | 821.9 (681.6) | 592.8 (522.6) |
| float jobs that leave their piece whole, every stage | 54.5 (43.9) | 43.1 (36.8) |
| float jobs, every stage | 973.6 (826.2) | 933.3 (818.9) |

- The exact merge now costs what the float merge does (0.98 of it); the exact Voronoi stage 1.47 times the float one
  (1.63 before). The merge decides on the hull's triangulation and makes faces only for the pairs it takes.
- The exact clip's cost was its face walk's mispredicted branches and the bisector's 64-bit gcd, not copying vertices.
- MSVC x64's rounding: 20 to 12 ns a coordinate to float, 24 to 10 to the grid (branchless conversions there only).
- Jobs that leave their piece whole: the merged-whole ones skip their physics hull; every job's site draws are cheaper.

## 2026-11-27 the low-end machine: potato-pc

The owner's old PC is the low-end benchmark machine, near the floor in docs/goals.md: an i5-4670 (Haswell, 4 cores,
4 threads, 3.4 GHz, AVX2, no AVX-512), 8 GB, a GTX 780 Ti (Kepler, driver 456.71, D3D feature level 11_0, Vulkan) beside
an Intel HD 4600, Windows 10 20H2, power plan High performance, idle when measured. Its binaries are cross-built on the
Spark (clang-cl 18 and lld-link, MSVC CRT 14.44 and SDK 10.0.26100 from xwin, static CRT; `tools/remote.py`) at
9886aa6. Every hash and stress solver hash of the ladder equals `bench/hashes.json` at 1, 2 and 4 workers, and
`lpf_test` passes (50 s, against 23 s on the Spark). Step avg ms, 600 ticks, best of 3 (`bench/timings/potato-pc.json`); the
Spark's gcc 13 build of the same commit, run alongside other agents' work (load about 3 of 20 cores); the laptop's
MSVC baseline from 8e3a349, an older commit (town and barrage break more since):

| rung | potato 1 / 2 / 4 | Spark 1 / 2 | laptop 1 / 8 |
|---|---|---|---|
| walls | 0.72 / 0.55 / 0.50 | 0.38 / 0.38 | 0.70 / 0.47 |
| town | 3.92 / 2.78 / 2.38 | 2.07 / 2.04 | 3.42 / 2.03 |
| pile | 2.23 / 1.45 / 1.01 | 1.23 / 1.12 | 2.06 / 0.87 |
| tower | 3.72 / 2.44 / 1.82 | 1.96 / 1.59 | 3.02 / 1.39 |
| keep | 6.77 / 5.36 / 4.75 | 3.55 / 3.26 | 6.39 / 4.61 |
| barrage | 10.74 / 7.34 / 5.93 | 5.67 / 4.14 | 8.41 / 4.41 |
| siege | 19.25 / 14.02 / 11.65 | 10.65 / 7.78 | 17.13 / 9.37 |

- At one worker the old i5 is within about 10% of the laptop's i7-10870H where the work is the same (walls, pile,
  keep), and about half the Spark's speed. Four workers give 1.4 to 2.2 times one (siege 1.65, barrage 1.81).
- The heaviest rung fits a 60 Hz frame on average at 4 workers (siege 11.7 ms), but its p95 is 20.7 ms and its max
  34.7 ms: on the floor machine, sustained siege-level destruction is where the frame budget goes.
- The sandbox renders on the 780 Ti (`remote.py shot`, a scheduled task in the logged-on session): the town at
  1600x900, 14k triangles, 2.6 ms a frame.

## 2026-11-27 Spark baseline

Development moved to the Spark (`spark-d683`: NVIDIA GB10, 10 Cortex-X925 + 10 Cortex-A725, ARM64, Ubuntu 24.04), and
the ladder's baseline split in two: `bench/hashes.json` (hashes and counts, one set for every machine; its counts
refreshed at HEAD, some older than the hash's last changes) and `bench/timings/<machine>.json` (the laptop's old MSVC
numbers became `laptop`). The Spark's: gcc 13.3 `gcc-release` at 3f0a1ee, `tools/bench.py --workers 1,2,8 --repeat 3
--update`, the machine quiet (load about 1.5 of 20 cores before, no inference running). Every hash and solver hash
equals `bench/hashes.json`, and the clang-release and gcc-portable (`LPF_INT128_PORTABLE`) builds give the same.
Step avg ms, 600 ticks, best of 3:

| rung | Spark 1 / 2 / 8 | Spark 8: p95 / max | laptop 1 / 8 (8e3a349) |
|---|---|---|---|
| walls | 0.38 / 0.37 / 0.35 | 0.76 / 2.07 | 0.69 / 0.47 |
| town | 2.08 / 1.66 / 1.70 | 3.69 / 5.23 | 3.42 / 2.03 |
| pile | 1.23 / 0.91 / 0.81 | 1.25 / 3.06 | 2.06 / 0.87 |
| tower | 1.99 / 1.57 / 1.18 | 2.83 / 6.45 | 3.02 / 1.39 |
| keep | 3.41 / 2.87 / 2.99 | 4.84 / 9.25 | 6.39 / 4.61 |
| barrage | 5.20 / 4.28 / 3.69 | 6.07 / 8.75 | 8.41 / 4.41 |
| siege | 10.61 / 7.70 / 6.25 | 10.92 / 19.14 | 17.13 / 9.37 |

- One Spark worker is 1.5 to 1.9 times the laptop's i7-10870H on the heavy rungs; at 8 workers the gap narrows to
  1.2 to 1.5 (the laptop scaled further from one worker).
- Beyond 2 workers only the heavy rungs gain (siege 7.70 to 6.25, tower, barrage); the small ones (lumber, ruins, yard,
  track, mech, all under 0.15 ms) get slower at 8, the pool's cost on steps with almost no work.
- Sanitizers now run here: `gcc-asan` and `clang-asan` (ASan + UBSan, undefined behaviour fatal) pass every test
  after three guards against NULL into `memmove`/`memcpy`/`memset` for empty arrays (hashes unchanged). gcc's
  use-after-return fake stacks are off: they spin forever on ARM64 in the hash's parallel rehash.

## 2026-11-27 milestone 11a: the masonry fix (band zones)

The masonry pattern now breaks a brick wall in two noisy ovals on its course grid (loose bricks inside, bonded bands
of three to six bricks cracked around them, nothing cut beyond), and a plan over the 128-cell limit leaves whole
courses to be refractured at once instead of losing cells (docs/research/m11a-exact-fracture.md, "The masonry fix").
Hashes change on purpose: walls, town, barrage, yard and track (every rung with brick walls); keep, siege, pile,
lumber, tower, ruins and mech are unchanged. Spark, gcc 13.3 `gcc-release`, before 3f0a1ee and after interleaved
(`build/masonry/ab.py`: each rung before then after, best of 3), 600 ticks. Step avg ms, before / after:

| rung | 1 worker | 2 workers | 8 workers | max pieces | p95 at 8 |
|---|---|---|---|---|---|
| walls | 0.39 / 0.47 (+20%) | 0.41 / 0.43 (+6%) | 0.36 / 0.39 (+8%) | 1229 / 1492 | 0.77 / 0.83 |
| keep | 3.57 / 3.54 | 2.81 / 3.22 (noise: same hash) | 2.89 / 2.98 | 4188 / 4188 | 4.86 / 4.99 |
| barrage | 5.62 / 7.02 (+25%) | 3.97 / 5.26 (+32%) | 3.79 / 4.35 (+15%) | 15912 / 16569 | 6.26 / 6.79 |
| siege | 9.49 / 9.43 | 7.70 / 7.70 | 6.22 / 6.09 | 8177 / 8177 | 10.99 / 10.95 |
| town | 1.99 / 1.96 | 1.95 / 1.55 | 1.67 / 1.63 | 8054 / 8453 | 3.81 / 3.75 |

- Walls: the walls really break now. Before, the over-limit job lost 23% of the wall's volume and left long course
  slabs that slid out (by tick 139 of walls_demo the wall's structure was one piece of 2.52 of 7.68 m^3); after, 237
  jobs (127 masonry, 16 cells left for refracturing), masonry's worst tiling error 7.3e-09 (was 0.229), no volume to
  any rule but ejecta and slivers.
- Barrage: the cost is the stress check. Its town's brick walls now stand as bonded bands instead of a few plates, so
  more structures re-solve (stress avg 1.08 to 1.65 ms at 1 worker, solves 1640 to 3369, 3.7 steps each instead of
  1.8). Fracture itself costs about what it did (cells 169 to 177 ms over the run).
- The first cut had bands of two to four bricks: walls +34% / +68% / +31% and barrage +27% / +22% / +17% at 1 / 2 / 8
  workers (max pieces 1547 and 17202). Three to six bricks halved walls' extra cost; barrage's is the stress check's
  either way. With no band cracks at all, barrage's town was slower still (7.02 ms, 17298 pieces: the zones' rows came
  loose as long pieces instead), so the cracks stay.
- `bench/hashes.json` and `bench/timings/spark-d683.json`: `tools/bench.py --workers 1,2,8 --repeat 3 --accept-hashes
  --update`. 1/4/8 workers agree (`check-determinism.py --scene walls --script scripts/walls_demo.txt`), and
  `check-fractures.py` on walls, keep, town, barrage and siege matches at 1 and 8 workers.
- The floor machine (potato-pc, i5-4670, cross clang-cl; `tools/remote.py bench potato-pc -c 56a4b01 --workers 1,2,4
  --repeat 3 --update`, the machine idle), against its timings at 9886aa6 (before the fix). Step avg ms, before / after:

  | rung | 1 worker | 2 workers | 4 workers | p95 at 4 |
  |---|---|---|---|---|
  | walls | 0.72 / 0.85 (+19%) | 0.55 / 0.65 (+17%) | 0.50 / 0.58 (+18%) | 1.13 / 1.19 |
  | keep | 6.77 / 6.78 | 5.36 / 5.38 | 4.75 / 4.77 | 8.71 / 8.68 |
  | barrage | 10.74 / 13.04 (+21%) | 7.34 / 8.70 (+19%) | 5.93 / 6.67 (+12%) | 9.87 / 10.47 |
  | siege | 19.25 / 19.37 | 14.02 / 14.14 | 11.65 / 11.67 | 20.70 / 20.74 |
  | town | 3.92 / 3.70 (-6%) | 2.78 / 2.62 (-6%) | 2.38 / 2.27 (-5%) | 5.24 / 5.16 |

  Every hash equals `bench/hashes.json` (Windows x64 agrees with the Spark). Barrage at 4 workers still fits a 60 Hz
  frame (p95 10.5 ms); siege remains the floor machine's limit, unchanged by this fix.

## 2026-11-27 milestone 11a C5b2: the exact fracture job

Every piece with an exact form (all of them, in the scenes) now breaks by exact clips: the exact Voronoi stage for
impact and grain, exact masonry, radial, snap and chips, C3's exact merge. The record and the tables are in
`docs/research/m11a-exact-fracture.md` ("C5: exact fracture in the engine"); in short, Spark, gcc 13, against c897ee8
(floats) and the commit before (C5b1 and its fixes):

- Recorded jobs replayed alone (job CPU, ms a rung, float / C5b1 / C5b2): walls 8.3 / 13.3 / 14.7, keep 69.5 / 75.8 /
  67.9, barrage 113.8 / 128.8 / 179.3, siege 209.2 / 204.2 / 202.8, town 33.1 / 30.5 / 47.7. Stone costs what it did
  (the exact merge is cheaper); the town's jobs cost a third to a half more each (36 to 48 us on barrage, 37 to 52 on
  town): pattern +50%, merge +40 to +70%, hulls +30%.
- Step avg ms, medians of seven runs at fragment scales within 3e-5 of 1 (a rung's step time swings by a tenth with a
  micrometre: contacts awake), float / C5b1 / C5b2: at 1 worker walls 0.51 / 0.53 / 0.56, keep 3.57 / 3.67 / 3.55,
  barrage 6.74 / 6.28 / 6.24, siege 9.39 / 9.23 / 9.55, town 2.00 / 1.91 / 2.09; at 8 workers 0.48 / 0.49 / 0.50,
  2.98 / 3.03 / 2.99, 4.34 / 4.34 / 4.48, 6.18 / 6.04 / 6.13, 1.69 / 1.65 / 1.79.
- `tools/check-fractures.py`: exactness violations 30466, 89175, 79621 and 27862 (keep, barrage, siege, town) to 0.
- `bench/hashes.json` and `bench/timings/spark-d683.json`: `tools/bench.py --repeat 3 --accept-hashes --strict-solver
  --update`; every rung's hash changes (the cells are other cells). The recorded town reads +19% at 1 worker: that run
  keeps 42% more contacts awake (2876 against 2021), one sample of a range of 1.97 to 2.37 ms.

## 2026-11-28 milestone 11a C5c: site draws that give up

A loop of the site generator that places no site in its first 64 draws gives up (`LP_SITE_FIRST_DRAWS`; the rule and
the four that were measured are in `docs/research/m11a-exact-fracture.md`, "C5c"). Spark, clang 18, against the
commit before (15f9ba8):

- Recorded jobs replayed alone, the same jobs with the rule and without (job CPU, ms a rung, best of 5): walls 10.2 to
  9.9, keep 62.0 to 60.4, barrage 154.7 to 147.9, siege 184.3 to 177.9, town 53.5 to 52.0: 3 to 4% less. Draws: a
  tenth fewer (the keep's C5b2 jobs, 145,413 to 132,768). Jobs that split and now leave their piece whole: 1 of 262, 10 of 641, 126 of
  3604, 76 of 2467, 25 of 1155.
- Step avg ms at 1 worker, medians of seven runs at fragment scales within 3e-5 of 1, before / after: walls 0.46 /
  0.46, keep 2.65 / 2.60, barrage 5.00 / 4.90, siege 8.46 / 7.77, town 1.69 / 1.52, tower 0.89 / 1.17. The tower's is
  not the rule: its step time follows whether the tower comes down within the run (2,200 to 5,000 contacts awake; the
  ranges are 0.82..1.31 and 0.88..1.75).
- `bench/hashes.json` and `bench/timings/spark-d683.json` updated: walls, town, pile, lumber, tower, keep, barrage and
  siege change (they have Voronoi or grain jobs); ruins, yard, track and mech do not.

## 2026-11-28 milestone 11a C5d: fracture under load

A step's first `fullFractureJobsPerStep` jobs (16) fracture in full; past them a blast leaves whole the pieces it
would throw nothing out of (options 1 and 2 of the early outs; the rules, the counts per rung and the tables are in
`docs/research/m11a-exact-fracture.md`, "C5d"). Spark, clang 18, step ms, medians of seven runs at fragment scales
within 3e-5 of 1, never under load (the commit before) / the default / always under load:

- 1 worker, avg: walls 0.48 / 0.50 / 0.45, keep 2.80 / 2.97 / 1.91, barrage 5.00 / 5.54 / 4.99, siege 8.89 / 7.47 /
  5.46, town 1.51 / 1.50 / 1.37, tower 1.17 / 0.90 / 0.70, pile 1.28 / 1.13 / 1.06.
- 1 worker, worst tick: walls 5.6 / 5.7 / 3.1, keep 14.8 / 15.8 / 9.6, barrage 13.1 / 12.2 / 11.2, siege 28.5 / 19.4 /
  17.3, town 7.8 / 6.2 / 4.7, tower 7.8 / 5.7 / 5.2, pile 8.5 / 4.8 / 4.2.
- 2 workers, avg (worst tick): keep 2.53 / 2.45 / 1.84 (11.2 / 10.2 / 7.3), barrage 4.39 / 4.41 / 4.05 (10.1 / 9.6 /
  8.5), siege 6.64 / 5.65 / 4.29 (21.4 / 14.2 / 13.0), town 1.51 / 1.50 / 1.34 (7.1 / 5.7 / 5.2).
- 8 workers, avg (worst tick): keep 2.20 / 2.20 / 1.79 (8.5 / 8.1 / 6.6), barrage 3.70 / 3.71 / 3.40 (8.6 / 8.6 / 7.8),
  siege 5.24 / 4.51 / 3.55 (16.4 / 11.5 / 9.9), town 1.34 / 1.35 / 1.20 (5.1 / 4.8 / 4.7).
- N = 8 and N = 4 at 1 worker, avg (worst tick): keep 2.32 (11.4) and 2.23 (9.2), siege 6.72 (19.2) and 6.13 (19.3),
  barrage 5.35 (11.4) and 5.11 (11.0), town 1.45 (5.0) and 1.44 (4.8).
- The default helps where a step holds more than one blast's worth of jobs (siege, pile, tower) and not where a blast
  makes fewer than 16 (the keep). The barrage's +11% at the default is inside its spread (4.63..6.07 never, 5.15..5.65
  at 16): its jobs are masonry and wood, which the rules barely touch (182 pieces left whole in 600 ticks).
- `bench/hashes.json` and `bench/timings/spark-d683.json` updated: walls, town, pile, tower, yard, keep, barrage and
  siege change; lumber, ruins, track and mech do not.

## 2026-11-28 milestone 11a C5: the speed pass (no hash changes)

Five changes to the exact fracture job that give the answers it gave (`docs/research/m11a-exact-fracture.md`, "The
speed pass"): refused merge pairs remembered, the hull's points sorted once per cell, the pre-reject bound on cached
face areas, rounding from the ratios a polyhedron keeps, and a double filter in front of the exact side test. All 24
hashes of the ladder are identical (`tools/bench.py --strict-solver`), and every recorded job replays to its digest.

- Recorded jobs replayed alone (Spark, gcc 13, job CPU ms a rung, best of 3 rounds of `--repeat 5`), c897ee8 on its
  own recording / C5d / now: walls 7.5 / 14.2 / 12.5, keep 67.3 / 52.0 / 40.2, barrage 102.3 / 126.6 / 113.2, siege
  193.3 / 122.4 / 96.6, town 29.7 / 27.5 / 24.6. Never under load (`--full-jobs 48`), C5d / now: walls 10.2 / 9.0,
  keep 65.7 / 51.4, barrage 125.3 / 108.5, siege 175.6 / 136.7, town 30.9 / 27.5. By stage on the barrage, c897ee8 /
  C5d / now: pattern 23.0 / 35.4 / 32.1, merge 52.6 / 57.5 / 47.9, hulls 21.6 / 26.6 / 26.7 (quickhull: C6's).
- Walls reads +67% at scale 1 because that run makes 342 jobs against 237; over seven fragment scales the job count
  is 237 to 303 on c897ee8 and 233 to 342 now (medians 264 and 278), and a job costs 31 us never under load against
  32.
- Step ms, medians of seven runs at fragment scales within 3e-5 of 1, c897ee8 / C5d / now, avg (worst tick):
  - 1 worker: walls 0.51 / 0.57 / 0.56 (3.3 / 6.5 / 5.4), keep 3.63 / 3.36 / 3.34 (17.4 / 16.3 / 14.6), barrage 6.85 /
    6.71 / 6.65 (15.4 / 14.0 / 13.9), siege 10.67 / 8.53 / 7.65 (35.0 / 21.6 / 19.7), town 2.15 / 1.90 / 1.90 (9.1 /
    7.0 / 6.4).
  - 2 workers: walls 0.49 / 0.55 / 0.57 (3.2 / 4.6 / 4.9), keep 3.23 / 3.07 / 3.15 (12.3 / 11.8 / 11.2), barrage 5.20 /
    5.62 / 5.17 (11.1 / 11.5 / 10.6), siege 8.02 / 6.55 / 6.53 (27.0 / 16.7 / 16.1), town 1.98 / 1.85 / 1.73 (7.1 /
    6.4 / 6.0).
  - 8 workers: walls 0.46 / 0.52 / 0.52 (3.2 / 5.0 / 4.1), keep 2.96 / 2.94 / 2.92 (10.5 / 9.6 / 8.9), barrage 4.13 /
    4.12 / 4.05 (9.4 / 9.5 / 9.0), siege 6.23 / 5.29 / 5.20 (20.5 / 12.7 / 12.3), town 1.74 / 1.68 / 1.65 (6.2 / 6.3 /
    5.9).
- `lpPlanImpacts` (C5d's plan of a step's full jobs), timed inside the step at 1 worker: 14.6 us a step on the keep
  (8.7 ms over 600 steps and 1426 impacts, half a percent of its 2.9 ms step), 3 us on walls, 14 on the town, 42 to 51
  on the barrage, 78 on the siege. The keep's 2.97 against 2.80 ms at C5d was its spread, not the plan.
- potato-pc (i5-4670, cross clang-cl, this commit's code, best of 3 runs at scale 1), step ms avg / p95 / worst tick,
  never under load (`--full-jobs 48`) and at the default of 16; its hashes are the Spark's at both settings:

  | rung | 1 worker, never | 1 worker, 16 | 4 workers, never | 4 workers, 16 |
  |---|---|---|---|---|
  | walls | 1.00 / 2.18 / 5.8 | 1.16 / 2.38 / 8.2 | 0.68 / 1.65 / 5.2 | 0.77 / 1.79 / 5.6 |
  | keep | 6.61 / 11.83 / 25.7 | 6.33 / 11.28 / 24.5 | 4.81 / 8.91 / 15.9 | 4.60 / 8.45 / 14.8 |
  | barrage | 12.66 / 17.91 / 26.2 | 12.68 / 18.39 / 23.1 | 6.39 / 9.91 / 14.3 | 6.68 / 10.79 / 13.0 |
  | siege | 18.47 / 31.80 / 51.3 | 15.57 / 25.47 / 36.8 | 11.12 / 19.47 / 30.2 | 9.51 / 15.79 / 22.8 |
  | town | 3.55 / 7.07 / 14.7 | 3.48 / 7.08 / 10.9 | 2.25 / 4.62 / 7.7 | 2.19 / 4.57 / 7.1 |

  On the floor machine the default takes 28% off the siege's worst tick at one worker and 25% at four (16% and 14%
  off its average), a quarter off the town's worst tick at one worker, and nothing off the keep's (a blast there makes
  fewer than 16 jobs). Walls at 16 is another run than walls never under load (342 jobs against 290; see above). Only
  the siege's worst ticks pass a 60 Hz frame at four workers.

## 2026-11-28 milestone 11a C5: the merge's bound on a piece's edges

The keeper merge refuses a piece of more than 128 edges (`LP_MERGE_MAX_EDGES`; the growth by generation that asked for
it, and the stone that was lost without it, are in `docs/research/m11a-exact-fracture.md`, "The merge's bound"). It
refuses 1 merge on the keep, 16 on the barrage and 25 on lumber in 600 ticks, and none on the other rungs.

- Step ms at 1 worker, medians of seven runs at fragment scales within 3e-5 of 1, no bound / 128 / 96 edges, avg
  (worst tick): keep 3.33 / 3.32 / 3.31 (14.5 / 14.4 / 14.2), barrage 6.70 / 6.53 / 6.67 (13.9 / 13.2 / 13.9), siege
  8.48 / 8.51 / 8.40 (21.3 / 21.2 / 21.7), town 1.92 / 1.88 / 1.87 (6.5 / 6.5 / 6.6). Neither bound moves a rung by
  2%, so 128 (the hull's own limit, the fewest merges refused) was taken; 96 would have needed 5%.
- `lpf_bench --growth stone:6,3,3` (200 lineages, ten generations): the job's mean time per generation is what it was
  (0.37 to 0.47 ms for the first five, falling with the piece's size); the largest cell 84 vertices where it reached
  122.
- Lumber's step reads +28% in the recorded ladder (0.07 to 0.09 ms): it has 253 pieces at its peak where it had 215
  (the tree's crown and the logs stay in more pieces), on a rung whose whole step is a tenth of a millisecond.
- `bench/hashes.json` and `bench/timings/spark-d683.json` updated: lumber, keep and barrage change, state and solver;
  the other nine rungs do not.

## 2026-11-28 milestone 11a C5 closed: the whole against where it started

Head 9e3f0b0 against c897ee8 (floats throughout, where C5 started) and 4e52fbe (C0, where 11a started; not the same
simulation, the masonry fix lies between). The tables, the replayed stages and the reading are in
`docs/research/m11a-exact-fracture.md`, "C5 closed".

- Spark, step ms at 1 worker, medians of seven fragment scales, C0 / base / head, avg (worst tick): walls 0.38 / 0.51 /
  0.57 (2.5 / 3.2 / 5.4), keep 3.58 / 3.59 / 3.31 (17.4 / 17.7 / 14.5), barrage 5.81 / 6.89 / 6.54 (15.3 / 15.4 /
  13.4), siege 11.01 / 10.10 / 7.64 (37.3 / 33.8 / 19.3), town 1.78 / 2.06 / 1.81 (7.7 / 8.4 / 6.4). At 8 workers:
  walls 0.34 / 0.46 / 0.50 (2.6 / 3.2 / 3.7), keep 3.02 / 2.91 / 2.85 (10.8 / 10.0 / 9.2), barrage 3.98 / 4.24 / 3.98
  (10.2 / 10.2 / 10.1), siege 6.20 / 6.27 / 5.15 (20.6 / 20.0 / 12.8), town 1.46 / 1.69 / 1.57 (5.9 / 6.6 / 5.5).
- Replayed job CPU ms, base / head: walls 7.4 / 12.2 (237 / 342 jobs), keep 65.0 / 42.9, barrage 100.2 / 106.2, siege
  194.3 / 99.0, town 29.7 / 24.7.
- Every rung but walls is at or below base. Walls is +12% on average and its worst tick 5.4 ms against 3.2 at one
  worker: physics after a blast and one step that fractures 14 to 18 pieces against 10, not dearer jobs.
- potato-pc (`bench/timings/potato-pc.json` updated at 9e3f0b0, workers 1, 2 and 4, best of 3; all 36 hashes equal the
  Spark's), step ms avg (worst tick) at 4 workers, base's tree / head: walls 0.58 / 0.75 (4.9 / 5.5), keep 4.77 / 4.67
  (16.9 / 14.7), barrage 6.67 / 6.16 (13.1 / 14.9), siege 11.67 / 9.47 (35.0 / 22.6), town 2.27 / 2.16 (8.2 / 7.1). At
  one worker the siege's worst tick is 36.9 ms against 58.2 and walls' 8.3 against 3.9.

## 2026-11-28 milestone 11a C6a: a hull from the piece's own faces (no hash changes, not yet in the step)

`lpShape_CreateHullWelded` (`src/whull.h`), measured beside the engine's quickhull on every cell that needs a hull
(256,120 on the twelve rungs, the house, the scripted tower and seven `--growth` cases; a scratch probe on the
fracture hook, ten at once, so the ratios are the finding). The whole is in `docs/research/m11a-exact-fracture.md`,
"C6a".

- A hull's build, us a cell, quickhull / from the faces: walls 1.85 / 0.69, keep 2.73 / 0.90, barrage 2.23 / 0.84,
  siege 2.85 / 0.93, town 1.46 / 0.56, lumber 5.15 / 2.15, tower 3.17 / 1.08, pile 2.00 / 0.71; stone broken ten
  generations deep 3.5 / 1.2. A third, as the design said, with the weld's plane rule in.
- The hulls are quickhull's size: edges a cell on siege 24.7 against 24.4, barrage 17.0 against 16.9, lumber 31.2
  against 29.7. So collision should cost what it does (C6b's ladder will say).
- The reduced step (never taken on these runs): 0.3 to 2.1 ms for a cell of 104 to 124 vertices.
- `--check-fractures` builds each cell's hull again for its census: siege's checks take 245 ms for 674 jobs against
  229 (one worker, three runs each).
- The step itself is untouched: all 24 hashes of `tools/bench.py --strict-solver` are the same.

## 2026-11-28 milestone 11a: Box3D's hull mass sums in double (every hash changes; no cost)

`b3UpdateHullBulkProperties` sums in double so that no needle's hull is refused for a negative float volume
(`extern/box3d/PATCHES.md`; "C6a", "The limit that is left" in `docs/research/m11a-exact-fracture.md`). Every
hull's mass moves in its last bits, so all 24 hashes change, state and solver.

- The hull stage of the recorded jobs, replayed alone (CPU ms, best of 3; before / after): walls 3.0 / 3.0, keep 8.2
  / 8.2, barrage 24.1 / 24.2, siege 19.6 / 19.9, town 6.0 / 6.2; whole jobs 12.2 / 12.3, 40.7 / 40.8, 101.6 / 101.3,
  95.4 / 96.5, 24.5 / 24.9. Noise. Every job replays to its recorded digest (cells are unchanged).
- The ladder's rows in `bench/timings/spark-d683.json` are new runs of chaotic rungs, not a cost. The one that
  moved far is the tower rung (1.89 ms a step against 0.96, 2864 pieces at its peak against 1180, 435 fractures
  against 170): at a shot every 12 ticks the tower mostly stood before and comes down now, in all seven fragment
  scales alike, since they share the run up to the first fracture. With the shots every 9 to 16 ticks instead, the
  build before peaks at 933 to 2794 pieces (mean 1965) and this one at 1364 to 3017 (mean 2187), each lowest at a
  different period: the same spread. C6b's A/B has this commit as its own column.

## 2026-11-28 milestone 11a C6b: the engine's hulls from the pieces' own faces (every hash changes)

`lpShape_CreateHull` (`src/whull.h`) replaces quickhull for every exact shape, fracture cells and authored parts
(`docs/research/m11a-exact-fracture.md`, "C6b"). All 24 hashes change: a hull's vertex, face and edge order, which
vertices of a cluster stand, and its planes.

- The recorded jobs of C5's close replayed alone (CPU ms, best of 3; C6a / the double sums / C6b), the hull stage:
  walls 3.0 / 3.0 / 1.2, keep 8.0 / 8.2 / 3.1, barrage 24.5 / 24.4 / 9.8, siege 19.7 / 19.9 / 7.5, town 5.9 / 6.0 /
  2.5; whole jobs 12.1 / 12.1 / 10.2, 39.7 / 40.7 / 35.0, 103.9 / 102.2 / 87.4, 96.2 / 96.5 / 83.6, 24.2 / 24.2 /
  20.5. The stage at 40%, the jobs a seventh less.
- The ladder on the Spark, medians of seven fragment scales, step average ms (worst tick), the double sums / C6b.
  One worker: walls 0.52 / 0.52 (5.6 / 4.9), keep 3.41 / 3.27 (14.4 / 13.7), barrage 6.56 / 6.53 (13.9 / 13.1),
  siege 7.82 / 8.50 (19.8 / 22.3; C6a 8.47 and 21.3), town 1.97 / 1.90 (6.8 / 6.4), tower 1.76 / 1.69 (8.0 / 7.0),
  pile 1.26 / 1.24 (5.6 / 5.4), lumber 0.11 / 0.10 (2.0 / 1.6). Eight workers: walls 0.48 / 0.49 (3.4 / 3.9), keep
  3.02 / 2.90 (9.3 / 8.8), barrage 4.22 / 4.14 (9.6 / 9.4), siege 5.32 / 5.24 (12.6 / 13.0), town 1.68 / 1.61 (6.1 /
  6.1), tower 1.10 / 1.09 (6.0 / 5.4), pile 0.84 / 0.85 (3.1 / 3.8), lumber 0.16 / 0.14 (2.3 / 1.6). Two workers in
  the research note. Nothing moved beyond the rungs' own spread: the hulls are quickhull's size, so collision costs
  what it did, and the hull stage's saving is a few hundredths of a millisecond a step.
- Walls' worst tick at one worker is still over 4.5 ms (4.9, the seven scales 4.8 to 5.6; base c897ee8 had 3.2).
  Looked into after the commit: it is where one shot lands, not what a job costs. In all seven scales it is tick 90,
  the 250 kJ blast of every fourth shot arriving where six untouched 1.6 m^3 blocks of the stone wall meet (in base's
  run, and on an untouched scene in both builds, that shot stops at the brick wall in front; by tick 90 of this run
  the bricks there are gone). Six jobs of 19 or 20 sites, 99 cells: 2.8 ms of jobs on one worker (pattern 0.6, the
  keeper merge 1.9 with 6 to 147 pairs tried a job, hulls 0.2), physics 1.1, stress 0.3 to 1.0. The same blast put
  on the untouched wall in both builds (same six blocks, same sites, 99 cells): base 5.55 ms a step (jobs 3.99: the
  merge 2.97), C6b 4.37 (jobs 2.73: the merge 1.85). Base's seven runs never have more than four untouched blocks in
  a step, and then with few sites. A stone block with 19 sites or more costs 0.38 ms in base's runs (40 jobs) and
  0.44 here (49 jobs, more pairs tried on average: other blocks, other hits). Nothing to fix in C6; what the step
  costs is the keeper merge on large blocks (the corner cuts that are with the owner would cut it).
- No hull reduced or refused anywhere: the four checked rungs at 1 and 8 workers (24,781 cells), `--growth` on five
  materials (225,763 cells), S5's 108 perturbed towers.
- potato-pc at 98c20f4 (workers 1, 2, 4, best of 3; all 36 hashes equal the Spark's; `bench/timings/potato-pc.json`),
  step average ms (worst tick), against its ladder at C5's close (9e3f0b0), which was taken before the machine's
  update to Windows 10 22H2 and so is a rough before. One worker: walls 1.16 -> 0.97 (8.3 -> 8.0), keep 6.34 -> 6.18
  (24.5 -> 23.4), barrage 12.40 -> 12.54 (24.4 -> 24.9), siege 15.55 -> 16.10 (36.9 -> 38.8), town 3.47 -> 3.31
  (10.8 -> 10.8), pile 2.25 -> 2.38 (9.5 -> 9.8), lumber 0.17 -> 0.18 (2.7 -> 1.9). Four workers: walls 0.75 -> 0.63
  (5.5 -> 4.4), keep 4.67 -> 4.46 (14.7 -> 14.4), barrage 6.16 -> 6.26 (14.9 -> 14.3), siege 9.47 -> 9.85 (22.6 ->
  23.4), town 2.16 -> 2.06 (7.1 -> 6.4), pile 1.02 -> 1.07 (4.5 -> 4.9), lumber 0.18 -> 0.17 (2.3 -> 1.8). The tower
  rung is another run since the double sums (1180 -> 2358 pieces at its peak): 1.84 -> 3.67 (9.0 -> 14.1) at one
  worker, 1.03 -> 1.81 (5.3 -> 7.0) at four. `lpf_test` passes there at e146965 and at 98c20f4.

## 2026-11-28 milestone 11a C7a: the exact weld test, built and counted (no hash changes)

`lpShape_NearlyOverlapExact` (grown planes both ways on two shapes' exact forms, an exact check on vertices in front
of the clip), the weld census (`lpf_bench --check-welds`) and a job's bonds by exact plane identity. Nothing in the
step asks the exact weld test yet; all 24 hashes are the same and 14,356 recorded jobs replay to their digests.
Details in `docs/research/m11a-exact-fracture.md` ("C7a").

- What the switch (C7b) will cost, measured by the census in `lpTryBond`, one worker on the Spark, best of three,
  ms over a rung's 600 ticks (worst step), float test / exact test: walls 0.31 / 0.49 (0.07 / 0.08), town 0.45 /
  1.25 (0.06 / 0.13), lumber 0.17 / 0.60 (0.04 / 0.13), tower 1.70 / 2.53 (0.11 / 0.16), keep 2.47 / 3.09 (0.27 /
  0.32), barrage 2.21 / 5.26 (0.13 / 0.39), siege 6.47 / 8.47 (0.31 / 0.37). The largest gain in a worst step is
  0.26 ms (barrage). Of the exact test's time the check on vertices is 60% and the clips 40%; the check decides 80%
  of the directions asked.
- Against the design's estimates on barrage: exact clips both ways with nothing in front 14.6 ms (1.08 in the worst
  step), with a float filter 7.7 (0.52); built, with the exact check, 5.26 (0.39).
- When objects are made (ten scenes): 0.25 ms by the float test, 1.07 by the exact one, once.
- The bonds stage of the recorded jobs with exact identity: barrage 3.0 ms before and after, town 1.0, walls 0.5.

## 2026-11-28 milestone 11a C7b: welds between exact pieces by the exact test (eight hashes change)

`lpTryBond` asks `lpShape_NearlyOverlapExact` of two exact pieces (grown planes both ways, 3 cm), the validator
the same at 3.5 cm; a pair with a float piece keeps the float test with its GJK. Hashes change on walls, town,
lumber, tower, ruins, keep, barrage and siege (state and solver: welds the two tests take differently, 60 and 56
of 9,405 on the runs as they are now, all beyond 3 cm); pile, yard, track and mech keep theirs. Details in
`docs/research/m11a-exact-fracture.md` ("C7b").

- In `lpTryBond`, one worker on the Spark, ms over 600 ticks (worst step), exact test / the float test on the same
  pairs: walls 0.50 / 0.32, town 1.33 / 0.49, lumber 0.63 / 0.19, tower 2.61 / 1.76, keep 3.09 / 2.46 (0.34 /
  0.27), barrage 5.30 / 2.30 (0.39 / 0.13), siege 8.28 / 6.32 (0.38 / 0.31).
- The ladder, medians of seven fragment scales, step avg (worst tick) ms, C7a / C7b. One worker: walls 0.54 / 0.53
  (5.0 / 5.0), keep 3.10 / 3.18 (12.8 / 13.6), barrage 6.73 / 6.64 (13.7 / 13.1), siege 8.77 / 8.64 (22.4 / 21.5),
  town 1.96 / 1.92 (6.6 / 7.2), tower 1.73 / 1.73 (7.3 / 8.0), pile 1.26 / 1.26 (5.5 / 5.7), lumber 0.09 / 0.09.
  Two workers: 0.52 / 0.52 (3.8 / 3.7), 3.04 / 3.04 (10.2 / 10.8), 4.97 / 4.95 (10.9 / 10.2), 6.47 / 6.45 (16.1 /
  15.9), 1.73 / 1.73 (6.2 / 6.0), 1.45 / 1.43 (6.1 / 6.2), 1.16 / 1.14 (4.1 / 4.7), 0.11 / 0.11. Eight: 0.48 / 0.48
  (3.6 / 3.4), 2.80 / 2.77 (8.7 / 9.1), 4.09 / 4.08 (9.3 / 9.5), 5.28 / 5.33 (13.4 / 12.5), 1.61 / 1.63 (5.9 / 6.1),
  1.16 / 1.16 (5.6 / 6.0), 0.86 / 0.82 (3.8 / 3.6), 0.13 / 0.14. All inside the seven runs' spread; pile, the same
  simulation in both, moves as much.
- potato-pc at 8dc0465 (workers 1, 2 and 4, best of 3; its 36 hashes equal the Spark's, `lpf_test` passes), against
  its ladder at C6b (98c20f4), step avg ms (worst tick). One worker: walls 0.97 -> 0.96 (8.0 -> 7.9), keep 6.18 ->
  6.18 (23.4 -> 24.8), barrage 12.54 -> 12.50 (24.9 -> 21.6), siege 16.10 -> 15.83 (38.8 -> 36.4), town 3.31 -> 3.32
  (10.8 -> 11.1), tower 3.67 -> 3.71 (14.1 -> 14.1), pile 2.38 -> 2.39 (9.8 -> 10.2), lumber 0.18 -> 0.18. Four
  workers: walls 0.63 -> 0.64, keep 4.46 -> 4.44 (14.4 -> 15.0), barrage 6.26 -> 6.30 (14.3 -> 12.3), siege 9.85 ->
  9.63 (23.4 -> 23.1), town 2.06 -> 2.06 (6.4 -> 6.6), tower 1.81 -> 1.82 (7.0 -> 7.8), pile 1.07 -> 1.09. Nothing
  moves on the floor machine either.

## 2026-11-28 milestone 11a C8c: the anchor by its exact plane (all 24 hashes change, in state only)

A kept cell stays anchored when it has a face on its piece's anchor plane, by integer plane identity; the piece
carries the plane as an `lpIPlane`, hashed in place of the float plane. Every state hash changes for the field's
form; every solver hash and every count in `bench/hashes.json` is the same, and with the exact test deciding while
the float plane was still hashed all 24 hashes were the same (m11a, "C8c"). No cost: the test is an integer compare
per face of a kept cell of an anchored parent (322 parents on the twelve rungs). C8a and C8b before it changed no
hash and no timing (C8b deletes the float fracture path, which nothing ran).

## 2026-11-28 milestone 11a closed: C8d, C8e and the whole against where it started (no hash changes)

C8d measured the float face test between former neighbours and built nothing; C8e is the exit check
(`tools/check-fractures.py --all --strict`: twelve rungs, S5's script and `--growth` on five materials at 1 and 8
workers, 0 violations, every hull from its cell's faces; two minutes on the Spark) and a step of the CI (four rungs,
about 40 s on the Linux x64 clang leg, inside the workflow's 11 to 12 minutes). Neither changes a hash or the step.
Details in `docs/research/m11a-exact-fracture.md` ("C8d", "C8e").

- The Spark, medians of seven fragment scales, step avg (worst tick) ms, the start of C5 (c897ee8) / C7b / the close
  (18acd6f). C7b and the close are the same simulation (the same counts on every rung). One worker: walls 0.49 /
  0.52 / 0.51 (4.3 / 5.0 / 4.9), keep 3.38 / 3.10 / 3.25 (16.4 / 13.2 / 13.7), barrage 6.62 / 6.09 / 5.99 (15.0 /
  11.7 / 12.2), siege 9.52 / 7.83 / 7.90 (33.6 / 19.7 / 20.3), town 2.02 / 1.84 / 1.87 (8.8 / 7.0 / 7.1), tower 1.66
  / 1.65 / 1.69 (10.4 / 7.6 / 7.3), pile 1.19 / 1.23 / 1.23 (6.5 / 5.4 / 5.7), lumber 0.10 / 0.09 / 0.09 (0.9 / 1.5
  / 1.5). Two workers: 0.44 / 0.45 / 0.44 (4.2 / 4.8 / 4.9), 2.84 / 2.69 / 2.66 (12.2 / 10.0 / 9.9), 4.61 / 4.29 /
  4.41 (10.1 / 8.9 / 9.3), 7.09 / 5.98 / 5.93 (23.6 / 14.7 / 14.2), 1.69 / 1.56 / 1.53 (6.2 / 5.6 / 5.2), 1.23 /
  1.24 / 1.23 (8.1 / 5.6 / 5.2), 0.88 / 0.92 / 0.94 (5.3 / 4.4 / 4.5), 0.14 / 0.11 / 0.13 (1.3 / 1.0 / 1.6). Eight:
  0.46 / 0.49 / 0.48 (3.1 / 3.8 / 4.4), 2.92 / 2.83 / 2.83 (10.2 / 9.2 / 8.9), 4.24 / 4.06 / 3.98 (10.1 / 9.6 /
  9.0), 6.07 / 5.22 / 5.24 (19.5 / 12.9 / 12.7), 1.71 / 1.58 / 1.59 (6.2 / 5.8 / 6.0), 1.11 / 1.12 / 1.14 (8.3 / 6.1
  / 5.6), 0.83 / 0.85 / 0.85 (3.0 / 3.8 / 3.4), 0.15 / 0.14 / 0.15 (1.0 / 1.7 / 1.8).
- potato-pc at 18acd6f (workers 1, 2 and 4, best of 3; its 36 hashes equal the Spark's, `lpf_test` passes, and the
  14 recordings made on the Spark replay there to their digests, 14,024 jobs), against its ladder at C7b (8dc0465),
  step avg ms (worst tick). One worker: walls 0.96 -> 0.96 (7.9 -> 8.0), keep 6.18 -> 6.20 (24.8 -> 24.6), barrage
  12.50 -> 12.58 (21.6 -> 21.5), siege 15.83 -> 15.86 (36.4 -> 37.0), town 3.32 -> 3.31 (11.1 -> 11.0), tower 3.71
  -> 3.69 (14.1 -> 14.2), pile 2.39 -> 2.40 (10.2 -> 10.0), lumber 0.18 -> 0.18. Four workers: walls 0.64 -> 0.63,
  keep 4.44 -> 4.47 (15.0 -> 15.3), barrage 6.30 -> 6.38 (12.3 -> 12.6), siege 9.63 -> 9.61 (23.1 -> 22.7), town
  2.06 -> 2.04 (6.6 -> 6.5), tower 1.82 -> 1.82 (7.8 -> 7.8), pile 1.09 -> 1.08. Nothing moves.
- The core: 28,898 lines in 48 files at the start of C5, 31,356 in 53 at the close (`tools/size.py`).

## 2026-11-28 milestone 11a, the review: one bond for a pair of pieces (ten hashes change), and the rest

Two reviewers read 11a at its close; what they found and what was done is in `docs/research/m11a-exact-fracture.md`
("The review"). Two of the fixes change hashes. B1 (the face test measures its 2 mm where the faces meet; seven
hashes) moved no time: at one worker every rung's median over seven fragment scales is inside the seven runs' spread
of the build before it (the largest difference siege's, 8.63 -> 8.90 ms in a spread of 7.7 to 9.1). B2 (a pair of
pieces has one bond, where a pair broken out of a merged piece had up to five identical ones; ten hashes, state and
solver) makes structures weaker by the copies, so some rungs break into more, and that is what its times show. R1 to
R4, the growth check and the simplifications change no hash and nothing a step runs (the simplifications take the
checks, the weld census and dead code out of the core: 31,908 lines to 29,315 by `tools/size.py`).

- B2 on the Spark, the build before it (90d0080) / B2 (e79ea03), interleaved, medians of seven fragment scales, step
  avg (worst tick) ms. One worker: walls 0.55 / 0.54 (5.1 / 5.0), keep 3.23 / 2.95 (13.8 / 13.7), barrage 6.13 /
  6.24 (12.9 / 12.8), siege 7.74 / 7.97 (20.3 / 20.6), town 1.88 / 1.90 (6.5 / 6.5), tower 1.60 / 2.02 (7.5 / 9.2),
  pile 1.24 / 1.32 (6.1 / 5.0), lumber 0.09 / 0.09 (1.5 / 1.4). Two workers: 0.60 / 0.56 (4.1 / 4.2), 3.33 / 3.06
  (12.2 / 11.8), 5.63 / 5.47 (11.0 / 11.4), 6.84 / 7.36 (18.1 / 17.3), 2.04 / 1.98 (6.8 / 6.8), 1.56 / 1.92 (6.8 /
  7.7), 1.41 / 1.42 (5.3 / 4.3), 0.12 / 0.12 (1.7 / 1.5). Eight: 0.51 / 0.45 (3.5 / 3.5), 2.85 / 2.67 (8.8 / 9.5),
  4.01 / 4.30 (8.8 / 9.5), 5.33 / 5.33 (13.4 / 13.2), 1.60 / 1.57 (5.7 / 5.8), 1.12 / 1.25 (6.0 / 6.0), 0.82 / 0.92
  (3.5 / 3.4), 0.15 / 0.14 (1.7 / 1.7). (The two-worker run's level is higher than the closing table's; each pair
  is interleaved, so the differences stand.)
- The tower rung is the one that moves: 1.60 -> 2.02 ms at one worker (+26%), 1.56 -> 1.92 at two, 1.12 -> 1.25 at
  eight, and its worst tick 7.5 -> 9.2 ms at one worker (7.7 at two, 6.0 at eight: no change there). It is the price
  of the fix and not a regression to chase: the tower was the rung with the most copied bonds (609 of its 1,983
  live bonds at tick 600 were in pairs bonded more than once), and without them it is hollowed at its foot and comes
  down in more pieces. Over the seven scales its fractures go from 292-375 to 342-425, its cells from a median 2,426
  to 2,888, its most pieces from 2,170 to 2,587, its jobs past the full count in a step from 203 to 426; the time is
  in the physics of those pieces (1.37 -> 1.68 ms of the step at one worker, the fracture jobs 0.18 -> 0.21). Pile
  is the same in small (most pieces 1,899 -> 2,013, 1.24 -> 1.32 ms). Keep gets faster (3.23 -> 2.95 ms) with the
  same counts: fewer bonds to carry (9,269 -> 9,082 live at tick 600) and fewer pairs for the weld test, the same
  pair no longer tried once per copy (in `lpTryBond` on the twelve rungs, 41,609 pairs tried -> 39,618, 16,561 ->
  14,529 examined by the weld test).
- potato-pc at 6058e3a (workers 1, 2 and 4, best of 3; its 36 hashes equal the Spark's, `lpf_test` passes), against
  its ladder at 11a's close (18acd6f), step avg ms (worst tick). One worker: walls 0.96 -> 1.03 (8.0 -> 8.0), keep
  6.20 -> 5.90 (24.6 -> 23.9), barrage 12.58 -> 13.23 (21.5 -> 24.9), siege 15.86 -> 16.10 (37.0 -> 37.3), town 3.31
  -> 3.69 (11.0 -> 11.6), tower 3.69 -> 3.50 (14.2 -> 15.3), pile 2.40 -> 2.45 (10.0 -> 9.0), lumber 0.18 -> 0.18.
  Four workers: walls 0.63 -> 0.67, keep 4.47 -> 4.28 (15.3 -> 15.2), barrage 6.38 -> 6.80 (12.6 -> 13.7), siege
  9.61 -> 9.85 (22.7 -> 23.5), town 2.04 -> 2.26 (6.5 -> 7.0), tower 1.82 -> 1.71 (7.8 -> 7.8), pile 1.08 -> 1.10
  (4.9 -> 4.0). Its ladder is one run of each rung, the one at fragment scale 1, so it moves as that run's counts
  did and not as the medians: there the tower happens to break into less (372 -> 342 fractures, 2,400 -> 2,312
  pieces at most) and town and walls into more (580 -> 607 and 159 -> 178 fractures), and the Spark's own run at
  that scale goes the same way (tower 1.92 -> 1.89 ms, town 1.73 -> 1.90, walls 0.53 -> 0.55). Barrage's 5% is in
  its physics (6.90 -> 7.23 ms; 5,347 -> 6,059 contacts in that run).

## 2026-11-28 tools: timing runs hold a lock and are pinned to the big cores (no hash changes)

Engine timings never come from a loaded machine. `lpftools.timing_lock` (flock on `build/locks/timing.lock`, the main
tree's even from a worktree) is held exclusive by every timing run and shared by the checks, so the two wait for each
other: `tools/bench.py` when it runs the ladder, `tools/timed.py -- <command>` for anything else timed
(`--replay-fractures --repeat`, a perf A/B), and per host in `tools/remote.py` (a host's ladder exclusive; its test,
run and screenshot shared). A timing run is pinned (`sched_setaffinity`, inherited by `lpf_bench`) to the cores whose
`cpuinfo_max_freq` is within 10% of the fastest: on the Spark the ten Cortex-X925, cpus 5-9 at 3.900 GHz, 15-18 at
3.978 and 19 at 4.004 (2.7% apart, under the 5% that would matter); the ten A725 (2.808 and 2.860 GHz) are left out.
`bench.py` records the setting with the timings (`host.pinned`) and says when a run's differs from the recorded one.

What pinning did, the Spark quiet, 89b6d78 gcc-release, `bench.py --repeat 1 --strict-solver` five times pinned and
five unpinned, interleaved (every run 24 same): over the 24 rung and worker cells, stepAvgMs's coefficient of variation
has a median of 2.0% pinned against 4.7% unpinned, its spread (max - min over median) 4.5% against 12.3%, the worst
15.8% (siege, one worker) against 60% (mech, one worker; the small rungs are the noisiest unpinned: track 40%, yard
27%, lumber 24% at one worker). At eight workers the pinned runs are also faster, pinned over unpinned 0.78 (track) to
0.93 (siege, keep); at one worker the same within the noise (0.79 to 1.10). One worker stays noisy pinned on the two
heaviest rungs, barrage 11% and siege 16%; the cores' 2.7% does not explain that much. A ladder took 25.3-26.8 s pinned,
27.0-28.3 unpinned.

## 2026-11-28 the Spark's timings recorded again, pinned (a break in the series; no hash changes)

`bench/timings/spark-d683.json` again, at 937245c (the engine as at 89b6d78), `tools/bench.py --workers 1,2,8 --repeat
3 --update` pinned to the X925s (its `host.pinned` says 5-9,15-19; the hashes the same, 24 of 24, `bench/hashes.json`
unwritten). **The Spark's timings before this entry and after it are not comparable**: the earlier ones were taken
unpinned, and an A/B across this line measures the pinning. Against the unpinned record (90d0080+), step avg: one
worker the same within the noise (-5% to +3%); eight workers 7-21% faster (walls -11%, town -15, pile -16, lumber
-18, tower -14, ruins -19, yard -21, keep -9, barrage -19, siege -7, track -12, mech -18), as the five-and-five
measurement above found (-7% to -22%); two workers mostly faster (-3% to -34%, walls +17% and yard +6% the
exceptions: two threads may land on two X925 or on an X925 and an A725 unpinned, so that column was the noisiest).

## 2026-11-28 tools: `tools/check.py --full` replaces milestone 11a's hand-made gate (no hash changes)

The gate before a commit was `build/c5/wt_gate.sh` (milestone 11a's, never committed): every stage in a row. Both on
b85df68, the Spark quiet, each twice, the builds warm: the old gate 402 and 401 s; `check.py --full --commit b85df68`
46 and 45 s (61 s the first time, four of its five presets built cold in its worktree). The fast tier: 11-12 s. The
full tier's pool against its wall time (twice each, CPU of every process it started): 8 jobs at once 64.5 and 64.7 s
(878 and 885 s CPU), 10 55.0 and 54.9 s (890, 892), 16 45.6 and 45.5 s (872, 867): the CPU is the same at every
pool, and 870 s over 20 cores is 44 s, so 16 (the default) is the machine's floor.

| the old gate's stage | where it went in `check.py --full` |
|---|---|
| gcc-release build | the five presets' builds, at once |
| `lpf_test` (serial, 35 s) | every test ctest knows (the ten suites, the catalogue), one pool job each, on all five presets |
| `lpf_test --contract` (16 s) | dropped: the same binary's full run has the 119 contract tests |
| `--check-catalogue docs/catalogue.md` | ctest's `catalogue` test, on all five presets |
| `bench.py --repeat 1 --strict-solver` (27 s, 24 same) | the 24 state and solver hashes read from the exit check's own JSON (`bench.py --results --hashes-only --strict-solver`), gcc's and now clang's |
| clang-release, gcc-portable, gcc-asan build and ctest | the same, each test a pool job |
| `check-determinism.py` on walls, keep, lumber (clang) | the same, each its own output directory |
| `check-fractures.py --all --strict`, gcc then clang (127 + 111 s) | 13 rungs and 12 `--growth` cases per compiler, a job each, every growth case as two processes (workers 1 and 8) compared by digest and `checked:` line; output per preset (the old gate's two runs shared `build/fractures/`: the clang run overwrote gcc's) |
| replays of `build/c5/c8/rec` (14 untracked recordings of an older commit) on gcc, clang, portable | the 13 recordings gcc made in the same run, replayed on clang and portable (gcc on its own recording dropped). What went: those recordings also checked today's jobs against an older commit's; a change of behaviour is the hashes' to catch |
| `build/c5/fa` (by hand): `lpf_test`, `--growth stone:6,3,3 --lineages 40 --workers 1,8 --check-fractures` | the `gcc-assert` preset: every test, and the same growth run (it keeps lpf_bench's own comparison of worker counts in one process) |
| (none) | CI's `ladder.sh` rung list against `bench.py`'s |

The same verdicts (everything passed in both) and the same numbers: the 24 hashes; clang's exit check, 13 rungs'
JSON without their times identical to the old gate's, and the 12 growth cases' digests and `checked:` lines at both
worker counts identical to the old gate's one-process runs; gcc's 13 rungs identical to item 1's serial run of the
same engine (89b6d78); the three scripted scenes' final hashes the same (walls 485cbf9dbbbbf72d, keep
e3c37337f86f9f58, lumber 1b0a96aebe9dfc91); replays 19,482 jobs on two builds, 0 differ (the old: 43,032 on three, 0
differ). A failing child: `--fail-stage "test gcc-asan stress"` at b85df68 reported that stage FAILED with its log,
ran the other 190 jobs, said "24 hashes same" and exited 1.
