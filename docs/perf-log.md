# Performance log

What a change cost, before and after. The current numbers are not here: they are `bench/timings/<machine>.json`
(per machine, per rung and worker count), written by `tools/bench.py --update`. Entries up to milestone 11a's review
(2026-09-27 to 2026-11-28) are behind the tag: `git show docs-archive-2026-11:docs/perf-log.md`.

## How timings are taken

- **The ladder** is `tools/bench.py` (its `rungs()` is the one list: each scene at its blast period, 600 ticks at 60
  Hz, headless `lpf_bench`); `--repeat 3` takes the best of three, `--workers` the worker counts (the Spark's file has
  1, 2 and 8; potato-pc's 1, 2 and 4). Step times in ms: avg, p95, max.
- **Never on a loaded machine.** Every timing run holds the timing lock exclusive (`lpftools.timing_lock`, an flock on
  a file in the main tree's build directory) and every check holds it shared, so the two wait for each other:
  `tools/bench.py` for the ladder, `tools/timed.py -- <command>` for anything else timed (a replay, an A/B), and
  `tools/remote.py` per host.
- **Pinned to the fast cores.** A timing run is pinned (`sched_setaffinity`, inherited by `lpf_bench`) to the cores
  whose `cpuinfo_max_freq` is within 10% of the fastest: on the Spark the ten Cortex-X925 (cpus 5-9, 15-19), not the
  A725s. `bench.py` records the setting (`host.pinned`) and warns when a run's differs from the recorded one.
- **A/B on one machine, interleaved,** against the commit before the change, not against the recorded baseline. A change
  that alters the simulation compares medians over seven fragment scales, since one run's counts move by chance.
- **Noise.** Pinned, a rung's step average varies by about 2% run to run (median coefficient of variation over the
  24 rung and worker cells; 4.7% unpinned); one worker on barrage and siege stays noisy (11% and 16% spread).

## The machines

- **`spark-d683`**, the dev box: NVIDIA GB10, 10 Cortex-X925 and 10 Cortex-A725, ARM64, Ubuntu 24.04, gcc 13. Its
  timings were recorded again pinned at 937245c (2026-11-28): the Spark's numbers before that and after it are not
  comparable (unpinned, eight workers ran 7 to 21% slower).
- **`potato-pc`**, the floor machine: i5-4670 (4 cores, AVX2), 8 GB, GTX 780 Ti beside an Intel HD 4600, Windows 10;
  binaries cross-built on the Spark (clang-cl, `tools/remote.py`). At one worker it runs about half the Spark's speed.
  Siege, the heaviest rung, fits a 60 Hz frame on average at 4 workers but not at its p95 or worst tick: sustained
  siege-level destruction is where the floor machine's frame goes. The sandbox renders the town there at 1600x900 in
  2.6 ms a frame.
- **`laptop`**: the old i7-10870H with MSVC, the dev box until 2026-11-27; its file is the last record of it.

## 2026-12-01 the sandbox syncs only what changed; the moving-ball cap measured with the render (no hash changes)

potato-pc, 4 workers, the town's load with 3,000 rain balls, 20,000 rubble and 8,000 scrap in a 1920x1061 window:
the sandbox's render+sync went 7.7 to about 1.25 ms a frame (p95 10.3 to 1.6). The piece and body walks (2.49 + 2.21
ms) became a lean piece walk (0.68) and the moving bodies alone (0.26, `lpWorld_GetMovingBodies`); a freed piece no
longer rewrites its vertex page, so uploads went 14 to 0.7 MB a frame. Per-frame p95 of step + render+sync, two runs
each, at 3,000 / 3,500 / 4,000 balls: 11.4, 11.3 / 12.8, 12.7 / 13.8, 14.2 ms (headless step p95 9.5 / 10.6 / 12.0).
Method: the sandbox built with a local patch that lays the bench's floor world (`lpf_bench --rest 20000,8000 --rain N
--rain-balls`, equal hashes), vsync off, frames 60 to 600 (graveyard research/2026-12-01-floor-caps/raw).

## 2026-12-01 debris steps 5 to 6 (every hash changes)

The debris branch whole, 4b3af39 against 9e99c5c (steps 1, 2, 4, 5, 5b, the parked chassis and 6; timed at 347e567,
whose code 9e99c5c is, rebased onto docs), on spark2 (`spark-95bc`), best of 3, ms a step at 1 / 4 workers; pieces
and contacts at the end of the run:

| rung | avg, 1 worker | avg, 4 workers | p95, 1 | p95, 4 | pieces | contacts |
|---|---|---|---|---|---|---|
| walls | 0.54 / 0.85 (+57%) | 0.43 / 0.64 (+49%) | 1.38 / 1.82 | 1.10 / 1.45 | 1493 / 1639 | 783 / 1380 |
| town | 1.92 / 2.93 (+53%) | 1.38 / 2.07 (+50%) | 4.16 / 5.15 | 2.95 / 3.62 | 7765 / 7731 | 1821 / 3856 |
| pile | 1.31 / 1.41 (+8%) | 0.81 / 0.93 (+15%) | 2.24 / 2.42 | 1.40 / 1.59 | 2004 / 2212 | 2976 / 2922 |
| lumber | 0.12 / 0.12 | 0.13 / 0.13 | 0.29 / 0.32 | 0.26 / 0.29 | 285 / 274 | 119 / 129 |
| yard | 0.07 / 0.09 (+29%) | 0.08 / 0.09 (+12%) | 0.13 / 0.18 | 0.14 / 0.16 | 317 / 311 | 76 / 77 |
| barrage | 6.22 / 8.47 (+36%) | 3.88 / 4.67 (+20%) | 8.80 / 11.84 | 6.06 / 7.00 | 16571 / 17683 | 5448 / 6322 |
| siege | 8.55 / 8.73 (+2%) | 5.11 / 5.17 (+1%) | 14.96 / 14.81 | 8.67 / 8.54 | 6738 / 6710 | 7960 / 7751 |
| track | 0.06 / 0.27 | 0.07 / 0.22 | 0.10 / 0.66 | 0.10 / 0.43 | 506 / 793 | 32 / 299 |
| mech | 0.04 / 0.05 | 0.07 / 0.07 | 0.06 / 0.07 | 0.10 / 0.10 | 86 / 86 | 19 / 18 |
| cuts | 0.02 / 0.03 | 0.03 / 0.04 | 0.05 / 0.07 | 0.06 / 0.10 | 124 / 130 | 34 / 42 |
| overpass | new: 2.49 | new: 1.81 | 8.69 | 5.89 | 5289 | 2818 |

The cost is the balls: ghost-sized fragments are two-way bodies now (the owner's price, ruled 2026-11-30), so walls'
contacts go 783 to 1380 and town's 1821 to 3856; on the track the chips the cars knock off are kept as balls, 506 to
793 pieces and 32 to 299 contacts. Siege and lumber are flat. The overpass is new (4b3af39's ladder had no such rung).
By step, from an earlier spark2 run of the same ladder (avg ms at 1 / 4 workers; 185f20a: steps 1 to 4, 823f2d7:
step 5, 127f31c: 5b; 347e567: the parked chassis and step 6):

| rung | 4b3af39 | 185f20a | 823f2d7 | 127f31c | 347e567 |
|---|---|---|---|---|---|
| walls | 0.54 / 0.43 | 0.53 / 0.43 | 0.65 / 0.49 | 0.86 / 0.65 | 0.85 / 0.64 |
| town | 1.92 / 1.38 | 1.95 / 1.48 | 2.69 / 1.92 | 2.93 / 2.13 | 2.93 / 2.07 |
| barrage | 6.22 / 3.88 | 5.96 / 3.81 | 9.08 / 5.12 | 7.53 / 4.63 | 8.47 / 4.67 |
| siege | 8.55 / 5.11 | 7.70 / 5.02 | 7.84 / 5.19 | 8.72 / 5.11 | 8.73 / 5.17 |
| track | 0.06 / 0.07 | 0.07 / 0.09 | 0.25 / 0.21 | 0.26 / 0.20 | 0.27 / 0.22 |
| overpass | | 2.22 / 1.59 | 2.65 / 1.96 | 2.33 / 1.69 | 2.49 / 1.81 |

Step 5 (balls) carries the cost on town, barrage and track; 5b (balls settle on their hulls) shifts walls' contacts
up (868 to 1380) and barrage's down (10428 to 6322); step 6 adds nothing measurable. The middle columns are another
day's run: barrage simulates the same at 127f31c and 347e567 (same hash) yet reads 7.53 against 8.47 at one
worker, so read them to about 10%. Hashes, state (solver), 4b3af39 to 9e99c5c: walls f065af3af54909a7 to
b3e7d4969398d4b8 (65d2bb6d1010fd16 to 6d5e4f2c6a76b8c8), town 619a6eac597264a8 to dee46871a7f9f69f (9fdbe4209d1c5bb4
to 37eab8a8241c855c), pile 127e02269f2d3c48 to c89065eb7ebd8c54 (b2e55e64d75123b0 to f6988d22588be3d4), lumber
b5ec106338d6234d to 8ffb715c1493e9a7 (9a527ef0ac18c374 to cc8ec736f12c3972), yard 71118bbb61cfa0d7 to
70c0517d75fb87e5 (d7f50bfc8a2861d9 to ced8e442797c2cc9), barrage 3c31326c47946224 to 49209be7948f7b92
(e687db9f3212729c to 625ee016dfcc2cd6), siege 7e2ead1b375ae4ff to 2785c14785bfd6c7 (7dc887a48917b7a9 to
9b95a2f18d1ed3b0), track cf5638bddd0cd5eb to e6cf2675309b4bb9 (2e43da4ae8867557 to 720de1bed3e73c0b), mech
af45c2f87ab66272 to 6d0dae256d286113 (fb8be6e5bdfbab66 to c9e1d35557d5b7fc), cuts 208840d66181a00d to
b80cd2c34e0596d5 (0a7013536df3fc2e to 032cb9b9fb6c4a33), keep 5fbcfae820e263c2 to ebef7ecfda3be36b (65033c960f4f88e3
to 0b1f5e5a5462f616), tower b110ee62cc292f73 to f4b0ed9e5879510a (ee9a8a6876cdd8bc to d406dc66798ea06c), ruins
ce006f575147a391 to ec335bb137e33caf (0a2465cf806bfaa2 to 47467eb10623cd60), overpass new c7e16d9ead800c78
(5353019712deef36). Keep, tower and ruins changed at step 2 only (timed in its entry below). The floor fixes (bodies
filed by class, the freeze backlog) follow as their own entry.

## 2026-12-01 debris step 7: the held blower's cost (no hash changes)

The default blower held over the overpass's rubble field (`420 blow 6 0.8 0 0 -0.08 1 180`), ms a step over ticks 420
to 599, without / with, best of 3 on spark2 (a8cf1bf): 1 worker 0.123 / 0.168 (worst tick 0.28 / 0.37), 4 workers
0.130 / 0.180 (worst 0.25 / 0.43). About 20 of the cone's 284 candidates are pushed a step, mostly ghosts and scrap.
The cuts rung, its script now blowing the axe's chips, steps as at 347e567 (0.03 / 0.04 ms at 1 / 4 workers).

## 2026-12-01 resting and moving debris at scale: bodies filed by class, the freeze backlog (seven hashes change)

The floor-caps study's three cheapest fixes, measured with its switches: `lpf_bench --rain N[,span] --rain-balls` (a
heap or a spread of balls), `--rest N[,scrap]` (N rocks laid over the town as rubble or standing scrap), `--caps
full,light,ghosts,rubble,scrap` (each tier's cap raised alone) and the peak-memory line; `sandbox --rest N` (their
render). spark2, 823f2d7 + the switches (e6236ac) against each fix, step avg / p95 / max ms and lpf_bench's `update`
(our passes), 4 workers:

| setup | before | after |
|---|---|---|
| town + 40k rubble | 3.49 / 7.54 / 10.49, 1.53 | 2.28 / 4.13 / 7.81, 0.33 |
| town + 40k scrap | 2.46 / 4.27 / 6.60, 0.64 | 1.91 / 3.40 / 5.69, 0.23 |
| 40k balls spread | 12.90 / 17.97, 5.34 | 9.72 / 17.57, 2.73 |
| 20k hulls spread | 5.52 / 10.92, 1.51 | 4.87 / 11.03, 1.06 |
| town | 1.96, 0.18 | 1.93, 0.18 |

- **Bodies filed by class** (structure, debris, flying, rubble, standing scrap: a bit per body and kept counts, in index
  order): the budget ladder ranks only the classes of the rungs over their caps, and the ghost, tracking, ball-settling,
  bounce and counter passes walk their own bodies. No hash changes. The rubble and scrap gains are this.
- **The freeze backlog:** once a step's freezes are spent the other candidates wait unexamined, and
  `maxFreezesPerStep` goes from 64 to 256. A 20k heap of balls (`--rain 20000,71 --rain-balls`, 900 ticks) has under
  1,000 bodies awake by tick 209, not 397; after tick 150 its p95 step falls from 11.0 to 6.0 ms (1 worker) and 5.6 to
  3.1 (4 workers), its worst stays 17.4 against 17.5 and 6.9 against 7.7. Over debris step 6, walls, town, pile,
  tower, overpass, barrage and siege change hash; S5 does not.
- **Ball heaps:** past the cap of settling hulls (`LP_MAX_SETTLING_HULLS`, 256) nearly every ball of a heap is slow and
  touching, held, for as long as the settled hulls take to freeze: about N / 256 freeze cycles of a step's walk of N
  balls, so our passes grow as N squared. A held ball now asks only whether it touches anything (`lpPhys_IsTouching`),
  not for its sorted contacts: no hash changes; a heap of 5k / 10k / 20k balls, our passes 0.70 / 4.72 / 20.47 ms
  against 0.57 / 3.44 / 12.18 a step (1 worker, the Spark). The square law remains: the settling cap sets it.
- **The budget ladder at a cap's edge:** a town with 30,000 rubble and 10,000 scrap at their caps goes a few pieces
  over every few steps, and each time the ladder sorted all 40,000 resting bodies to convert a few. The ranking is now a
  heap popped only as far as the rungs read, in the sort's own order: no hash changes. Our passes on potato-pc, 4
  workers, avg / p95 / max ms, qsort against the heap: at the caps 4.07 / 7.87 / 8.52 against 0.91 / 2.57 / 3.24; both
  over (rubble 10,000 past its cap, scrap 9,000, the scrap rung sinking through the rubble's entries) 3.42 / 5.22 / 8.49
  against 0.93 / 1.93 / 4.32.
- **Sandbox:** the body and piece maps are uploaded only when they changed (a scene at rest uploads nothing: 0.7 MB a
  frame at 20,000 rocks). On the Spark under xvfb the CPU's sync then costs 0.92 ms at 20,000 resting pieces: the walk
  of every piece (0.53) and body (0.43) through the public API. An engine list of moved bodies belongs with milestone
  12, where transforms live on the GPU.
- **Culling, set aside:** both passes culled by chunks of 3,072 vertices (the camera's frustum, the shadow map's own
  box) gave identical screenshots and cut a 20,000-rock town seen from the side from 2.31M to 0.87M vertices drawn, the
  default views about none, for 0.19 ms more CPU. Revisit on a real GPU (the laptop, mid-December).

## 2026-12-01 finer fragments at 1x, on by default, and balls born at their inscribed radius (hashes change)

9b2a50d (floor-fix) to aafbd68 (balls at their inscribed radius, 0x) to a069b0a (finer fragments 1x on), best of 3,
avg / p95 / max ms. spark2, 4 workers: town 2.00 / 3.5 / 5.6, 1.91 / 3.6 / 6.1, 2.01 / 3.6 / 5.8; siege 5.15 / 8.1 /
11.3, 5.04 / 8.4 / 12.6, 6.01 / 9.6 / 15.3. spark2, 1 worker: town 2.85 / 5.0 / 8.5, 2.77 / 5.4 / 8.1, 3.01 / 5.3 /
8.0; siege 7.73 / 12.5 / 17.8, 7.77 / 12.9 / 18.1, 9.49 / 14.4 / 22.0. potato-pc, 4 workers (9b2a50d to a069b0a):
town 3.10 / 5.58 / 7.99 to 3.25 / 5.75 / 8.65 (p95 +3%), siege 9.11 / 14.61 / 21.13 to 10.63 / 16.64 / 27.96 (+14%).
Pieces at the end: siege 6517 to 8944, town 7618 to 8881. The split cap (`finerSplitsPerStep` 64, fewer past 500
moving debris bodies) binds on nearly every siege blast step; without it siege's worst step at 4 workers doubled.
The worst tick still grows: potato-pc siege's max 21.1 to 28.0 ms, the step time dilation and milestone 12 must answer.

## 2026-11-30 the fallen deck comes to rest: still bodies freeze, rubble on links (every hash changes)

spark2 ladder, b15f0b4 / 0506978, best of 3, avg ms at 1 / 4 workers: overpass 2.63 / 2.45, 1.96 / 1.57 (physics
-10% / -27%, awake contacts 3783 / 2747); keep 3.37 / 2.92, 2.75 / 2.45; lumber -24% / -20%; walls, tower, yard, cuts
the same or less. Town +8% / +9% and pile +3% / +6% do more: 718 fractures against 637 and 8026 pieces against 7765
(town), rubble frozen sooner is struck and broken where it was knocked loose. Past tick 450 the overpass steps in
0.06 ms against 0.97, 3 to 8 bodies awake against 184 (900 ticks, one worker, spark-d683).

## 2026-11-30 a starving stress solve held through changes (S11; three hashes change)

Past `stressPatience` steps without a judgement a solve runs on through changes on the system it has, taking them in
every `stressPatience` steps: no rebuild a step after each shot. On spark2 (`spark-95bc`, the same hardware as
`spark-d683`), fbaf2f5 / fbf7a1e interleaved, medians of seven fragment scales within 3e-5 of 1, ms:

| rung | workers | avg | p95 | worst tick | stress avg | judged | joints broke |
|---|---|---|---|---|---|---|---|
| keep | 1 | 2.90 / 3.08 | 5.34 / 5.47 | 12.91 / 12.27 | 1.35 / 1.35 | 11 / 15 | 236 / 780 |
| keep | 4 | 2.47 / 2.64 | 4.53 / 4.65 | 8.25 / 8.54 | 1.36 / 1.37 | | |
| siege | 1 | 7.85 / 7.72 | 13.33 / 13.20 | 20.16 / 20.25 | 2.22 / 2.08 | 3 / 6 | 4 / 665 |
| siege | 4 | 5.33 / 5.14 | 8.87 / 8.66 | 13.10 / 12.79 | 2.27 / 2.13 | | |
| barrage | 1 | 6.34 / 6.32 | 9.22 / 9.23 | 12.66 / 13.05 | 1.67 / 1.67 | 829 / 833 | 2780 / 2931 |
| barrage | 4 | 3.95 / 3.95 | 6.23 / 6.11 | 8.91 / 8.61 | 0.79 / 0.78 | | |
| town | 1 | 2.04 / 2.04 | 4.06 / 4.20 | 7.13 / 7.28 | 0.62 / 0.62 | 543 / 543 | |
| town | 4 | 1.52 / 1.57 | 3.05 / 3.07 | 5.33 / 5.69 | 0.50 / 0.51 | | |

Stress time is the same or less (siege: held steps build nothing); the keep's average step grows 0.2 ms with the
joints it now breaks (more debris to step). Town is unchanged to the bit, its rows noise.

## 2026-11-30 crumbs under load (F21): options timed, none taken

On spark2, siege at 1 worker, worst tick 20.7 ms today: B (decide after the merge, exact) 23.8, A′ and B′ (also no
out-of-reach shortcut) 27.6 and 30.1; pieces left whole 648 today, 494 / 75 / 322. Not taken: keeping a cracked block
whole, crumbs and all, is a load-shedding shortcut the owner approves. If the crumbs are ever wanted, B is the exact one.

## 2026-11-30 grain sites drawn on a frame fitted to the piece (fourteen hashes change)

Grained pieces at an angle (a grain across a slab, the town's rafters, lumber's turned planks) now draw the sites one
along its axes does, so they break where they used to give up or keep whole: the wood rungs fracture more. Measured on
spark2 (`spark-95bc`, the same hardware as `spark-d683`, quiet), 887eead / cacd6c3, interleaved, medians of seven
fragment scales within 3e-5 of 1; ms at 1 and 4 workers, worst tick, p95, fracture ms in the worst step:

| rung | workers | worst tick | p95 | fracture, worst step | pieces at most |
|---|---|---|---|---|---|
| keep | 1 | 13.06 / 12.54 | 5.32 / 5.34 | 8.90 / 8.68 | 3913 / 3901 |
| keep | 4 | 8.26 / 8.21 | 4.56 / 4.46 | 5.97 / 5.99 | |
| siege | 1 | 20.55 / 20.12 | 13.21 / 13.21 | 9.66 / 9.51 | 6537 / 6779 |
| siege | 4 | 13.44 / 13.11 | 8.70 / 8.78 | 8.01 / 8.09 | |
| town | 1 | 6.53 / 7.77 | 3.92 / 4.34 | 4.46 / 4.41 | 7458 / 7925 |
| town | 4 | 5.03 / 5.53 | 2.98 / 3.05 | 3.54 / 3.58 | |
| lumber | 1 | 1.40 / 3.50 | 0.16 / 0.30 | 1.27 / 3.38 | 235 / 285 |
| lumber | 4 | 1.18 / 2.96 | 0.17 / 0.27 | 1.07 / 2.79 | |

Keep and siege are inside the noise. The town's worst tick grows a fifth at one worker with fracture's share unchanged:
the time is in the physics of the rafters' pieces. Lumber's planks lying at an angle now splinter (a worst step of a few
ms where nothing broke). Pieces a tick, which the floor machine pays for (1 worker, the same seven scales, from
`--tick-log`): town 10.5 / 11.3 a tick on average (pieces at 600 ticks 7458 / 7925), the worst tick +496 / +502, the
95th percentile of the ticks that grow 142 / 141; siege 7.6 / 8.0 a tick (6537 / 6779), the worst tick +164 / +164,
p95 144 / 143. More pieces, not bigger bursts. The Spark's recorded timings are not updated (it was shared while the
ladder ran).

## 2026-11-28 milestone 11a's review: one bond for a pair of pieces (ten hashes change)

B2 (one bond for a pair of pieces, `docs/research/m11a-exact-fracture.md`) makes structures weaker by the copied bonds
it removes, and its times show it. The Spark, 90d0080 / e79ea03, interleaved, medians of seven fragment scales, step avg
ms at one worker: tower 1.60 / 2.02 (+26%; worst tick 7.5 / 9.2), pile 1.24 / 1.32, keep 3.23 / 2.95; walls, town,
barrage, siege and lumber inside the noise. The tower had the most copies (609 of its 1,983 live bonds), and without
them it breaks into more (fractures 292-375 to 342-425 over the scales); the time is in the physics of those pieces. It
is the fix's price, not a regression to chase. B1, R1 to R4 and the simplifications moved no time.

## 2026-11-28 `tools/check.py --full` replaces milestone 11a's hand-made gate (no hash changes)

The old gate (every stage in a row) took 402 s; `check.py --full` 45 s with warm builds (61 s with four presets
built cold), the fast tier 11-12 s, the same verdicts and numbers. The full tier's pool: 8 jobs at once 64.5 s, 10
55.0 s, 16 45.6 s, the CPU the same at each (about 870 s over 20 cores is 44 s), so 16, the default, is the Spark's
floor.
