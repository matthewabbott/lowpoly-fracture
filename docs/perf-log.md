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
