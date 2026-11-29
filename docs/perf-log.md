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
