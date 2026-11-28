# Milestone 11a: exact fracture geometry

The running record of milestone 11a (roadmap §11a): fracture's float32 geometry replaced by exact integer geometry
(integer sites and bisector planes, exact classification, hulls from exact topology), with no plane-shift hack and no
tolerance flip left in fracture. Its exit: recorded blasts fracture exactly. The steps are C0 to C9; each lands as one
commit and adds its section here.

Closed 2026-11-28: "C8e: the exit check, and 11a closed" has the exit check's numbers, what was done against the
roadmap's sentence, the numbers that stay and what is left open; the steps ended at C8.

## C0: the recorder, the validators, the stats and the before-numbers (2026-10-07)

C0 measures the float engine as it stands. It changes no simulation: every `lpf_bench` hash is the same.

### What was built

- **Stats** (`lpFractureStats`, fracture.h; counted, never hashed, never branched on). The float clip is counted by
  caller (Voronoi, grain, radial, masonry, snap, chips) through `lpPoly_ClipCounted` (poly.h; `lpPoly_Clip` is
  unchanged): clips, plane shifts and the largest, tolerance outs (an answer only the tolerance decided: a vertex just
  outside kept whole, or just inside dropped) and failures. The pattern: sites drawn, slivers absorbed, cells dropped,
  cells out. The merge: pairs tried, too big, pre-rejected, quickhulls, accepted, faces retagged by the 0.9999 rule and
  bridge faces. Bonds by tag and by the `lpShape_Contact` fallback. Physics hulls built and failed (a cell with more
  edges than Box3D's 128, or degenerate: today either turns the cell to dust). Ghosts chipped and chips made. Stage
  times for the bonds and chips beside the pattern, merge and hulls. The output cells' face and vertex counts (the
  largest, and histograms). `lpStats` gains `planeShifts`, `cellBondCpuMs` and `chipCpuMs`, which the bench prints.
- **The job hook** (`lpWorld_SetFractureHook`, world.h): sees each job in phase 3, in job order, after it ran and
  before its cells become pieces. The job is const, and its output digest is checked unchanged after the hook in every
  build (a hard failure). The job's input is still intact there: `lpFracture_RunJob` reads the poly and the input and
  writes only cells (moved into the body frame), classes, hulls and bonds (a test writes the snapshot before and after a
  run and compares the bytes).
- **Snapshots and digests** (`src/fcheck.c`): `lpFractureJob_Write` and `_Read` carry everything the job reads (poly,
  input, tier thresholds, merge slack, chip splits, centre, local impact, and the impact for the integration) as
  little-endian bytes with exact float bits, a version and a checksum; a read refuses short, long, corrupt or out of
  range bytes. `lpFractureJob_Digest` hashes a finished job's output bit for bit in job order: cells (vertices, faces
  with planes, tags and materials, loops, mass), sites, classes, the physics hulls' points and planes, bonds.
- **Validators** (`src/fcheck.c`, pure, in double from the float cells; each check callable alone, for tests and C5):
  - a. tiling: the pattern cells' volumes (re-run from the snapshot) sum to the parent's (to 1e-9, C5's tolerance);
  - b. overlap: each pair of pattern cells whose bounds meet, one clipped by the other's face planes without tolerance;
  - c. siblings: every cut face of a pattern cell against the faces of the other cells on its opposite plane: *exact*
    (its twin: the exactly negated plane and the same vertices), *covered* (faces on the exactly negated plane that
    reach past it, or several of them, meet it at T-junctions: a masonry plate under its bricks, radial rings across a
    wedge's side), *near* (covered within 1 mm and 0.1% of its area, but not exactly) or *unmatched*;
  - d. validity of the output cells: a closed oriented 2-manifold, Euler 2, no degenerate face or repeated vertex, and
    convexity (the largest excess of a vertex over a face plane) and planarity;
  - e. merge containment: every keeper before the merge (re-run and classified as the job did) inside one cell after it;
  - f. chips (made again by the job's own code on the job run without chips) tile their ghost cell without overlap, and
    with the cells left whole are the job's own cells, digest for digest;
  - g. census: the largest coordinate in the object frame, vertices past 128 m, the shortest edge and smallest face,
    vertex pairs of one cell closer than 2^-16 m, distinct vertices of one cell on one 2^-16 m grid point. And the
    census of a scene's parts as built (`lpWorld_CensusParts`), for C3.
  Any nonzero error is a violation. Tests inject each fault (a gap, an overlapping pair, a moved vertex, a mismatched
  sibling face, a merged cell missing part of a source cell, an open cell, chips with a gap or an overlap) into an exact
  tiling of a cube into octants, which itself reports none.
- **lpf_bench** (`bench/fractures.c`): `--check-fractures` validates every job of each run and prints what the jobs
  did and what the checks found (with the worst job of each check and a breakdown by pattern), into `--json` too; it
  exits 5 on a violation and 6 when worker counts disagree. `--record-fractures path` writes every job's snapshot,
  digest and tick from the first worker count's run. `--replay-fractures path [--job k] [--repeat n]` runs recorded
  jobs alone, says same or differs per job, times each stage best of n, and lists the slowest jobs.
- **`tools/check-fractures.ps1`**: the four rungs (keep, barrage, siege, town) at 1 and 8 workers, two tables, JSON in
  `build/fractures/`; `-Record` keeps the recordings; `-ReportOnly` (the default until C5) fails only on a crash or a
  disagreement between worker counts.

### The gates

Written before the results; all pass. Timings are provisional (another agent may have been compiling on the laptop).

| gate | result |
|---|---|
| G1 | `tools/build.ps1 -Test`: 10 of 10 suites; `lpf_test --contract` passes; the catalogue check: 174 tests, 113 in the contract, no problems. |
| G2 | `tools/bench.ps1 -Repeat 3`: every rung's hash `same` against `bench/baseline.json` (12 rungs at 1 and 8 workers). |
| G3 | keep, barrage, siege and town at 1 and 8 workers: the world and solver hashes with `--check-fractures`, with `--record-fractures`, with neither, and from the unmodified build are all equal (keep `8253462fa0036e93`, barrage `dc3c85713d8fbf85`, siege `b00ae8d8bf643bd3`, town `d4e4fb0a443a1adf`). `check-fractures.ps1 -Record` (both at once) gives them too. |
| G4 | The counts (every field but the timings) are identical at 1 and 8 workers on the four rungs: the bench compares them (exit 6 otherwise) and the script compares them again. |
| G5 | All 6,946 jobs recorded on the four rungs (from msvc-release, 1 worker) replay `same` on msvc-release, on clang-cl (Windows, warnings not errors as in CI: the clang-release preset's `-Werror` stops at two warnings already on the branch, in `stress.c` and the tests), under the MSVC ASan build, and on the DGX Spark with gcc 13.3 and clang 18 (aarch64). On the Spark, `--check-fractures` gives the same counts and magnitudes as Windows on all four rungs at both worker counts, and `lpf_test fracture` passes. |
| G6 | `TestCheckCatchesFaults`: the octant tiling reports nothing; a gap, an overlapping pair, a moved vertex, a sibling face pulled 1/1024 m away, a merged cell missing half a source cell, an open cell, and chips with a gap or an overlap are each caught with their exact magnitude. |
| G7 | `tools/check-determinism.ps1`: 240 ticks identical at 1, 4 and 8 workers, and the per-tick log identical to the unmodified build's. |
| G8 | `tools/build.ps1 -Preset msvc-asan -Test`: 10 of 10 (598 s), and the fracture suite again after the last edits. Twelve truncated or corrupted recordings (cut mid-record, in a size, in a digest, in the header; empty; a flipped bit in a snapshot; a size past the end or negative; a header length past the end; garbage after the header; an index past the vertices under a valid checksum) all fail cleanly under the ASan bench: exit 1 with the record named, or exit 2 for a flipped digest, and no ASan report. Walls with `--check-fractures --record-fractures` and full replays with checks of keep, town and barrage run clean under ASan. |
| G9 | The ladder, best of 3, unmodified build against this one (ms per step at 1 / 8 workers): walls 0.75 / 0.48 against 0.75 / 0.49, town 4.07 / 2.44 against 4.03 / 2.29, pile 2.41 / 0.92 against 2.26 / 0.92, tower 3.77 / 1.60 against 3.71 / 1.56, keep 7.23 / 5.14 against 7.30 / 5.17, barrage 10.54 / 5.26 against 10.95 / 5.27, siege 19.25 / 10.80 against 19.31 / 10.55; the small rungs within 0.02 ms. A second pair on four rungs: barrage 11.28 / 5.43 against 11.92 / 5.80, town 4.57 / 2.41 against 4.07 / 2.29. Within the noise (both builds ran 10-40% slower than the baseline's day); for the lead to measure again on a quiet machine. |

### The before-numbers

Counts are the same at 1 and 8 workers on every rung (600 ticks; keep and town a blast every 12 ticks, barrage town
every 3, siege keep every 4). A job is a piece the impact reached; "checked" are those that split (two cells or more).

| rung | jobs (checked) | impact / grain / radial / masonry / snap | pattern cells | cells out | float clips | plane shifts (share, max) | tolerance outs | clip failures |
|---|---|---|---|---|---|---|---|---|
| keep | 626 (298) | 530 / 96 / 0 / 0 / 0 | 3,331 | 2,699 | 37,343 | 4 (0.011%, 0.040 mm) | 4 | 0 |
| barrage | 2,853 (1,837) | 1,340 / 635 / 277 / 470 / 131 | 16,442 | 17,798 | 123,132 | 23 (0.019%, 0.040 mm) | 54 | 0 |
| siege | 2,427 (973) | 2,228 / 199 / 0 / 0 / 0 | 9,602 | 7,742 | 98,505 | 31 (0.031%, 0.040 mm) | 6 | 0 |
| town | 1,040 (689) | 516 / 176 / 140 / 111 / 97 | 6,543 | 7,880 | 51,973 | 22 (0.042%, 0.040 mm) | 21 | 0 |

| rung | merges tried / too big / pre-rejected / quickhulls / accepted | faces retagged / bridges | bonds by tag / by contact | physics hulls (failed) | chips: ghosts into |
|---|---|---|---|---|---|
| keep | 10,399 / 0 / 3,016 / 7,383 / 641 | 5,181 / 3,623 | 8,411 / 0 | 2,681 (0) | 9 into 18 |
| barrage | 14,834 / 0 / 2,448 / 12,386 / 2,960 | 26,394 / 12,550 | 16,575 / 10,562 | 11,634 (0) | 1,527 into 5,855 |
| siege | 28,492 / 0 / 7,339 / 21,153 / 1,860 | 16,444 / 10,004 | 22,451 / 0 | 7,739 (0) | 0 |
| town | 5,294 / 0 / 1,142 / 4,152 / 1,037 | 8,861 / 4,536 | 6,854 / 4,633 | 4,508 (0) | 832 into 3,211 |

The checks (violations are counts of jobs, pairs, faces, cells, keepers or chip sets):

| rung | violations | tiling: jobs off (max) | overlap: pairs (max, total m^3) | sibling faces: exact / covered / near / unmatched | near: max distance | not convex (max excess) | containment (max excess) | chip sets off |
|---|---|---|---|---|---|---|---|---|
| keep | 29,665 | 284 (3.9e-6) | 6,508 of 12,161 (7.0e-7, 4.1e-6) | 64 / 1 / 18,175 / 4 | 0.099 mm | 2,503 (2.4 µm) | 2,182 of 2,220 (2.4 µm) | 9 of 9 |
| barrage | 84,700 | 1,468 (6.7e-5) | 17,485 of 36,809 (2.1e-5, 7.8e-5) | 7,296 / 7,237 / 43,386 / 14 | 0.48 mm | 14,443 (9.3 µm) | 6,380 of 7,834 (14 µm) | 1,524 of 1,527 |
| siege | 80,807 | 947 (1.3e-4) | 17,699 of 32,466 (1.9e-5, 8.2e-5) | 362 / 8 / 48,746 / 25 | 0.15 mm | 7,156 (3.6 µm) | 6,234 of 6,338 (3.6 µm) | none |
| town | 35,651 | 538 (7.7e-5) | 7,230 of 15,843 (1.1e-5, 3.4e-5) | 3,136 / 3,151 / 17,900 / 16 | 0.23 mm | 6,606 (12 µm) | 2,529 of 3,097 (20 µm) | 832 of 832 |

By pattern (barrage), the largest tiling error, overlap and near-sibling distance: impact 3.6e-5, 9.3e-6 m^3, 0.35 mm;
grain 6.7e-5, 2.1e-5 m^3, 0.48 mm; radial 1.1e-7, 1.8e-9 m^3, 0.36 µm; masonry 6.1e-7, 8.5e-9 m^3, 3.6 µm; snap
1.0e-7, 2.3e-8 m^3, and its two halves are exact twins. The patterns that shift planes (Voronoi and grain) are the
ones whose errors reach tenths of a millimetre.

No cell is topologically invalid and no face degenerate on any rung; no validator ran out of room.

The output cells (histograms by faces: up to 6, 8, 12, 16, 24, 32, 48, more; by vertices: up to 8, 12, 16, 24, 32, 48,
64, more):

| rung | faces: max, histogram | vertices: max, histogram |
|---|---|---|
| keep | 40: 230, 692, 1334, 259, 152, 28, 4, 0 | 38: 233, 719, 924, 768, 49, 6, 0, 0 |
| barrage | 55: 10019, 3737, 3020, 616, 283, 62, 55, 6 | 46: 10059, 3973, 2438, 1177, 118, 33, 0, 0 |
| siege | 51: 528, 1770, 3975, 826, 519, 100, 23, 1 | 46: 529, 1869, 2689, 2384, 238, 33, 0, 0 |
| town | 45: 4775, 1629, 1083, 239, 112, 31, 11, 0 | 41: 4791, 1700, 867, 462, 51, 9, 0, 0 |

The census (object frames):

| | parts at build (without the ground) | the ground | cells out: max coordinate | shortest edge | smallest face | vertex pairs under 2^-16 m | on one grid point |
|---|---|---|---|---|---|---|---|
| keep | 1,972 parts, within 13.9 m, edges from 6 cm, 6 faces and 8 vertices at most | 60 m | 13.9 m | 31 µm | 2.2e-8 m^2 | 0 | 0 |
| barrage | 1,149 parts, within 10.5 m, edges from 4 cm, up to 24 faces and 14 vertices | 120 m | 10.5 m | 16 µm | 3.0e-10 m^2 | 0 | 0 |
| siege | as keep | 60 m | 13.9 m | 12 µm | 5.2e-10 m^2 | 1 | 0 |
| town | as barrage | 120 m | 10.5 m | 10 µm | 6.7e-10 m^2 | 2 | 2 |

The jobs' stage times (CPU ms summed over a run's jobs, 1 worker, from the runs above; provisional, see G9), and the
replays' (each job alone, best of 3, summed; C2's go/no-go baseline):

| | jobs | pattern | merge | hulls | bonds | chips | total |
|---|---|---|---|---|---|---|---|
| keep, in the run | 626 | 22.6 | 116.3 | 21.7 | 1.5 | 0.0 | 162.1 |
| keep, replay MSVC / clang-cl | 626 | 20.7 / 16.0 | 115.1 / 101.8 | 21.3 / 18.8 | 1.3 / 1.0 | 0.0 / 0.0 | 158.4 / 137.7 |
| barrage, in the run | 2,853 | 74.7 | 176.2 | 67.0 | 8.4 | 7.8 | 334.2 |
| barrage, replay MSVC / clang-cl | 2,853 | 64.1 / 49.1 | 166.1 / 144.5 | 59.7 / 52.0 | 6.9 / 5.9 | 6.3 / 5.0 | 303.1 / 256.4 |
| siege, in the run | 2,427 | 74.8 | 354.5 | 66.6 | 4.1 | 0.1 | 500.1 |
| siege, replay MSVC / clang-cl | 2,427 | 68.6 / 53.9 | 348.3 / 306.5 | 62.4 / 54.2 | 3.8 / 2.8 | 0.0 / 0.0 | 483.1 / 417.5 |
| town, in the run | 1,040 | 28.6 | 58.2 | 25.1 | 3.6 | 4.2 | 119.7 |
| town, replay MSVC / clang-cl | 1,040 | 26.8 / 19.5 | 62.6 / 55.4 | 27.8 / 25.1 | 3.3 / 2.6 | 3.8 / 2.7 | 124.4 / 105.2 |

The merge is 50 to 73% of a job (its quickhull per tried pair), the pattern 13 to 22%, the physics hulls 13 to 22%;
bonds and chips are small. The slowest single jobs take 2 to 3.6 ms, nearly all of it merging 14 to 19 cells. The
recordings are in `build/fractures/` (`tools/check-fractures.ps1 -Record` writes them again, byte for byte).

### What was surprising

- **Plane shifts are rare.** 0.01 to 0.04% of clips push their plane, never past 0.04 mm (two steps of the shift);
  walls has none at all. Tolerance outs are as rare. The plane-shift hack is not why siblings disagree.
- **Twins are almost never exact anyway.** A Voronoi face and its twin lie on exactly negated planes (the bisector is
  computed the same way from either side), but each cell reaches its vertices through its own sequence of clips, so
  the rounding differs: 64 of 18,244 cut faces on keep are exact twins. Masonry's head joints are (both sides clip the
  same slab by the same plane), and T-junctions on exactly negated planes cover their faces as they should.
- **Shallow corners amplify.** A 0.04 mm shift in a grain cell moved a vertex at a shallow corner 0.48 mm (barrage job
  1681): the near-sibling distance is twelve times the shift. Impact cells reach 0.35 mm, likely the same way. The
  unmatched faces (4 to 25 a rung, 3.7 cm^2 at most in total) are, where looked at (job 1681), such twins slid sideways
  by more than 0.1% of their area.
- **Masonry can lose part of a wall.** On walls (not a rung), a masonry job hit the 128-cell limit and dropped cells
  without a word: job 7 lost 23% of the parent's volume (tiling error 0.229, 18 cut faces unmatched, 2.5 m^2). It is
  the only gap found (no rung has a job off by more than 1e-3).
- **Vertices closer than the grid.** Cells out have edges down to 10 µm (under 2^-16 m = 15 µm), faces down to
  3e-10 m^2, and two vertex pairs in town (one in siege) closer than 2^-16 m, which C5's grid will merge. Objects stay
  within 14 m; the grounds reach 60 and 120 m, inside ±128 m but close to it.
- **A third to half of the jobs split nothing.** On barrage 1,016 of 2,853 jobs give fewer than two cells (town 351 of
  1,040, keep 328 of 626, siege 1,454 of 2,427): their piece stays whole after paying for the attempt.
- **Faces:** the largest cells have 55 faces and 46 vertices; under 0.1% of cells have more than 48 faces. No physics
  hull failed on any rung.

## C1: 128-bit integers, integer planes and their predicates (2026-10-07)

Built beside the engine (nothing calls it yet; no simulation hash changes; the determinism self-test's hash does).

- `src/int128.h`: `lpI128`, two 64-bit words everywhere, so values hash and serialise alike. Paths: `__int128` on gcc
  and clang; `_umul128` / `_mul128` on MSVC x64, which clang-cl takes too (its `__int128` products could need
  compiler-rt); `__umulh` / `__mulh` on MSVC ARM64; the portable 32-bit-limb reference, always compiled, which every
  path is tested against and the whole build can run on (`-DLPF_INT128_PORTABLE=ON`).
- `src/geom.h/.c`: canonical `lpIPlane`s (n.x <= d, gcd 1, so equal planes are equal field by field and a negation
  stays canonical) from four range-checked constructors (bisector, grain's metric bisector, snapped normal through a
  grid point, plane about an integer axis), each returning a reason when it makes no plane; vertices of three planes
  (`lpIVertex`, homogeneous int128 by Cramer's rule, w > 0); classification in int128, and a grid point against a
  plane in int64.
- **The bit budget**, proved in geom.h's header with |n_i| <= A = 2^24 - 1 and grid points within P = 2^23 u: W <= 4A^3
  (< 2^74), numerators <= 12A^3P (< 2^98.6), the classification <= 48A^4P (< 2^124.6): two bits spare in a signed
  int128. The determinant bound (the largest determinant of a +-1 matrix: 4 for order 3, 16 for order 4) is what keeps
  them there; the triangle inequality alone gives 2^99.2. Every bound is reached by planes in a Hadamard sign pattern,
  and `TestPredicateBudget` checks them against a 256-bit reference.
- For C2 and C3: compare vertices by incidence, never by cross-multiplying (173 bits); a vertex is the same from its
  three planes in any order; the bisector seen from either site is the exact negation; an int64 orientation is exact
  only for points within about 2^20.3 u (20 m) of each other on every axis; a plane through three grid points more than
  about 4.4 cm apart can exceed A, so bridge and authored faces go through the snapped constructor.

Gates: the tests pass on msvc-release, clang-cl, a whole portable build, and the Spark's gcc 13.3 and clang 18 (aarch64,
the `__int128` path), with the same self-test hash everywhere; `clang-cl --target=aarch64-pc-windows-msvc` built the
MSVC ARM64 path (MSVC's own ARM64 tools are not installed; the CI leg builds it); the bench's hashes are the same.
Classification costs 9 ns on MSVC x64 (70 ns portable), 6 ns on clang-cl, 3-4 ns on the Spark; a vertex from three
planes 15-25 ns (laptop busy: provisional).

**Grain.** Wood's cells are longer along the grain: a metric Voronoi, K = sI - t g g^T up to scale, with the axis g a
small integer vector, c = 1 - 1/stretch^2 quantised as t/Q, and the job's sites on a lattice L so that bisector normals
2K(b - a)/L stay below A. Axis precision, stretch precision and the lattice share one budget (K grows with Q |g|^2, and
the lattice with K). As built in C1, |g_i| <= 8 and Q = 256: the axis up to 5.0 degrees off in 3D (the plan said 3.6,
true only within a coordinate plane), wood's 3.5 stored as 3.49, the worst axis's lattice 3.1 cm on a 4 m piece.
**The owner's decision (2026-10-07): |g_i| <= 16 with Q = 64** (to land at C5): the axis within 2.5 degrees, the same
lattice, wood's stretch stored as 3.58 (cells 2% longer; a material can be tuned to a stored value). The axis search
(about 18,000 candidates by brute force) runs once per piece when its object is made, is stored on the piece and
hashed, and fragments inherit it exactly; an assert build recomputes it, and a search over the rounding neighbours of
each largest component (about 64 candidates) is tested against the brute force. A load-dependent switch to the coarser
axis would save nothing per fracture once the axis is cached: noted with the real load-time knobs in roadmap §17.

## C2: the exact polyhedron beside the float one, and the go/no-go (2026-10-07)

Built beside the engine: nothing calls it but the tests and the bench, so every simulation hash is the same.

### What was built

- `int128.h`: `lpI128_Shl` on every path (and the portable reference), and `lpI128_ToDouble`, one formula on the two
  words for every path (within 2^-51; estimates only).
- `geom.h/.c`, canonical rounding: a rational to the nearest grid point (ties half away from zero, as the snap and the
  GPU lab's toy) and to the nearest float in metres (ties to even, IEEE's own). Both take a double estimate (within
  2^-50), keep it when it is more than 2^-45 from every boundary, and otherwise decide by integer comparisons (2x
  against (2q -+ 1) w; x against w times the float's midpoint, shifted on whichever side keeps both below 2^101). One
  exact point gives one float, so siblings' shared vertices are bit-identical in float. And `lpGeom_GridPoint`.
- `xpoly.h/.c`, `lpXPoly`: faces on canonical `lpIPlane`s with material and tag; each vertex its cached homogeneous
  point, a double estimate (for bounds and early outs) and a defining triple of its faces; today's limits (128, 64,
  512). `lpXPoly_Clip` (exact, no tolerance, no shift, failure only at capacity), `FromPlanes` (the box at the grid's
  range clipped by each half-space; unbounded when a range face survives), `MakeBox` (six snapped planes),
  `FromPoly` (each float face's plane snapped through the grid point nearest its vertices' mean, then `FromPlanes`:
  the authoring path's first draft), `Round`, `ComputeMass` (doubles from the canonical floats: the thresholds' mass),
  `ComputeMassPrecise` (offsets from a grid point exact in int128, for checks), `ToPoly`, `Validate`, `SamePoint` (by
  incidence) and `Digest`.
- `xvoronoi.h/.c`, the exact Voronoi stage as a prototype (not wired in): today's sites (`lpFracture_VoronoiSites`,
  the same draws) rounded to the grid in the object frame, de-duplicated, kept only strictly inside (int64); neighbours
  by exact int64 distance; each cell clipped by `lpIPlane_MakeBisector`s, with the float loop's early out made exact
  (a bisector beyond the cell's reach, the largest site-to-vertex distance from the doubles plus one grid unit, stops
  the loop: provably no later plane cuts); vertices rounded, mass in doubles, shapes made as the float pattern makes
  them, slivers absorbed in the same three passes; `lpXVoronoi_Check` (validity, tiling from the precise masses, every
  cut face's twin on the exactly negated plane holding the same points, and their floats bit-identical).
- `lpf_bench --replay-fractures path --exact-voronoi [--repeat n] [--job k]`: every impact and grain job's float
  pattern stage (`lpFracture`, what `voronoiMs` measures) against the exact stage on the same input, each job's best of
  n summed; the parents' conversion timed apart (C5's pieces are exact already); counts, histograms, the checks, the
  phases of a run with timers per cell, the cost of a classification and of a new vertex on the exact cells
  themselves, and digests of the exact cells and of their float shapes.
- Tests (suite `geom`): `TestCanonicalRounding` (200,000 random rationals over the whole budget, vertices of random
  planes, 20,000 constructed grid ties and 9,452 float ties with their neighbours, the budget's largest and smallest
  values and the grid domain's edge, all against the 256-bit reference), `TestXClipFuzz` (3,000 random exact
  polyhedra, eight planes each, half of them through a vertex, along an edge or in a face: both halves valid, caps the
  same values in opposite orders, on-plane vertices in both caps, volumes to 1e-12; 51% of 24,000 planes touch a
  vertex, 12,250 cuts touch, 13,459 triples re-picked, worst volume error 6.8e-14), `TestXHalfSpaces` (1,500 sets
  against brute force, with repeats and pencils: 690 built, 510 unbounded, 300 empty), `TestXBuild` (boxes and
  converted float boxes), `TestRoundingCost` and `TestXClipCost` (timing); `TestInt128` gains the shift at every k and
  the conversion's bound, against the portable and 256-bit references.

### The gates

Written before the results. The laptop was quiet for the timings (no builds, 1% load); the Spark's load was 0.05.

| gate | result |
|---|---|
| G1 | `tools/build.ps1 -Test`: 11 of 11; `lpf_test --contract` passes; the catalogue check: 185 tests, 113 in the contract, no problems. |
| G2 | `tools/bench.ps1 -StrictSolver`: every rung's hash and solver hash `same` (12 rungs at 1 and 8 workers); `tools/check-fractures.ps1 -Record` writes the four recordings again byte for byte. |
| G3 | The tests pass on msvc-release, clang-cl (warnings not errors; none from the new code), a whole portable build (every suite) and the Spark's gcc 13.3 and clang 18 (every suite). The fuzz prints the same counts everywhere, and the exact cells of the four recordings and their float shapes have the same digests on all five builds (keep `5ffe071379840380`, barrage `43fb33b778959c85`, siege `65bb0cf690df103e`, town `f88a971de5cd5642`). `clang-cl --target=aarch64-pc-windows-msvc` compiles the new code on the MSVC ARM64 path. |
| G4 | Impact jobs: exact 1.68 times the float stage on MSVC, 1.78 on clang-cl (per rung 1.65 to 1.87), under 3: C9 stays where it is. Grain (plain bisectors): 1.34 and 1.48. The table below; the first measurement, with nothing tuned after it. |
| G5 | Every exact cell valid (26,033 on the four rungs), the tiling within 2.2e-15 of the parent's volume (the precise masses), every one of 128,100 cut faces an exact twin, no float mismatch, no overflow, no reject. |
| G6 | `tools/build.ps1 -Preset msvc-asan -Test`: 11 of 11 (geom 11 s); rebuilt with the final code, `lpf_test geom` again and the exact replays of the four recordings under ASan with asserts on: clean, the same checks and digests. |

### The go/no-go

Each job's best of 3, summed (ms); the same jobs on both sides: the float pattern stage of the impact and grain jobs
against the exact stage, the parents made exact beforehand and timed apart (impact: MSVC 42 ms on the four rungs,
clang-cl 33).

| rung | compiler | impact float | impact exact | ratio | grain float | grain exact | ratio |
|---|---|---|---|---|---|---|---|
| keep | MSVC | 15.96 | 27.81 | 1.74 | 0.30 | 0.40 | 1.31 |
| barrage | MSVC | 32.03 | 54.25 | 1.69 | 10.46 | 13.91 | 1.33 |
| siege | MSVC | 52.49 | 86.51 | 1.65 | 0.62 | 0.81 | 1.30 |
| town | MSVC | 13.66 | 23.48 | 1.72 | 3.06 | 4.18 | 1.37 |
| total | MSVC | 114.1 | 192.0 | **1.68** | 14.4 | 19.3 | 1.34 |
| keep | clang-cl | 12.56 | 23.48 | 1.87 | 0.21 | 0.34 | 1.59 |
| barrage | clang-cl | 25.35 | 45.08 | 1.78 | 7.90 | 11.56 | 1.46 |
| siege | clang-cl | 41.68 | 72.68 | 1.74 | 0.43 | 0.68 | 1.60 |
| town | clang-cl | 10.64 | 19.01 | 1.79 | 2.20 | 3.30 | 1.50 |
| total | clang-cl | 90.2 | 160.2 | **1.78** | 10.7 | 15.9 | 1.48 |
| total | Spark gcc 13 | 60.8 | 72.6 | 1.19 | 6.3 | 6.9 | 1.11 |
| total | Spark clang 18 | 43.8 | 70.9 | 1.62 | 5.0 | 6.9 | 1.37 |

A second pass on the quiet laptop (nothing changed in the timed code): impact 1.62 on MSVC and 1.76 on clang-cl (per
rung 1.60 to 1.84), grain 1.30 and 1.45. The grain ratio is not like for like: the float side squashes and re-planes
(Newell), the exact side clips plain bisectors of the unsquashed sites (its cells are isotropic, not the float's).
Masonry jobs that fall back to the Voronoi pattern are left out (their draws follow masonry's).

Where the exact stage spends its time (impact, the four rungs, a run with timers per cell; MSVC / clang-cl, ms):
sites (the same float draws as the float stage, then grid, de-duplication and inside tests) 37 / 32; the clips 135 /
110, of which classification about 28 / 19 (3.1 million at 9.3 / 6.2 ns), new vertices about 17 / 16 (537,000 at 32 / 30
ns, with their doubles) and the rest, bookkeeping (copying 91-byte vertices into each clip's output, face walks, the
reach, the sort) 89 / 75; rounding to floats 13 / 12.5 (13 to 20 ns a coordinate on MSVC, 3 to 5 on the Spark: MSVC's
uint64-to-double conversions); mass and shapes 17 / 14. The bookkeeping, not the arithmetic, is the larger cost.

The cells (impact and grain, the four rungs, MSVC; the same on every build): the same number of cells as the float
pattern on every rung (26,033), faces mean 8.8 to 9.6 and max 37 to 40 on both sides, histograms within a few cells;
vertices mean +0.2 to +0.4 and max 70 to 76 against 45 to 47. The extra vertices come from the parents: float parents
have vertices where four faces or more meet (barrage's impact parents: 13.9 vertices for 11.0 faces, where three faces
a vertex would give 18), and snapping their planes one by one splits each such vertex into a cluster of degree-three
vertices a few grid units apart (exact parents +11% to +30% vertices; the faces the same but 3 on siege, whose snapped
planes came out redundant). No sites were lost to rounding (no duplicate, none outside), no clip in the recorded jobs
touched a vertex (generic sites), and exact clips number about what float clips did (keep 37,287 against 37,343).

### Decisions

- **Triples by face index, re-picked; the point kept.** Only a vertex exactly on the cutting plane can lose a face of
  its triple; it takes the cap and the faces of its two cap edges, whose planes always meet in one point (the cap edges
  are never collinear). The cached point is kept as made, not recomputed from the new triple, so the two halves of a
  clip (which may re-pick differently) keep the same values; the validator checks the incidence. Planes by value
  would cost 72 bytes a vertex against 3, and C5's lpShape stores face triples anyway.
- **Cuts decided from vertex classes alone:** nothing outside, unchanged; nothing strictly inside, empty; a face kept
  only with a vertex strictly inside; its cut edge the one pair of neighbours on the plane; new vertices made after the
  face walk, once both faces of the edge are known. No case analysis beyond that.
- **Validity's orientation by volume:** consistent loops are all counter clockwise or all clockwise; the precise
  volume's sign says which (an exact per-face test would need products past the budget).
- **The prototype runs in the object frame** (the job's poly and sites moved by its centre in doubles), as C5 will.
- **Conversion snaps at k = 23** (normals within 8.4e-8 rad; axis-aligned faces reduce to unit normals).
- **Limits unchanged:** no overflow on any rung (exact cells reach 40 faces and 76 vertices).
- **Grain uses plain bisectors** in the prototype, as the brief allowed.

### For C3 to C5

- Converting float parents inflates vertices (+11 to +30%) where four faces met: C3's authoring merge should snap
  concurrent faces so they still meet (or merge near-coplanar ones); C5's fractures are exact from the start and keep
  any number of faces meeting at one point.
- The bookkeeping is 44% of the stage: a vertex pool per cell (clips append new vertices and pass indices, nothing
  copied) and `lpXPoly_Copy` of the parent per cell are C5's (or C9's arenas') easy wins; MSVC's rounding wants a
  conversion without uint64-to-double. None was tried here: the ratio did not ask for it.
- The portable path costs 7.5 times the float clip (1.9 us a clip against 0.25, TestXClipCost) against 1.9 to 2.2 on
  MSVC x64, 2.1 on clang-cl and 1.15 to 1.7 on the Spark: fine as a reference and a fallback, not as a target's main
  path.
- lpShape for C5: `lpXPoly_ToPoly` gives float planes from the integer normals (unit normal, offset in metres); the
  float shapes of the exact cells are bit-identical across the five builds.

## C3: the exact hull, authored parts made exact, the merge's bridges and the grown-plane weld test (2026-10-07)

Built beside the engine (nothing in a simulation calls it): every simulation hash is the same.

### What was built

- `src/xhull.h/.c`, **`lpGeom_Hull`**: the exact convex hull of up to 128 grid points. Incremental (beneath and
  beyond) over the points sorted (x, y, z), repeats dropped; a point strictly beyond some facet is added, one on or
  inside the hull skipped; triangles exactly coplanar across an edge merge into one face, and loop vertices where the
  boundary goes straight on are dropped, so the faces and vertices are the hull's true ones. Every decision is an
  orientation: int64 for points within `LP_HULL_SPAN64` = 1,664,510 u (25.4 m) on every axis, int128 beyond. The
  budget (in the header) is tighter than C1's 4 S^3: a coordinate at the box's low or high side gives its column of
  b - a, c - a, d - a one sign, so the determinant is S^3 times a 0/1 determinant (at most 2) and normals are at most
  S^2. Output: vertices in sorted order with their lowest input index, faces sorted by their first edge, loops counter
  clockwise from their lowest vertex, each face's normal (b - a) x (c - a) of its first corners (not reduced: the gcd
  was 37% of the hull's time) and offset in int128; a flat set, a line, a point, too many points or one off the grid
  reported as such. `lpGeomHull_Volume6` (exact), `lpGeomHull_FacePlane` (the face as a canonical `lpIPlane` when its
  primitive normal fits), `lpXPoly_FromHull`, `lpGeom_Orient`.
- **Near-coplanar faces** (`lpGeomHull_MergeFlat`, the authoring path's one tolerance): adjacent faces, least deviation
  first, join while their vertices fit a slab `LP_XPART_FLAT` = 4 u (61 um) thick normal to the area-weighted mean
  normal (deterministic doubles from the exact integers).
- **Authored parts** (`lpXPoly_FromPart`): a box takes C2's `lpXPoly_MakeBox` (six snapped planes); points go to the
  grid, through the hull and the flat merge, and each face gets a plane: its exact one when it merged nothing and its
  primitive normal fits A, else snapped at k = 23 (`lpIPlane_MakeSnappedD`, constructor c with a double normal)
  through an anchor vertex; then `lpXPoly_FromPlanes`. Anchors keep concurrent faces concurrent where they can: a
  vertex of d >= 4 faces stays one point only if every snapped face through it is anchored there, so anchors are a
  weighted independent set, greedily (most saved, d - 3, per vertex blocked first); the rest are counted as clusters.
- **Constructor e, `lpIPlane_MakeSupport`** (geom.h): a snapped normal made primitive and the least integer offset that
  holds a set of exact points (double estimates settled by classification). The bridges use it.
- `src/xmerge.h/.c`, **the merge prototype**: `lpXMerge_Pair` decides by the exact hull of the two cells' vertices
  rounded to the grid (its volume against the allowance, and no keep-out grid point strictly inside), then builds the
  piece from the cells' faces whose planes hold the other cell (exactly; they keep tag and material by provenance)
  and bridges: the hull facets no kept face explains (a kept plane holds a vertex nearest each corner, or every corner
  is within 4 u of one kept plane: a rounding sliver along a face's edge), flat-merged, each group one supporting plane
  of every vertex of both cells. The piece holds both cells by construction. `lpXMerge_Cells` is lpMergeCells' loop
  (the same pairs in the same order, today's float pre-reject) on exact cells; `lpXPoly_Contains`. `lpf_bench
  --replay-fractures path --exact-merge` runs it on every impact and grain job's exact Voronoi cells (C2's stage)
  against lpMergeCells on the same cells' float shapes, with validity, containment, counts, times and a digest.
  `lpHullVolumeLowerBound` (fracture.c) is exported for it.
- **The grown-plane weld test** (`lpXPoly_NearlyOverlap`, xpoly.h): a clipped by b's face planes each pushed out by its
  growth (the least integer t > margin |n|, exact), keeping a volume, or b by a's. A superset of distance <= margin
  (a point of A within the margin of B is strictly inside every grown plane), and, both ways round, of today's vertex
  tests; it takes more near edges (margin / sin(theta / 2) out from a dihedral theta) and corners.
- `lpWorld_SetObjectHook` (world.h): a tool's view of each object lpCreateObject makes (the test's parts).
- Tests (suite `geom`, `test/test_xhull.c`): `TestHullFuzz`, `TestHullBudget`, `TestAuthoredHulls`, `TestGrownFuzz`,
  `TestMergePieces` (mechanism), `TestHullCost` (timing).

### The gates

Written before the results. The laptop showed 3 to 6% load for the timings; another agent worked on C4 in its own
worktree, so timings are provisional.

| gate | result |
|---|---|
| G1 | `tools/build.ps1 -Test`: 11 of 11; `lpf_test --contract` passes; the catalogue check: 191 tests, 113 in the contract, no problems. |
| G2 | `tools/bench.ps1 -StrictSolver`: all 24 rows `same` (keep 8253462fa0036e93, barrage dc3c85713d8fbf85, siege b00ae8d8bf643bd3, town d4e4fb0a443a1adf, as C0). |
| G3 | `TestHullFuzz`: 10,000 seeded sets (random, lattices, coplanar, collinear, repeats, points on a coarse polytope's faces and edges, the grid's whole range; 4 to 64 points, spans 2 u to 2^24 u): 6,502 solid, 1,614 flat, 1,645 lines, 239 points; 2,703 on the int128 path; 4,166 faces of four corners or more; 38,504 input points not corners. Each against brute force (every plane through three points with all points on one side; corners in no triangle or segment of the face's other points): the same kind, vertex set, faces (normal direction, offset, corners), loops convex and counter clockwise from the lowest vertex, sorted faces, a closed 2-manifold, Euler 2, positive exact volume; and the same hull, bit for bit, from a shuffled copy. `TestHullBudget`: 200,000 orientations within S = 1,664,510 u, int64 equal to int128, 1,157 at the bound 2 S^3; 2 S^3 < 2^63 <= 2 (S + 1)^3. |
| G4 | `TestAuthoredHulls`, every part of the 12 scenes and the two templates (4,254 parts: 3,961 boxes, 293 point sets): all valid, none failed; face counts equal Box3D's quickhull's on every part (268 near-coplanar merges, slab at most 0.85 u, none needed explaining). Volume: point parts within 9.2e-5 but one template part (1.2e-4); **boxes up to 2.2e-4, 439 of them over 1e-4**, every one within half the grid's floor (a face snapped through the grid point nearest its centre moves up to 0.5 u: 2.5e-4 for a 6 cm thick box); the test asserts each part within 1e-4 or within its floor. The gate's 1e-4 is below the grid's resolution for thin parts at arbitrary float positions: see the decisions. |
| G5 | Every pair today's welding examines (bounds within 3 cm and no shared face of 1 cm^2): 1,972 pairs, both take 1,590, neither 382, only grown planes 0, **only GJK 0**; the 9,259 pairs bonded by a shared face are all taken too. `TestGrownFuzz`: 4,000 box pairs taken exactly when within the margin on every axis; 6,000 random shapes of known distance (their support points t u apart across a slab): all 2,015 within the margin taken, 151 of 3,985 beyond it (up to 2.18 margins, at sharp corners); GJK takes 2,014, today's test 2,134, none that grown planes miss. |
| G6 | The four rungs' recordings, `--exact-merge`: every merged piece valid (19,830), every cell (26,033) inside its piece exactly by classification, **0 overflows**, 0 unbounded. The table below. `TestMergePieces`: 1,500 polyhedra split in two rejoin face for face (every face of the whole holds both halves; bridges cut nothing); with a corner cut off one half they merge into pieces that hold both exactly, valid, within the whole (673 needed bridges); a keep-out point inside or too little allowance refuses each. |
| G7 | The geom suite and `--exact-merge` on the four rungs pass on msvc-release, clang-cl (warnings not errors: none from the new code), a whole portable build (and every suite there and on clang-cl), and the Spark's gcc 13.3 and clang 18 (every suite; no new warnings). Every build prints the same: the authored parts' digest `850c1f7040bfea82`, the merged pieces' digests (keep `d00e5e4ec918af8d`, barrage `c34e0f643d39995b`, siege `6b876bd453e056c3`, town `8c40c63c88e81931`) and every fuzz count. The ASan preset (asserts on): the geom suite and the four rungs clean, the same digests. |

### Authored parts

Boxes are six faces and eight vertices on both sides everywhere; the vertices column is the point parts' (exact /
Box3D). Clusters: hull vertices of four faces or more that split (vertices they became, widest spread). Shortest
edge of the point parts: inside a cluster, and between two different hull vertices.

| scene | parts (boxes) | faces exact / Box3D | point parts' vertices | merges (slab) | four-face corners kept | clusters | shortest edge | volume error: boxes (over 1e-4), points |
|---|---|---|---|---|---|---|---|---|
| walls | 42 (37) | 295 / 295 | 108 / 69 | 21 (0.54 u) | 6 of 25 | 19 (58, 0.77 u) | 4e-4 u; 163 mm | 2.1e-4 (7), 1.5e-5 |
| house | 93 (85) | 611 / 611 | 146 / 92 | 21 (0.65 u) | 8 of 36 | 28 (82, 3.9 u) | 4e-5 u; 159 mm | 1.8e-4 (15), 1.9e-5 |
| town | 1,150 (1,091) | 7,206 / 7,206 | 934 / 619 | 126 (0.68 u) | 49 of 207 | 158 (473, 3.5 u) | 1e-4 u; 143 mm | 2.2e-4 (112), 4.0e-5 |
| tower | 102 (96) | 665 / 665 | 132 / 79 | 21 (0.55 u) | 9 of 34 | 25 (78, 0.17 u) | 5e-4 u; 163 mm | 2.4e-5 (0), 1.1e-5 |
| pile | 513 (352) | 5,103 / 5,103 | 4,190 / 1,818 | 1 (0.09 u) | 397 of 1,667 | 1,270 (3,642, 8.7 u) | 5e-6 u; 16 mm | 5.2e-5 (0), 4.5e-5 |
| lumber | 81 (50) | 699 / 699 | 604 / 455 | 78 (0.85 u) | 23 of 93 | 70 (219, 6.1 u) | 6e-4 u; 144 mm | 1.1e-4 (10), 3.4e-5 |
| ruins | 22 (13) | 132 / 132 | 72 / 72 | 0 | none | 0 | 500 mm | 3.1e-5 (0), 1.3e-5 |
| yard | 34 (28) | 288 / 288 | 216 / 216 | 0 | none | 0 | 60 mm | 1.6e-4 (4), 9.2e-5 |
| keep | 1,973 (1,973) | 11,838 / 11,838 | none | 0 | none | 0 | (boxes 60 mm) | 2.2e-4 (280) |
| track | 82 (78) | 488 / 488 | 24 / 24 | 0 | none | 0 | 700 mm | 1.9e-4 (8), 8.2e-6 |
| mech | 81 (79) | 484 / 484 | 12 / 12 | 0 | none | 0 | 1.07 m | 1.9e-4 (2), 6.8e-6 |
| contraption | 79 (79) | 474 / 474 | none | 0 | none | 0 | (boxes 140 mm) | 1.7e-4 (1) |
| templates | 2 (0) | 53 / 53 | 73 / 35 | 0 | 12 of 29 | 17 (55, 0.02 u) | 2e-4 u; 70 mm | 1.2e-4 (1) |
| all | 4,254 (3,961) | 28,336 / 28,336 | 6,511 / 3,491 | 268 (0.85 u) | 504 of 2,091 | 1,587 (4,607, 8.7 u) | 5e-6 u; 16 mm | 2.2e-4 (439), 1.2e-4 (1) |

735 faces kept their exact plane, 3,835 were snapped; no face was lost and no vertex strayed. Prisms, frustums,
wedges and logs (ruins, yard, track, mech) come out with Box3D's vertices exactly; triangulated point clouds (pile's
rocks, the canopies, the cannonball) carry the clusters. The digest of the exact parts is the same on all five builds.

### The weld comparison

| scene | pairs within 3 cm | by a shared face | examined | both | only grown | only GJK | neither |
|---|---|---|---|---|---|---|---|
| walls | 75 | 51 | 24 | 24 | 0 | 0 | 0 |
| house | 292 | 213 | 79 | 55 | 0 | 0 | 24 |
| town | 3,967 | 2,807 | 1,160 | 815 | 0 | 0 | 345 |
| tower | 265 | 167 | 98 | 93 | 0 | 0 | 5 |
| lumber | 128 | 86 | 42 | 34 | 0 | 0 | 8 |
| keep | 6,296 | 5,764 | 532 | 532 | 0 | 0 | 0 |
| track | 116 | 92 | 24 | 24 | 0 | 0 | 0 |
| mech | 52 | 39 | 13 | 13 | 0 | 0 | 0 |
| ruins, yard | 40 | 40 | 0 | | | | |
| all | 11,231 | 9,259 | 1,972 | 1,590 | 0 | 0 | 382 |

Grown planes (on the exact parts, margin 1,967 u) and GJK (on the float shapes, 3 cm) agree on every examined pair of
every scene: authored parts are either touching or well apart, so the over-reach near edges and corners never shows.

### The merge prototype

The impact and grain jobs of the four recordings with two exact cells or more; lpMergeCells on the exact cells' float
shapes against the exact merge on the exact cells; each job's best of 3, summed (ms, MSVC):

| rung | jobs (keepers) | tried | hulls: float / exact | accepted: float / exact | exact refused: too full, kept out, too big | bridges: float / exact | cells out: faces, vertices (float / exact) | largest piece (float / exact) | ms: float / exact |
|---|---|---|---|---|---|---|---|---|---|
| keep | 484 (2,677) | 10,398 | 7,380 / 7,379 | 641 / 637 | 6,710, 32, 0 | 3,584 / 3,676 | 27,688 / 27,783; 40,740 / 44,753 | 40 f 54 v / 42 f 80 v | 116.1 / 132.5 (1.14) |
| barrage | 1,452 (6,304) | 13,393 | 11,165 / 11,154 | 2,731 / 2,718 | 7,806, 630, 20 | 10,334 / 10,617 | 66,772 / 67,390; 96,008 / 107,542 | 55 f 70 v / 62 f 120 v | 155.4 / 233.3 (1.50) |
| siege | 1,538 (7,688) | 28,461 | 21,155 / 21,145 | 1,859 / 1,859 | 19,195, 91, 0 | 9,883 / 10,093 | 82,782 / 82,923; 123,324 / 134,788 | 51 f 62 v / 50 f 96 v | 321.1 / 402.4 (1.25) |
| town | 500 (2,349) | 5,006 | 3,912 / 3,918 | 988 / 989 | 2,658, 271, 3 | 3,987 / 4,095 | 25,431 / 25,507; 36,567 / 40,564 | 45 f 74 v / 50 f 96 v | 52.5 / 81.7 (1.55) |

Totals, float against exact: MSVC 645 / 850 ms (1.32), clang-cl 582 / 707 (1.21), Spark gcc 271 / 345 (1.28),
Spark clang 268 / 323 (1.20), portable 641 / 1,479 (2.31). The exact side's time is the decisions (a hull per tried
pair: 98, 142, 300, 50 ms on MSVC) more than building the accepted pieces (16, 59, 47, 21 ms). The exact hull of 26
points costs about Box3D's quickhull (TestHullCost: MSVC 8.0 against 7.3 to 8.9 us, clang-cl 6.9 / 7.7, Spark 3.8 to
4.0 / 3.5 to 3.7); its faces are about a quarter of that. Accepted pieces exceed their hull's volume by 1.1e-4 at most
(the bridges' slack and the slivers left to kept faces). Decisions agree with the float merge's to within half a percent
of the accepted merges.

### Decisions

- **The hull's normals are not reduced** (the brief allowed it): a face's normal is the cross product of its first
  three corners, so it is a function of the point set alone; `lpGeomHull_FacePlane` reduces where a plane is made.
  Sorting faces by their first edge rather than their normal keeps the order canonical without the gcd.
- **Boxes take MakeBox**, not their eight corners through the hull: always six exact faces and eight three-face
  corners, while snapped corners of a rotated box are not coplanar.
- **The authoring tolerance is a 4 u slab.** Snapping coplanar float points moves each up to 0.87 u, so a face's
  facets deviate a unit or two; Box3D's coplanar merge (a few tenths of a unit to two at these sizes) keeps the same
  faces. With 4 u every scene's face counts equal Box3D's; the widest merge was 0.85 u.
- **Anchors as a weighted independent set.** Against "most faces first" it keeps 504 corners of four faces or more
  against 464, but the vertex count barely moves (6,511 against 6,517): a triangle has one anchor, so at most about a
  quarter of a triangulated hull's vertices can keep. The clusters are inherent in snapping planes through one point.
- **G4's volume bound.** Snapped through grid points (the brief's constructor), a box face lands within 0.5 u of its
  float position, which is 2.5e-4 of a 6 cm box: every part over 1e-4 is within half that floor. Meeting 1e-4 would
  take planes off the grid points (a normal snapped at k bits with the offset rounded at 2^-k u: a sixth constructor,
  volumes to about 1e-11) at the price of losing the accidental exact coincidence of faces authored at the same float
  position, which grid planes give for free and plane welding (C7) relies on. Not done; the lead's call.
  **Post hoc (the lead, 2026-10-07):** G4's 1e-4, written before the results, did not allow for the grid's floor on
  thin parts. Accepted as built: a face within 7.6 µm of where it was authored is invisible, and keeping faces on grid
  points keeps C7's exact coincidence. The gate is relaxed after the results; this note says so.
- **The merge's slivers.** Without the 4 u sliver rule, one barrage merge needed 45 kept planes and 33 bridges and
  overflowed 64 faces; most bridges were rounding slivers along kept faces' edges. Leaving a bridge out only makes the
  piece larger, so containment is never at risk (an unbounded piece would be refused, and none is).
- **Keep-out and allowance as today's**: the float pre-reject, the float allowance in double, keep-out points rounded
  to the grid and tested strictly inside the exact hull.
- **Welds both ways round**: one-sided grown planes hold distance <= margin, but not today's test of b's vertices
  against a's planes; trying both costs a second pass only on rejection.

### For C5 to C7

- **Vertex inflation**: exact authored point clouds have about twice Box3D's vertices (+87%), and exact merged pieces
  about a tenth more than the float merge's (+10% keep, +12% barrage, +9% siege, +11% town; the largest 120 vertices
  against 70). Both come from snapped planes that cannot pass through rational or off-plane points; C5's cells inherit
  them. The 128-vertex limit was reached by none, but barrage's largest piece is at 120 and 20 of its pairs were too
  big to try (more than 128 vertices together; the float cells had none): watch both at C5.
- **Micro-edges reach 5e-6 u (1e-10 m) inside clusters**, against a shortest corner-to-corner edge of 16 mm. C6's
  hulls from topology will see them: weld the physics hull's vertices (rounded floats within Box3D's linear slop), or
  measure Box3D on them first.
- **The merge's cost** is in the decisions: 60 to 75% of the exact merge is a hull per tried pair, of which the faces
  are a quarter; a decision that stops at the triangulation (volume and keep-out need no faces) and a visible-region
  walk instead of a scan of every triangle are the easy wins if the spike gate asks.
- **Welds (C7)**: the grown-plane test needs nothing but the exact parts; at C5 the comparison becomes exact against
  exact. Pieces made at run time (children against neighbours, impact.c) were not compared here.
- The object hook stays useful for C5's authored-part checks (or goes, once parts are exact in the world).

## C4: physics hulls from known topology, the Box3D side (2026-10-07)

Built beside the engine; nothing calls it yet, and every `lpf_bench` hash is the same.

- **The patch** (`extern/box3d/src/hull.c`, in PATCHES.md): `b3CreateHullFromFaces( points, pointCount, planes,
  faceSizes, faceCount, indices )` takes a plane per face and the face loops back to back (counter clockwise from
  outside) and keeps their order: vertex i is point i, face i is loop i, each face's edge starts at its loop's first
  point. The step after quickhull (layout, SOA copies, bounds, bulk properties, hash) is split off the end of
  `b3CreateHull` as `b3MakeHull` and shared, so quickhull's hulls are byte for byte what they were. It returns NULL for
  a surface that is open, not manifold (an edge used twice the same way, a twin on the same face, two fans at a point)
  or inconsistently oriented, for bad indices or points, non-unit planes, over 128 vertices, faces or edges, and for no
  volume or a centroid not behind every plane; convexity is the caller's. The bulk-property step reports degeneracy by
  its return value only (its three debug `B3_VALIDATE`s become one on quickhull's result), and `b3IsValidHull`'s
  checks are compiled in every build as `b3ValidateHull` (our presets define NDEBUG).
- **The seam:** `lpPhys_CreateHullFromFaces` (plain data in our types), `lpPhys_IsValidHull`, `lpPhys_GetHullVolume`,
  `LP_PHYS_MAX_HULL_FACES` and `_EDGES`; `lpShape_CreateHullFromFaces` gathers a shape's faces.
- **`TestHullFromFaces`** on boxes, prisms, random hulls, cut boxes and about 13,700 parts and post-bombardment pieces
  of walls, lumber, town, ruins and keep: every hull passes Box3D's checks and keeps the shape's points, planes and
  loops bit for bit; none refused within the limits; centroids as quickhull's to 6e-7 of (radius + distance from the
  origin); volumes within 1e-6 plus what float vertices an ulp off their planes leave open (two triangulations differ
  by up to FLT_EPSILON x area x farthest coordinate; the worst used 0.41 of it). Bad inputs are refused one fault at a
  time; the pinched corner only by the fan check (Box3D's own checks pass it).
- **Cost:** on 5,784 town pieces, 0.97 µs a hull against quickhull's 3.4 µs (3.6x).
- **For C6:** no face merging can rescue a big cell, so the limit is exactly V + F - 2 <= 128 edges (77 the most seen
  here, 99 on C0's rungs). Quickhull split a face a float's width off its plane in 49 of 400 cut boxes and merged
  near-coplanar faces in 4 of 5,784 town cells; hulls from faces keep the shape's faces, so hull order, contact features
  and mass properties change at C6, and the hashes with them.
- **Gates:** tests and the contract on msvc-release and clang-cl; every suite under ASan; the Spark's gcc 13.3 and
  clang 18 (every suite); CI on all 14 legs (run 37600682266, branch `m11a-ci-c4`); the bench `same` on all 24 rows;
  only `phys_box3d.c` sees Box3D.

## C2b: pure-win speed-ups before the switch (2026-10-07)

Nothing changes behaviour: every simulation hash, every recorded job's digest and every exact digest is the same.

### What was built

- **Clipping in a vertex pool** (xpoly.h): `lpXCell` is a working polyhedron whose vertices are references into an
  `lpXPool` (each point and its doubles held once); `lpXCell_Clip` copies a 2-byte reference and the triple of each
  vertex it keeps and appends the vertices it makes. A pool belongs to one job: its base is the parent's vertices, so a
  cell starts from the parent without a copy (`lpXPool_Restart`), and `lpXPool_Reserve` moves a cell's vertices down when
  the pool nears its capacity (counted; never on the rungs). `lpXPoly` stays the result and the public form
  (`lpXCell_ToPoly`): `Validate`, `Digest` and the tests see nothing new. The pool lives inside the builders (the Voronoi
  stage; `lpXPoly_FromPlanes`, and through it the merge's pieces, boxes and authored parts; the weld test), which take
  an `lpXWork` where they took a scratch polyhedron. A pool inside `lpXPoly` itself would have tied every cell of a job
  to one pool for its life (no reset per cell, no move) and changed every caller for nothing more.
- **One clip, fewer branches**: `lpXClipTopology` makes the clip's decisions for both forms. A face strictly inside is
  copied with its loop mapped, and a face across the plane with no vertex on it is made from its exit and entry edges;
  only faces touching the plane take the vertex-by-vertex loop. C2's clip is kept in `TestXClipFuzz` as the reference:
  both halves of all 24,000 clips equal it value for value, and the cell clip equals them (12,000 times after a move).
- **The bisector's gcd**: Stein's binary gcd, and no division when the gcd is 1 (a 32-bit one otherwise). A bisector
  cost 145 ns on MSVC, 15 classifications, in two 64-bit Euclid loops; 61 ns now.
- **Rounding** (int128.h, geom.c): MSVC x64 compiles a 64-bit unsigned conversion to double as a branch on the top bit,
  and `lpI128_ToDouble`'s sign as another, both as good as random on geometry's values; it now takes branchless forms
  (32-bit halves, the sign by mask). Other compilers keep the plain forms, which they compile without branches (the
  halves cost ARM64 1.5 to 3 ns a coordinate: measured and withdrawn there). A vertex converts its w once for its three
  coordinates; on x64 the grid's floor is a truncation (MSVC calls a library floor) and the half is added as an integer.
  The same bits: `TestInt128` compares the conversion with the compiler's own on 1,026,400 values (every bit length 54
  to 64 at each rounding boundary) on every path, and `TestCanonicalRounding` is unchanged.
- **The hull in two steps** (xhull.h): `lpGeom_HullTriangulate`, then `lpGeom_HullFaces`. The merge decides on the
  triangulation (`lpHullTriangulation_Volume6` and `_HoldsStrictly`, exactly the faces' values: the triangles tile the
  faces on their planes) and makes faces only for the pairs it takes (9 to 25% of those it tries). A point's visible
  triangles are found by a walk from one it sees (the last point's cone first) and then taken in slot order, so the
  triangulation is the old one slot for slot; the horizon and the removal walk that list, not every slot. `TestHullFuzz`
  checks every solid's volume and 746,240 probes (each point, a unit off it, midpoints, the mean) against the faces.
- **Jobs that split nothing** (fracture.c): the site generator's inside-by-the-margin test stops at the first face that
  refuses (`lpPoly_OutsideMargin`: the same comparisons); the Voronoi pattern copies its parent only to squash a grain,
  and the float and exact stages take room for cells only once two sites are drawn; a job whose merge leaves one cell
  that no chips will split returns before its physics hull, bonds and chips (impact.c drops it, and below two cells the
  job's digest holds no hull). The stats count one physics hull fewer for each such job.
- **`lpf_bench --replay-fractures path --whole-jobs`**: each job that leaves its piece whole, why, and its cost by stage.

### The gates

Written before the results. G4 ran on a quiet laptop (load 1 to 6%, nothing else running), twice.

| gate | result |
|---|---|
| G1 | `tools/build.ps1 -Test`: 11 of 11; `lpf_test --contract` passes; the catalogue check: 193 tests, 113 in the contract, no problems. |
| G2 | `tools/bench.ps1`: all 24 rows `same`. |
| G3 | Taken at C4's commit before any change, and after, on msvc-release, clang-cl, the portable build and the Spark's gcc 13.3 and clang 18: exact Voronoi cells keep `5ffe071379840380`, barrage `43fb33b778959c85`, siege `65bb0cf690df103e`, town `f88a971de5cd5642` (float shapes `74e8d4a62729e420`, `02e731ecb82e0e14`, `e77fa2ba425558df`, `b7891f700e4c9d75`); merged pieces keep `d00e5e4ec918af8d`, barrage `c34e0f643d39995b`, siege `6b876bd453e056c3`, town `8c40c63c88e81931`; every check clean, no pool move. All 6,946 recorded jobs replay `same` on the five builds (the float engine's changes). |
| G4 | The table below. |
| G5 | The geom suite and every other pass on clang-cl, a whole portable build, and the Spark's gcc 13.3 and clang 18; the fuzz counts, the authored parts' digest `850c1f7040bfea82` and G3's digests are the same on all of them. |
| G6 | The ASan preset (asserts on): the geom, fracture and poly suites, and the four rungs' exact Voronoi, exact merge, replay and `--whole-jobs`: clean, the same digests, every job `same`. |

### Speed (G4)

Each job's best of 3, summed over the four rungs (ms); two passes, the second in brackets.

| | MSVC before | MSVC after | clang-cl before | clang-cl after |
|---|---|---|---|---|
| exact Voronoi stage (impact and grain) | 214.3 (211.0) | 194.8 (188.9): -9 to -10% | 178.5 (178.6) | 167.8 (164.3): -6 to -8% |
| against the float stage | 1.63 (1.63) | 1.47 (1.47) | 1.75 (1.75) | 1.66 (1.66) |
| exact merge | 821.9 (815.2) | 592.8 (589.9): -28% | 681.6 (681.9) | 522.6 (523.3): -23% |
| against the float merge | 1.35 (1.36) | 0.98 (0.98) | 1.26 (1.26) | 0.97 (0.97) |
| float jobs that split nothing, every stage | 54.5 (51.2) | 43.1 (42.8): -16 to -21% | 43.9 (44.0) | 36.8 (35.8): -16 to -19% |
| of which their pattern / their hulls | 24.7 / 6.0 | 20.5 / 0.0 | 19.4 / 5.1 | 17.3 / 0.0 |
| float pattern stage, every job | 152.0 (144.2) | 147.5 (145.6): within noise | 117.0 (115.8) | 116.6 (113.9) |

By rung, the exact Voronoi stage against the float one (MSVC, first pass): keep 1.73 to 1.55, barrage 1.59 to 1.42,
siege 1.63 to 1.49, town 1.64 to 1.46; the exact merge against the float merge: keep 1.24 to 0.88, barrage 1.59 to 1.20,
siege 1.24 to 0.88, town 1.58 to 1.20. Inside them (MSVC, the four rungs): the merge's hulls and decisions 569 to 357 ms,
building its pieces 137 to 122; the Voronoi clips' cost beyond classification and new vertices 98 to 84, its sites 43
to 38. Alone: rounding a coordinate to float 20 to 12 ns, to the grid 24 to 10 (clang-cl 13 to 11, 15 to 9); a hull of
26 points 7.7 to 6.9 us (faces included). On the Spark, pinned to a big core, the Voronoi stage is flat with gcc (keep
+1%, siege -1%) and 2 to 5% faster with clang, and the exact merge takes 260 ms with gcc and 252 with clang on the
four rungs, against C3's 345 and 323.

### The jobs that split nothing

C0's jobs that left their piece whole are of two kinds. Some never split: the Voronoi pattern drew fewer than two sites
(or a radial pattern's cells held the piece in one). The others split, and the keeper merge joined every cell back into
one piece; every cell of every such job was a keeper
(none had one to eject), and the job paid for its pattern, its merge and a physics hull.

| rung | jobs | split | whole at the pattern: Voronoi, 0 / 1 site; radial, in one cell | merged back whole | whole jobs' share of job time (pattern, merge, hulls ms) |
|---|---|---|---|---|---|
| keep | 626 | 298 | 142: 39 / 103; 0 | 186 | 3.4% (2.1, 2.0, 0.7) |
| barrage | 2,853 | 1,837 | 527: 124 / 403; 12 | 477 | 7.9% (8.9, 11.5, 2.0) |
| siege | 2,427 | 973 | 889: 178 / 711; 0 | 565 | 4.3% (9.5, 5.8, 2.3) |
| town | 1,040 | 689 | 192: 68 / 124; 5 | 154 | 7.1% (3.2, 3.7, 0.7) |

The draws fail on pieces small or thin against the damage, near the impact: on barrage's whole jobs, of 95,048 inner
draws 27% fell outside the damage sphere, 37% to the density, 35% not inside the piece by the margin and 0.6% too close
to a site (330 taken); of 23,640 ring draws 99% were not inside the piece. Fewer than two sites can be proved before
drawing only when no part of the piece lies within 1.5 radii of the focus (less the margin) and at most one far site
fits: 1 job in 6,946, so no such test was built. What was built makes every job's draws cheaper and stops the
merged-whole jobs before their hulls.

### Early outs that would change behaviour (proposed, not built)

1. **A blast that ejects nothing leaves the piece whole**: a Voronoi job whose cells are all keepers stops after the
   pattern. Today such a job merges back to one piece (every merged-whole job above) or splits into keeper plates bonded
   with damaged bonds: keep 134 jobs, siege 434 (barrage 439 and town 174 counting snap, radial and masonry jobs, which
   never merge and would be left out). It would save most of their time: 88 ms of keep's 140 and 258 of siege's 414
   (at most 101 of barrage's 282, 27 of town's 106). A player would see fewer cracks: a wall or block beside a crater,
   outside the break radius, stays one piece instead of a few plates with weakened bonds, so structures hit near, not
   in, a blast end up stronger, and later collapses start elsewhere.
2. **Pieces wholly beyond the break radius are not fractured** (decided before the pattern from the parent's face
   planes: a lower bound on the distance to the impact): a part of 1 that also saves the pattern. It would spare the
   whole of 111, 147, 505 and 52 jobs on keep, barrage, siege and town (already whole today) and leave whole 50, 86, 171
   and 28 jobs that split today (29, 23, 90 and 7 ms of job time).
3. **Fewer draws where they keep missing** (say, the inner loop giving up after 32 refusals in a row): the
   never-split jobs cost about 6 us each in the pattern (0.8, 3.1, 5.4 and 1.2 ms a rung, before C2b). Now and then a
   small piece that splits in two on a late draw would stay whole. (Built at C5 as 64 draws before a loop's first
   site: "32 in a row" does far more than this says. See "C5c" below.)

### For C5

- C2 put the stage's bookkeeping down to copying vertices. Cycle counters inside the stage said otherwise: the clip's
  face walk (a branch or two a vertex, mispredicted: nearly half of a cut's cost) and the bisector's gcd (64-bit divisions)
  came first; the pool alone saved a few percent. Classification is now the largest single cost of a clip (C9's double
  filter, if the spike gate asks).
- The exact merge now costs what the float merge does; the exact Voronoi stage 1.47 (MSVC) and 1.66 (clang-cl) times
  the float stage.
- One `lpXVoronoiWork` and one `lpXMergeWork` per worker suffice: each job loads its own pool and nothing carries over
  from one job to the next.
- Not done: each bisector is made from both of its sites (a job's cache of the negations would save half, about 4% of
  the stage); the hull's point sort is about 9% of a hull.
- Stats: `hullsBuilt` no longer counts the merged-whole jobs' hulls; `lpXVoronoiStats.poolMoves` counts the pool's.

## The masonry fix: band zones (2026-11-27)

The fix the owner asked for before C5 (below, "The masonry fix"), in `lpFractureMasonry` (src/fracture.c).

### What was built

- **The plan.** It comes from the impact alone, never from the piece: its point on the wall's course grid
  (`lpFractureInput.gridImpact`, body frame), its radius (`outerRadius`) and a seed from its fields (`planSeed`:
  point, radius, energy and the world's seed). So every piece one impact refractures follows the same plan, and two
  pieces of one wall agree at their shared faces.
  - The inner oval is about the break radius, its half-width along each course drawn with ±0.35 of a brick of noise.
    Bricks whose centres lie inside it come loose; those within half the radius shatter into chips.
  - The outer oval reaches the impact's radius, clamped to 1.5 to 2.5 break radii along the wall and at least 0.75 of
    that up. Each course's band zone ends at its own head joint, 0 to 1.5 bricks past the oval on each side, so the
    zone's edge is ragged. The bands crack at head joints into bonded pieces of three to six bricks.
  - Beyond the zone nothing is cut but what convex pieces need. The column the zone stands in is cut from the blocks
    either side of it (when more than a brick of the piece is left there), on a head joint of the even courses. The
    plates above and below the zone are cut from the column. No seam runs from the zone along the wall.
  - Every cut is on the grid: bed joints, head joints, and the column's sides. So C5 can move them to exact planes
    (geom.h, constructor c) unchanged.
- **Over the cell limit**, nothing is lost. The plan counts its cells first. If they are over 128, each course with
  loose bricks becomes one cell (`LP_SITE_REFRACTURE`); if the rows are still too long, every course of the zone does.
  These cells keep the parent's depth. Their bonds take no damage and are marked with the impact. The same impact
  refractures them at once, as its next wave through `lpFractureCandidates`; past the step's job budget, the rest waits
  in the deferred queue. A single course fits: no chips, then loose bricks in groups of up to 8.
  - A zone taller than 96 courses falls back to the impact pattern, which no blast on the scenes' walls reaches.
  - Cells of the plan are never crumbs.
- **Volume by rule** (`lpFractureStats`): `dustVolume` (ejecta under the particle volume), `sliverVolume`,
  `noHullVolume`, `droppedVolume` (with `cellsDropped`; an assert in masonry, which counts its cells) and
  `cellsRefractured`. `lpf_bench --check-fractures` prints them as "volume to dust by rule". The job snapshot is
  version 2 (the three plan fields).
- **Seam damage** was already taken at the seam's centroid (`lpImpactDensity` at `cb.contact.centroid`). With the plan
  local, a masonry seam never runs far from its zone.
- **The contract**: catalogue F19, "a blast's effects stay local" (`TestBlastStaysLocal`, sheet
  `docs/catalogue/F19.png`, script `scripts/masonry_local.txt`). It uses a 40 m brick wall in a calm world, with a
  grenade 12 m from each end.
  - Half a second after the second grenade, the first's pieces and the bonds between them (contact, joint, health)
    are bit-identical to a control run without it: 71 of 71 pieces and 164 of 164 bonds.
  - Two seconds on, after the stress checks have judged both blasts, every cut face lies within 4 m of a blast along
    the wall (528 cut faces, 0 far). The wall sampled every 0.5 m beyond that is still held by standing pieces.
  - The old pattern fails it: 135 of its 173 cut faces are far from both blasts.

### Numbers

- walls (`check-fractures.py`):
  - Masonry's worst tiling error is 7.3e-09 (was 0.229, job 7), with 4 sibling faces unmatched (was 77). No job is off
    by more than 1e-3.
  - 237 jobs (127 masonry; was 148 and 34), and 16 cells left for refracturing.
  - Volume to dust: ejecta 8e-06 m³ and slivers 3.8e-04 m³; no hull failures, degenerate cells or drops.
- barrage: 688 masonry jobs (was 400) and 320 cells refractured. Masonry's worst tiling error is 5.8e-05 (was 6.1e-07):
  float clips of the bands' long cuts, still under 1e-3, and gone with C5's exact planes.
- Hashes change on walls, town, barrage, yard and track, which are the rungs with brick walls. 1/4/8 workers agree.
  Speed: walls +6 to +20%, barrage +15 to +32% (its stress check: more bonded bands to solve), and the rest unchanged
  (docs/perf-log.md, 2026-11-27).
- What a player sees (walls_demo, the sandbox):
  - A grenade leaves a round, stair-stepped hole with loose bricks falling out of it, and the rest of the wall stands
    whole.
  - The tick-140 cannon strikes the wall's top edge. Its oval, cut by the edge, takes a V of bricks down to the first
    hole: 6 bonds broken by the blast and 29 by stress over the next 7 ticks, all within 2.33 m of the impact (its
    radius is 2.3 m).
  - Before the fix, that wall had already lost its upper courses as sliding slabs, and the cannon's shot went into
    the stone wall behind.

### For C5

- The plan's planes are bed joints, head joints and the column's sides, all with snapped normals. C5 swaps
  `lpKeepBehind` for the exact clip without touching the plan.
- The plan's noise is drawn per course from `planSeed` and the course index (PCG32, one draw per statement), so it
  carries over.

## C5: exact fracture in the engine (2026-11-27)

The switch, in commits that each say which hashes they change: C5a the grain's axis, C5b1 exact shapes on the pieces,
C5b2 the exact job, then the early outs: C5c the site draws that give up and C5d fracture under load (both below),
a speed pass that changes no hash, and the merge's bound on a piece's edges. "C5 closed" below has the whole against
where it started.

### What was built

- **C5a (d04a350): the grain's axis.** |g_i| <= 16, Q = 64, snapped once per piece when its object is made
  (`lpGeom_SnapAxis`), kept on the piece, inherited by its cells and hashed.
- **C5b1 (a98520b, 38966e1): exact shapes on the pieces.** An `lpShape` can carry its exact form: its faces' integer
  planes and each vertex's three faces (`lpShape_CreateExact`, `lpShape_ToXPoly`). Authored parts are made exact when
  their object is made (`lpXPoly_FromPart`; a spawn copies its template's shapes). 4252 authored pieces of the scenes:
  none in floats, none invalid. Shape memory 398 to 585 bytes on average.
- **C5b2: the job.** `lpFracture_RunJob` cuts a piece that has its exact form with exact clips only (`src/xpattern.c`,
  `lpXFracture`):
  - impact and grain: the exact Voronoi stage (`lpXVoronoi_Run`). A grain job makes its metric from the piece's snapped
    axis and the material's stretch, puts its sites on the metric's lattice and cuts with metric bisectors;
  - masonry: fracture.c's plan untouched (`lpMasonryPlan_Make`), its joints as planes with a snapped normal through a
    grid point of the joint; `lpKeepBehind` is replaced by the exact clip on both sides of a joint;
  - radial: the wedges' sides are planes about the piece's snapped axis through the grid point nearest the impact, so
    they meet in one line exactly; the rings have snapped normals;
  - snap, and the chips of ghost cells: planes with a snapped normal (about the snapped axis for wood and glass chips);
  - the keeper merge is C3's `lpXMerge_Cells` for the Voronoi patterns (masonry, radial and snap never merged);
  - cells come out in the body's frame with their exact form, so their children fracture exactly in turn.
  Each worker has its own scratch (`lpFractureWork`, 1.1 MB, made on a worker's first job;
  `lpTaskPool_ParallelForWorkers` tells a call its worker). A job's snapshot carries the piece's planes and triples
  (version 3, at most 8192 bytes).
- **The checks judge exact cells on their exact form** (`src/fcheck.c`): tiling from exact volumes, overlap by exact
  clips, validity by `lpXPoly_Validate`, containment by classification, a cut face against its neighbours by incidence
  (its twin: the same points) or by exact area (covered by several: T-junctions), and whether a face is a cut face by
  its plane against the parent's planes (the float test's 10 um is less than a float plane's rounding at 120 m).

### What stays in floats, and why

- **The draws and the plan** (Voronoi sites, wedge angles, ring radii, tilts, chip planes, the masonry plan and its
  noise): they are choices, not geometry. Any deterministic choice will do, and each is rounded to the grid before it
  cuts.
- **The fates of cells** (keeper, ejecta, dust; the merge's volume allowance): read from the cells' canonical floats,
  which every machine has bit for bit (each the float nearest an exact point).
- **A piece with no exact form**: one that reaches past 128 m in its body's frame keeps its float shape and breaks with
  the float patterns, clips and merge, counted (`floatJobs`; none in any scene). `TestFractureAtRange` breaks pieces of
  all four patterns 120 m out exactly (0 violations, the farthest vertex at 123 m) and one reaching to 130 m in floats.
  (Until C8b, 2026-11-28: there is no such piece now, an object with a part past the range is refused when it is
  made, and the float patterns, clip and merge are deleted.)
- **Physics hulls** (quickhull of the cells' floats, until C6), **welds** (GJK, until C7), **bonds by contact**
  (`lpShape_Contact`, for cells without shared tags), **render meshes**.

### Two rules that C5b2 added

- **A cell under 0.1 mm wide gets no physics hull and turns to dust** (`lpShape_IsThin`, `LP_HULL_MIN_WIDTH`): a rule
  that removes volume, counted by cells and by volume (`hullFailsThin`, `thinVolume`; `--check-fractures` prints both).
  No rung made one (0 cells on walls, keep, barrage, siege, town).
- **A masonry joint within 30 um of the piece's surface does not cut** (`LP_XPATTERN_THIN`, decided exactly on the
  piece's vertices). The plan puts joints where a wall ends, in floats; the float clip's 20 um tolerance took such a
  joint for the face, and the exact clip shaved a slab half a micrometre thick off the wall.

Both came from one hang: Box3D's quickhull never returned for slabs micrometres thick, or crashed (an eighth of the
thin shapes of a fuzz). It is patched since (`extern/box3d/PATCHES.md`: it returns NULL), and the fuzz
(`lpf_test --fuzz 4000000 poly TestQuickhullThin`) gives the guard's margin: of solids 32 um to 0.1 mm wide 1.1% get
no hull, of 746,834 solids of 0.1 mm or more, none. A cell of 0.1 mm or more whose hull fails all the same is dust by
no rule: counted apart (`hullFailsLarge`, `hullFailsOther`, `hullFailVolume`; `--check-fractures` prints them) and 0 on
every rung.

### The checks (`tools/check-fractures.py`, 600 ticks, 1 and 8 workers agree)

| rung | violations before (C5b1) | after | tiling, worst relative error | overlaps | cut faces: twinned / covered / near / unmatched |
|---|---|---|---|---|---|
| keep | 30466 | 0 | 1.2e-15 | 0 | 18460 / 0 / 0 / 0 |
| barrage | 89175 | 0 | 1.8e-15 | 0 | 56566 / 14187 / 0 / 0 |
| siege | 79621 | 0 | 1.7e-15 | 0 | 49876 / 0 / 0 / 0 |
| town | 27862 | 0 | 2.0e-15 | 0 | 17430 / 6073 / 0 / 0 |

No float clip, no plane shift, no clip out of room, no plane refused, no job in floats (37819, 121410, 99570 and 40704
exact clips). That is C8's exit check on these rungs. What the validators cannot see until C6 and C7: the physics
hulls are still quickhull's (it welds vertices up to 49 um apart: `TestHullFromFaces` measures the shaving), and welds
between pieces are still GJK's.

### Speed (Spark, gcc 13, 600 ticks)

Base is c897ee8 (floats throughout), head is C5b1 with the fixes before C5b2.

Recorded jobs replayed alone (`--replay-fractures --repeat 3`, each build on its own recording; job CPU ms summed):

| rung | build | jobs | cells out | pattern | merge | hulls | total | per job us |
|---|---|---|---|---|---|---|---|---|
| walls | base / head / C5b2 | 237 / 275 / 362 | 1656 / 1844 / 1913 | 2.2 / 3.1 / 4.3 | 3.3 / 6.8 / 6.3 | 2.2 / 2.8 / 3.3 | 8.3 / 13.3 / 14.7 | 35 / 48 / 41 |
| keep | | 626 / 668 / 653 | 2699 / 2807 / 2769 | 10.6 / 11.6 / 14.1 | 49.6 / 54.0 / 42.7 | 8.6 / 9.4 / 10.2 | 69.5 / 75.8 / 67.9 | 111 / 114 / 104 |
| barrage | | 3165 / 3573 / 3740 | 20046 / 21591 / 21237 | 27.2 / 31.7 / 47.8 | 57.7 / 64.5 / 89.6 | 23.0 / 26.1 / 33.6 | 113.8 / 128.8 / 179.3 | 36 / 36 / 48 |
| siege | | 2427 / 2342 / 2477 | 7742 / 7586 / 8000 | 34.0 / 33.5 / 44.6 | 147.6 / 143.7 / 124.8 | 25.6 / 25.0 / 31.3 | 209.2 / 204.2 / 202.8 | 86 / 87 / 82 |
| town | | 850 / 824 / 914 | 8168 / 7728 / 7859 | 7.7 / 7.6 / 12.4 | 15.5 / 13.3 / 22.3 | 7.2 / 7.0 / 9.5 | 33.1 / 30.5 / 47.7 | 39 / 37 / 52 |

The stone rungs cost what they did (keep -10%, siege -1%: the exact merge is cheaper there); the town's rungs cost a
third to a half more per job (barrage +33%, town +41%). By pattern (barrage, us a job, head to C5b2): impact's pattern
21 to 26 and merge 45 to 57, grain's pattern 15 to 18 and merge 20 to 38, masonry's pattern 6.3 to 8.6. A profile of
town's jobs puts a fifth of the time in rounding vertices to their canonical floats (Voronoi cells are rounded, then
the merged pieces again), an eighth in the merge hull's flats and a sixth in quickhull; and parents carry more vertices
than they did (17.9 against 14.5 on barrage's impact jobs: see "For C6").

The ladder, step avg ms. A rung's step time moves by a tenth or more when anything moves a fragment by a micrometre
(more or fewer contacts awake), so each rung was run at seven fragment scales within 3e-5 of 1, and the medians
compared (range in brackets, C5b2's):

| rung | 1 worker: base / head / C5b2 | 8 workers: base / head / C5b2 |
|---|---|---|
| walls | 0.51 / 0.53 / 0.56 (0.50 to 0.71) | 0.48 / 0.49 / 0.50 (0.45 to 0.64) |
| keep | 3.57 / 3.67 / 3.55 (3.51 to 3.66) | 2.98 / 3.03 / 2.99 (2.88 to 3.02) |
| barrage | 6.74 / 6.28 / 6.24 (5.66 to 7.21) | 4.34 / 4.34 / 4.48 (4.17 to 4.79) |
| siege | 9.39 / 9.23 / 9.55 (9.32 to 10.93) | 6.18 / 6.04 / 6.13 (6.00 to 6.43) |
| town | 2.00 / 1.91 / 2.09 (1.97 to 2.37) | 1.69 / 1.65 / 1.79 (1.70 to 1.90) |

Within 6% of base everywhere but walls at one worker (+10%, inside its own range of 0.44 to 0.61 on base). The ladder
as recorded (`bench/timings/spark-d683.json`, best of 3 at scale 1) is one sample of those ranges: town reads +19% there
because that run keeps 42% more contacts awake, and 1.97 to 2.37 across the seven.

### Found on the way (each its own commit before C5b2, or part of it)

- **A detonator below `hitSpeed`** (3a681a7) and **a structure under a rolling wheel** (6f72c2b): two engine bugs that
  C5b1's micrometres uncovered.
- **A joint a hair over its limit** (ef3f8b1): strain grew by the utilization less one, so a joint at 1.00024 creaked
  for 69 s with its structure unsettled; it now strains by at least 1/300 a check.
- **S5, the felled tower** (1666969, and C5b2's ten shots): with six shots the tower came down in three runs of four in
  every build back to before 11a (each shot moved up to 4 cm: 40 of 54 on base, 89 of 108 on head, 76 of 108 on C5b2),
  so the cut became ten shots and the limits were set from 108 perturbed runs (the catalogue's rule on perturbation).
- **Fast rubble is `lpShove`**, not cells pushed apart at birth: light rubble in the way of a falling block is set to
  1.1 times the block's speed where the rubble lies. On the tower a body passed 25 m/s in two runs of three in every
  build (the most 46 m/s), each one rubble that had lain still for seconds. Cells that overlapped at birth would be
  pushed apart in their first ticks, and the largest gain in speed in a body's first three ticks went down or stayed,
  base to C5b2: walls 5.6 to 2.1 m/s, town 6.3 to 4.3, tower 5.8 to 4.3, barrage 9.2 to 6.0, siege 3.8 to 3.1, keep
  3.3 to 3.1, lumber 2.1 to 1.0, ruins 1.8 to 1.6, track 4.5 to 4.6, mech 1.1, pile 1.1 to 1.6, yard 0.6 to 1.0.

### C5c: site draws that give up (option 3, 2026-11-28)

**The rule.** Each loop of the site generator (inner, ring, far) gives up when its first 64 draws place no site
(`LP_SITE_FIRST_DRAWS`). A loop that has placed a site runs its attempts out as before. A count, so the same on every
machine; both the float and the exact Voronoi and grain stages draw their sites here.

**Why not "32 refused in a row"**, as the note of 2026-10-07 had it. The generator refuses most draws by design: its
1/d density thins them toward the rim, and a draw must fall inside the damage sphere and inside the piece by a margin.
The keep takes 145,413 draws for 3,524 sites, 41 a site. So 32 misses in a row come up in jobs that are doing well, and
the rule as written is not a corner cut but a coarser fracture. Four rules on the jobs recorded at C5b2 (keep, barrage,
siege, town; each job replayed alone, best of 3, against no rule):

| rule | jobs that differ | cells out | job CPU |
|---|---|---|---|
| A. 32 refused in a row | 52% / 39% / 48% / 29% | -43% / -19% / -57% / -10% | -64% / -51% / -69% / -46% |
| B. 128 refused in a row | 9% / 13% / 15% / 8% | -3.5% / -3% / -9% / -1% | -9% / -8% / -11% / -3% |
| C. 32 draws before a loop's first site | 15% / 16% / 17% / 12% | -7% / -6% / -15% / -2.5% | -4% / -11% / -15% / -6% |
| **D. 64 draws before a loop's first site** | 4% / 8% / 6.5% / 5% | -2% / -2.6% / -5% / -1% | -1% to -4% |

D was taken (the lead, 2026-11-28). A is half the fracture for a third of the cost: a real offer, but a look, not an
early out (see "What is left").

**What D does.** On the jobs recorded at the commit before it (600 ticks, the same jobs with the rule and without):

| rung | jobs | split nothing, without -> with | of them fewer than two sites | loops that gave up | draws |
|---|---|---|---|---|---|
| walls | 262 | 82 -> 83 | 59 -> 61 | 28 | 19,452 |
| keep | 641 | 336 -> 346 | 138 -> 160 | 97 | 131,328 |
| barrage | 3604 | 1309 -> 1435 | 789 -> 986 | 717 | 514,554 |
| siege | 2467 | 1476 -> 1552 | 873 -> 1005 | 635 | 567,862 |
| town | 1155 | 339 -> 364 | 171 -> 216 | 158 | 137,559 |

So 1, 10, 126, 76 and 25 jobs that split now leave their piece whole (0.6 to 8% of the jobs that split): small pieces
at a blast's rim that used to get their second site on a late draw. More jobs than that stop at the pattern, because
some of them used to make two or three cells that the merge put back together. The time it buys is small, 3 to 4% of
the replayed job time (the perf log), because a job that draws no site was already cheap: what a rim piece costs is its
merge, which is option 1's business.

**The test** (`TestSiteDrawsGiveUp`): a pane too thin for a site stays whole as it did, for a tenth of the draws
(8,600 against 91,100 over 50 seeds); a slab broken well, by impact and along its grain, makes the same draws and the
same sites to the bit with the rule and without (200 jobs, 8,604 sites), and the rest of a job is a function of those.

**Hashes** change on the rungs with Voronoi or grain jobs (walls, town, pile, lumber, tower, keep, barrage, siege:
state and solver); ruins, yard, track and mech keep theirs. `--check-fractures` stays at 0 violations on the four
rungs. A run's totals move far more than the rule does (the town's 1155 jobs became 771): one job that differs early
changes what stands and what is hit after it, the chaos every hash-changing commit of C5 shows; the medians over seven
fragment scales are in the perf log.

### C5d: fracture under load (options 1 and 2, 2026-11-28)

**The setting.** `lpWorldDef.fullFractureJobsPerStep` (N, 16 by default; part of the session, so machines that play
together must agree on it). A step's first N fracture jobs break their pieces in full. Past them the step is under
load, and two rules leave a piece whole where a blast would throw nothing out of it:

- **Nothing thrown out** (option 1; in the job): the pattern runs, and when no cell has its centroid inside the break
  radius the job stops. In full, such a job's cells all stay on the piece, merged back into one or as plates with
  damaged bonds between them; the merge, the hulls and the bonds are most of what it costs.
- **Out of reach** (option 2; before any job): the whole piece lies beyond the break radius, by the signed distance
  the pieces are sorted by (a lower bound on the true distance), so no cell of it could be thrown out. No job at all.
  It is option 1 decided early, and changes nothing that option 1 would not.

Either way the piece gets a mark: `lpPieceInfo.weakened`, a byte that counts the blasts that left it whole, stops at
255, is inherited by the piece's fragments and is part of the state hash (it sits in a byte of the piece's hash
element that was zero, so a world that is never under load hashes as before). Nothing in the engine reads it: it is
for a game to show (cracks in the texture, placed from the impact the game saw) or to act on. The bonds around a piece
left whole take the blast's damage as they always did (`lpDamageBonds` is not part of the job), so nothing more was
added for them. Only the impact and grain patterns have these rules; a snap, a pane and masonry cut in full always.
**What a blast throws out is the same under load as in full, to the bit**: a job with ejecta runs to its end
(catalogue F21, `TestBlastUnderLoad`).

**The rung, and who gets the full jobs.**
- A job's rung is fixed serially, from the ordered list of its impact's pieces and before any job of that impact
  runs, from counts every machine has. For lockstep that is the same as goals.md's "fixed at the start of a tick"; it
  is finer (a step is not all full or all cheap), and the nearest pieces go first.
- Every job launched in full counts toward N, whatever its pattern (a snap or a masonry job is load too). A job
  under load does not.
- **Several impacts in one step share N by distance rank**: one job each in impact order, round after round
  (`lpPlanImpacts`, `lpShareFullJobs`; two blasts and N = 6 give three each). An impact changes the pieces the next
  one finds, so the plan counts each impact's pieces as the world is when the impacts begin (one more query and
  distance per piece, only when a step has two impacts or more); an impact may use its share, what the ones before it
  left, and what the plan had over. Nearest-first per impact in impact order would give the first impact everything.
- **Deferred work.** Jobs deferred from an earlier step by `maxFractureJobsPerStep` were past N when their impact
  happened: they stay under load and take nothing from the step's N (and most of them, the farthest pieces of a large
  blast, are out of reach and never become a job). A snap the stress check deferred is a job in full like any other
  and counts. Masonry's bands that are refractured in the same step are full jobs of their impact and count against
  its share.
- N = 0: every step is under load. N at `maxFractureJobsPerStep` (48) or more: never.

**What it does at the default** (N = 16; 600 ticks; the counts are the same on every machine):

| rung | steps under load | pieces past the full jobs | left whole | of them out of reach | marked at the end (1 / 2 / 3 / more) |
|---|---|---|---|---|---|
| walls | 6 | 53 | 11 | 3 | 41 / 0 / 10 / 0 |
| keep | 14 | 168 | 139 | 62 | 160 / 12 / 0 / 0 |
| barrage | 62 | 916 | 182 | 59 | 391 / 51 / 15 / 0 |
| siege | 42 | 887 | 609 | 315 | 634 / 126 / 18 / 5 |
| town | 10 | 199 | 11 | 5 | 42 / 0 / 0 / 0 |
| tower | 4 | 36 | 16 | 10 | 12 / 2 / 0 / 0 |
| pile | 20 | 319 | 221 | 86 | 532 / 73 / 44 / 2 |
| yard | 1 | 20 | 4 | 0 | 8 / 0 / 0 / 0 |

(More pieces carry a mark than were left whole where marked pieces broke later: their fragments inherit it.) At
N = 0: 74, 51, 392, 148, 178, 108 and 48 steps under load on walls, keep, barrage, siege, town, tower and pile, and
48, 322, 575, 1109, 82, 229 and 388 pieces left whole.

**What it costs and saves** (Spark, clang 18; step ms, medians of seven runs at fragment scales within 3e-5 of 1;
never / N = 16 / 8 / 4 / always):

| rung | avg, 1 worker | worst tick, 1 worker | avg, 8 workers (never / 16 / always) | worst tick, 8 workers |
|---|---|---|---|---|
| walls | 0.48 / 0.50 / 0.47 / 0.46 / 0.45 | 5.6 / 5.7 / 5.7 / 3.9 / 3.1 | 0.46 / 0.45 / 0.39 | 3.8 / 3.9 / 2.5 |
| keep | 2.80 / 2.97 / 2.32 / 2.23 / 1.91 | 14.8 / 15.8 / 11.4 / 9.2 / 9.6 | 2.20 / 2.20 / 1.79 | 8.5 / 8.1 / 6.6 |
| barrage | 5.00 / 5.54 / 5.35 / 5.11 / 4.99 | 13.1 / 12.2 / 11.4 / 11.0 / 11.2 | 3.70 / 3.71 / 3.40 | 8.6 / 8.6 / 7.8 |
| siege | 8.89 / 7.47 / 6.72 / 6.13 / 5.46 | 28.5 / 19.4 / 19.2 / 19.3 / 17.3 | 5.24 / 4.51 / 3.55 | 16.4 / 11.5 / 9.9 |
| town | 1.51 / 1.50 / 1.45 / 1.44 / 1.37 | 7.8 / 6.2 / 5.0 / 4.8 / 4.7 | 1.34 / 1.35 / 1.20 | 5.1 / 4.8 / 4.7 |

At 2 workers (never / 16 / always): keep 2.53 / 2.45 / 1.84 (worst 11.2 / 10.2 / 7.3), barrage 4.39 / 4.41 / 4.05
(10.1 / 9.6 / 8.5), siege 6.64 / 5.65 / 4.29 (21.4 / 14.2 / 13.0), town 1.51 / 1.50 / 1.34 (7.1 / 5.7 / 5.2). The
default takes a third off the siege's worst tick and a sixth off its average, and does little where one blast a step
makes fewer than 16 jobs (the keep's blasts make 13 on average): there the rim pieces are among the first 16. Most of
the saving is not the jobs but what they no longer make: the keep's pieces peak at 4231 never under load, 3902 at the
default and 3282 always under load, and physics follows (1.48, 1.57 and 0.92 ms a step).

**What it looks like.** Contact sheets of the barrage and the siege after 300 ticks and of the keep's front after one
cannon shot, never under load, at the default and always under load (looked at, not committed): the craters are the
same, and a block cracked into plates cannot be told from a whole one on a flat-shaded wall. What differs shows
later: always under load, less of the wall around a crater comes down (the keep's wall has fewer loose plates on it
and less rubble at its foot after 300 ticks), because a block that was never cut has no plates to shed.

**Could option 1 be the only behaviour?** The evidence for: with N = 0 as the default every contract test passes
(116 of 116; the two tests that fail are ones that set a step's job budget to 1 and expect jobs to wait); a blast's
ejecta are the same to the bit; the worst tick falls by a third to a half on stone (keep 14.8 to 9.6 ms, siege 28.5
to 17.3, walls 5.6 to 3.1) and the average by a third (keep, siege); nothing is lost that a still picture shows.
Against: the fracture count halves on stone (the keep's fractures over the run 305 to 142, the siege's 866 to 474),
so a wall hit near, not in, a blast stays one block where it used to end as plates with damaged bonds, structures
around a crater are stronger, and later collapses start elsewhere; a game that wants the rim to crumble on a second
hit has only the bonds between pieces for it (they do take the damage), not cracks inside them. A middle course is a
small N (4 or 8: most of the worst-tick gain on the keep and the town, half of the siege's average gain). The owner's
call; C5 ships N = 16 as agreed, which is "under load" only when a step holds more than one blast's worth of jobs.

**Hashes.** Every rung with a step past 16 jobs changes, state and solver: walls, town, pile, tower, yard, keep,
barrage, siege. Lumber, ruins, track and mech never reach 16 jobs in a step and keep theirs, and at N = 48 every rung
has the hash it had before this commit (the mark is a zero byte, the plan does not run).

### The speed pass (2026-11-28; no hash changes)

C5b2 left the town's rungs a third to a half dearer per job than floats. Five changes, each giving the answers it gave
(all 24 hashes of the ladder identical, state and solver; every recorded job replays to the same digest):

- **A refused merge is not asked again.** The merge loop asks about pairs of neighbours again after every merge that
  is taken, though only the merged cell has changed. Each cell now has a number that is renewed when it merges, and a
  pair that the bound or the hull refused is remembered with its two numbers (`lpXMergeWork.refused`); asked again
  with both cells as they were, it is refused without the hull (`lpXMergeStats.repeated`: 441 of 1343 pairs on
  walls, 3702 of 9604 on keep, 3578 of 12414 on barrage, 8727 of 22774 on siege, 496 of 2221 on town). A refusal for
  size (xpoly's limits) is not remembered. With asserts on, every remembered refusal is asked anyway and must refuse.
- **The hull's points come sorted.** The exact hull sorts its points by x, y, z; each cell's grid points are now
  sorted once, when they are made, and a pair's two lists are merged (`lpGeom_SortPoints`,
  `lpGeom_HullTriangulateSorted`, `lpXMerge_PairSorted`).
- **The pre-reject bound keeps each cell's face areas** (`lpXLowerBound`: bit for bit `lpHullVolumeLowerBound`'s
  value, the areas made once per cell and its loops turned inside out).
- **Rounding from the ratios an `lpXPoly` already keeps.** Rounding to floats and to the grid was filtered since C2b
  (the double quotient decides unless it is within 2^-45 of a boundary), so the cost left was the int128 to double
  conversions and divisions; a polyhedron keeps those quotients for each vertex (`approx`), and
  `lpIVertex_RoundToFloatFrom` and `lpIVertex_RoundToGridFrom` start from them: 8.7 to 6.1 ns a vertex.
- **A double filter in front of the exact side test.** `lpIVertex_ClassifyFrom` (geom.h): from the same ratios, in
  doubles, s = n.r - d and m = sum of |terms|; the error of s is below 1.63 2^-50 m (derived in the header), so when
  |s| > 2^-47 m its sign is the exact sign, and anything nearer the plane falls back to `lpIVertex_Classify` on
  int128. Used by both clips, the merge's "this plane holds the other cell" and the patterns' inner and outer tests.
  The answer is the exact one by the bound, never a different rule: with asserts on, every fast answer is checked
  against the exact one (the ladder's nine scenes run that way, none fired), and `TestSideFromRatios` does it for
  60,000 vertices, half of them placed within a few units of a plane.

Tried and dropped: stopping the hull as soon as its volume passes the allowance (a pair that is too full passes it
after nine tenths of its points, so there is nothing to save), a faster start for the hull's point location (2.3 tests
an insertion already), and skipping `lpPlanImpacts` for impacts too weak to break anything (C5d's plan costs 15 us a
step on the keep, 45 on the barrage and 78 on the siege: half a percent of a step).

Recorded jobs replayed alone (`--replay-fractures --repeat 5`, best of 3 rounds, Spark, gcc 13; job CPU ms summed;
base is c897ee8 on its own recording, C5d and the speed pass on C5d's):

| rung | jobs base / C5d | pattern base / C5d / now | merge | hulls | total | now against base |
|---|---|---|---|---|---|---|
| walls | 237 / 342 | 1.9 / 3.7 / 3.4 | 3.0 / 6.7 / 5.4 | 2.1 / 3.1 / 3.0 | 7.5 / 14.2 / 12.5 | +67% (per job +16%) |
| keep | 626 / 553 | 9.9 / 11.7 / 10.0 | 48.0 / 31.5 / 21.6 | 8.5 / 8.2 / 8.0 | 67.3 / 52.0 / 40.2 | -40% |
| barrage | 3165 / 3254 | 23.0 / 35.4 / 32.1 | 52.6 / 57.5 / 47.9 | 21.6 / 26.6 / 26.7 | 102.3 / 126.6 / 113.2 | +11% |
| siege | 2427 / 2001 | 30.2 / 32.1 / 27.9 | 137.3 / 68.2 / 47.6 | 24.0 / 20.5 / 19.8 | 193.3 / 122.4 / 96.6 | -50% |
| town | 850 / 768 | 6.6 / 7.7 / 6.7 | 14.1 / 10.7 / 9.1 | 6.7 / 6.1 / 6.1 | 29.7 / 27.5 / 24.6 | -17% |

Never under load (`--full-jobs 48`, the like-for-like comparison with base; C5d / now): walls 10.2 / 9.0 (290 jobs:
31 us a job, base's 32), keep 65.7 / 51.4, barrage 125.3 / 108.5 (+6% on base), siege 175.6 / 136.7, town 30.9 / 27.5.
The speed pass takes 11 to 23% off C5d's jobs, and exact fracture now costs what floats did or less everywhere but
the barrage, whose pattern stage is the difference (23.0 to 32.1 ms: the exact clip of masonry and of wood along the
grain, on parents that carry more vertices than float ones did) with the hulls (21.6 to 26.7: quickhull on cells with
vertex clusters, which C6 replaces).

**Walls' 342 jobs against 237** is the spread of a chaotic rung, not a rule: over seven fragment scales within 3e-5 of
1 the walls make 237 to 303 jobs on base (median 264) and 233 to 342 now (median 278; 233 to 305 never under load,
median 280), and scale 1 happens to be base's fewest and our most. What did move is the mix: impact-pattern jobs 69
to 144 (median 98) on base and 77 to 171 (median 117) now, snaps 8 to 16 (median 11) against 4 to 9 (median 5; the
strain floor). The per-job rise at scale 1 (31.6 to 36.5 us) is that mix: half of this recording's jobs are impact
jobs, which carry the merge, against a third of base's.

The ladder, step ms at 1, 2 and 8 workers, medians of seven fragment scales (base / C5d / now; worst tick in brackets):

| rung | 1 worker | 2 workers | 8 workers |
|---|---|---|---|
| walls | 0.51 / 0.57 / 0.56 (3.3 / 6.5 / 5.4) | 0.49 / 0.55 / 0.57 (3.2 / 4.6 / 4.9) | 0.46 / 0.52 / 0.52 (3.2 / 5.0 / 4.1) |
| keep | 3.63 / 3.36 / 3.34 (17.4 / 16.3 / 14.6) | 3.23 / 3.07 / 3.15 (12.3 / 11.8 / 11.2) | 2.96 / 2.94 / 2.92 (10.5 / 9.6 / 8.9) |
| barrage | 6.85 / 6.71 / 6.65 (15.4 / 14.0 / 13.9) | 5.20 / 5.62 / 5.17 (11.1 / 11.5 / 10.6) | 4.13 / 4.12 / 4.05 (9.4 / 9.5 / 9.0) |
| siege | 10.67 / 8.53 / 7.65 (35.0 / 21.6 / 19.7) | 8.02 / 6.55 / 6.53 (27.0 / 16.7 / 16.1) | 6.23 / 5.29 / 5.20 (20.5 / 12.7 / 12.3) |
| town | 2.15 / 1.90 / 1.90 (9.1 / 7.0 / 6.4) | 1.98 / 1.85 / 1.73 (7.1 / 6.4 / 6.0) | 1.74 / 1.68 / 1.65 (6.2 / 6.3 / 5.9) |

The fracture jobs are a small part of a step by now (the keep's are 57 ms of a 2 s run), so the pass shows in the
worst ticks (keep 16.3 to 14.6 ms, siege 21.6 to 19.7 at one worker), not the averages. Walls is the one rung above
base: +10% on average at every worker count (0.05 ms), with its worst tick at 5.4 ms against 3.3. Its ranges overlap
base's (0.45 to 0.63 against 0.50 to 0.70), its fracture time is base's (0.12 ms a step) and the difference is in
physics (0.35 to 0.39 ms): more pieces awake after a blast, not dearer jobs. Its worst tick is the fracture phase of
one blast on the stone wall, 3.6 to 4.6 ms at one worker against base's 2.1: 14 to 18 fractures in that step against
base's 10, their cells 0.6 to 2.9 ms of it and the rest splitting bodies and making their shapes.

### The merge's bound: growth by generation (2026-11-28)

C5b2 found that vertex clusters compound ("For C6" below) and one cell of the perturbed tower turned to dust for it.
Measured on its own: one block, its largest remaining piece hit again, ten generations deep, 200 lineages a case,
never under load (`lpf_bench --growth stone:6,3,3 [--hit 1.3,70000]`; a hit of 0.6 m and 14 kJ unless said).

Brick, wood and a concrete panel do not grow. Largest cell at any generation, and the mean cell's vertices:

| block | pattern | vertices max | mean | edges max | cells with no hull |
|---|---|---|---|---|---|
| brick wall 3 x 2.8 x 0.3 m | masonry | 14 | 8.1 to 8.6 | 21 | 0 in 9,542 jobs |
| wood plank 7 x 0.2 x 0.8 m | grain | 44 | 12.4 to 14.9 | 66 | 0 in 29,784 |
| wood beam 4 x 0.3 x 0.3 m | grain | 32 | 10.1 to 13.6 | 48 | 0 in 21,736 |
| concrete panel 7 x 0.2 x 6 m | pane | 50 | 12.9 to 13.9 | 75 | 0 in 2,832 |

Stone and plaster, whose keepers the merge joins, grow until the merge's own input limit stops them (two cells of at
most 128 vertices together). Stone 6 x 3 x 3 m, by generation, before the bound and with it:

| generation | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| lineages that got there | 200 | 200 | 200 | 200 | 200 | 200 | 200 | 195 | 132 | 50 |
| largest cell, vertices: before | 52 | 82 | 100 | 106 | 116 | 120 | 122 | 118 | 80 | 114 |
| with the bound | 52 | 82 | 80 | 84 | 84 | 84 | 84 | 78 | 54 | 40 |
| largest cell, edges: before | 78 | 123 | 150 | 159 | 174 | 180 | 183 | 177 | 120 | 171 |
| with the bound | 78 | 123 | 120 | 126 | 126 | 126 | 126 | 117 | 81 | 60 |
| cells past 128 edges: before | 0 | 0 | 1 | 5 | 13 | 13 | 10 | 4 | 0 | 1 |
| mean cell, vertices: before | 19.8 | 20.2 | 21.8 | 22.1 | 22.7 | 23.4 | 23.7 | 22.5 | 21.7 | 22.0 |
| with the bound | 19.8 | 20.2 | 21.8 | 22.0 | 22.6 | 22.9 | 22.8 | 21.7 | 20.9 | 19.5 |
| piece kept (hit next), mean vertices: before | 20.9 | 26.5 | 32.8 | 40.5 | 47.0 | 47.0 | 37.1 | 27.9 | 24.6 | 25.1 |
| with the bound | 20.9 | 26.5 | 32.7 | 39.6 | 45.5 | 43.5 | 35.2 | 27.0 | 22.8 | 20.6 |
| the job, ms mean: before | 0.38 | 0.42 | 0.48 | 0.43 | 0.38 | 0.30 | 0.19 | 0.09 | 0.06 | 0.05 |
| with the bound | 0.37 | 0.42 | 0.47 | 0.42 | 0.37 | 0.30 | 0.18 | 0.08 | 0.05 | 0.03 |

- The mean cell hardly grows (20 to 24 vertices) and the job's time does not (it falls with the piece's size; the
  dearest job is 0.94 ms before and 0.86 with the bound): what grows is the largest piece, a merged keeper.
- Without the merge at all (its slack set to 0) the largest cell is 42 vertices and the mean 15 to 17 at every
  generation: the merge's bridges and the clusters they make are the whole growth.
- **Before the bound, stone was lost.** 4 cells in 90,867 jobs (the 6 x 3 x 3 m block at both hit sizes) had no hull
  because quickhull's result passed Box3D's 256 half-edges: 1.06 and 0.58 m^3 of stone to dust, one of them a cubic
  metre, by no rule.
- **The bound** (`LP_MERGE_MAX_EDGES`, 128, xmerge.h): a merge whose built piece has more than 128 edges (V + F - 2,
  what a Box3D hull holds and what C6's `b3CreateHullFromFaces` takes) is refused, and the two cells stay two pieces
  of the body with their bond. With it, on the same runs: no cell past 84 vertices and 126 edges at any generation, 0
  of 77,646 cells past 128 edges, 0 without a hull in 92,383 jobs (127 and 292 merges refused, at the small and the
  large hit). Plaster (a 3 x 2.8 x 0.3 m wall): largest cell 124 vertices and 186 edges at the sixth generation before,
  82 and 123 with the bound (32 merges refused in 46,943 jobs); none lost either way.
- A limit on the merge's input instead does not do it: with the two cells held to 96, 64 or 48 vertices together the
  largest cell is still 120, 98 and 74 vertices (a piece has more vertices than the points its hull was made of, and
  the next generation's cells inherit them).
- **96 edges was measured as the alternative** and not taken: it holds every cell to 64 vertices, but the ladder does
  not get faster for it. Step ms at 1 worker, medians of seven fragment scales, no bound / 128 / 96, avg (worst tick):
  keep 3.33 / 3.32 / 3.31 (14.5 / 14.4 / 14.2), barrage 6.70 / 6.53 / 6.67 (13.9 / 13.2 / 13.9), siege 8.48 / 8.51 /
  8.40 (21.3 / 21.2 / 21.7), town 1.92 / 1.88 / 1.87 (6.5 / 6.5 / 6.6): all inside 2%, against the 5% that would have
  chosen it. At 96 the ladder refuses 4, 70, 17 and 7 merges (keep, barrage, siege, town) where 128 refuses 1, 16, 0
  and 0, so it would also change what more blasts look like.
- **On the ladder** the bound refuses 1 merge on the keep, 16 on the barrage and 25 on lumber (the tree's crown and
  the logs: lumber's largest cell goes from 118 vertices and 61 faces to 80 and 44, and it peaks at 253 pieces
  where it had 215); those three rungs' hashes change, state and solver. Walls, town, pile, tower, ruins, yard, siege,
  track and mech make no such piece and keep theirs, so S5's perturbed tower runs were not run again. Side by side
  after 600 ticks of bombardment lumber shows the same kinds of pieces (crown chunks, split logs, planks); a merged
  piece that is now two reads as one more crack in a chunk.
- A clipped cell can still have more edges than its parent in principle (none did, in 300,000 jobs of these runs), and
  quickhull can still fail for another reason, so C6 keeps a fallback that never loses volume. Catalogue F22
  (`TestMergedPiecesBounded`) holds the outcome: stone hit eight generations deep, no cell past the bound, none
  without a hull.

### C5 closed: the whole against where it started (2026-11-28)

Head is 9e3f0b0 (the merge's bound, the last commit that changes a hash); base is c897ee8, floats throughout, where C5
started; C0 is 4e52fbe, where 11a started, built again for this (it needs `-Wno-error=maybe-uninitialized` under today's
gcc). C0 is not the same simulation as base: the masonry fix lies between them (walls records 148 jobs at C0 and 237 at
base), so read it as where the milestone began, not as a like-for-like build.

Step ms on the Spark (gcc 13, 600 ticks), medians of seven runs at fragment scales within 3e-5 of 1, avg (worst tick):

| rung | 1 worker: C0 / base / head | 2 workers: base / head | 8 workers: C0 / base / head |
|---|---|---|---|
| walls | 0.38 / 0.51 / 0.57 (2.5 / 3.2 / 5.4) | 0.50 / 0.57 (3.0 / 4.0) | 0.34 / 0.46 / 0.50 (2.6 / 3.2 / 3.7) |
| keep | 3.58 / 3.59 / 3.31 (17.4 / 17.7 / 14.5) | 3.23 / 3.10 (12.5 / 11.6) | 3.02 / 2.91 / 2.85 (10.8 / 10.0 / 9.2) |
| barrage | 5.81 / 6.89 / 6.54 (15.3 / 15.4 / 13.4) | 5.26 / 4.80 (11.6 / 10.9) | 3.98 / 4.24 / 3.98 (10.2 / 10.2 / 10.1) |
| siege | 11.01 / 10.10 / 7.64 (37.3 / 33.8 / 19.3) | 7.84 / 6.65 (26.0 / 15.6) | 6.20 / 6.27 / 5.15 (20.6 / 20.0 / 12.8) |
| town | 1.78 / 2.06 / 1.81 (7.7 / 8.4 / 6.4) | 1.99 / 1.74 (6.9 / 5.7) | 1.46 / 1.69 / 1.57 (5.9 / 6.6 / 5.5) |

Recorded jobs replayed alone, each build on its own recording (job CPU ms summed, best of 3 rounds of `--repeat 5`):

| rung | jobs C0 / base / head | pattern | merge | hulls | total | head against base |
|---|---|---|---|---|---|---|
| walls | 148 / 237 / 342 | 1.7 / 1.9 / 3.3 | 3.9 / 3.0 / 5.3 | 1.6 / 2.0 / 3.0 | 7.6 / 7.4 / 12.2 | +65% (a job +14%) |
| keep | 626 / 626 / 574 | 10.1 / 9.7 / 10.8 | 45.9 / 46.5 / 22.9 | 8.3 / 8.2 / 8.6 | 65.0 / 65.0 / 42.9 | -34% |
| barrage | 2853 / 3165 / 3099 | 24.6 / 22.6 / 30.7 | 58.6 / 51.4 / 44.1 | 21.1 / 21.2 / 25.2 | 108.6 / 100.2 / 106.2 | +6% |
| siege | 2427 / 2427 / 2001 | 32.3 / 30.4 / 28.5 | 137.5 / 138.0 / 48.8 | 25.0 / 24.2 / 20.3 | 196.6 / 194.3 / 99.0 | -49% |
| town | 1040 / 850 / 768 | 10.4 / 6.5 / 6.7 | 21.1 / 14.1 / 9.2 | 9.0 / 6.7 / 6.1 | 42.6 / 29.7 / 24.7 | -17% |

- **Every rung but walls is at or below base**, at every worker count: the stone rungs by a twelfth to a quarter on
  average (siege 10.1 to 7.6 ms) and by a fifth to two fifths in their worst tick (siege 33.8 to 19.3 ms, keep 17.7
  to 14.5), the town's rungs by 5 to 12%.
- **Walls is slower: +12% on average (0.06 ms) and a worst tick of 5.4 ms against 3.2 at one worker.** Its fracture
  time is base's (0.13 ms a step against 0.12); the difference is physics (0.35 to 0.40 ms: more pieces awake after
  a blast, 1665 at its peak against 1492) and one blast on the stone wall that fractures 14 to 18 pieces in a step
  where base's fractured 10. Explained under "The speed pass"; it is the price C5 leaves on the ladder.
- **The exact job is dearer where the merge does not dominate**: the pattern on town's rungs (barrage 22.6 to 30.7
  ms: the exact clip of masonry and grain, on parents with more vertices) and quickhull on clustered cells (21.2 to
  25.2 ms), which is C6's to take back. Where the merge dominates (stone), the refusal memo and the load switch halve
  the job time.
- **The floor machine** (potato-pc, i5-4670, clang-cl; `tools/remote.py bench`, best of 3; hashes equal the Spark's
  on all twelve rungs at 1, 2 and 4 workers), step ms avg (worst tick), base's tree (56a4b01) / head:

| rung | 1 worker | 2 workers | 4 workers |
|---|---|---|---|
| walls | 0.85 / 1.16 (3.9 / 8.3) | 0.65 / 0.86 (3.9 / 5.8) | 0.58 / 0.75 (4.9 / 5.5) |
| keep | 6.78 / 6.34 (29.4 / 24.5) | 5.38 / 5.11 (20.5 / 17.5) | 4.77 / 4.67 (16.9 / 14.7) |
| barrage | 13.04 / 12.40 (24.6 / 24.4) | 8.70 / 8.10 (17.1 / 17.7) | 6.67 / 6.16 (13.1 / 14.9) |
| siege | 19.37 / 15.55 (58.2 / 36.9) | 14.14 / 11.49 (42.1 / 26.9) | 11.67 / 9.47 (35.0 / 22.6) |
| town | 3.70 / 3.47 (16.3 / 10.8) | 2.62 / 2.51 (10.2 / 7.7) | 2.27 / 2.16 (8.2 / 7.1) |
| tower | 3.70 / 1.84 (17.5 / 9.0) | 2.44 / 1.29 (11.4 / 6.2) | 1.82 / 1.03 (9.4 / 5.3) |
| pile | 2.25 / 2.25 (11.2 / 9.5) | 1.46 / 1.46 (6.8 / 6.0) | 1.02 / 1.02 (4.5 / 4.3) |
| lumber | 0.21 / 0.17 (1.6 / 2.7) | 0.19 / 0.14 (1.3 / 2.1) | 0.21 / 0.18 (1.3 / 2.3) |

  One run at scale 1 a build, so a rung's row is one sample of its spread. The same shape as on the Spark: walls up
  (a third on average there, its worst tick 8.3 ms at one worker: the sample of 342 jobs against base's 237), the
  siege's worst tick down from 58 to 37 ms at one worker and from 35 to 23 at four, which leaves it the only rung past
  a 60 Hz frame at four workers. The barrage's worst tick is up at four workers (13.1 to 14.9 ms) while its average is
  down 8%. The tower's rung halves, but its collapse is a different one since the strain floor and `lpShove`'s fix, so
  that is not like for like. Lumber's worst tick rises by a millisecond (1.6 to 2.7): its grain jobs on logs with
  the most clustered cells of any rung.
- **The checks at head** (`tools/check-fractures.py`, 1 and 8 workers agree): 0 violations on keep, barrage, siege and
  town (574, 3099, 2001 and 768 jobs; 2324, 18069, 5434 and 6914 cells); tiling within 1.6e-15 of the parent; no
  overlap; siblings twinned by exact plane 16094, 45246, 36054 and 12304 (covered 0, 13515, 0, 5716; none near, none
  unmatched); no float clip, plane shift or float job; no cell without a hull and none thin. One failure is counted,
  on town at tick 227: a snap (an overloaded beam's one cut) whose plane did not pass through its piece, which stays
  whole, as the float snap left it.
- **S5's two findings, restated.** Over the three sets of 108 perturbed runs (after `lpShove`'s fix, after C5c, after
  C5d; the speed pass and the merge's bound do not change the tower's hash, so no fourth set):
  *The fast block*: once, seed 46 of the first set, a 44 t arc of six blocks born of a split at rest under the falling
  tower reaches 31 m/s in 8 ticks with nothing but contacts on it. A contact-solver defect with deep overlap right
  after a split, recorded on the roadmap and not tuned away; it has not recurred in the 216 runs since (nothing but
  blast debris over 24.1 m/s). C6's hulls sit inside their cells, so C6b measures the kicks again.
  *The standing tower*: the tower comes down in 322 of 324. In seed 43 of the second set it stands on its cut
  (13.0 m); in seed 56 of the third a stump of 8.8 m is left. Never three in a set, so no eleventh shot. The highest
  stone otherwise is 5.6, 7.0 and 6.1 m against the limit of 8, never over 7.5.
- **Corner cuts proposed to the owner, none built** (what C5 took is above: rule D, the load switch at N = 16):
  1. *Coarser fracture under load*: rule A (a loop gives up after 32 refused draws in a row) for the jobs past N.
     Measured on recorded jobs: -46 to -69% job CPU for 10 to 57% fewer cells; larger pieces at a blast's rim, the
     same at its centre; a quiet scene never shows it.
  2. *A lower default N* (8, 4 or 0): the table under "C5d". At 0 the keep's worst tick falls a third and every
     contract test passes; the rim of a crater is stronger and the keep sheds visibly less rubble.
  3. *A weakened piece's bonds weaken too* (the owner's own option, not built, not measured): it would cost nothing
     and would undo part of what 2 changes, since a piece left whole would come off at the next hit or stress check.

### For C6

- **Vertex clusters compound.** C3 measured the exact merge's pieces at a tenth more vertices than the float merge's,
  and a cell's average still is (walls 10.7 to 11.6, keep 14.9 to 16.6, barrage 10.1 to 11.1, siege 15.5 to 17.2, town
  9.3 to 10.0). But a merged piece that breaks again hands its clusters to its cells, and their merges add more: the
  largest cell went from 36 to 121 vertices on walls, 38 to 92 on keep, 48 to 114 on barrage, 46 to 88 on siege and 32
  to 90 on town, and cells over 64 vertices from none to 6, 3, 27, 11 and 3.
- **Cells past C6's limit existed at C5b2** (the merge's bound above ended them): V + F - 2 > 128 for 2 cells on
  walls (9.3 m^3 of wall), 2 on keep, 6 on barrage (36.6 m^3), 1 on siege, 1 on town; the most edges 183. Quickhull
  welded them (every one had its hull). A hull from the faces as they are would fail for them, and a failed hull is
  dust: C6 must weld the clusters (or C7's welds must remove them first), not just measure them.
- 9 merges in all were not tried for having more than 128 vertices together (walls 2, barrage 6, siege 1).
- **One such cell has already turned to dust.** On the felled tower with its shots moved (S5's perturbed runs;
  `tools/perturb-script.py scripts/tower_topple.txt 49`, at the commit that removed `lpShove`'s spin term), tick 159: a
  keeper cell of 122 vertices and 63 faces (183 edges), 0.23 m^3 of stone, whose quickhull still had 129 edges after
  its welding (Box3D: "hull final half edge count of 258 exceeds limit of 256"). No hull, so dust: volume lost by no
  rule (`hullFailsLarge`, `hullFailVolume`). 1 cell in 108 runs; none on the ladder.
- **C6's exit, added:** `hullFailVolume` is 0 on the ladder and on S5's 108 perturbed runs. A cell over the limit must
  never become dust (the lead, 2026-11-28): the physics hull need not be exact. It may be made from the cell's
  canonical floats with vertices welded in a fixed order within a fraction of Box3D's linear slop, and what is still
  over the limit gets a reduced hull that keeps its volume within a stated tolerance, counted. The exact form stays as
  it is for fracture and the validators. A cheap first step for the list: on NULL, quickhull again on the points
  welded to a 0.1 mm grid (it may not bring a 183-edge cell under 128, so it is not the whole answer).
- The render mesh drops a face's vertices within 0.1 mm of the one before (`LP_FACET_WELD`): a log's end drew 76
  triangles for 40 vertices and draws 48 (40 in floats).

### C6: the design (2026-11-28; reviewed the same day: the lead's answers are at its end, C6a below built it)

**The exit.** `hullFailVolume` is 0 on every rung of the ladder, on S5's 108 perturbed tower runs and in
`lpf_bench --growth` for stone and plaster at both hit sizes; no cell becomes dust except by the named rule (thinner
than 0.1 mm, `hullFailsThin`); and `tools/check-fractures.py` fails on a hull that failed.

**What was measured for it** (a scratch probe on the fracture hook, `build/c5/c6probe.c`: every cell that needs a
hull, 256,120 of them on the twelve rungs, the house, the scripted tower and seven `--growth` cases at this commit, and
256,165 at the commit before the merge's bound, which still makes cells past 128 edges):

| rung | cells | cell V / E | quickhull's V / E | us | faces welded: V / E | us | cells the weld changes | farthest move, mm | volume off |
|---|---|---|---|---|---|---|---|---|---|
| walls | 1366 | 12.7 / 19.1 | 11.5 / 17.9 | 1.84 | 11.7 / 18.0 | 0.64 | 166 | 0.21 | 1.3e-4 |
| keep | 2205 | 16.8 / 25.2 | 15.4 / 23.8 | 3.38 | 15.5 / 23.9 | 1.13 | 330 | 0.16 | 1.0e-4 |
| barrage | 12552 | 11.7 / 17.6 | 11.0 / 16.9 | 1.68 | 11.1 / 17.0 | 0.61 | 1261 | 0.18 | 2.1e-4 |
| siege | 5169 | 17.3 / 26.0 | 15.8 / 24.4 | 3.46 | 15.9 / 24.5 | 1.13 | 964 | 0.19 | 1.4e-4 |
| town | 3946 | 10.4 / 15.6 | 9.9 / 15.1 | 1.39 | 10.0 / 15.2 | 0.53 | 298 | 0.17 | 2.5e-4 |
| lumber | 218 | 23.8 / 35.9 | 17.7 / 29.7 | 5.80 | 18.8 / 30.8 | 2.00 | 98 | 0.19 | 3.8e-5 |
| tower | 1248 | 17.5 / 26.2 | 15.6 / 24.3 | 3.41 | 15.7 / 24.4 | 1.11 | 266 | 0.20 | 5.3e-5 |
| pile | 1656 | 13.5 / 20.2 | 12.3 / 19.0 | 2.66 | 12.5 / 19.2 | 0.98 | 415 | 0.17 | 2.2e-4 |

(Means per cell; times are a hull's build, best of 3, taken with 14 probes running at once, so the ratios are the
finding. A hull from the faces as they are, clusters and all, takes 0.45 to 1.9 us.)

- **Every cell within the bound gets its hull from its own faces.** Of 256,120 cells, `b3CreateHullFromFaces` refuses
  none, as they are or welded, and Box3D's checks pass every hull. Stone and plaster in `--growth`: 179,855 cells, the
  largest 128 edges, none refused.
- **Clusters are real in the floats**: 0.4 to 1.8 edges a cell are shorter than 0.1 mm (5 on lumber's logs), a quarter
  of them of length zero (two vertices on one float point: 708 on the keep). Box3D takes them, but they are what makes
  a cell's hull a tenth larger than quickhull's (a third on lumber), and what carried cells past 128 edges.
- **Welding along short edges gives quickhull's hull back**: vertex and edge counts within 2% of quickhull's (6% on
  lumber), no loop pinched (a vertex twice in one face) in any cell, a vertex at most 0.26 mm from the one it stands
  for, the hull's volume within 4.6e-4 of the cell's (quickhull's on the ladder today: within 2.6e-4).
- **The cells past the bound, from before it** (289 in those runs, the four stone cells that were lost among them, and
  the perturbed tower's from seed 49 at the commit that found it): the 0.1 mm weld alone brings 268 under 128 edges;
  the other 21 get a hull with the weld widened by doubling (10 at 0.2 mm, 6 at 0.4, 2 at 0.8, 2 at 1.6, 1 at 6.4),
  their volume within 1.4e-4 of the cell's. None is left without one.

**What builds the hull.** `lpShape_CreateHull` of an exact shape stops calling quickhull:

1. *Weld.* Over the shape's canonical floats and face loops, in index order: a union-find of vertices, joined along
   every loop edge shorter than `LP_HULL_WELD` (0.1 mm, the render mesh's `LP_FACET_WELD` and a fiftieth of Box3D's
   linear slop of 5 mm), each class standing at its lowest vertex, whose float it keeps (nothing is averaged, so the
   hull's vertices are vertices of the cell and the hull lies inside the cell). A join that would leave a member
   farther than three weld widths from its class's vertex is not made, which bounds the move (0.3 mm; 0.26 seen).
   Loops drop repeated vertices; a face left with fewer than three goes; the faces keep their planes (the exact
   form's, as floats). (As built, a join must also keep the class's vertex within 10 um of every plane its members
   are on: the review's point (d), and "C6a" below.)
2. *Faces.* `b3CreateHullFromFaces` on what is left (C4): vertex order, face order and each face's first edge are
   ours, so the hull is a function of the shape alone.

The physics hull may then differ from the exact shape by the weld: at most 0.3 mm at a vertex, inside the shape,
with the shape's own face planes. The exact form, its canonical floats, the validators and the render mesh are
untouched; mass comes from the hull as it does today (Box3D's, by density), within 5e-4 of the shape's.

Why weld and not the faces as they are, which Box3D also accepts: the clusters would enter collision (a tenth more
edges on stone, a third on logs, zero-length edges in the edge-pair tests, whose count is the product of two hulls'
edges), and a cell's room under the 128-edge limit would be spent on them. Welded, the hulls are the size quickhull
makes today, so contact cost should not move (the ladder will say).

**The fallback, counted, never dust** (as reviewed; the design first had wider welds and then the shape's bounding
box here). When the faces are refused (more than 128 edges after the weld, or a surface that is not closed and
manifold: none seen within the bound), the hull is made of fewer of the cell's own vertices, through our exact hull
(`lpGeom_Hull`) and `b3CreateHullFromFaces`: "C6a" below has the step as built and what was measured for it. It is
counted (`hullsReduced`, with the volume it leaves out), expected 0 everywhere, and a failure of
`tools/check-fractures.py --strict` when it is not. `hullFailsLarge` and `hullFailsOther` then have no source for
exact shapes, and `hullFailVolume` is 0 by construction (but for the needles Box3D's floats cannot weigh: "C6a"). The
lead's first suggestion for this step, quickhull again on the points snapped to a 0.1 mm grid, is not taken: it keeps
quickhull in the step.

**Determinism.** The weld compares squared distances of canonical floats (the same bits on every machine, being
derived from the exact form) in index order, with one constant and no tolerance of Box3D's; it is a pure function of
the shape, so the parallel jobs stay pure. Quickhull leaves the step for exact shapes at both of its calls: the
job's hull loop (`fracture.c`) and a piece's first physics shape (`lpCreatePieceShape`, world.c: authored parts and
spawns). It stays in two places, both outside what exact fracture reaches: float shapes (pieces past +-128 m, whose
jobs run the float patterns and `lpMergeCells`, and a part that could not be made exact: 0 of the ladder's 4252),
which have no clusters; and `lpMakePartShape`, which still runs quickhull on a point part for its extents before it
builds the exact polyhedron, at object or template creation (C8 can take the extents from the exact form). GJK stays
in the welds between pieces until C7.

**Cost.** A hull costs a third of quickhull's (the table). The hulls are 20 to 26% of a job's CPU today, so the jobs
should lose about an eighth: barrage about 13 of 113 ms, siege 12 of 97, keep 5 of 40, town 3.4 of 24.6, walls 1.6
of 12.5 (a rung's cells times the difference). Collision should cost what it does, the hulls being the same size.
**C7 changes nothing here**: its grown-plane test replaces `lpShape_Contact`'s GJK on float vertices (the bonds
stage: 1 to 3 ms a rung, 3% of a job) and reads the exact form, never the hull. After C6 and C7 an exact piece's
step calls neither quickhull nor GJK. The two do not meet: bonds are decided on the exact shapes, contacts on hulls
that lie up to 0.3 mm inside them, far below the slop either works with.

**Hashes and the order of commits.** Every rung's hash changes at the switch, state and solver: a hull's vertex and
face order, its faces (C4: quickhull split a face a float's width off its plane in 49 of 400 cut boxes and merged
near-coplanar ones in 4 of 5,784 cells) and its mass to 5e-4 differ for every piece, authored boxes included.

1. **C6a, no hash change:** the weld and the fallback behind `lpShape_CreateHullWelded`, called by nothing in the
   engine. Tests: the five cells that had no hull; every cell of the ladder's rungs and of `--growth` gets a valid
   hull whose volume is within 1e-3 of its shape's; a fuzz of thin and needle shapes down to the 0.1 mm rule
   (2ac8585's); welded input through `b3CreateHullFromFaces`. `--check-fractures` prints the hulls' census. Built:
   "C6a" below.
2. **C6b, every hash changes:** `lpShape_CreateHull` takes that path for exact shapes (cells and authored parts in
   one commit, so the hashes move once); the stats; the exit check in `check-fractures.py`; the ladder A/B against
   this commit at 1, 2 and 8 workers with worst ticks, potato-pc's ladder, S5's 108 perturbed runs again, the contact
   sheets. The catalogue's F22 gains "and no reduced hull".
3. **C6c, if wanted:** quickhull out of `lpMakePartShape` (extents from the exact polyhedron), or left for C8.

**The lead's review (2026-11-28).** The design was accepted with these answers, which C6a and C6b follow:

- (a) *The weld's width* is 0.1 mm (`LP_HULL_WELD` = `LP_FACET_WELD`). Half a millimetre is not measured.
- (b) *The last resort is neither the bounding box nor quickhull.* A box overlaps its siblings wherever the cell is
  oblique, which brings back the separation kick that `lpShove`'s fix removed; quickhull keeps Box3D's tolerances in
  the step. Instead: a hull of the cell's own vertices, fewer of them, through `lpGeom_Hull`. It stays inside the cell,
  adds no volume and overlaps nothing; its point count caps its edges; it is ours. Counted (`hullsReduced`, with the
  volume it loses), expected 0, a failure of `--check-fractures --strict`.
- (c) `LP_MERGE_MAX_EDGES` stays after C6: it is what keeps the fallback a fallback (289 cells past the bound before
  it, none after) and bounds the exact form itself.
- (d) *Face consistency, a new requirement.* A weld that keeps each face's plane while moving its vertices puts the
  move straight into penetration depth, because contact clipping takes the reference face's plane and its polygon
  together (0.3 mm at the 0.1 mm weld; 9.2 mm on the stone cell that needed 6.4 mm, twice Box3D's slop). So: the
  farthest a face's vertex lies from its plane and the farthest a hull's vertex lies outside any of its planes are
  measured on every cell, kept in the hull census and asserted in debug builds; and past the first weld the faces are
  not kept but rebuilt from the vertices that are left (`lpGeom_Hull`).
- (e) *Mass* stays Box3D's by density for C6. C8 decides whether mass and inertia come from the exact form.
- (f) *C6c is left for C8*: quickhull in `lpMakePartShape` runs at creation, is deterministic, and is not in the
  exact-fracture path.
- (g) *C6b's evidence*, on top of the list above: the fastest debris per rung and S5's kick numbers before and after
  (the welded hulls lie inside their cells, so overlaps at birth should fall), and the settling of a freshly broken
  stack in the contact sheets.

### C6a: the hull from a piece's own faces, built (2026-11-28; no hash changes)

`lpShape_CreateHullWelded` (`src/whull.h`): a physics hull without quickhull, in two steps, each ours and a function
of the shape alone. Nothing in the engine calls it yet (C6b), so every hash is as it was. The same probe as the
design's, on the new code (`build/c5/c6probe2.c`, results in `build/c5/c6b/`): the 256,120 cells that need a hull at
this commit, and the 256,165 of a build without the merge's bound.

**Step 1, the faces welded.** As designed, with one rule added for the review's (d): a join is made only when the
vertex that would stand for the class is within `LP_HULL_WELD_PLANE` (10 um) of the plane of every face any member is
on. Only the vertices of one corner are joined then, so a face keeps its plane *and* its vertices stay on it; an edge
that is short because the shape is thin there is left alone. What the tolerance buys, on siege, barrage and lumber:

| a join's vertex within | a face's vertex off its plane, mm | most edges of a hull | hull's volume off |
|---|---|---|---|
| (no rule: the design's weld) | 0.189 | 87 / 93 / 87 | 1.4e-4 / 2.1e-4 / 3.8e-5 |
| 0.1 mm | 0.100 | 87 / 93 / 87 | 1.4e-4 / 2.1e-4 / 3.8e-5 |
| 30 um | 0.030 | 88 / 94 / 87 | 5.6e-5 / 5.6e-5 / 3.3e-5 |
| **10 um** | 0.010 | 89 / 95 / 87 | 1.9e-5 / 2.7e-5 / 3.9e-6 |
| 1 um | 0.002 | 95 / 105 / 97 | 1.6e-6 / 1.8e-6 / 5.8e-7 |

At 10 um the hulls are the size they were without the rule (a cell's mean on siege: 16.0 vertices against 15.9) and
the plane error is a five-hundredth of Box3D's slop; at 1 um the clusters start to come back. Two guards: a welded
hull whose volume is not its shape's to a thousandth (`LP_HULL_WELD_LOSS`) is not used, the faces as they are go
instead; and a vertex left on two faces only is dropped from both loops (it is on their edge).

**The planes and the convexity of every hull (the review's (d)), on the 256,120 cells:**

- The farthest a face's vertex lies from that face's plane: **0.0101 mm** (the rule's 10 um and a float's rounding).
- The farthest a hull's vertex lies outside any plane of its hull (convexity): **0.0013 mm**, which is the cells' own
  (`--check-fractures`' "not convex" excess of the floats is the same 1.3 um: a float 14 m out steps by 1 um).
- The farthest a vertex of the cell lies outside its hull: 0.0013 mm. The hull's volume against the cell's: within
  7.8e-5 (4.6e-4 with the design's weld).
- All 256,120 hulls come from their faces (56,959 with a weld), none reduced, none refused, none invalid; the largest
  has 114 edges.

Both are in the hull census (`lpf_bench --check-fractures`, check h; `tools/check-fractures.py`'s third table), and
asserted on every hull of an exact shape in builds with asserts, with room for the floats' step that far from the
origin (`lpShape_CreateHullWelded`).

| rung | cells | cell V / E | quickhull's V / E | us | from faces: V / E | us | welded | most edges | off plane, mm | outside, mm | volume off |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walls | 1366 | 12.7 / 19.1 | 11.5 / 17.9 | 1.85 | 11.7 / 18.1 | 0.69 | 159 | 99 | 0.0100 | 0.0005 | 1.0e-5 |
| keep | 2205 | 16.8 / 25.2 | 15.4 / 23.8 | 2.73 | 15.6 / 24.0 | 0.90 | 323 | 96 | 0.0101 | 0.0013 | 1.1e-5 |
| barrage | 12552 | 11.7 / 17.6 | 11.0 / 16.9 | 2.23 | 11.1 / 17.0 | 0.84 | 1230 | 95 | 0.0100 | 0.0011 | 2.7e-5 |
| siege | 5169 | 17.3 / 26.0 | 15.8 / 24.4 | 2.85 | 16.0 / 24.7 | 0.93 | 942 | 89 | 0.0101 | 0.0013 | 1.9e-5 |
| town | 3946 | 10.4 / 15.6 | 9.9 / 15.1 | 1.46 | 10.0 / 15.2 | 0.56 | 293 | 71 | 0.0098 | 0.0005 | 1.5e-5 |
| lumber | 218 | 23.8 / 35.9 | 17.7 / 29.7 | 5.15 | 19.1 / 31.2 | 2.15 | 98 | 87 | 0.0100 | 0.0010 | 3.9e-6 |
| tower | 1248 | 17.5 / 26.2 | 15.6 / 24.3 | 3.17 | 15.8 / 24.6 | 1.08 | 259 | 81 | 0.0100 | 0.0011 | 9.5e-6 |
| pile | 1656 | 13.5 / 20.2 | 12.3 / 19.0 | 2.00 | 12.5 / 19.3 | 0.71 | 411 | 60 | 0.0100 | 0.0000 | 1.8e-5 |
| stone, 0.6 m hits | 34287 | 20.7 / 31.1 | 17.8 / 28.1 | 3.47 | 18.4 / 28.7 | 1.19 | 10125 | 107 | 0.0100 | 0.0003 | 2.0e-5 |
| stone, 1.3 m hits | 43454 | 20.8 / 31.2 | 17.9 / 28.3 | 3.55 | 18.5 / 28.9 | 1.21 | 13612 | 114 | 0.0100 | 0.0003 | 2.3e-5 |
| plaster, 0.6 m hits | 34778 | 17.5 / 26.2 | 15.7 / 24.4 | 3.70 | 15.9 / 24.6 | 1.30 | 10009 | 100 | 0.0100 | 0.0002 | 3.0e-5 |
| plaster, 1.3 m hits | 67336 | 14.5 / 21.7 | 13.8 / 21.0 | 2.44 | 13.7 / 21.0 | 0.81 | 11993 | 89 | 0.0100 | 0.0002 | 2.9e-5 |

(Means per cell; a hull's build best of 3 with ten probes running at once, so read the ratios: the chain costs a
third of quickhull, and its hulls are quickhull's size but for lumber's logs, 5% more edges.)

**Step 2, fewer of the cell's vertices** (`lp_hullPathReduced`), when step 1 is refused. The review asked for the
cell's support points along a fixed set of directions. That alone can be refused for a solid cell: a low pyramid
(base 1 m, 1 cm high, its base tilted off the axes) has its apex as the extreme vertex only within 1.1 degrees of the
base's normal, which is the slope of its side faces, and the 26 directions of a cube's faces, edges and corners leave
gaps of 18.8 degrees; so every support point is on the base and their hull is flat. Any fixed set has that hole. So
the step is (the lead agreed, 2026-11-28):

1. a starting simplex (the lowest vertex, the one farthest from it, the one farthest from their line, the one
   farthest from their plane), which is solid whenever the cell is;
2. the 26 support points, which keep the cell's extents along those directions;
3. one at a time, the vertex farthest outside the hull of those chosen so far, while one is more than 0.1 mm outside
   (ties to the lowest index; the exact hull, `lpGeom_HullTriangulate`, at every step).

The hull of the chosen points is our exact hull on a grid, its near-coplanar triangles joined into faces
(`lpGeomHull_MergeFlat` in a slab `LP_HULL_WELD` thick, since grid points of one flat face are never exactly
coplanar), given to `b3CreateHullFromFaces`. **The first 40 points always fit:** a triangulated hull of V points has
3 V - 6 edges, 114 for 40, under Box3D's 128 whatever the points are (`LP_HULL_REDUCED_POINTS`). Stopping there was
measured and is not enough (the cubic metre of stone below loses 6.1e-3 of itself and a corner 14.9 mm deep), so more
points are taken in the same order while Box3D still takes the hull (8 at a time, the step halved on a refusal): the
five cells below end with 50 to 68. The hull's vertices are grid points nearest vertices of the cell, so the hull is
**inside the cell to within half a grid unit an axis (13 um)**, adds no volume and cannot reach into a sibling. The
grid is the shape's own: the fracture grid's 15 um about the shape's lowest corner, made finer by a power of two
while the shape spans under 2^20 units (down to 59 nm), because a shape near the 0.1 mm rule is six fracture units
wide. Two guards for such shapes: joined faces whose hull has not the exact hull's volume are not used (the exact
hull's triangles, then), and a hull that loses more than a hundredth of the shape is made again from every vertex
that is outside at all. The step is slow, 0.3 to 2.1 ms for these cells, which matters only if it ever runs.

**The middle step was measured and dropped.** The review's chain had doubling welds (0.2 mm, 0.4 mm, ...) with the
faces rebuilt through `lpGeom_Hull` between the first weld and the reduced hull, to be kept only if it clearly did
better on some cell. The cells step 1 refuses: 30 in the runs without the merge's bound (28 distinct; the stricter
weld joins less, so they are more than the design's 21) and the perturbed tower's. Volume lost is of the cell's;
"moved" is the farthest a vertex lies from the one that stands for it, "cut" the farthest a vertex of the cell lies
outside the hull:

| cell | V / F / E | m^3 | first weld that fits | hull V / E | lost | moved, mm | cut, mm | reduced: hull V / E | lost | cut, mm | a face's vertex off its plane, mm |
|---|---|---|---|---|---|---|---|---|---|---|---|
| plaster, 0.6 m hits | 124 / 64 / 186 | 0.1671 | 0.2 mm | 61 / 123 | 6.1e-06 | 0.28 | 0.03 | 53 / 110 | 3.7e-06 | 0.07 | 0.010 |
| plaster, 0.6 m hits | 115 / 60 / 173 | 0.1524 | 0.2 mm | 57 / 119 | 5.2e-06 | 0.19 | 0.07 | 39 / 85 | 6.1e-06 | 0.07 | 0.015 |
| plaster, 0.6 m hits | 104 / 54 / 156 | 0.0579 | 0.2 mm | 66 / 121 | 7.0e-06 | 0.17 | 0.08 | 53 / 101 | 8.5e-06 | 0.08 | 0.017 |
| stone, 0.6 m hits | 114 / 59 / 171 | 0.2984 | 1.6 mm | 62 / 127 | 5.0e-05 | 1.44 | 0.62 | 60 / 118 | 4.9e-06 | 0.04 | 0.004 |
| stone, 0.6 m hits | 122 / 63 / 183 | 0.2205 | 0.4 mm | 60 / 123 | 2.1e-05 | 0.43 | 0.30 | 54 / 115 | 3.6e-06 | 0.02 | 0.064 |
| stone, 0.6 m hits | 118 / 61 / 177 | 0.0474 | 0.4 mm | 61 / 125 | 6.0e-05 | 0.46 | 0.30 | 50 / 112 | 3.1e-05 | 0.09 | 0.064 |
| stone, 0.6 m hits | 116 / 60 / 174 | 1.0164 | 6.4 mm | 69 / 126 | 1.0e-04 | 9.22 | 2.85 | 68 / 128 | 3.4e-05 | 0.25 | 0.024 |
| stone, 0.6 m hits | 120 / 62 / 180 | 0.1479 | 0.4 mm | 55 / 125 | 4.2e-05 | 0.38 | 0.14 | 41 / 99 | 8.6e-06 | 0.04 | 0.006 |
| stone, 0.6 m hits | 118 / 61 / 177 | 0.1958 | 3.2 mm | 54 / 123 | 7.6e-05 | 2.84 | 0.82 | 45 / 102 | 3.3e-05 | 0.08 | 0.021 |
| stone, 0.6 m hits | 120 / 62 / 180 | 0.4626 | 0.8 mm | 58 / 126 | 6.7e-06 | 0.60 | 0.24 | 51 / 110 | 4.4e-06 | 0.02 | 0.008 |
| stone, 0.6 m hits | 112 / 58 / 168 | 0.1082 | 0.2 mm | 59 / 125 | 4.3e-06 | 0.14 | 0.08 | 41 / 91 | 1.9e-05 | 0.06 | 0.051 |
| stone, 0.6 m hits | 120 / 62 / 180 | 1.1260 | 1.6 mm | 56 / 122 | 1.1e-05 | 2.36 | 0.09 | 51 / 117 | 1.4e-06 | 0.08 | 0.009 |
| stone, 0.6 m hits | 114 / 59 / 171 | 0.1231 | 0.8 mm | 61 / 120 | 1.1e-05 | 0.57 | 0.02 | 57 / 116 | 5.7e-06 | 0.02 | 0.024 |
| stone, 0.6 m hits | 122 / 63 / 183 | 0.3941 | 0.4 mm | 57 / 124 | 1.7e-05 | 0.31 | 0.07 | 39 / 88 | 1.2e-05 | 0.06 | 0.014 |
| stone, 0.6 m hits | 110 / 57 / 165 | 0.5120 | 0.2 mm | 59 / 128 | 9.9e-06 | 0.17 | 0.10 | 46 / 101 | 1.2e-05 | 0.09 | 0.002 |
| stone, 0.6 m hits | 110 / 57 / 165 | 0.2037 | 0.2 mm | 64 / 122 | 4.9e-06 | 0.19 | 0.02 | 56 / 109 | 9.7e-06 | 0.04 | 0.030 |
| stone, 1.3 m hits | 118 / 61 / 177 | 1.4904 | 0.8 mm | 55 / 123 | 1.1e-05 | 0.76 | 0.27 | 50 / 110 | 3.2e-06 | 0.01 | 0.057 |
| stone, 1.3 m hits | 112 / 58 / 168 | 1.2651 | 0.8 mm | 62 / 128 | 1.1e-05 | 0.76 | 0.27 | 56 / 113 | 2.5e-06 | 0.01 | 0.057 |
| stone, 1.3 m hits | 104 / 54 / 156 | 0.3142 | 0.8 mm | 59 / 128 | 3.6e-05 | 0.78 | 0.23 | 48 / 103 | 5.8e-06 | 0.02 | 0.002 |
| stone, 1.3 m hits | 114 / 59 / 171 | 0.2051 | 0.4 mm | 60 / 128 | 8.4e-06 | 0.67 | 0.12 | 53 / 113 | 5.6e-06 | 0.02 | 0.019 |
| stone, 1.3 m hits | 120 / 62 / 180 | 0.1576 | 0.4 mm | 61 / 126 | 1.1e-05 | 0.40 | 0.12 | 50 / 107 | 1.5e-05 | 0.08 | 0.022 |
| stone, 1.3 m hits | 108 / 56 / 162 | 0.0389 | 0.4 mm | 57 / 120 | 1.8e-04 | 0.57 | 0.48 | 43 / 92 | 1.0e-04 | 0.05 | 0.055 |
| stone, 1.3 m hits | 120 / 62 / 180 | 0.3124 | 3.2 mm | 54 / 123 | 2.2e-04 | 4.62 | 2.26 | 45 / 103 | 9.7e-06 | 0.04 | 0.005 |
| stone, 1.3 m hits | 110 / 57 / 165 | 0.1908 | 0.4 mm | 60 / 127 | 1.2e-05 | 0.73 | 0.14 | 45 / 103 | 3.0e-05 | 0.10 | 0.021 |
| stone, 1.3 m hits | 118 / 61 / 177 | 0.1169 | 0.4 mm | 55 / 120 | 1.7e-05 | 0.60 | 0.03 | 46 / 101 | 1.3e-05 | 0.06 | 0.009 |
| stone, 1.3 m hits | 122 / 63 / 183 | 0.4557 | 0.4 mm | 59 / 127 | 1.1e-05 | 0.45 | 0.04 | 53 / 118 | 4.7e-06 | 0.02 | 0.004 |
| stone, 1.3 m hits | 112 / 58 / 168 | 0.4248 | 6.4 mm | 65 / 124 | 2.1e-05 | 9.51 | 1.37 | 65 / 125 | 5.6e-06 | 0.08 | 0.011 |
| lumber (a log) | 118 / 61 / 177 | 5.0121 | 3.2 mm | 54 / 120 | 4.2e-05 | 3.75 | 2.05 | 51 / 116 | 2.8e-06 | 0.10 | 0.003 |
| tower, seed 49, tick 159 | 122 / 63 / 183 | 0.2296 | 0.8 mm | 59 / 123 | 3.8e-05 | 0.99 | 0.20 | 54 / 115 | 1.7e-05 | 0.07 | 0.081 |

The doubled weld loses less volume on 7 of the 29, by 1.8e-5 of the cell at most; the reduced hull loses less on 22,
by up to 2.1e-4. The worst loss is 2.2e-4 for the weld and 1.0e-4 for the reduced hull, a hundredth of the 1% that
would have counted, and the reduced hull leaves a vertex 0.25 mm outside at most where the weld leaves 2.8 mm (and
moves vertices 9.5 mm). The weld does not clearly do better on any cell, so the chain is two steps. On the reduced
hulls, whose faces are joined ones: a face's vertex at most 0.081 mm from its plane (the slab is 0.1 mm), a vertex
at most 0.0005 mm outside a plane.

**The limit that is left: what Box3D's floats cannot weigh.** `b3CreateHullFromFaces` (and quickhull's last stage)
sums the hull's volume, centre and inner radius in floats and refuses a hull whose volume or radius comes out not
positive. On a needle the error of that sum goes with the square of length over width, and past a few thousand it
is the size of the volume, whoever built the faces. Prisms of 3 to 8 sides, half of them 100 m from the origin, 2000
a row (`build/c5/needleprobe2.c`):

| width | length / width | faces refused | quickhull refused | reduced refused | both steps refused | Box3D's volume off: median, worst |
|---|---|---|---|---|---|---|
| 0.15 mm | 4000 | 0 | 0 | 0 | 0 | 5.5%, 64% |
| 0.15 mm | 8000 | 4 | 129 | 3 | 1 | 9.4%, 82% |
| 0.15 mm | 16000 | 146 | 800 | 144 | 49 | 22%, 240% |
| 0.5 mm | 4000 | 0 | 1 | 0 | 0 | 1.7%, 22% |
| 0.5 mm | 8000 | 6 | 148 | 3 | 1 | 4.1%, 79% |
| 0.5 mm | 16000 | 189 | 921 | 180 | 45 | 14%, 535% |
| 2 mm | 4000 | 0 | 0 | 0 | 0 | 1.0%, 24% |

(Nothing is refused at 2000 or under. A section 0.15 mm across, 100 m out, has 5% of its area in the floats' steps
alone, which is the first row's median.) So "no solid cell without a hull" holds up to 4000 to 1 and not past it: of
4.2 million fuzzed solids up to there none is refused, of 371,149 needles past it 580 are. Quickhull, which the
engine uses today, refuses many times more of them (129 of 2000 against 1 at 8000 to 1). In the runs, ten cells are
over 500 to 1, all slivers of the town's plaster (town and barrage), five of them over 2000 and the longest 2748 (a
third of a metre by 0.12 mm, which gets its hull); no other run has a cell over 134. Plates do not have the problem
(their error goes with the ratio, not its square; plates 10,000 times their thickness pass the fuzz).
Three ways on, for the lead before C6b:

- *Leave it.* A needle that both steps refuse is dust as today, counted in `hullFailVolume` (a 0.5 mm needle 4 m
  long is 1 cm^3). C6's exit then holds on the runs, not by construction.
- *Sum Box3D's bulk properties in double* (one function, `b3UpdateHullBulkProperties`; a patch for PATCHES.md).
  Tried as a scratch patch (`build/c5/bulk_double.patch`, not applied): no hull from the faces or from the reduced
  step is refused on any row of the table, up to 32,000 to 1, and Box3D's volume of a 0.5 mm needle stays within 6%
  at any length. It changes every hull's mass in its last bits, so every hash: C6b is its moment, and it speaks to
  the review's (e) (it is most of what exact mass would give).
- *A rule*: a cell more than 4000 times as long as wide is thin, dust by name. It deletes volume the patch would keep.

**Taken: the sums in double (2026-11-28, its own commit before C6b; every hash changes).** The lead chose the second
way. `b3UpdateHullBulkProperties` sums volume, centroid, area and inertia in double and rounds once
(`extern/box3d/PATCHES.md` has the entry and the table before and after). Hulls from faces refused, on the rows
above: 4, 146, 6 and 189 before, none after; and none on rows up to 512,000 to 1 (0.15 mm by 77 m), which is as far
as the ±128 m grid lets a needle go. Box3D's volume of a 0.5 mm needle is within 6% at any length (it was 535% out
at 16,000 to 1), which is the needle's own float vertices and no longer the sum. Quickhull gains little (129 -> 123
refused at 8000 to 1, 800 -> 781 at 16,000): it gives a needle up in its builder, before the sums.
`TestWeldedHullThin` now makes needles up to 32 m long and judges them up to 256,000 to 1, half of the largest
ratio found clean: of 12 million seeds, 4,541,773 solids, every one with a hull from its faces, and 1665 needles
past the ratio, counted, all with a hull too. (The plane measure is asked of exact shapes only: 1273 of the
solids are needles too slender for the grid to build and come from quickhull as float shapes, whose own planes of a
sliver face are up to 9 cm off its far vertices before any hull is made.) Every hull's mass, centre and inertia move in
their last bits (2e-7, 1 um, 2e-6 on ordinary hulls), so all 24 hashes change and nothing else is meant to: the
recorded jobs replay to their digests, the hull stage costs the same (24.1 against 24.2 ms on barrage), and
`check-fractures` is unchanged in kind (0 violations at 1 and 8 workers). The third way is not taken; past whatever
the patch covers, a cell without a hull is dust and counted, as before.
One contract test flipped with the new last bits, S12 (`TestBuildingGoesQuiet`): a block of the house's rubble
stirred at 28 s. By the catalogue's rule it was run perturbed, 156 runs before the patch and 156 after: "nothing
over 5 cm/s after 20 s" held in 139 of each, so it was luck, and the outcome is reworded to what S5 asks (at most 4
bodies over 0.5 m/s at the 20th and at the 30th second; 311 of 312). The defect behind it, a block of a rubble heap
that rocks on or tips off after lying still, is in the catalogue's row.
S5's 108 perturbed runs again, since the tower's hash changed: the tower comes down in all 108 (430 of 432 over four
sets); the highest stone left is at 7.86 m (seed 44; the limit is 8 m and the sets before had 5.6, 7.0 and 6.1 m, so
this one is close and is flagged, not tuned); nothing above the ground over 32.9 m/s, no step gain over 15.4 m/s,
nothing moving at the 20th second in any run. C6b runs them again.

**Tests** (all mechanism; the contract is unchanged at 117):
- `TestWeldedHull` (poly): a box as it is; a box with a corner cut 4 um deep, its three vertices welded to one; the
  five cells that once had no hull, as tables of integer planes (`test/hull_cells.h`), each with a valid reduced hull
  of at most 128 edges that keeps 0.9999 of the cell, and again from 40 points only (the floor); a prism of 43 sides;
  the low pyramid and a shallow cap on a block, whose apex is no support point and is kept.
- `TestWeldedHullThin` (poly): 1600 seeds of the thin-solid fuzz and needles, through the chain and through the
  reduced step alone; `lpf_test --fuzz n poly TestWeldedHullThin` for more (12 million seeds: 4,217,977 solids, all
  from their faces, 150,736 welded; 3 million seeds again with asserts on).
- `TestCellHulls` (fracture): every cell that needs a hull on the keep, the town and lumber under bombardment and of
  a stone block broken eight generations deep (11,630 cells): from its faces, valid, within a thousandth of the
  cell's volume, its planes within 12 um of their vertices.
- The hull census: `lpf_bench --check-fractures` builds each cell's hull by the chain beside the engine's own and
  counts it (from faces, welded, reduced with the volume left out, none, invalid, the plane and convexity maxima); a
  cell without a hull or with an invalid one is a violation, and `tools/check-fractures.py --strict` also fails on a
  reduced hull. On the four rungs at 1 and 8 workers: 23,872 cells, all from their faces, none reduced.

### C6b: the engine's hulls from the faces (2026-11-28; every hash changes)

`lpShape_CreateHull( shape, &path, &welded )` (`src/whull.h`) is now the engine's one way to a physics hull, at both
places that make one: the fracture job's hull loop (`src/fracture.c`) and `lpCreatePieceShape` (`src/world.c`:
authored parts, spawned templates, a piece that had no hull yet). An exact shape goes through C6a's two steps (its
own faces with the vertices of one corner welded; else a hull of fewer of its vertices); a float shape (a piece
past +-128 m, an authored part that could not be made exact: none of 4252) keeps quickhull, renamed
`lpShape_CreateHullQuick`. In builds with asserts every hull the engine makes is measured and asserted (a face's
vertex within 10 um of its plane, no vertex outside a plane). Quickhull is still called for an authored point
part's shape when its object is made (`lpMakePartShape`, C8), by the float merge of a float job, and by tests that
compare against it; GJK stays until C7.

**Every hash changes, all 24 (state and solver), on purpose.** Three things differ from quickhull's hull:
- the order of a hull's vertices, faces and edges. A box's hull from its faces has quickhull's 8 points and 6 planes
  in another order, and contact points, their order and their warm starts follow it. That alone moves the mech,
  whose parts are all boxes (36 pieces, none differing from quickhull's in a count, the volume or the centre);
- which vertices of a cluster stand: on the 4252 authored pieces the hulls have 35,151 vertices where quickhull kept
  35,144 (of 38,126). Per scene, pieces whose hull has other counts than quickhull's: walls 1 of 42, town 2 of 1150,
  pile 3 of 513, lumber 1 of 81, none elsewhere; welded: pile 161, town 17, lumber 8, tower 3, walls 2. Volumes
  agree within 8.9e-6, centres within 1.6 um, and no vertex of one lies more than 1.3 um outside the other;
- the planes, which are the cell's own and not quickhull's fit through the vertices it kept.

**Counted, so that a regression shows.** `lpFractureStats` gains `hullsFaces`, `hullsWelded`, `hullsReduced`,
`hullsQuick` and `reducedVolume`; the job keeps each cell's path (`hullPaths`, `hullWelded`; never hashed). Check h
of `--check-fractures` no longer builds a second hull: it measures the job's own. `tools/check-fractures.py` prints
them with the volume the reduced hulls leave out and fails on a cell without a hull or with an invalid one, with
`--strict` on a reduced one; `lpf_bench --growth` exits 5 on a reduced hull; the world counts the reduced hulls it
builds outside jobs (`reducedHulls`, none: `TestExactShapes`); F22 asks for no reduced hull.

| rung, 1 and 8 workers alike | cells that need a hull | from faces (welded) | reduced, m^3 left out | quickhull | none | most edges | off plane, mm | outside, mm | volume off |
|---|---|---|---|---|---|---|---|---|---|
| keep | 2218 | 2218 (328) | 0, 0 | 0 | 0 | 94 | 0.0101 | 0.0013 | 1.1e-5 |
| barrage | 13263 | 13263 (1399) | 0, 0 | 0 | 0 | 102 | 0.0100 | 0.0011 | 1.6e-5 |
| siege | 5378 | 5378 (972) | 0, 0 | 0 | 0 | 89 | 0.0101 | 0.0013 | 1.4e-5 |
| town | 3922 | 3922 (266) | 0, 0 | 0 | 0 | 66 | 0.0098 | 0.0010 | 2.2e-5 |

No violations, no volume lost by no rule (`hullFailVolume` 0), no thin cell. `lpf_bench --growth` (200 lineages, ten
generations) on stone and plaster at both hits, brick, wood and concrete: 277,051 jobs, 225,763 cells, none without
a hull, none reduced, none past 128 edges. With asserts on (`LP_FORCE_ASSERT`): the whole of `lpf_test`, 3 million
seeds of `TestWeldedHullThin` and six rungs of the bench pass.

**Speed.** The recorded jobs of C5's close (`rec/*_e.lpfr`), replayed alone by the three builds (CPU ms, best of 3;
C6a / the double sums / C6b). A job's digest covers its hulls, so the jobs that have one replay to another digest
(walls 218 of 342, keep 261 of 574, barrage 1824 of 3099, siege 674 of 2001, town 555 of 768); the cells are the
same.

| rung | hulls | whole jobs |
|---|---|---|
| walls | 3.0 / 3.0 / 1.2 | 12.1 / 12.1 / 10.2 |
| keep | 8.0 / 8.2 / 3.1 | 39.7 / 40.7 / 35.0 |
| barrage | 24.5 / 24.4 / 9.8 | 103.9 / 102.2 / 87.4 |
| siege | 19.7 / 19.9 / 7.5 | 96.2 / 96.5 / 83.6 |
| town | 5.9 / 6.0 / 2.5 | 24.2 / 24.2 / 20.5 |

The hull stage costs 40% of what it did and the jobs a seventh less, as the design expected. The ladder on the
Spark, medians of seven fragment scales, step average and (worst tick), ms; C6a / the double sums / C6b:

| rung | 1 worker | 2 workers | 8 workers |
|---|---|---|---|
| walls | 0.57 / 0.52 / 0.52 (5.4 / 5.6 / 4.9) | 0.63 / 0.59 / 0.57 (5.0 / 4.8 / 4.1) | 0.52 / 0.48 / 0.49 (4.5 / 3.4 / 3.9) |
| keep | 3.31 / 3.41 / 3.27 (14.4 / 14.4 / 13.7) | 3.33 / 3.44 / 3.23 (11.7 / 12.0 / 11.1) | 2.93 / 3.02 / 2.90 (9.1 / 9.3 / 8.8) |
| barrage | 6.59 / 6.56 / 6.53 (13.7 / 13.9 / 13.1) | 5.47 / 5.57 / 5.22 (12.2 / 11.4 / 10.4) | 4.17 / 4.22 / 4.14 (9.4 / 9.6 / 9.4) |
| siege | 8.47 / 7.82 / 8.50 (21.3 / 19.8 / 22.3) | 6.69 / 7.18 / 7.07 (15.4 / 17.3 / 17.6) | 5.23 / 5.32 / 5.24 (12.7 / 12.6 / 13.0) |
| town | 1.85 / 1.97 / 1.90 (6.6 / 6.8 / 6.4) | 2.02 / 2.07 / 2.03 (6.4 / 6.3 / 6.7) | 1.63 / 1.68 / 1.61 (5.6 / 6.1 / 6.1) |
| tower | 1.00 / 1.76 / 1.69 (5.3 / 8.0 / 7.0) | 1.10 / 1.68 / 1.52 (4.8 / 6.9 / 6.4) | 0.85 / 1.10 / 1.09 (4.1 / 6.0 / 5.4) |
| pile | 1.22 / 1.26 / 1.24 (5.2 / 5.6 / 5.4) | 1.35 / 1.38 / 1.42 (4.7 / 4.9 / 5.3) | 0.83 / 0.84 / 0.85 (3.4 / 3.1 / 3.8) |
| lumber | 0.09 / 0.11 / 0.10 (1.5 / 2.0 / 1.6) | 0.12 / 0.14 / 0.12 (1.7 / 2.1 / 1.7) | 0.13 / 0.16 / 0.14 (1.6 / 2.3 / 1.6) |

Each column is another run of a chaotic rung (the three builds do not share one simulation), so the table says only
that nothing moved: collision costs what it did (the hulls are quickhull's size), and the hull stage's saving is a
few hundredths of a millisecond a step. (The tower's jump is the double sums' run, explained there.)

**The review's evidence (g).**

*The fastest debris*, m/s, the median of seven fragment scales and (the worst), before (the double sums) and after:
walls 19.1 (21.2) and 19.5 (33.9: a piece that left the ground slab and fell for four seconds), town 19.8 (20.0)
and 19.9 (20.0), pile 26.8 (26.9) and 22.6 (26.0), lumber 21.1 (26.1) and 16.4 (20.6), tower 19.5 (27.2) and 22.7
(23.6), ruins 18.4 and 18.4, yard 30.1 (30.5) and 30.1 (30.1), keep 18.3 (19.1) and 18.1 (22.0), barrage 22.4
(22.4) and 20.1 (25.2), siege 21.5 and 23.4, track 27.8 (30.4) and 27.9 (58.6: below), mech 12.0 and 12.6. Bodies
that gain over 5 m/s in their first three ticks: 55 of 213,529 births before, 46 of 213,676 after; the largest such
gain 13.2 and 12.5 m/s.

*Overlap at birth*, taken from the physics engine itself: every contact point of a debris body in the step it is
born, against another cell of the same fracture job (on any body), by its depth. The review expected the welded
hulls to bring birth overlaps down. They cannot, because the hulls were never their cause, and the measure says
what is:
- With the keeper merge switched off (every material's `mergeSlack` 0, so that every cell is one cell of its job's
  tiling), 84 runs each: 692,991 such points before, 6 of them deeper than 3 um (all on the town, up to 41 mm,
  not looked into); 690,808 after, none deeper than 3 um, the deepest 2 um. So cells that tile do not overlap at
  birth, whoever builds their hulls, bar those six.
- With the merge as it ships: 583,963 points before, 35,585 of them (6.1%) deeper than 5 mm, the deepest 0.68 m;
  590,933 after, 35,612 deeper than 5 mm (6.0%), the deepest 1.02 m. Rung by rung the same before and after (keep
  4626 and 4405, barrage 10,885 and 10,351, siege 9724 and 10,524, town 4799 and 4760). On the keep's own run all 806 points
  deeper than 10 um have a body of several pieces on the other side: a keeper on the parent's body.

That overlap is the keeper merge's, by design: a merged keeper is the convex hull of its cells, accepted while the
hull is no more than the material's `mergeSlack` larger than they are (8% for stone, 30% for wood) and holds no
ejected cell's centroid. So it may cover any part of an ejected neighbour but its centre, and the neighbour is born
inside it by centimetres to a metre; the merged keepers of one piece overlap each other the same way, which shows
when they later come apart (the "deep overlap right after a split" of the roadmap's squeezed block). Not changed
here. A merge that refused a piece reaching into a cell it does not take can be tested exactly now; it changes the
look of every break and every hash, so it is put to the owner ("What is left").

*S5's 108 perturbed runs* (fifth set; all hashes changed, so the earlier four were not comparable run for run):
the tower comes down in 108 of 108 (538 of 540 over the five sets). Highest stone left 7.79 m (seed 55; over the
7.5 m watch line as seed 44 was at the double sums, under the limit of 8 m, which stays), 9 runs over 5 m. At 20 s
no body moves in 105 runs and one at most. Kicks (the largest gain in a step after the shots), the median and the
five largest: 9.1 and 12.6, 12.6, 13.1, 13.3, 15.4 m/s before; 9.3 and 13.6, 15.5, 17.7, 19.3, 38.6 after. Fastest
above the ground, the median and the largest: 25.1 and 32.9 before, 24.8 and 41.5 after. The 38.6 and the 41.5 are
one event, seed 83, and S5 fails in that run on both limits (25 and 40 m/s): a 69 kg block lying under a 29 t
section of the fallen tower leaves upward at 41.5 m/s in the step in which the 285 kg piece it lies on splits from
its body (tick 179). It is the squeezed block of seed 46 again (roadmap), the second in 540 runs, and not a hull's
doing as far as can be told: nothing about the hulls differs by more than 10 um. Recorded in the catalogue's row,
not tuned.

*On the track*, the ladder's own run after C6b has the same class of event: a wheel torn off at tick 255 is run
over by its own 1.7 t car at tick 292 and leaves downward at 58.6 m/s (14 of 60 fragment scales share that run up to
there; none of 60 before, where that wheel stayed on).

*The settling drop* of a freshly broken stack: none to see in the contact sheets (the brick wall's hole F19, the
walls F9, the tower S5, the keep and the town under bombardment, each before and after, looked at), and none to
expect: a hull's vertices are the cell's own, at most 1.3 um inside or outside its planes, so a stack of hulls
stands where the cells do.

**Tests that moved**, by the catalogue's rule on knife edges (each run again perturbed, before and after):
- V10 `TestTrackLap`: one car lost two wheels on the crates' wreckage. With the cars' velocities moved by parts in
  ten thousand at the start, all three cars lap whole in 18 runs of 25 before and in 18 of 25 after; two of three
  in all 50. Luck, so the outcome now asks for two of three, and the row says what stops a car.
- R9 `TestRigLosesLegs`, with the right front and rear legs off. Not luck: from 16 starting places the mech before
  C6b stalls, takes to its belly and makes 0.09 to 0.20 m/s; after, it never stalls long enough to, stays on its
  feet and goes crabwise, 2.0 to 2.6 m across in 10 s and 0.03 m/s backward, in all 16. Quickhull for the authored
  parts alone puts the old behaviour back, and the parts are boxes whose hulls differ only in the order of their
  vertices. So which regime the four-leg gait falls into hangs on contact detail: `gait.c` counts a stall in
  consecutive ticks, and one lurch while stepping starts the count again. The clause is reworded (it stays up and
  moves, forward or crabwise). A stall judged over a window was tried next and not taken ("What is left").
- `TestLockstepPair` and `lpf_bench --inject-desync` nudged the first moving piece of debris by one ulp; that is now
  a piece sliding to rest, whose ulp rounds away in the next step, leaving no desync to find. They nudge the
  fastest piece instead, and the test says so when the two worlds are the same again a step after the nudge.

### C7: the design (2026-11-28; for review, no code)

**What is decided where today.** Two float tests join pieces, and only one of them has GJK in it:

- `lpShape_Contact` (`poly.c`) is the *shared face* test and has no GJK: a face of each with normals opposite to
  within 2.6 degrees (dot under -0.999), plane offsets within 2 mm, and the two loops' overlap, clipped in 2D, which
  gives the bond its area, centre and extents. It runs in the bonds stage of a job for cells without Voronoi tags
  (masonry, radial, snaps, chips: `lpFindCellBonds`, pairs whose bounds come within 2 mm) and first in `lpTryBond`.
- `lpShape_NearlyOverlap` (`poly.c`) is the *weld* test, and the GJK is here: a vertex of one within 3 cm of every
  face plane of the other (`lpShape_SignedDistance`, either way round), else Box3D's GJK distance of the two float
  vertex sets under 3 cm (`lpPhys_HullDistance`: two solids can cross edge to edge with no vertex near the other).
  `lpTryBond` (`world.c`) asks it of two pieces of one body whose bounds come within 3 cm and which share no face of
  1 cm^2; if it says yes they get a weld, a nominal square patch of area 0.5 cbrt(v^2) of the smaller piece, facing
  from one centroid to the other. `lpTryBond` is called for the parts of a new object (`lpBondParts`) and, in the
  step, for every child of a fractured piece against each former neighbour of its parent (`impact.c`). The third
  caller is a test's validator (`lpWorld_ValidateBondGeometry`, at 3.5 cm).

So C7's subject is the weld test; nothing in a job calls GJK. Both tests read float shapes today whether or not the
pieces are exact.

**What the grown-plane test decides** (`lpXPoly_NearlyOverlap`, C3): whether a, clipped exactly by every face plane
of b pushed out by the margin, keeps a volume. It holds every pair within the margin (a point of a within the margin
of b is strictly inside every grown plane of b) and more at b's sharp edges and corners, where the grown planes meet
margin / sin(theta / 2) out. C3 built it to say yes when *either* direction does, which makes it a superset of
today's vertex tests, and compared it on authored parts only, where the two agreed on all 1,972 pairs.

**Measured** on the twelve rungs (600 ticks, one worker) with `lpTryBond` and `lpFindCellBonds` instrumented in a
scratch tree: every pair they try, by today's tests and by the candidates, the true distance of each pair by GJK, and
the time of each. The decisions taken were today's, so the runs are the ladder's own.

*Welds at creation* (the ten scenes; 1,893 pairs with no shared face): today welds 1,535 (121 of them only by GJK);
grown planes either way and both ways weld the same 1,535, none of them farther apart than 3.0 cm: authored parts
touch (1,463 within 0.1 mm), stand in a gap of 1 mm to 3 cm (72), or are well apart.

*Welds in the step* (children against their parent's former neighbours):

| rung | pairs tried | by a shared face | examined | welded today (of them by GJK) | either way: same / new / lost | both ways: same / new / lost | farthest weld, cm: today / either / both |
|---|---|---|---|---|---|---|---|
| walls | 975 | 552 | 423 | 267 (0) | 267 / 5 / 0 | 265 / 0 / 2 | 6.6 / 8.9 / 3.1 |
| town | 3989 | 2673 | 1316 | 1078 (53) | 1078 / 18 / 0 | 1077 / 1 / 1 | 5.1 / 7.4 / 3.5 |
| pile | 70 | 0 | 70 | 68 (0) | 68 / 0 / 0 | 68 / 0 / 0 | 1.1 / 1.1 / 1.1 |
| lumber | 223 | 44 | 179 | 156 (0) | 156 / 2 / 0 | 156 / 1 / 0 | 1.6 / 3.6 / 3.1 |
| tower | 3218 | 1153 | 2065 | 1200 (10) | 1200 / 68 / 0 | 1185 / 5 / 15 | 13.8 / 13.8 / 9.2 |
| ruins | 64 | 27 | 37 | 25 (0) | 25 / 3 / 0 | 24 / 0 / 1 | 4.2 / 4.2 / 1.8 |
| yard | 95 | 75 | 20 | 8 (0) | 8 / 0 / 0 | 8 / 0 / 0 | 2.0 / 2.0 / 2.0 |
| keep | 6714 | 4380 | 2334 | 853 (11) | 853 / 96 / 0 | 842 / 8 / 11 | 6.3 / 16.7 / 4.2 |
| barrage | 11109 | 6792 | 4317 | 3373 (74) | 3373 / 55 / 0 | 3368 / 7 / 5 | 5.4 / 10.7 / 3.7 |
| siege | 15734 | 9515 | 6219 | 2534 (38) | 2534 / 260 / 0 | 2496 / 29 / 38 | 10.7 / 14.4 / 5.2 |
| track, mech | 69 | 65 | 4 | 3 (0) | 3 / 0 / 0 | 3 / 0 / 0 | 1.9 |
| all | 42,260 | 25,276 | 16,984 | 9,565 (186) | 9,565 / 507 / 0 | 9,492 / 51 / 73 | 13.8 / 16.7 / 9.2 |

The same welds by the true distance between the two pieces:

| test | under 0.1 mm | to 1 mm | to 1 cm | to 3 cm | 3 to 3.5 cm | to 4.25 | to 6 | farther |
|---|---|---|---|---|---|---|---|---|
| today (vertex tests, then GJK) | 7334 | 69 | 574 | 1455 | 74 | 32 | 21 | 6 |
| grown planes, either way (C3's) | 7334 | 69 | 574 | 1455 | 209 | 200 | 156 | 75 |
| grown planes, both ways | 7334 | 69 | 574 | 1455 | 77 | 27 | 6 | 1 |

**Which is right.** The rule is "within 3 cm", and all three take every one of the 9,432 pairs that are; they differ
only in what they take beyond it, and none of that is right:
- *Today's* takes 133 pairs farther than 3 cm, up to 13.8 cm (tower, tick 471, pieces 2080 and 772: 0.042 and
  0.044 m^3 of stone 13.8 cm apart, welded). Its GJK is exact about distance, but its vertex test, which decides 98%
  of the welds, is already a grown-plane test: `lpShape_SignedDistance` is the greatest plane distance, so a vertex
  that faces a knife edge passes from far off. The 186 welds GJK alone finds are all within 3 cm, as they must be.
- *Either way* keeps all of today's and adds 507 (5%), up to 16.7 cm (keep; siege, tick 458, pieces 2832 and 2826:
  14.4 cm apart): the vertex test's over-reach, extended from a's vertices to all of a.
- *Both ways* (a reaches b grown *and* b reaches a grown) is still a superset of "within the margin", by the same
  proof once in each direction, and the over-reach is left only where a sharp feature of each faces the other: 111
  pairs beyond 3 cm against today's 133, the farthest 9.2 cm (tower, tick 449, pieces 1810 and 1620), 104 of them
  under 4.25 cm. Against today it loses 73, every one a vertex-test weld between 3.05 and 13.8 cm, and adds 51
  between 3.06 and 9.2 cm (47 under 4.25 cm: edge to edge, where no vertex test passes and GJK refuses). Net 22
  welds fewer in 9,565.

Two cheaper ways to cut the over-reach were tried in floats on top of either way and dropped: capping planes along a
cube's 26 directions (416 new, 21 lost) and bevel planes through each edge and vertex (253 new, 66 lost, at three
times the cost). Both ways is tighter than either and needs no new plane.

**Proposed: the weld test is grown planes both ways, on the exact forms, for a pair of exact pieces.** A weld then
means: no direction of either piece's faces separates the two by more than the margin. Margin 1,967 grid units
(3 cm rounded up), as C3 used. A pair with a float piece (one reaching past 128 m in its body's frame, or a part
that could not be made exact: none of the ladder's 4,252) keeps `lpShape_NearlyOverlap`, GJK and all. The test's
validator asks the same question of an exact pair, at its wider margin.

**Shared faces, measured with it.** Could `lpShape_Contact`'s tolerances go too, a shared face being two faces on
exactly opposite integer planes? Float test against exact identity (same clip for the area):
- *A job's cells* (the bonds stage): 31,063 pairs tried on the six rungs with such cells, 24,660 bonded (barrage
  16,276, town 6,429, walls 1,423, track 290, yard 241, tower 1), and the two agree on every pair, with the same
  area to the bit. Sibling cells share planes exactly, as check (c) of the validators says.
- *Authored parts* (the ten scenes): 8,242 of 9,046 face bonds are on exactly opposite planes; 804 are not (keep
  672, town 132). Each part is made exact on its own, so two faces authored at one float position
  can land one grid unit apart (625213 against 625214 on the keep), and a turned part's snapped normal can differ
  from an axis by 2^-23 (the town's roofs against their walls). C3's "exact coincidence for free" holds for 91% of
  the faces, not all.
- *Children against neighbours*: 24,268 of 25,276; the 1,008 others (barrage 706, town 275) are the cells of those
  parts.

So exact identity is safe inside a job and loses a tenth of the face bonds between authored parts, which would turn
into welds with a nominal area in place of their own. Proposed: the job's bonds by exact identity (no decision
changes: no hash should, to be shown), `lpTryBond`'s shared-face test left as it is. Making neighbouring parts'
faces coincide when an object is made is a change to C5b1's part snapping and is put as a question.

**Cost.** In `lpTryBond`, ms summed over a rung's 600 ticks and (the worst step), one worker:

| rung | pairs examined | today | both ways, exact | with a float filter in front, pairs that reach the exact test |
|---|---|---|---|---|
| walls | 423 | 0.24 (0.05) | 1.4 (0.32) | 0.7 (0.14), 91 |
| town | 1316 | 0.33 (0.04) | 2.3 (0.38) | 1.4 (0.19), 407 |
| lumber | 179 | 0.19 (0.03) | 2.3 (0.42) | 1.2 (0.17), 53 |
| tower | 2065 | 1.32 (0.09) | 8.0 (0.57) | 4.1 (0.26), 336 |
| keep | 2334 | 1.81 (0.20) | 4.4 (0.43) | 3.7 (0.34), 895 |
| barrage | 4317 | 1.74 (0.11) | 14.6 (1.08) | 7.7 (0.52), 1087 |
| siege | 6219 | 4.80 (0.23) | 13.7 (0.48) | 10.6 (0.40), 2220 |

(pile, ruins, yard, track, mech: under 0.5 ms a rung either way.) The exact test costs three to eight times today's,
because it clips where today's reads vertex distances: 13 ms more over barrage's 600 ticks (0.02 ms a step on a
6.5 ms step) and up to 1 ms more in its worst step. The filter is today's vertex arithmetic used only where it is
certain: a vertex of a inside every grown plane of b by a slack says yes, a face of b with all of a beyond its grown
plane by the slack says no, anything else goes to the exact test. With 0.1 mm of slack it decided 70% of the pairs
and was never wrong in 32,382 directions; the slack needs its bound derived (float planes and vertices against the
exact ones at 128 m) and, as in the speed pass, the exact test asserted behind it in builds with asserts. Filtered,
the switch costs 6 ms over barrage's 600 ticks and 0.4 ms in its worst step. At creation: town 0.3 to 1.1 ms once,
keep 0.02 to 0.2. The scratch version also converts both shapes to `lpXPoly` each time (a fifth of its time); the
built one loads a from the shape and reads b's planes. The job's bonds by exact identity cost what the float test
does (barrage 3.8 against 4.3 ms).

**Hashes.** At creation nothing changes on any rung (the same 1,535 welds), so every scene is built as it is. In the
step the bonds differ on walls, town, lumber, tower, ruins, keep, barrage and siege (the table's new and lost), and
their hashes will change; pile, yard, track and mech have no pair that differs and should keep theirs. The tower's
changes, so S5's 108 runs are run again.

**Commits.**
1. *C7a, no hash change:* the two-way test on shapes with its filter (`xpoly.h`), called by nothing in the step;
   tests (C3's fuzz again for both ways: every pair within the margin taken, boxes exactly, the filter never
   disagreeing with the exact test); a census of welds in the bench (`--check-welds`: every pair `lpTryBond`
   examines by both tests, same, new and lost with the true distances; the world counts, decides as today); the
   job's bonds by exact identity if agreed, with the digests of the recorded jobs unchanged as the proof.
2. *C7b, the switch (eight hashes):* `lpTryBond` asks the exact test of exact pairs, the validator with it; the
   ladder A/B at 1, 2 and 8 workers with worst ticks, potato-pc, S5's runs, contact sheets; the census then reports
   what the float test would have said.

**What C8 still has to do after it.** GJK and quickhull are then called only for float shapes (and quickhull by
`lpMakePartShape`): C8 moves them out of the physics backend, or drops GJK with the float weld if float pieces may
weld by the vertex tests alone. `lpShape_Contact`'s three tolerances in `lpTryBond` (and the question of parts'
faces one unit apart). The tolerances left in fracture and the plane-shift workaround. Whose solid is weighed. The
record, the review, the exit check.

**Questions for the lead.**
1. Both ways (proposed: 51 new and 73 lost in 9,565, nearer the rule than today) or C3's either way (nothing lost,
   507 new, up to 16.7 cm)?
2. The float filter in front (half the added cost, one more bound to prove and assert), or the exact test alone?
3. The job's bonds by exact identity in C7a, given no decision changes in 24,660?
4. Authored parts whose shared faces are one grid unit apart or tilted by 2^-23: leave `lpShape_Contact`'s float
   test in `lpTryBond` (proposed for C7), or have C8 make neighbouring parts' faces coincide when the object is
   made (hashes of every scene)?
5. One for the owner, not for C7: 2,029 of the step's 9,565 welds (21%) join a child to a neighbour it does not
   touch, across 1 mm to 3 cm of air, each with the nominal area. That is the 3 cm margin doing at run time what
   it was written for at creation (a roof plank on a gable); whether a child should inherit its parent's weld
   across a gap is a behaviour question the exact test neither answers nor changes.

**The lead's answers (2026-11-28), which C7a and C7b build.**
1. Both ways. A weld means neither piece's faces separate the two by more than the margin, 1,967 grid units as in
   C3. `lpXPoly_NearlyOverlap`'s header says what that gives up against the float test's vertex tests (73 welds, all
   beyond 3 cm) and why that is right. Exact pairs only: a pair with a float piece keeps `lpShape_NearlyOverlap`,
   GJK included. The validator asks an exact pair the same question at 3.5 cm.
2. No float filter. An exact check in front of the clip, with no slack to derive: each shape's own exact vertices
   against the other's grown integer planes. A vertex strictly inside every grown plane says the direction is yes, a
   grown plane with every vertex on it or beyond says the pair is no, and only an undecided direction clips; the
   shape is loaded and the other's planes read without an `lpXPoly` each time. The fuzz must show the check never
   disagrees with the clip over a million pairs or more, with boxes exactly and every pair within the margin taken.
   If a rung's worst step at one worker still gains more than 0.5 ms, stop before adding anything float.
3. Yes: the job's bonds by exact plane identity in C7a for exact cells, float cells keeping the float test, proved
   by the recorded jobs' digests at 1 and 8 workers and the 24 hashes.
4. `lpTryBond` keeps `lpShape_Contact`'s float face test for C7. C8 measures snapping neighbouring parts' faces to
   one integer plane when an object is made (how many of the 804 it fixes, and what causes the 2^-23 tilts) and
   decides with those numbers; not taken if a tolerance stays anyway.
5. The gap welds go to the owner, with numbers from C7a's census and no behaviour change: of the step's welds
   across more than 0.1 mm, how many had the parent bonded to that neighbour by a face and how many by a weld.

### C7a: the weld test both ways, built and counted (2026-11-28; no hash changes)

What the design said, with the lead's answers: built, called by nothing that decides, and measured again by the
engine's own census. All 24 hashes are the same (`tools/bench.py --strict-solver`).

**The test** (`src/xpoly.h`). `lpXPoly_NearlyOverlap` is both ways now (`lpXPoly_GrownInside` is one direction: the
clips, the definition). `lpShape_NearlyOverlapExact( a, b, margin, work, stats, how )` is the engine's form: two
shapes with their exact forms, no `lpXPoly` made. Each direction is decided on a's own exact vertices (each the
meeting point of its triple's planes, made when first asked) against b's grown planes:
- a vertex of a strictly inside every grown plane of b: a reaches b (a point of a in b's open grown region, so a
  keeps a volume around it);
- a grown plane of b with every vertex of a on it or beyond: it does not (a is the hull of its vertices), and the
  pair is refused without asking the other direction;
- neither: the clip, by the planes that have a vertex of a on them or beyond (the others cut nothing of a).

There is no tolerance and no slack in it: the check and the clip are the same exact classification
(`lpIVertex_ClassifyFrom`, the speed pass's). What is tuned is only the order of asking, which changes the cost and
never the answer: each vertex is asked first of the plane the vertex before it failed at, and a vertex is not made
once one is found inside. Builds with asserts run the clip behind every checked answer.

**The fuzz** (`TestWeldCheck`, suite `geom`; `lpf_test --fuzz n geom TestWeldCheck` for n pairs). Solids scattered
about a margin apart (hulls of random grid points, and boxes), and the cells of blocks cut by snapped planes, some in
parallel pairs 0.3 to 2.5 margins apart (as a fracture's cells meet: sharing planes, touching, apart by a sliver's
width); margins of 50 to 2,450 units and the engine's 1,967; up to 64 m from the origin. Every pair is asked both
ways round and each direction's answer held against `lpXPoly_GrownInside`:

| run | pairs | directions | decided by a vertex inside | by a plane with nothing inside | by a clip | disagreements | within the margin, refused |
|---|---|---|---|---|---|---|---|
| release, `--fuzz 2000000` | 2,000,027 | 5,361,496 | 2,621,763 | 2,604,704 | 135,029 | 0 | 0 |
| with asserts, `--fuzz 1500000` | 1,500,019 | 4,026,383 | 1,977,188 | 1,946,771 | 102,424 | 0 | 0 |

The default slice is 250,000 pairs (0.7 s; ASan and UBSan run it). `TestGrownFuzz` keeps C3's two checks for both
forms of the test: 4,000 pairs of boxes, each taken exactly when within the margin on every axis (2,022 are), and
6,000 pairs of known distance, the 2,015 within the margin all taken, 19 of the 3,985 beyond it (up to 1.09 margins),
none that GJK takes refused. The float test takes 100 of those pairs that both ways does not, all beyond the margin.
The parts of the 13 scenes (C3's G5) still weld the same by both: 1,590 of 1,972.

**Found by the fuzz: Box3D's GJK can say 0 for two solids well apart.** One pair in four million (two 8-vertex cells
0.75 m apart, 48 m from the origin): `b3ShapeDistance` returns distance 0 with both closest points at (1024, -128,
128), and 0.748 m with the two shapes exchanged; the same at the origin. It was recorded in `PATCHES.md`'s known
issues and patched the same day by the lead (307fa24: `b3SolveSimplex4`'s inside region asks for four coordinates of
one sign; no hash changes). It is the float weld test's last word today (for a pair whose bounds are within 3 cm and
whose vertex tests fail), so such a pair would be welded; none of the ladder's 18,877 examined pairs has two GJK
answers (the census asks both orders and counts them). After C7b only a pair with a float piece asks GJK at all.

**The census** (`lpWorld_SetWeldCensus`, `src/world.h`; `lpf_bench --check-welds`, `bench/welds.c`). Every pair
`lpTryBond` tries, when an object is made and in the step: by a shared face or examined; the float test and the
exact one, same, new and lost, each by the pair's true distance (GJK, the larger of the two orders) in eight bins
with the farthest pair named; what decided each direction of the exact test; each test's time, summed and in its
worst step, the clips' apart; and the step's welds across more than 0.1 mm by how the fractured parent held that
neighbour (a bond now remembers whether it is a weld, and across a gap or not: `lpBond.weld`, read by the census
alone, not hashed). The world decides as before; a run with the census has the run's hash (`TestWeldCensus`:
the keep under bombardment with and without, and what the two tests do not share is beyond 3 cm). Exit 5 if a pair
within the margin (less 0.1 mm) is refused by the exact test, 6 if worker counts disagree. On the twelve rungs it
gives the design's numbers again: when objects are made 1,893 examined, 1,535 welded by both, none new or lost; in
the step 16,984 examined, 9,565 by the float test, 9,543 by the exact one, 9,492 the same, 51 new and 73 lost, all
124 beyond 3 cm, none within the margin refused.

**Cost by layer**, one worker on the Spark, one rung at a time, best of three; ms over a rung's 600 ticks and (in
its worst step). The times include the census's own clock reads (two around the float test, three for the exact
one, about 25 ns each):

| rung | pairs examined | float test | exact test | its check on vertices | its clips | worst step gains | directions checked / clipped |
|---|---|---|---|---|---|---|---|
| walls | 423 | 0.31 (0.065) | 0.49 (0.084) | 0.33 | 0.16 | +0.02 | 600 / 92 |
| town | 1316 | 0.45 (0.057) | 1.25 (0.130) | 0.73 | 0.51 | +0.07 | 1940 / 464 |
| pile | 70 | 0.02 (0.005) | 0.12 (0.054) | 0.07 | 0.05 | +0.05 | 123 / 15 |
| lumber | 179 | 0.17 (0.037) | 0.60 (0.128) | 0.31 | 0.29 | +0.09 | 283 / 54 |
| tower | 2065 | 1.70 (0.106) | 2.53 (0.157) | 1.81 | 0.72 | +0.05 | 2927 / 354 |
| ruins | 37 | 0.03 (0.016) | 0.07 (0.048) | 0.04 | 0.03 | +0.03 | 51 / 10 |
| keep | 2334 | 2.47 (0.272) | 3.09 (0.324) | 1.95 | 1.13 | +0.05 | 2311 / 926 |
| barrage | 4317 | 2.21 (0.130) | 5.26 (0.389) | 3.18 | 2.08 | +0.26 | 6546 / 1166 |
| siege | 6219 | 6.47 (0.306) | 8.47 (0.371) | 5.37 | 3.10 | +0.07 | 6549 / 2308 |

(yard, track, mech: under 0.05 ms either way.) The check decides 80% of the directions asked (21,360 of 26,754: a
vertex inside 16,182, a plane 5,178) and the clips, by 5.9 planes each, the rest. The switch will cost 3 ms over
barrage's 600 ticks and 2 over siege's, and at most 0.26 ms in any rung's worst step (barrage, tick 368: 0.39
against 0.13), under the 0.5 ms the lead set as the limit for going on without a float filter. The design's filtered
estimate was 7.7 ms and 0.52 on barrage; exact and unfiltered clips were 14.6 and 1.08. When objects are made: 1.07
ms against 0.25 over the ten scenes (town 0.67 against 0.20, keep 0.26 against 0.03), once.

**The job's bonds by exact plane identity** (`lpShape_ContactExact`, `poly.h`; `lpFindCellBonds`): two exact cells
without Voronoi tags share a face where they hold one plane, a plane and its negation, with no tolerance; the patch
is measured as before. Cells of a float job keep the float test. Proof that nothing moves: the jobs of walls, keep,
barrage, siege, town, yard and track recorded at C6b, at 1 and at 8 workers (14 recordings, 14,356 jobs), all replay
to their recorded digests, which hash every bond's cells, area, centre, normal and extents; and the 24 hashes. The
bonds stage costs what it did (barrage 3.0 ms of its jobs' 96, town 1.0, walls 0.5).

**The welds across a gap, for the owner's question.** (Counted with pairs bonded several times, as bonds then were;
recounted each pair once in the review's B2, below: the shares hold.) Of the step's 9,565 welds by the float test,
2,231 join two pieces more than 0.1 mm apart. By how the fractured parent was bonded to that neighbour:

| the parent held the neighbour by | welds across a gap | to 1 mm | to 1 cm | to 3 cm | farther |
|---|---|---|---|---|---|
| a shared face | 1,404 (63%) | 44 | 371 | 907 | 82 |
| a weld where they touch (within 0.1 mm) | 185 (8%) | 6 | 36 | 122 | 21 |
| a weld across more than 0.1 mm | 642 (29%) | 19 | 167 | 426 | 30 |

So "a child welds across a gap only where its parent was welded across one" would keep 642 of the 2,231 (29%), and
827 (37%) if any weld of the parent counts. The 1,404 under a face are children that do not touch the neighbour
their parent shared a face with: a sibling lies between, or the keeper merge took the face. By rung, face / touching
weld / weld across a gap: walls 23 / 3 / 6, town 75 / 16 / 33, pile 5 / 0 / 0, lumber 0 / 1 / 31, tower 103 / 36 /
40, ruins 3 / 1 / 1, keep 284 / 17 / 106, barrage 208 / 51 / 121, siege 700 / 60 / 304, yard 1 / 0 / 0, track 2 /
0 / 0. Stone is mostly the first kind, logs wholly the last (their parts are authored apart). With the exact test
the three are 1,398, 182 and 629 of 2,209. Nothing is changed by this count.

### C7b: the switch (2026-11-28; eight hashes change)

`lpTryBond` asks the exact test (`lpShape_NearlyOverlapExact` at 1,967 grid units) of two exact pieces, and
`lpWorld_ValidateBondGeometry` asks the same question at 3.5 cm (2,294 units). A pair with a float piece keeps
`lpShape_NearlyOverlap`, GJK and all; no run has one. No GJK and no float decides a weld between exact pieces any
more; the census goes on asking the float test and says what it would have done.

**Hashes.** Eight rungs change, state and solver, as the design said: walls, town, lumber, tower, ruins, keep,
barrage, siege. Each has welds the two tests take differently (below), and the runs part from the first one. Pile,
yard, track and mech keep theirs at 1 and 8 workers: their step's welds are the same by both tests (68, 8, 2 and
1). Nothing changes when objects are made (1,535 welds, the same pairs).

**The census after the switch** (`lpf_bench --check-welds`, twelve rungs, the runs as they are now). In the step
16,702 pairs examined; the exact test welds 9,405; the float test would have welded 9,401 of those pairs; 9,345 the
same, 60 the float test would have refused, 56 it would have taken that are refused now. Every pair truly within 3
cm is welded (9,286; none within the margin refused). Beyond 3 cm:

| rung | welds | of them beyond 3 cm: now (farthest) | the float test, same pairs (farthest) | only now / only the float test |
|---|---|---|---|---|
| walls | 265 | 2 (3.1 cm) | 4 (6.6) | 0 / 2 |
| town | 1,077 | 3 (3.5) | 0 (2.9) | 3 / 0 |
| lumber | 159 | 3 (3.1) | 0 (1.6) | 3 / 0 |
| tower | 1,167 | 8 (3.7) | 15 (6.2) | 4 / 11 |
| ruins | 24 | 0 (1.8) | 1 (4.2) | 0 / 1 |
| keep | 871 | 31 (4.2) | 26 (5.7) | 13 / 8 |
| barrage | 3,295 | 11 (3.7) | 6 (5.4) | 7 / 2 |
| siege | 2,468 | 61 (5.0) | 63 (10.7) | 30 / 32 |
| all twelve | 9,405 | 119 (5.0) | 115 (10.7) | 60 / 56 |

By distance the 119 are 87 under 3.5 cm, 25 under 4.25, 7 under 6 and none farther; the float test's 115 would have
been 65, 25, 22 and 3. So the count beyond the margin is the same and its tail is gone: the farthest weld is 5.0
cm where it was 10.7 (13.8 on the runs of the design). What stays beyond 3 cm is what grown planes take by
construction, an edge or corner of each facing the other.

**Cost.** In `lpTryBond`, one worker, ms over 600 ticks (worst step), the exact test now against the float test on
the same pairs: walls 0.50 / 0.32 (0.08 / 0.07), town 1.33 / 0.49 (0.12 / 0.05), lumber 0.63 / 0.19, tower 2.61 /
1.76 (0.16 / 0.10), keep 3.09 / 2.46 (0.34 / 0.27), barrage 5.30 / 2.30 (0.39 / 0.13), siege 8.28 / 6.32 (0.38 /
0.31): C7a's forecast, and 0.26 ms at most in a worst step. On the ladder it does not show. Medians of seven
fragment scales, step avg (worst tick) ms, C7a / C7b, the machine otherwise idle:

| rung | 1 worker | 2 workers | 8 workers |
|---|---|---|---|
| walls | 0.54 / 0.53 (5.0 / 5.0) | 0.52 / 0.52 (3.8 / 3.7) | 0.48 / 0.48 (3.6 / 3.4) |
| keep | 3.10 / 3.18 (12.8 / 13.6) | 3.04 / 3.04 (10.2 / 10.8) | 2.80 / 2.77 (8.7 / 9.1) |
| barrage | 6.73 / 6.64 (13.7 / 13.1) | 4.97 / 4.95 (10.9 / 10.2) | 4.09 / 4.08 (9.3 / 9.5) |
| siege | 8.77 / 8.64 (22.4 / 21.5) | 6.47 / 6.45 (16.1 / 15.9) | 5.28 / 5.33 (13.4 / 12.5) |
| town | 1.96 / 1.92 (6.6 / 7.2) | 1.73 / 1.73 (6.2 / 6.0) | 1.61 / 1.63 (5.9 / 6.1) |
| tower | 1.73 / 1.73 (7.3 / 8.0) | 1.45 / 1.43 (6.1 / 6.2) | 1.16 / 1.16 (5.6 / 6.0) |
| pile | 1.26 / 1.26 (5.5 / 5.7) | 1.16 / 1.14 (4.1 / 4.7) | 0.86 / 0.82 (3.8 / 3.6) |
| lumber | 0.09 / 0.09 (1.4 / 1.4) | 0.11 / 0.11 (1.1 / 1.4) | 0.13 / 0.14 (1.5 / 1.7) |

Every difference is inside the seven runs' spread (keep's worst tick at one worker 12.4 to 13.6 before, 12.9 to
14.1 after; tower's 6.5 to 9.2 and 6.1 to 10.0); pile is the same simulation and moves as much. Counts stay where
they were (keep 260 and 262 fractures, barrage 1,990 and 1,981, siege 691 and 690, town 621 and 620 at the median).

**S5's 108 perturbed runs** (sixth set; the tower's hash changed). The tower comes down in 108 of 108 (646 of 648
over six sets). Highest stone 7.98 m (seed 99, a stump: 2 cm under the limit, flagged and the limit not raised; it
was 4.35 m in the fifth set, as seeds 44 and 55 were 7.86 and 7.79 in theirs and 2.9 to 4.6 since), the next 6.31;
ten runs over 5 m. At 20 s nothing moves in 103 runs, one body at most. Fastest above the ground: median 24.9,
largest 34.0 m/s (seed 106); 41.5 before (seed 83, the squeezed block, whose run peaks at 22.7 m/s now).
Largest gain in a step after the shots: median 9.3, the five largest 13.4, 13.6, 13.8, 15.5 and 23.1 (seed 24: a
0.099 m^3 block born at tick 154, from 4.7 to 27.8 m/s in the step of tick 168 at 2 m up, under the falling
tower: the squeezed block's kind, under the 25 m/s limit, so the outcome holds in all 108). No limit is passed in
this set.

**The catalogue.** All 117 contract tests pass as they are and no row's wording moves; S5's row has the sixth set.
The full suite passes with asserts on (the clip run behind every checked answer of the engine's own welds).

**Contact sheets** (before C7a's binary, after C7b's; F19, S5, keep, siege, town, tower under bombardment; looked
at): F19's four frames are the same files byte for byte (that script's run has no weld the tests take
differently), and so are three of S5's four (the fourth differs in bytes and not to the eye): the scripted tower
falls the same way to the same heap; keep, siege, town and tower have the same craters, breaches and
spread of rubble, differing as two runs of a chaotic scene do (single stones, which roof plank lies where). I saw
no piece hanging in the air and none held to a wall across a gap in either.

### C8: the plan (2026-11-28; reviewed the same day: the lead's answers are at its end)

What closing 11a still takes, item by item, with what was measured for it (scratch worktree `build/c5/c8wt` at
a4cbd37; nothing here is built). The roadmap's words for 11a: integer sites and bisector planes, exact
classification, hulls from exact topology; the plane-shift hack and every tolerance flip in fracture removed;
quickhull and GJK into a geometry module of our own. Exit: recorded blasts fracture exactly.

**Where each stands today.**

| the roadmap's item | state after C7b |
|---|---|
| integer sites and bisector planes | done (C5: `xvoronoi`, the grain's metric bisectors, the other patterns' snapped planes) |
| exact classification | done (C1, C5; the double filter in front of it proved in `geom.h` and asserted) |
| hulls from exact topology | done (C6b: every hull of the runs from its cell's own faces, none from quickhull) |
| the plane-shift hack removed | not reached on any run (0 shifts, 0 float jobs on the twelve rungs), but still in the code: the float clip (`lpPoly_ClipCounted`, `poly.c`) and the float patterns behind it, kept for a piece with no exact form |
| every tolerance flip in fracture removed | the float path's (below, 1); one left on the exact path (3); one filter (4); authored parts' shared faces (5), which is bonding and not fracture |
| quickhull and GJK in a module of our own | the engine's exact path calls neither; quickhull is still called for an authored part's extents and by the float path, GJK by the float weld test and the census (2) |
| recorded blasts fracture exactly | holds: `check-fractures.py --strict` exits 0 on keep, barrage, siege and town at 1 and 8 workers (6,616 jobs, 33,315 cells, 0 violations, every hull from its faces) |

**1. The float fracture path goes, and with it the plane shift and the float tolerances.** Today a piece with no
exact form (an authored part that reaches past 128 m in its object's frame, or past the polyhedron's limits) keeps a
float shape, breaks by the float patterns (`lpFracture`: the clip with `input->tolerance` 2e-5 and its plane shift,
the chips' clips at 1e-5, the float merge's 2e-3 and its quickhull per pair, `lpShape_Contact` at 2e-3 for its
bonds), gets its hull from quickhull and welds by `lpShape_NearlyOverlap` with GJK. No scene has one (0 float parts
of 4,252, 0 float jobs) and fracture cannot make one (a cell lies inside its parent). Proposed: an object with a
part that cannot be made exact is refused when it is made (`lpCreateObject` fails and says which part and which
limit), so every piece is exact, and all of that code goes: about 1,000 of `fracture.c`'s 2,047 lines (the float
Voronoi, radial, masonry, snap, chips and `lpMergeCells`), the float clip in `poly.c` (about 280 lines),
`lpShape_CreateHullQuick`, `lpShape_NearlyOverlap`, `lpShape_Contact`'s use in a job, the job's
`exact` flag, `lpStats.planeShifts` and the bench's float columns. Site draws, the masonry plan and the fates of
cells stay as they are (choices on canonical floats, "What stays in floats" above). The tests of the float stages
go with them (`TestClipBox`, `TestClipFuzz`, the float half of `test_xpoly`'s comparison, the bench's
`--exact-voronoi` and `--exact-merge` against the float stage, `TestFractureAtRange`'s float job, which becomes
"an object reaching past 128 m is refused"); tests that only use `lpFracture` to get cells move to the job.
*Hashes: none change* (proof: 24 the same, and the recorded jobs replay to their digests before the snapshot
version is bumped for the lost flag).

**2. Quickhull and GJK leave the engine.** With (1) quickhull has one caller left in the engine: a points part's
half extents in `lpMakePartShape` (the bounds of quickhull's polyhedron). Taken from the exact polyhedron's bounds
instead, measured: *no hash changes* on the ten scenes (walls, town, pile, lumber, tower, ruins, yard, keep, track,
mech; barrage and siege are town and keep). GJK has the census's true distance left (`lpCensusWeld`), which the
bench can hand in as a function, so `src/` calls neither. Proposed: `lpPhys_CreateHull` and `lpPhys_HullDistance`
leave `phys.h`, the list of what a physics backend must provide, and stay as two extras of the Box3D backend in a
header of their own that only tests and the bench include (the build's include scan enforces it), for the tests that
compare against quickhull or test Box3D's own (`TestQuickhullThin`) and those that take GJK's distance as the truth
(the weld fuzz, `TestGjkFlatTetrahedron`, the census). The roadmap's "a geometry module of our own" is then met by
having no need of one: our hulls are `whull.c` and `xhull.c`, our distance question is the grown-plane test.
Milestone 12's backend needs neither service. *Hashes: none change.*

**3. The last tolerance flip on the exact path: which cells stay anchored** (`impact.c`, `lpIntegrateFractureJob`:
`lpShape_HasFaceOnPlane( cell, anchorPlane, 1e-3f )`, a face within 2.6 degrees and 1 mm of the parent's anchor
plane, in floats). Exactly: a kept cell stays anchored when it holds the anchor plane itself. Measured on ten
rungs: 321 anchored parents fractured, each with exactly one exact plane as its anchor; of their 1,855 kept cells
the two tests anchor the same 535 and differ on none. To build it the piece carries its anchor as an `lpIPlane`
in place of the float plane (set when the object is made, inherited by cells, hashed). *Hashes: all 24 change in
state* (the hashed field changes its form; no decision changes on the runs), so it is its own commit. The other
way is to leave the float test and call it a rule on canonical floats; I would take the exact one, since "no
tolerance flip left in fracture" is the milestone's own sentence and this is one.

**4. A filter that cannot decide, tightened.** `lpFindCellBonds` skips a pair of cells whose float bounds are more
than 2 mm apart before the exact face test. Two cells on one plane have bounds that meet to within the rounding of
their vertices (half a grid unit), so the 2 mm never decides; it becomes a grid unit so that nobody has to wonder.
The bond's least area (1 cm^2, three places) gets a name; it is a rule about a measured patch, like the dust
rule's 0.1 mm. *Hashes: none expected* (digests of the recorded jobs).

**5. Authored parts' shared faces (C7's question 4): measured first, built only if it removes the tolerance.**
`lpTryBond`'s first test is `lpShape_Contact` in floats (normals within 2.6 degrees, offsets within 2 mm, a patch
of 1 cm^2). 804 of the 9,046 face bonds made with the ten scenes are not on exactly opposite planes: 692 a grid
unit apart (keep 672), 112 tilted by 2^-23 (the town's roofs). What I found reading the code, not yet measured:
- *The tilt.* A box part's planes are `lpIPlane_MakeSnapped( lpRotateVector( q, axis ), 23 bits, ... )`. A quarter
  turn's quaternion in floats gives an axis like (1, 0, -1.2e-7), and 23 bits keep that last ulp as a tilt of
  2^-23. A rule "a component under 2^-20 of the largest is zero" (1e-6 rad: 10 um over 10 m, under a grid unit)
  would make such a normal the axis. To measure: how many of the 112 it fixes, and which hashes move.
- *The unit.* Each face goes through the grid point nearest its own centre, computed for each part from its own
  centre and half extent in floats; two parts meant to touch round to neighbouring units where the sum falls near
  a half. To measure: (i) when an object is made, for each pair the bonding sweep finds with antiparallel planes
  one unit apart, the later part takes the earlier one's plane (how many of the 692; whether chains of parts stay
  consistent; what moves); (ii) the same at the source, the scene kits authoring on the grid, with no engine rule.
- *The decision rule (the lead's):* taken only if every one of the 804 is fixed, so that `lpTryBond` asks
  `lpShape_ContactExact` of two exact pieces and the three float tolerances leave it. If one tolerance has to
  stay, nothing is built and the float face test is recorded as the one tolerance left, in bonding, outside
  fracture. *Hashes if taken:* keep, town, barrage and siege at least (their parts' planes move by a unit or
  lose a tilt), any scene with a turned box besides; counted before it is committed.

**6. Mass and inertia from the exact form: measured, and I propose not to take it.** The engine already holds two
masses for a body: Box3D's, from the welded hulls by density (the dynamics), and the pieces' own, shape volume
times density (the stress solver's loads, the shove). Over the runs, every dynamic debris body sampled every 50
ticks (`build/c5/massprobe.c`):

| rung | body samples | mass off: mean | worst | over 1e-5 | centre of mass off: worst |
|---|---|---|---|---|---|
| walls | 2,981 | 1.2e-7 | 6.8e-6 | 0 | 3.8 um |
| town | 6,853 | 1.4e-7 | 2.2e-5 | 2 | 5.8 um |
| pile | 9,105 | 3.5e-7 | 1.5e-5 | 15 | 2.3 um |
| lumber | 564 | 2.6e-7 | 3.7e-6 | 0 | 3.2 um |
| tower | 6,797 | 2.7e-7 | 1.3e-5 | 3 | 5.0 um |
| keep | 4,922 | 2.0e-7 | 9.2e-6 | 0 | 4.6 um |
| barrage | 18,085 | 2.0e-7 | 1.4e-5 | 7 | 5.4 um |
| siege | 12,751 | 2.4e-7 | 1.4e-5 | 24 | 4.3 um |

The two agree to 2.2e-5 at worst (a single cell of 13 litres) and to 2e-7 on average; centres to 6 um. Taking the
mass from the exact form would need an inertia sum of our own per piece, a sum per body and
`b3Body_SetMassData` behind `phys.h`; it would change every hash, save nothing (Box3D still sums each hull's bulk
when it is made), and move no body by anything one could see.
What it would buy is a mass that does not depend on the hull's weld, which matters when the physics core is
replaced: milestone 12's own core should weigh the exact cell from its first day. Not in 11a.

**7. Box3D's GJK, the convergence test: measured, and I propose to leave it recorded.** Both orders asked of
every call from empty caches (a wrapper in the scratch `distance.c`), twelve rungs at one worker, 1.80 million
calls: 4 pairs answer more than 0.1 mm apart (siege 2, town 1, track 1), 2 of them more than 1 mm, both on siege
and both the 120 m ground slab against one piece of debris: 5.95 cm one way (the true gap: the lowest vertex's
height) and 7.06 the other, 5.65 and 6.56 a little later. Traced: in the order (debris, slab) the simplex takes a
slab corner at a weight of 6e-6, the closest point's distance comes out at 0.0705906 where it was 0.0705903, a
rise inside the rounding of sums over coordinates of 60 m, and "the distance did not drop" ends the search one
vertex short. The other order rounds the other way and goes on. So it is a stall taken for convergence, on a very
large shape, and a textbook convergence test does not address it. Two variants, hashes against today's:

| variant | rungs whose hash changes | two-order answers over 0.1 mm (over 1 mm) | worst |
|---|---|---|---|
| today | - | 4 (2) | 7.06 against 5.95 cm |
| stop when the new support gains under 1e-6 of the distance | 10 of 12 (not pile, mech) | 4 (3) | 17.9 against 2.8 cm (barrage) |
| go on through a rise under 1e-4 (four times at most) | 11 of 12 (not mech) | 3 (1) | 3.9 mm against 0, a false zero (siege) |

Neither is a fix, both move nearly every hash, and each trades the slab's centimetre for something worse. A GJK
that holds in float32 against a 120 m slab is more work than a test (the search direction from the closest point
and not from the simplex's normal, or the ground as a plane), and after (2) no code of ours asks GJK anything: it
is Box3D's own, in CCD's time of impact and its shape casts, where a gap overestimated by a centimetre lets a
body arrive a centimetre late. Proposed: no patch in 11a; the cause above goes into `PATCHES.md`'s known issue
(the lead's file since 307fa24: the wording is theirs to place), and milestone 12 does not inherit it.

**8. The numbers that stay, named for what they are.** Not tolerances on a geometric predicate, but rules and
choices evaluated on exact data or on canonical floats, the same on every machine: the dust rule
(`LP_HULL_MIN_WIDTH`, 0.1 mm), a joint within 30 um of the surface does not cut (`LP_XPATTERN_THIN`, 2 grid
units, exact), a chip's least volume, the merge's allowance per material and the 1.001 on its volume bound, sliver
absorption's volume, the masonry plan's course and plate thresholds, the fates of cells, the bond's least area,
the weld margin (1,967 units, exact) and the 3 cm on bounds in front of it; the physics hull's weld widths
(`whull.h`: the hull need not be exact), the render mesh's weld. C8's record lists them with file and line once
(1) to (5) are in, so that the next reader does not take them for leftovers.

**9. The exit check.** `lpf_bench --check-fractures` already exits 5 on an exactness violation and
`check-fractures.py --strict` on a hull that is not from its faces; what the close adds is the breadth and the
record: all twelve rungs, S5's script and `--growth` (stone, plaster, brick, wood, concrete), at 1 and 8 workers,
with 0 violations, 0 float jobs (there is no such thing by then), 0 hulls not from faces; the recorded jobs of
one machine replaying to their digests on the others (the Spark with gcc and clang, potato-pc cross-built: C0's
gate G5 again, on today's jobs); the fuzzes at their long counts (weld check 2 million pairs, thin hulls 12
million, with asserts 1.5 and 3 million); `CLAUDE.md`'s "report only until 11a's C5" corrected. Then the record
(this document's summary, the perf log, the roadmap's 11a entry reworded to what was done) and the review.

**The order, and which commits change hashes.**

| commit | what | hashes |
|---|---|---|
| C8a | (2) extents from the exact form; quickhull and GJK out of `src/` and of `phys.h` as far as (1) allows; (4); the names of (8) | none |
| C8b | (1) every piece exact: creation refuses otherwise; the float fracture path, the float clip and its shift, the float weld test and their tests deleted; snapshot version | none (24 the same; digests before the bump) |
| C8c | (3) the anchor by exact plane | all 24, state only (a field's form; no decision changes on the runs) |
| C8d | (5) measured; built only if all 804 are fixed | if built: keep, town, barrage, siege at least |
| C8e | (9) the exit check, the record, docs; then the review | none |

(6) and (7) are decisions with their numbers and no commit. C8a and C8b could be one commit; they are apart so
that the deletion is a diff of deletions. If C8d is built it could share C8c's hash change; I would keep them
apart so that each change of hashes has one cause.

**Questions for the lead.**
1. *A piece with no exact form:* refused when its object is made (proposed: no silent second path, and the
   limits are an object's own frame, +-128 m, not the world's), or kept as a float piece that never breaks (a
   very large ground slab stays possible as one part, but a wall that silently does not break is worse)? Today
   a points part quickhull cannot build is skipped without a word; under the proposal that is a refusal too.
2. *The float stages' tests and bench modes* go with the code (proposed), the gates they served staying in this
   document as history. Or keep the float clip as a test-only reference?
3. *The anchor (3):* every hash for a field's form and no change of decision. Take it (proposed), or leave the
   float test and name it a rule?
4. *The census after C8:* it has done its work for C7. Keep it with the exact test and the true distance (the
   bench handing in GJK), dropping the float column with the float test (proposed), or drop it whole?
5. *Mass (6) and GJK (7):* agreed that neither is built in 11a? For (7), may I add the traced cause to
   `PATCHES.md`'s known issue, or will the lead?
6. *The exit check in CI:* `.github/` is another agent's. Should the close ask for a leg that runs
   `check-fractures.py --strict` (four rungs, 1 and 8 workers), or stay a tool?
7. The owner's open questions stay open and unbuilt: the gap welds (C7a's numbers), the keeper merge's birth
   overlap, the default N, the corner cuts.

**The lead's answers (2026-11-28).**

1. *Refuse.* An object with a part that cannot be made exact fails in `lpCreateObject`, naming the part and the
   limit; no float piece that never breaks. `lpf.h` says at the object's and the part's def that an object spans
   +-128 m in its own frame, so ground larger than that is several objects; `TestFractureAtRange` becomes the test
   of the refusal, with one more that two ground objects side by side work (a body resting across the seam); a
   points part that makes no polyhedron is refused too.
2. The float stages' tests and bench modes go with the code; no test-only float clip. The tests of Box3D's own
   (`TestQuickhullThin`, `TestGjkFlatTetrahedron`, the weld fuzz's GJK as the truth) stay, through the header of
   backend extras.
3. The exact anchor is taken (C8c, its own commit, all 24 hashes in state only). The anchor plane is already a
   part's own face, so it is set from that face's `lpIPlane`; the commit shows that no decision changes (the
   anchored sets per rung the same).
4. The census stays, with the exact test and the true distance handed in by the bench; the float column goes with
   the float test. The owner's question on gap welds still reads its numbers.
5. Neither mass from the exact form nor a GJK patch is built in 11a. The roadmap's milestone 12 gets the line that
   its own core weighs the exact cell from its first day; the traced cause and the two variants' table go into
   `PATCHES.md`'s known issue (C8a).
6. The exit check becomes a CI leg in C8e: `check-fractures.py --strict` on the four rungs at 1 and 8 workers, as a
   Linux x64 gcc leg or a step on one, without making the workflow slower than its slowest leg today (11 to 12
   minutes); keep and barrage only if it would.
7. The owner's questions stay open and unbuilt.

On (5), the rule refined: a fix by a rule on exact or authored input when the object is made counts as a fix. Two
such rules: a turned part's normal that is within a grid unit of an axis snaps to it (a canonical form of the
input), and of two antiparallel planes one unit apart between parts of ONE object the later part takes the earlier
one's (an exact integer compare, in part order, so chains are deterministic). They are rules like
`LP_XPATTERN_THIN`, not float tolerance flips. Built only if they fix all 804, so that `lpTryBond` asks two exact
pieces the exact contact alone and `lpShape_Contact`'s three tolerances go; the engine rule is measured first, the
kits on the grid only if it leaves some; the measurement says whether any of the 804 lie between parts of different
objects, which a rule at creation cannot reach. If any stays, nothing is built and the float face test is recorded
as the one tolerance left, in bonding.

The order: C8a, C8b, C8c, C8d (measured; built by the rule above, or recorded), C8e (the exit check, with the
recorded jobs replayed on potato-pc, and the record), then the review.

### C8a: what could go before the float path (2026-11-28; no hash changes)

Four small things, none of which changes a hash (all 24 the same, strict-solver; the 14 recordings of C7a, 14,356
jobs, replay to their digests).

- *A points part's half extents* come from its exact polyhedron's bounds (`lpMakePartShape`), no longer from
  quickhull's. A part that cannot be made exact still takes quickhull's until C8b refuses it.
- *The census's true distance is handed in* (`lpWeldCensus.distance`: the bench and the test give
  `lpPhys_HullDistance`), so `world.c` no longer calls GJK. What still does in `src/` is the float weld test
  (`lpShape_NearlyOverlap`), which C8b deletes; quickhull is left to `lpPoly_MakeFromPoints` and
  `lpShape_CreateHullQuick`, the same.
- *The filter in front of a job's exact face test* is one grid unit on the cells' bounds (`LP_BOND_BOUNDS`,
  `poly.h`, with the bound: two vertices that meet exactly are at most 2^-17 m apart as floats, and the comparison
  rounds by 2^-18 m more); it was 2 mm. A float job's cells keep 2 mm until C8b.
- *The bond's least area* has its name (`LP_BOND_MIN_AREA`, 1 cm^2: in a job's bonds and in `lpTryBond`).

Recorded with it: the traced cause of GJK's two answers and the two variants' table, in `extern/box3d/PATCHES.md`'s
known issue; the roadmap's milestone 12, which weighs the exact cell.

### C8b: every piece exact, and the float path gone (2026-11-28; no hash changes)

The plan's (1) and the rest of its (2). All 24 hashes are the same (strict-solver), and the 14 recordings of C7a
(14,356 jobs, written at snapshot version 4) replay to their digests with the float path deleted: on the runs
nothing ever took it. The core loses 1,628 lines (`tools/size.py`: 32,940 to 31,312): `fracture.c` 2,047 to 990,
`poly.c` 1,092 to 705, `xvoronoi.c` 424 to 334; `bench/fractures.c` 1,848 to 1,183.

*The refusal.* `lpCreateObject` makes every part's exact shape and its physics hull before it touches the world. If
one part cannot be made, the whole object is refused: it returns -1, nothing of the object exists (no body, no
piece, no detonator; the hash is the same as before the call), and one line on stderr names the part and the limit,
for example `lpCreateObject: refused, parts[0] (of 1) cannot be made: it reaches past 128 m from its object's
origin, or is not finite (an object spans +-128 m in its own frame: ground larger than that is several objects)`.
The limits: within 128 m of the object's origin on every axis and finite; at most 128 points, and a polyhedron of at
most 128 vertices and 64 faces; a volume (not a box with an extent of zero, not points in one plane: the points part
quickhull once failed on is refused here, by the exact hull); at least 0.1 mm thick (the dust rule: thinner gets no
physics hull). `lpWorld_AddTemplate` refuses the same parts the same way (-1, no template), so a spawn command,
which copies its template's shapes, never fails for its parts. `lpf.h` says it at `lpPartDef`, `lpObjectDef`,
`lpCreateObject` and `lpWorld_AddTemplate`: an object spans +-128 m in its own frame, and ground or a structure
larger than that is several objects side by side, each with its own transform. `lpWorld.floatParts` is gone: there
is nothing to count.

*What went.* From `fracture.c`: the float Voronoi and grain cells, the radial, masonry and snap patterns, the float
keeper merge with its volume bound, the float chips, and the job's `exact` flag; `lpFracture_RunPattern` now is the
job's pattern stage for tools and tests (`lpXFracture` on the job's exact parent). From `poly.c`: the float clip
with its plane shift and its tolerance counters (`lpPoly_Clip`, `lpPoly_ClipCounted`, `lpClipStats`),
`lpPoly_MakeFromPoints`, `lpShape_NearlyOverlap` (the float weld test, with its GJK), `lpShape_CreateHullQuick`,
`lpShape_Translate`. With them: `lpFractureInput.tolerance`, `lpStats.planeShifts`, the stats `floatJobs`,
`hullsQuick`, `hullFailsLarge` and the per-caller clip counts, `lp_hullPathQuick`, the float tiling check in
`fcheck.c`, `lpXVoronoi_Check` (C2's go/no-go check, which only the bench mode called). `lpTryBond` and
`lpWorld_ValidateBondGeometry` ask the exact weld test alone; `lpShape_CreateHull` has one way, the shape's faces.
What stays in floats is what C5 listed without its third item: the draws and the masonry plan, the fates of cells,
bonds between former neighbours by `lpShape_Contact` (C8d), render meshes.

*Quickhull and GJK* are out of `phys.h`. `src/phys_extra.h` declares the two (`lpPhys_CreateHull`,
`lpPhys_HullDistance`) as extras of the Box3D backend, and the build refuses a file under `src/`, `include/lpf/`,
`scenes/` or `app/` that includes it (a scan at configure time, beside the one that keeps Box3D's headers in the
backend; tried with an include in `world.c`: CMake stops and names the file). Who includes it: `bench/welds.c` (the
census's true distance), and the tests through `test/test_quick.h` (`TestQuickhullThin`, `TestGjkFlatTetrahedron`,
the weld fuzzes' GJK truth, and the hull comparisons of `TestWeldedHull` and `TestHullFromFaces`).

*The job's snapshot* is version 5: no tolerance, no exact flag. The reader still takes versions 3 and 4 (the flag
must be 1: a float job's recording is refused), so C7a's recordings stay a proof; C8e's are written at 5.

*The census* (`lpf_bench --check-welds`, `lpWorld_SetWeldCensus`) counts the engine's test alone: pairs tried, by a
shared face, examined, welded; the welds by true distance in eight bins with the farthest named; what decided each
direction; the time and the worst step's; the step's welds across a gap by how the parent held the neighbour (the
owner's question reads these); a pair within the margin and refused (exit 5). The columns of the float test (same,
new, lost) went with it. The keep at period 4, 300 ticks, 1 and 8 workers alike: when it is made 532 examined and
532 welded (farthest 2.50 cm); in the step 9,111 tried, 5,681 by a face, 3,430 examined, 1,367 welded (792 touching,
14 to 1 mm, 137 to 1 cm, 393 to 3 cm, 31 beyond, the farthest 4.41 cm), none within the margin refused.

*The bench* loses `--exact-voronoi` and `--exact-merge` (each timed an exact stage against the float one it
replaced; their numbers are in C2, C2b and C5 above) and the float columns of `--check-fractures`;
`tools/check-fractures.py` prints clips (all exact), cuts not made, merges, hulls and bonds, and its hull table has
no quickhull column.

*The tests.*

- `TestClipBox` and `TestClipFuzz` (the float clip) are gone, as is the float half of `TestXClipCost`. The exact
  clip has its own (`TestXClipFuzz`, `TestXHalfSpaces`, suite geom).
- The pattern tests (`TestImpactPattern`, `TestGrainPattern`, `TestRadialPattern`, `TestMasonryGrid`,
  `TestFractureDeterminism`, `TestFractureFuzz`, `TestSiteDrawsGiveUp`, the debris suite's) called `lpFracture` on a
  float polyhedron. They now build the job a piece would give (`test/test_pattern.h`: the parent made exact from its
  corners, the job's frame at its centre, the grain snapped, the masonry grid at the frame's origin) and run the
  engine's pattern stage. Their cells tile the exact parent to 1e-5 of its volume where the float cells were asked
  for 1e-3 (the fuzz's worst is 4.1e-7, float rounding of exact tilings). `TestMasonryGrid` has 91 cells where it
  had 43: its band plan is now laid about the impact, as a piece's is (the old test left the plan's impact at the
  grid's origin); the row F4 reads "more than 10 and no more than a job holds".
- Test shapes that were cut with the float clip (`TestHullFromFaces`' cut boxes, the thin plates and wedges of
  `TestQuickhullThin` and `TestWeldedHullThin`) are cut with the exact clip; a plate thinner than the grid is cut in
  its own frame scaled up by a power of two and scaled back.
- `TestFractureAtRange` is the test of both halves of the limit. Four pieces 120 m from their object's origin break
  by every pattern exactly (43 jobs, 261 cells, 0 violations, tiling within 2.9e-16, the farthest vertex at 123 m).
  Then the refusals, each -1 with its line: a wall whose far end is at 130 m, a 300 m ground slab as one part, a
  points part in one plane, a good part with a detonator beside a bad one, the same as a template, a part 0.04 mm
  thick; after them the world has the bodies, pieces, detonators, templates and hash it had, and takes the good part
  alone as an object and as a template.
- `TestGroundOfTwoObjects` (new; outcome S15 of the catalogue): two static slabs of 60 by 200 m end to end, each its
  own object, 400 m of ground. A car at full throttle over the seam for five seconds and its twin on one slab both
  go 69.24 m and reach 27.79 m/s, their heights and speeds the same to the printed digit all the way; a crate
  dropped across the seam rests at y 0.3000 and its twin at 0.2999. Nothing marks the seam.
- The vehicle tests' own ground was too long for one object in three places (a 500 m strip, a 300 m square, a 320 m
  strip): the strips are objects of at most 200 m end to end now (`AddStrip`), the square is 240 m.
  `TestWheelHighSpeedStable` crosses two seams at 40 m/s with a bounce of 0.000 m.
- `TestWeldCensus` asserts the census's own numbers (every weld made with the keep within 3 cm, none in the step in
  the last bin, none within the margin refused) and that the run's hash is the run's without it.

Gates: the full suite on gcc, clang, the portable int128 build, ASan and with asserts on; 1, 4 and 8 workers
identical; `check-fractures.py --strict` exit 0 at 1 and 8 workers with C7b's counts; the catalogue at 208 tests,
118 in the contract, 0 problems; potato-pc's `lpf_test`.

### C8b, after the commit: what slides across a seam (2026-11-28; tests and docs, no hash changes)

The lead's question on S15: the test had a body at rest across the seam of two ground objects and a car whose wheels
are shape casts, and claimed that nothing marks the seam; a hull sliding across two static boxes is what a seam
risks. Measured (`TestSeamLikeParts`: a wooden crate of 0.8 by 0.6 by 1.2 m and a stone chunk of seven points pushed
along the ground at 3 and 8 m/s, flat, pitched 3 degrees, yawed 20 and 35, from 24 starts each so that the leading
edge reaches the seam at every stage of the slide, 264 slides, each on three grounds: two objects, two parts of one
object, one slab):

- *The ghost edge is real.* Against the same slide on one slab 115 of the 264 catch on the seam (they end more than
  5 cm from where the slab's ends, or go up 0.1 m/s faster): the crate at 3 m/s in 15 of 24 starts flat, 12 pitched,
  13 yawed, stopping up to 0.55 m short of a 0.65 m slide and hopping at up to 0.73 m/s; at 8 m/s in 6 flat, 7 and 6
  pitched either way, 8 yawed, 2 pitched and yawed, up to 4.45 m short of 4.6 m, up at 2.2 m/s, spinning at 4.3
  rad/s; the chunk in 10 at 3 m/s and 18 of 24 at 8 m/s, up to 3.97 m short of 4.3 m, up at 1.9 m/s, 5.4 rad/s, 0.78
  m aside. On one slab nothing goes up faster than 0.02 m/s. Box3D collides a hull with each static hull apart and
  has no ghost-edge handling for hulls, so the leading edge meets the next hull's side face.
- *It is not the range's seam.* Over the seam of two parts of one object the same slides catch in the same numbers,
  kind by kind (15, 12, 13, 6, 7, 6, 8, 2, 10, 18, 18), and 261 of the 264 end within a centimetre and 1 cm/s of the
  two-object slide (the three others within 1.4 cm and 0.03 m/s; four more sets of 1,067 slides from other starts:
  10 to 17 differ, by 6.2 cm and 0.10 m/s at worst). Every piece is its own hull on its static body, so every seam
  between static pieces has it and always had: a floor of parts, a wall's top, ground of several objects.

So S15 says what holds: a body rests across the seam and a car drives over it as on one slab, and the seam between
two objects is the seam between two parts of one object, no more (asserted: at most one slide in 20 differs by more
than a centimetre, none by 25 cm). The ghost edge is in its row as a known defect with these numbers, measured by a
test that does not fail on it, and is not fixed in 11a: it is a contact problem, and the roadmap's milestone 12 (the
core, which owns contacts) has it with two candidates: one collision hull for a static body's hulls on one plane, or
ghost-edge handling between static hulls, which the exact planes can decide without a tolerance.

### C8c: the anchor by its exact plane (2026-11-28; all 24 hashes change, in state only)

The plan's (3), the last tolerance flip on the fracture path. A piece anchored to the world is held through the face
of its part that points most downward; when the piece breaks, a kept cell stays anchored if it still has a face
there. That was a float test (`lpShape_HasFaceOnPlane( cell, anchorPlane, 1e-3f )`: a face within 2.6 degrees and 1
mm of the plane). Now the piece carries the plane as the face's own integer plane (`lpPiece.anchorPlane`, an
`lpIPlane`, set from `shape->planes` when the object is made and inherited by every cell), and a kept cell stays
anchored exactly when one of its faces is on that plane (`lpShape_HasFaceOn`: plane identity, no tolerance).
`lpShape_HasFaceOnPlane` is gone.

*No decision changes.* Proved in two steps. First the exact test decided while the float plane was still carried and
hashed: all 24 hashes the same (strict-solver), and on every rung at 1 and 8 workers the float test, asked beside
it, differs on none of the kept cells of anchored parents:

| rung | anchored parents fractured | their kept cells | anchored by both tests | differ |
|---|---|---|---|---|
| walls | 20 | 170 | 39 | 0 |
| town | 53 | 347 | 75 | 0 |
| lumber | 6 | 5 | 5 | 0 |
| tower | 23 | 135 | 51 | 0 |
| ruins | 7 | 35 | 14 | 0 |
| yard | 10 | 59 | 16 | 0 |
| keep | 4 | 11 | 9 | 0 |
| barrage | 179 | 997 | 263 | 0 |
| siege | 19 | 96 | 63 | 0 |
| track | 1 | 29 | 5 | 0 |
| pile, mech | 0 | 0 | 0 | 0 |

(322 parents, 1,884 kept cells, 540 anchored on the twelve rungs.) Then the float plane went and the integer plane
is hashed in its place (three words of normal and two of offset where there were four floats): every rung's state
hash changes, at 1 and 8 workers alike, and nothing else in `bench/hashes.json` does: every solver hash and every
count is the one it was (pieces, bodies, fractures, cells, contacts, stress solves). The runs are the same
simulation, so S5's 108 perturbed runs were not run again.

`TestAnchorFollowsFace` (mechanism): three anchored stone blocks of 1.6 by 2 by 1 m blasted five times at mid
height; after every step each piece of stone on the structure is anchored exactly when it has a face on y = 0 facing
down (3,933 checks over 150 steps, none wrong; 20 cells still anchored at the end and 25 on the structure that are
not). With the rule broken on purpose (every kept cell of an anchored piece anchored) it fails on 6,030.

With this, fracture has no tolerance flip left: every cut, every classification, which cells are siblings, which
stay anchored, which pieces weld are decided on integers. What is left in floats on the way from a blast to its
pieces is choice (the draws, the plan, the fates of cells on canonical floats) and, in bonding, the face test
between former neighbours (`lpShape_Contact` in `lpTryBond`), which C8d measures.

### C8d: the face test between former neighbours, measured; nothing built (2026-11-28; no hash changes)

The question left from C7 and put by the plan's item (5): `lpTryBond` asks `lpShape_Contact` first, a float test (a
face of each with normals opposite within 2.6 degrees, offsets within 2 mm, a patch of 1 cm^2 or more; the 2 mm has
been the gap where the faces overlap since the review's B1, below, which also recounts this census), and 804 of
the 9,046 shared faces the ten scenes are made with are not on exactly opposite planes. Two rules on authored input
were to be measured, and built only if they left `lpTryBond` asking two exact pieces the exact contact alone.

**The census.** `lpf_bench --check-welds` now also sorts every shared-face bond by the exact planes of its two faces
(`lpFaceKind`, `src/world.h`; the sorting is the bench's, handed to the census like the true distance: it counts and
decides nothing, and the counts are the same at 1 and 8 workers). As the code is, 600 ticks:

| rung | when made: shared faces | not on one plane (a unit apart, turned) | in the step: shared faces | not on one plane (a unit apart, turned, tilted) | in the step with both rules below: not on one plane |
|---|---|---|---|---|---|
| walls | 51 | 0 | 553 | 4 (0, 0, 4) | 4 |
| town | 2,807 | 132 (20, 112) | 2,635 | 273 (58, 215, 0) | 3 |
| lumber | 86 | 0 | 44 | 0 | 0 |
| tower | 167 | 0 | 1,160 | 11 (0, 0, 11) | 0 |
| ruins | 20 | 0 | 27 | 0 | 0 |
| yard | 20 | 0 | 75 | 0 | 0 |
| keep | 5,764 | 672 (672, 0) | 4,399 | 0 | 0 |
| barrage | the town's | | 6,743 | 701 (127, 563, 11) | 3 |
| siege | the keep's | | 9,413 | 22 (7, 0, 15) | 13 |
| track | 92 | 0 | 65 | 0 | 0 |
| pile, mech | 0, 39 | 0 | 0 | 0 | 0 |
| all | 9,046 | 804 (692, 112) | 25,114 | 1,011 (192, 778, 41) | 23 of 24,836 |

"A unit apart": exactly antiparallel planes one grid unit apart (two authored parts, each rounded to the grid on its
own; and their cells later). "Turned": tilted by under 1e-6 rad, in fact by 2^-23 (a part turned a quarter turn,
whose quaternion in floats gives an axis like (1, 0, -1.2e-7); the 23 bits of the snapped normal keep that last
bit). "Tilted": by more, 0.010 to 2.5 degrees on these runs. So the step has what creation has not: 41 bonds between
faces that are not parallel at all, on rungs with no fault in their authored parts (walls, tower).

**The two rules, applied in a scratch build** (not in the tree):

- *A turned box's normal near an axis snaps to it:* a component under 2^-20 of the largest is zero. 1,280 normals on
  the town, 60 on the tower, 24 on the mech. It fixes all 112 turned pairs (the town's 132 become 20 a unit apart)
  and changes the hashes of town, barrage and tower (the mech's are the same: its snapped components rounded to zero
  already).
- *Of two antiparallel planes a grid unit apart between parts of one object, the later part takes the earlier one's*
  (integer compare, in part order; the part is rebuilt from its planes): 280 planes on the keep, all 672 fixed; with
  the first rule 14 planes on the town. It changes keep, siege, town and barrage.
- *Both:* none of the 9,046 shared faces at creation is off its plane, on all ten scenes. None of the 804 lies
  between parts of different objects (`lpTryBond` pairs pieces of one body only), so rules at creation reach them
  all. No kit needs to be put on the grid.
- *In the step, with both:* 23 of 24,836 shared-face bonds are still not on one plane (other runs of the same rungs,
  since the hashes move): walls 4, siege 13, barrage 3, town 3. 21 are tilted, by 0.010 to 2.5 degrees; 2 are
  exactly antiparallel and 17 grid units (0.26 mm) apart, a cell's cut face that close inside its part's end,
  against the neighbouring part.

**What the tilted ones are.** Every one, with the rules and without (all 41), joins two cells of ONE authored part,
of different generations, in stone or plaster, and one of the two faces has a normal whose largest component is a
power of two: a plane made by snapping, where a Voronoi cell's own cut faces are bisectors of grid points with small
normals. That is the keeper merge's bridge (`lpIPlane_MakeSupport` in `xmerge.c`): a merged keeper is the convex
hull of its cells, the faces the cells do not supply are snapped support planes of that hull, and such a face leans
over the neighbour it faces instead of lying on the bisector between them. When the keeper breaks later, its
children carry that face and are tried against the keeper's former neighbours. Checked by switching the merge off in
the scratch build: without it no tilted pair is left on any rung (walls 0 of 821, tower 0 of 2,621, siege 0 of
13,828, barrage 0 of 9,379), and with both rules as well no shared face at all is off its plane on the twelve rungs
(0 of about 38,000 in the step).

No rule at creation can reach these: the two planes are made in the step, from different points, and are different
planes by construction. An exact rule for them would be a rule of the merge (a keeper that does not reach into a
cell it does not take: the owner's open question on the merge's overlap at birth, "What is left"), which 11a does
not build.

**What the float test does for them.** As the code is, the 41 bonds (walls 4, tower 11, barrage 11, siege 15, of
25,114 in the step) have patches of 0.04 to 0.11 m^2 on average by rung, 3.3 m^2 in all. Every one of the 41 pairs
would be welded by the exact weld test if the face test refused it, at the weld's nominal area (4.1 m^2 in all). So
the tolerance decides the kind and the area of 41 bonds in 25,114, never whether two pieces hold together; nothing
in these numbers says it matters to the stress solver, and no change is proposed for it.

**So nothing is built, by the rule set for it.** The two rules fix all 804, but they do not leave `lpTryBond` with
the exact contact alone: dropping the float test would turn the step's tilted face bonds into welds on walls and
tower too (a change of hashes beyond keep, town, barrage and siege, which was the other limit), and keeping it
leaves the tolerance in place with nothing reading the 804's new exactness. `lpShape_Contact` in `lpTryBond`
(normals within 2.6 degrees, the planes within 2 mm, measured at the origin then and where the faces overlap since
the review's B1; the 1 cm^2 is `LP_BOND_MIN_AREA`, a rule on a measured patch) is the one tolerance left in 11a, in
bonding and not in fracture, and its numbers are as they were (B1 changed where the 2 mm is measured, not the
numbers). The two creation rules stay measured here for whoever answers the merge's question: with a merge that
bridges nothing over a neighbour, they are what completes bonding by exact plane.

### C8e: the exit check, and 11a closed (2026-11-28; no hash changes)

**The exit, "recorded blasts fracture exactly", as one command.** `python3 tools/check-fractures.py --all --strict`
runs `lpf_bench --check-fractures` on the twelve rungs of the ladder and on S5's script (the tower felled, nothing
else fired) at 1 and 8 workers, then `lpf_bench --growth --check-fractures` (new: `--growth` takes worker counts and
validates every job of its runs) on stone, plaster, brick, wood and concrete at both hits, 200 lineages of 10
generations each. It fails on a validator's violation (the cells of a job tile their piece, overlap nowhere, share
exact planes with their siblings, are valid and convex; a merged piece holds its cells; chips tile their cell), on a
cell that needs a physics hull and has none, an invalid one or one not from its own faces, and on worker counts that
make other jobs. At the close, on the Spark with gcc and with clang (the two outputs are the same to the byte):

| runs | jobs | cells out | violations | hulls needed | from the cell's faces (welded) | reduced, none, invalid | 1 against 8 workers |
|---|---|---|---|---|---|---|---|
| the twelve rungs and S5's script | 9,476 | 43,123 | 0 | 33,018 | 33,018 (4,630) | 0 | the same counts and hashes |
| `--growth`, ten cases | 56,882 checked | 295,769 | 0 | 290,711 | 290,711 (57,676) | 0 | the same jobs (digests) |

Tiling is within 1.9e-15 of the piece's volume on every run (the cells tile it exactly; that is the float sum's
rounding). One cut is counted as not made on barrage (a snap whose plane misses its piece, which stays whole: C5's
close); nothing else failed. No job is float (there is no such job since C8b) and no clip is shifted (there is no
shift).

**The recorded jobs on other compilers and another machine** (C0's gate G5 on today's jobs). The 14 recordings made
at C8b on the Spark with gcc (walls, keep, barrage, siege, town, yard and track at 1 and 8 workers; 14,024 jobs;
ARM64) replay to their digests, every job, with gcc, with clang, with the portable 128-bit integers
(`LPF_INT128_PORTABLE`) and on potato-pc (x64, clang-cl, Windows): 0 differ everywhere.

**The long fuzzes.** The weld check on 2,000,027 pairs: 0 disagreements between the check on vertices and the clips,
0 pairs within the margin refused; 1,500,019 pairs with asserts on (each checked answer clipped behind it). Thin
shapes on 12 million draws: 4,542,201 solids, every hull from its faces (154,037 welded), none reduced, none of
1,665 needles past 256,000 to 1 without a hull; 3 million with asserts on.

**In the CI.** The `determinism` workflow's Linux x64 clang leg runs `check-fractures.py --strict` on keep, barrage,
siege and town at 1 and 8 workers as a step ("Fractures exactly") and keeps the tables in its artifact. By the
ladder's time on the same runner it is about 40 s, which takes that leg from about 150 s to 190 s, under the slowest
native leg (250 s) that the emulated legs wait for, so the workflow's 11 to 12 minutes do not grow. `--all` is two
minutes and stays a local gate.

**The numbers that stay** (the plan's item 8: so that the next reader does not take them for leftovers). None is a
tolerance on a geometric predicate of fracture; each is a rule or a choice evaluated on exact data or on canonical
floats, the same on every machine. Lines as of this commit.

| what | value | where | kind |
|---|---|---|---|
| the dust rule: a cell thinner than this gets no hull and is dust, counted | 0.1 mm | `LP_HULL_MIN_WIDTH`, `src/poly.h:129` | rule, on canonical floats |
| a joint or cut this close to the surface does not cut | 2 grid units (30 um) | `LP_XPATTERN_THIN`, `src/xpattern.c:350` | rule, exact |
| a chip's least volume | 1e-5 m^3 for a snap's chips, the material's particle volume for a ghost's | `src/xpattern.c:415`, `src/fracture.c:758` | rule |
| a grain draw too near the axis is drawn again | 1e-4 (squared length) | `src/xpattern.c:129` | choice among draws |
| a loop of site draws gives up | 64 draws without a site | `LP_SITE_FIRST_DRAWS`, `src/fracture.h:150` | rule, a count |
| the keeper merge's allowance, and the room on its volume bound | `mergeSlack` per material; 1.001 | `src/impact.c:78`, `src/xmerge.c:488` | rule on exact volumes rounded once |
| a merged piece's edges | 128 | `LP_MERGE_MAX_EDGES`, `src/xmerge.h:42` | rule, a count |
| sliver absorption | a cell under the larger of the particle volume and a tenth of the ghost volume | `src/impact.c:106`, `src/xvoronoi.c:282` | rule |
| the masonry plan: courses, joints, plates | 1e-4 of a course, 1e-3 of a brick, 1 mm | `src/fracture.c:419`, `494`, `531` | choice (the plan is laid in floats, cut exactly) |
| the fates of cells (keep, light, ghost, puff) | volumes per material | `src/fracture.c:737`, `883` | rule |
| the grain's axis | components to 16, Q = 64 | `LP_GRAIN_AXIS_MAX`, `LP_GRAIN_Q`, `src/geom.h:122` | canonical form, exact |
| a snapped normal | 23 bits | `LP_XPOLY_SNAP_BITS`, `src/xpoly.h:173` | canonical form, exact |
| a points part's near-coplanar hull faces merge | within 4 grid units | `LP_XPART_FLAT`, `src/xhull.h:200` | rule on authored input, exact |
| the side test's fast path | 2^-47 | `LP_SIDE_SLACK`, `src/geom.h:257` | a filter in front of the exact test, its bound proved |
| a bond's least area; a patch's least half extent | 1 cm^2; 1 mm | `LP_BOND_MIN_AREA`, `src/poly.h:141`; `src/poly.c:569` | rule on a measured patch |
| the bounds filter of a job's exact face test | 1 grid unit | `LP_BOND_BOUNDS`, `src/poly.h:147` | filter, never decides |
| the weld margin; the validator's | 1,967 and 2,294 grid units (3 and 3.5 cm) | `src/world.h:379`, `380` | rule, exact |
| the bounds filter in front of the weld test | the margin and 2 grid units (since the review's R4; 3 cm before, which decided at the margin) | `LP_WELD_FILTER`, `src/world.h` | filter |
| **the face test between former neighbours** | **2.6 degrees; 2 mm where the faces overlap (at the origin before the review's B1)** | **`lpShapeContact`, `src/poly.c`; `lpTryBond`, `src/world.c`** | **the one tolerance left, in bonding ("C8d")** |
| the physics hull's welds | 0.1 mm, 3 widths, 10 um, 1e-3 and 1e-2 of the volume, 40 points | `src/whull.h:70` to `76`, `src/whull.c:278`, `475` | the hull need not be exact; counted and measured (check h) |
| the render mesh's weld | 0.1 mm | `LP_FACET_WELD`, `src/facet.h:20` | rendering |

**What 11a did, against the roadmap's sentence.**

- *Integer sites and bisector planes, exact classification:* C1 (128-bit integers, integer planes, vertices of three
  planes and their classification, the bit budget proved), C2 (the exact polyhedron and clip), C5 (the fracture job
  cuts exact shapes with exact clips only: Voronoi, grain, radial, masonry, snaps, chips, the keeper merge). Every
  piece is exact since C8b: an object with a part that cannot be made exact (past 128 m in its own frame, flat,
  thinner than 0.1 mm) is refused when it is made.
- *Hulls from exact topology:* C4 (Box3D takes a hull from known faces), C6 (a piece's physics hull is its own faces
  with the vertices of a corner welded; a reduced hull of its own vertices behind that, counted and never taken on
  the runs), with Box3D's mass sums in double so that no needle's hull is refused.
- *No plane-shift hack and no tolerance flip in fracture:* the float clip and its shift are deleted (C8b); which
  cells are siblings (C7a), which pieces weld (C7b: neither one's faces pushed out 3 cm separate the two, decided on
  integers) and which kept cells stay anchored (C8c) are plane identities or exact clips. One float tolerance is
  left, in bonding and not in fracture: the face test between former neighbours, kept by the faces the keeper merge
  bridges ("C8d").
- *Quickhull and GJK into a geometry module of our own:* met by having no need of one. No code under `src/` asks
  either; they left `phys.h` for `src/phys_extra.h`, which only tests and the bench may include (the build refuses
  another include). Box3D still uses its own inside the physics step.
- *Exit, recorded blasts fracture exactly:* the table above, in the CI on four rungs.

Also done on the way, each with its own entry above: the masonry fix (band zones), fracture under load (the first 16
jobs of a step in full, the rest by two cheap rules; a count in the session), site draws that give up, the merge's
bound of 128 edges, the speed pass, lpShove's push, two Box3D patches beside the mass sums (quickhull returning NULL
instead of hanging; the lead's GJK flat tetrahedron), the weld census, and the catalogue's perturbation rule with
S5, S12, V10, R9 and S15 worded to what holds.

**Speed at the close.** C8 itself changed no timing: C8a, C8b and C8d change no hash, and C8c only the form of a
hashed field (the runs at C7b and at the close have the same counts on every rung, and their step times agree within
the spread of seven runs). The whole milestone against where C5 started (c897ee8, before any exact code ran in the
step; not the same simulation: fracture under load, the site draws, the merge's bound and the welds came in
between), on the Spark, medians of seven fragment scales, step avg (worst tick) ms, start / close:

| rung | 1 worker | 2 workers | 8 workers |
|---|---|---|---|
| walls | 0.49 / 0.51 (4.3 / 4.9) | 0.44 / 0.44 (4.2 / 4.9) | 0.46 / 0.48 (3.1 / 4.4) |
| keep | 3.38 / 3.25 (16.4 / 13.7) | 2.84 / 2.66 (12.2 / 9.9) | 2.92 / 2.83 (10.2 / 8.9) |
| barrage | 6.62 / 5.99 (15.0 / 12.2) | 4.61 / 4.41 (10.1 / 9.3) | 4.24 / 3.98 (10.1 / 9.0) |
| siege | 9.52 / 7.90 (33.6 / 20.3) | 7.09 / 5.93 (23.6 / 14.2) | 6.07 / 5.24 (19.5 / 12.7) |
| town | 2.02 / 1.87 (8.8 / 7.1) | 1.69 / 1.53 (6.2 / 5.2) | 1.71 / 1.59 (6.2 / 6.0) |
| tower | 1.66 / 1.69 (10.4 / 7.3) | 1.23 / 1.23 (8.1 / 5.2) | 1.11 / 1.14 (8.3 / 5.6) |
| pile | 1.19 / 1.23 (6.5 / 5.7) | 0.88 / 0.94 (5.3 / 4.5) | 0.83 / 0.85 (3.0 / 3.4) |
| lumber | 0.10 / 0.09 (0.9 / 1.5) | 0.14 / 0.13 (1.3 / 1.6) | 0.15 / 0.15 (1.0 / 1.8) |

Exact fracture costs nothing on the heavy rungs and they end faster than they began, by the cheap rules under load
and the merge's memo; the costs that stay are walls' worst tick (one blast on six untouched stone blocks: the keeper
merge), lumber's (the merge's bound leaves more pieces) and a few percent on the pile. On potato-pc at the close
(18acd6f, workers 1, 2 and 4, best of 3) all 36 hashes equal the Spark's and `lpf_test` passes; against its own
ladder at C7b nothing moves (within 1% on the heavy rungs), and against its ladder before C5 (56a4b01, before its
Windows update, so a rough before) one worker goes, step avg (worst tick): walls 0.85 -> 0.96 (3.9 -> 8.0), keep
6.78 -> 6.20 (29.4 -> 24.6), barrage 13.04 -> 12.58 (24.6 -> 21.5), siege 19.37 -> 15.86 (58.2 -> 37.0), town 3.70
-> 3.31 (16.3 -> 11.0), pile 2.25 -> 2.40 (11.2 -> 10.0); four workers: walls 0.58 -> 0.63 (4.9 -> 4.4), keep 4.77
-> 4.47 (16.9 -> 15.3), barrage 6.67 -> 6.38 (13.1 -> 12.6), siege 11.67 -> 9.61 (35.0 -> 22.7), town 2.27 -> 2.04
(8.2 -> 6.5), pile 1.02 -> 1.08 (4.5 -> 4.9). The core went from 28,898 lines in 48 files to 31,356 in 53
(`tools/size.py`): the exact geometry came in and the float fracture path went out.

**Left open** ("What is left" below): the owner's questions (gap welds, the keeper merge's overlap at birth and with
it the face test's tolerance, the default N of full jobs, the corner cuts), the defects recorded and not tuned (the
squeezed block, the crawl with one leg left on a side, wheels torn off by wreckage, a rubble block that rocks, a
hull catching on a seam between static pieces), and for milestone 12 its own mass from exact cells and its own GJK.

## The review (2026-11-28)

Two reviewers read 11a at its close (0a5f782), each alone: one of ours and one of another make. Their reports are
not in the repository; what they found, what was decided and the commit that did it are here, in the order built.
Each fix has its test. What was refused is at the end.

### R1: the radial pattern lost slivers (a reviewer's bug 1; no hash changes)

**The fault.** A cell of the radial pattern (glass) with a volume, and none once its vertices are rounded to floats,
was dropped: `lpShape_CreateExact` refuses it, the pattern counted it (`cellsDropped`) and went on, and the job's
cells no longer tiled its piece (a gap, and faces of the neighbours with no twin). Masonry has `LP_XPATTERN_THIN`
against this and the Voronoi patterns absorb their slivers; radial had neither. It happens when the impact lies on
an edge face of the piece: the wedges' sides all hold one line through the impact's grid point, that line lies under
a grid unit inside the edge face (the face passes between grid points when the piece is turned or was cut before),
and every wedge that faces out of the face is a sliver under a unit thick. The exit check missed it: the ladder's
panes are struck on their faces, and `--growth` had no glass. The reviewer's probe (boxes of six materials 2 m and
100 m from their object's origin, half of them turned, 14 blasts each, every job validated) had 83 jobs with a
violation in 73,094 at 2 m and 200 in 71,655 at 100 m, every one radial; `lpf_bench --growth glass:3,2.8,0.3 --hit
1.3,70000 --check-fractures` exited 5 with 4 violations.

**The fix** (`src/xpattern.c`). `lpXSplitWhole` splits a piece by a plane so that nothing is lost: the cut is not
made when the plane passes within `LP_XPATTERN_THIN` of the piece's surface (masonry's rule, `lpXJointSide`), nor
when a part it would leave could not be a cell (its rounded floats hold no volume: `lpXViable`, the question
`lpShape_CreateExact` asks), and the piece then goes whole to one side. Splits made one after another on what the
last one left are a tree, so the cells tile the piece whatever is refused, and each can be made when the piece can.
A wedge's rings are such splits now, always. The wedges themselves are still cut plainly, each by its two sides from
the whole piece, while that is safe: when a side cuts the piece within the thin rule's reach of its surface, or a
wedge could not be a cell, the cells made so far are taken back and the wedges are cut as a tree instead
(`lpXRadialTree`: the piece in two by the first side's plane, then each half by the sides on it, a wedge at a time;
counted in `lpFractureStats.radialTrees`). The plain cut is kept for every other job because a tree of full planes
must cut one wedge in two (the one across the first side's plane from the axis), and because the cells' vertex order
would be another: on the ladder nothing changes, so its 24 hashes are the same.

The thin rule alone, as proposed, is not enough, and neither is it sound on the plain wedges. Not enough: a sliver
can be a unit thick and several units wide, more than two units past the plane that cuts it off and still without a
volume in floats; in the probe 9 cuts in 78,921 radial jobs are refused by the second rule (`cutsRefused`). Not
sound on plain wedges: each wedge is the piece behind one side and in front of the next, which tiles only while
every side is a plane through the one line; a side "not made" for one wedge and made for its neighbour leaves points
near the axis in two wedges or in none. Hence the tree.

**After.** The probe: 0 jobs with a violation in 73,265 split jobs at 2 m, in 72,781 at 100 m and in 55,971 at 126.4
m (the grid's edge); of 39,109 radial jobs at 2 m 341 are cut as trees, of 39,812 at 100 m 384; no pattern drops a
cell. The glass commands exit 0 (49,013 jobs checked at the large hit, 12,229 at the small one, the same digests at
1 and 8 workers), and glass at both hits is in the exit check's `--growth` cases (`tools/check-fractures.py`: twelve
cases now). `TestRadialOnEdge` (240 panes struck on an edge face, turned, half of them 100 m out: 0 cells dropped, 0
violations, 100 cut as trees; with the old pattern 100 cells dropped and 70 faces without a twin). `lpf_bench
--check-fractures` prints the trees and the refused cuts.

**How often the tree runs** (counted at R2, `radialTrees` and `cutsRefused`; `lpf_bench --check-fractures` and
`--growth` print both). On the ladder, never: the twelve rungs and S5's script have 431 radial jobs of two cells or
more (barrage 262, town 134, track 21, walls 14) and none is cut as a tree, no cut is refused. In `--growth
glass:3,2.8,0.3`, where a pane is broken ten generations deep and its shards are struck on their cut edges: 442 of
81,617 radial jobs at the hit of 1.3 m and 70 kJ (0.54%) and 334 of 15,552 at 0.6 m and 14 kJ (2.1%), no cut
refused. In the reviewer's probe, which strikes edge faces on purpose: 341 of 39,109 at 2 m and 384 of 39,812 at 100
m (0.9% and 1.0%), 3 and 6 cuts refused.

### R2: holes in the exactness check (both reviewers; no hash changes, the recordings made again)

**A check that could not be made passed.** An overlap or a sibling-face measure that ran out of room in its
polyhedron was counted (`validatorOverflows`) and skipped, and the count was no violation: exit 5 and `--strict` did
not see it. A reviewer's pair shows it: two prisms of 36 sides, one turned half a side, share a prism of 72 sides,
which has 144 vertices where a polyhedron holds 128; the check reported one overflow and no violation. Two things
now. The count is a violation (`lpFractureCheck_Violations`). And the measure no longer runs out of room on such a
pair (`lpXClippedMeasure`, which the overlap check, the chips' check and the sibling faces' cover all use): when a
clip finds no room, the first cell is cut in two across its longest side by a grid plane and the halves are
measured, six deep; the halves share only that plane, so volumes and areas add. The reviewer's pair measures
6.287182 m^3 (a prism of 72 sides: 6.287176) and is the overlap violation it should be (`TestCheckCatchesFaults`).

Could a real job have reached it? In principle yes, in practice none has, which is why the measure was widened
rather than left to the count. The room needed is the first cell's faces plus those of the second that cut it;
siblings share their parent's planes, which cut nothing, so what counts is one cell's faces and the other's cut
faces. The ladder's cells have up to 46 faces (lumber; 44 on barrage and keep: merged pieces at the 128-edge limit),
so two merged siblings can in principle pass 64 between them. None does: no measure is made in halves
(`measuresHalved`, printed and in the JSON) in the 9,476 jobs of the rungs and S5's script nor in the 118,124 of
`--growth`. Halving is not a proof for every shape (planes of two cells that all pass through one point stay
together in one half), and what it cannot measure is still counted, now as a violation.

**The job's digest did not cover all that the simulation reads.** It hashed each cell's rounded geometry and each
hull's points and planes, but not the cells' integer planes and triples (which the next cut, the anchor and the
welds read) nor the hulls' face loops (which collision reads): a cell's plane moved by one unit of offset left the
digest as it was. It covers them now (`lpFractureJob_Digest`). The fracture hook's check ("a hook changes nothing of
its job", a hard failure in every build) compared that digest alone, so what the integration reads of the job's
input, the local impact first, was outside it: `lpFractureJob_InputDigest` hashes everything the snapshot holds, and
the world asks both before and after the hook. `TestJobSnapshotRoundTrip` moves a plane, a triple, the local impact
and the impact's energy on each of 60 jobs and sees the digests change.

**Versions.** The snapshot is version 6: the same bytes as version 5, with the recorded digests of the new kind.
Versions 3 and 4 are no longer read (their branches are gone, and a recording of another version is refused by name:
"record again"). The 14 recordings were made again (`walls`, `keep`, `barrage`, `siege`, `town`, `yard`, `track` at
1 and 8 workers, 14,024 jobs): the two worker counts' files differ only in their header line, and all replay to
their digests with gcc, clang and the portable int128 build. The digests printed earlier in this record
(`--growth`'s "digest of every job") are of the old kind and no longer what the tools print.

**Gates.** The 24 hashes the same (strict-solver); `check-fractures.py --all --strict` exit 0 with gcc and clang,
the two outputs the same; gcc, clang, portable, asan and the asserts build pass; determinism at 1, 4 and 8 workers
identical; the catalogue 211 tests, 119 in the contract, 0 problems. The checks of barrage's 2,039 jobs take 290 ms
before and after.

### R3: four faults at the edges of the range (the other reviewer's bugs 1 to 4; no hash changes)

None of these is reached by a stock scene; each is reached by an input the engine accepts, and each has its test.

**A template made under the caller's rounding** (`src/command.c`, `src/session.c`). `lpWorld_AddTemplate` makes its
parts' shapes when it is called (since C5: a spawn copies them), in floats, on the caller's thread, and unlike
`lpCreateObject` it did not put the floating-point control word back first; and the session's description hashed
what was authored, not what was made. The reviewer registered one box with the thread rounding to nearest and again
rounding downward: one face a grid unit away, two descriptions the same to the byte, and the first spawn's hashes
apart. Now the call guards the control word (`lpGuardFp`, counted in `fpRepairs` like the others), and a template's
line in the description also covers the digest of each shape it made and its extents, so two machines whose
templates differ for any reason are refused by `template.N` before the first tick. `TestTemplateRounding`: the same
shapes, descriptions and spawn hashes under both roundings (without the guard the test fails), and a shape that
differed is named. A session's `template.N` values are other numbers than before, so a build from before this commit
and one from after it refuse each other when the session has templates (as they should: machines of a session run
one build); nothing else of a description moves.

**Two Voronoi sites with no bisector** (`src/xvoronoi.c`). Two grid sites 2^23 units or more apart on an axis, in a
piece longer than 128 m, can have a bisector whose reduced normal is past a plane's range (`geom.h`, constructor a:
only sites under 2^23 apart on every axis always get one). The cell loop skipped such a cut on both sides, so each
of the two cells kept what the other had: the reviewer's box 254 m long with two sites came out as two cells that
were each the whole box (4,064 m^3 twice). The fix is the simpler of the two proposed: before any cell is made, the
later site of a pair with no bisector is dropped (`lpXDropUnbisected`, counted in `sitesUnbisected`), so every two
sites that stay have their plane. It costs one pass over the sites (their extent) on every piece under 128 m long
and the pairs only beyond. Behind it a guard for what should not happen: a partition in which a cut was not made on
one side of it (a bisector refused all the same, a clip out of room; both were counted and skipped before) is not
used, and the piece stays whole (`partitionsDiscarded`; never seen: on the rungs and S5 no site is dropped and no
partition discarded). `TestLongPieceSites`: 100 jobs on the 254 m box, 93 split and 7 left whole, 22 sites dropped,
no plane refused, tiling within 2.2e-16 and no overlap; the reviewer's job (seed 3) drops one of its two sites and
leaves the box whole.

**The masonry plan's integers** (`src/fracture.c`). The plan counts courses and bricks in `int`, from positions over
the course height and the brick length through `lpFloatToInt`, which clamps; the arithmetic after the clamp could
overflow (the reviewer's sanitizer run: `INT_MIN - 1` for a course height of 1e-8 m on a piece 100 m below its
grid's origin), and a row was walked brick by brick however long. Now the ranges are checked first: the eight
quotients every index comes from (the piece's extent and the zone's, over the course height and the brick length)
must be under `LP_MASONRY_INDEX_MAX` (2^20; a piece within the grid's range on a grid of a millimetre is at 2^17),
and no course's row may be longer than `LP_MASONRY_ROW_MAX` (4,096 bricks); otherwise the plan answers -1, which
already meant "the impact pattern instead". `TestMasonryPlanBounds` (the reviewer's case and six more, a
not-a-number among them, and a plan just inside the range that is still made); the sanitizer builds run it.

**A masonry joint whose point is off the grid** (`src/xpattern.c`). A joint n.x = d was made through the grid point
nearest n d, its point nearest the origin, and refused when that point lay outside the grid's cube, although a joint
across a diagonal run can cross the cube's corner region with that point outside (165 bricks along (0.8, 0, 0.6) is
the point (132, 0, 99)). The reviewer's wall, moved by (120, 0, 115), had four joints refused and made 8 cells where
the same wall at the origin made 45. Now `lpXJointPoint` keeps the old point when it fits (so every job that worked
is cut by the same planes: no hash changes) and otherwise puts the coordinate that is out on the cube's face and
solves another from the joint, which finds a point whenever a joint with a normal in a coordinate plane crosses the
cube; the point is a function of the joint alone, so every piece of a wall is still cut by one exact plane.
`TestMasonryFarJoint`: no joint refused, the same 16 bonded cells with the same volume at the origin and 165 bricks
out, and as much come loose (the number of chips differs by one: a brick's chips are drawn by its index).

**Gates.** The 24 hashes the same (strict-solver); the 14 recordings replay to their digests on three builds;
`check-fractures.py --all --strict` exit 0 with gcc and clang; gcc, clang, portable, asan and the asserts build
pass; determinism at 1, 4 and 8 workers identical; the catalogue 215 tests, 119 in the contract, 0 problems.

### R4: the bounds filter decided at the weld margin (a reviewer's bug 4; no hash changes)

`lpTryBond` and the sweep that finds its pairs ask whether two shapes' bounds come within the weld margin before
anything else, and asked it at `0.03f`, which is 1,966.08 grid units: a fraction of a unit under the exact test's
margin of 1,967 (3 cm rounded up). So for faces along an axis the filter decided, not the test: two unit boxes 1,967
units apart, which the exact test welds, got no bond (the reviewer's probe), and the record's table called the 3 cm
of `lp_weldMargin` a filter when it was the bound. The filter is now `LP_WELD_FILTER`, the margin and two grid units
(`src/world.h`): a shape's bounds are its exact vertices rounded to floats and the filter adds in floats, each under
a unit off within the grid's range, so every pair the exact test would weld reaches it. `TestWeldAtMargin`: boxes
1,965 to 1,970 units apart along each axis, 100 m out, are welded up to 1,967 and not beyond (before: not at 1,967).
No pair of the ladder sits in the band between: the 24 hashes are the same. `lp_weldMargin` stays as the census's
bound for "a pair this close that was refused". Gates as for R3 (the exit check's output is the same to the byte;
`--check-welds` on walls, keep, barrage and siege exits 0; the catalogue 216 tests, 119 in the contract, 0
problems).

### The growth check asks the hulls (found while building B1; no hash changes, no engine code)

**What turned up.** With B1 built, the exit check failed on one of its twelve `--growth` cases (plaster, 0.6 m and
14 kJ): "1 cell of more than 128 edges", with no violation, every hull from its cell's faces and none reduced. The
cell: in a job of a neighbour of the piece being hit, tenth generation, no merge accepted in the job; its parent has
84 vertices, 44 faces and 126 edges, inside the bound, and the cell is the parent less four small cells, with 88
vertices, 46 faces and 132 edges. Its physics hull is its own faces, welded: 55 vertices, 45 faces, 98 edges, of the
128 a hull holds. Nothing is wrong with the piece or its hull, and B1, which touches no job, only moved the run.

**What was wrong is the check.** `lpf_bench --growth` exited 5 on "a cell of more than `LP_MERGE_MAX_EDGES` edges",
and F22's test asserted the same of its run (where the largest cell had exactly 128: a knife edge). Both count the
edges of the exact form and take the merge's bound for a bound on every cell. It never was one: the bound stops the
merge from making such a piece (`src/xmerge.h`), and a cell cut plainly from a piece at the bound has the cut's
faces more. The criterion dates from the bound's own commit (9e3f0b0), before C6, when a hull was a quickhull of the
cell's vertices and the exact form's edges were the hull's. Since C6b a hull is the cell's faces with their clusters
welded, and what a hull holds is a question about the hull.

**What the check asks now.** `--growth` exits 5 on a physics hull of more edges than a hull holds
(`LP_PHYS_MAX_HULL_EDGES`, counted on the hull: vertices and faces less two), on a cell without a hull, on a reduced
hull, and with `--check-fractures` on a violation or a hull not from its cell's faces, as before. The cells past the
merge's bound in their exact form are counted, and printed by generation beside the largest exact form of every
job's cells; they are no fault. F22's test asserts the same of its hulls (the largest 105 edges on its run), and
still that the merge refused at least once, that no cell is without a hull and that no hull is reduced. F22's row,
`bench/growth.h`, `CLAUDE.md`, `docs/architecture.md` and the bound's comment say what is bounded: the pieces the
merge makes, and every hull. A rule that refuses a cut whose cell passes the bound was not built (pieces that will
not break, and hashes).

**Does the exact form grow from generation to generation?** It levels off at the merge's bound and does not climb.
The largest exact form of any job's cells by generation, in edges, on the twelve cases (200 lineages, the tree
before B1; no cell past 128 on any):

| case | generations 1 to 10 | the largest hull |
|---|---|---|
| stone 6 x 3 x 3 m, 0.6 m and 14 kJ | 78 123 120 128 126 126 126 126 126 126 | 107 |
| stone, 1.3 m and 70 kJ | 93 123 126 126 126 126 126 126 123 126 | 114 |
| plaster 3 x 2.8 x 0.3 m, 0.6 m and 14 kJ | 57 90 93 117 120 127 117 126 114 120 | 103 |
| plaster, 1.3 m and 70 kJ | 42 69 102 96 117 102 87 84 42 45 | 91 |
| brick 3 x 2.8 x 0.3 m (both hits) | 18 to 24 | 24 |
| wood 7 x 0.2 x 0.8 m (both hits) | 30 to 66 | 57 |
| concrete 7 x 0.2 x 6 m (both hits) | 30 to 75 | 58 |
| glass 3 x 2.8 x 0.3 m (both hits) | 18 to 36 | 36 |

Run to sixteen generations, stone stays at 126 through the tenth and then falls (117, 123, then under 70 as the last
lineages run out of piece), plaster the same from 127. So the merge fills pieces up to its bound by the third or
fourth generation and holds them there; a plain cut can then put a cell a few edges over (132 is the one seen, in
the run B1 makes), and the next merge of such a cell is refused. Only stone and plaster come near: the other
materials' cells stay under 76 edges. The hulls, welded, stay under 115 of 128.

### B1: the face test measured where the faces meet (a reviewer's bug 2; seven hashes change)

**The fault.** `lpTryBond` asks first whether two former neighbours share a face (`lpShape_Contact`, in floats: two
faces with normals within 2.6 degrees of opposite, their planes within 2 mm, a patch of 1 cm^2 or more where one
lies on the other). "Within 2 mm" compared the two planes' offsets, which is the gap between them at the frame's
origin; for normals an angle apart the gap at a point differs from that by the angle times the point's distance from
the origin, up to 4.5 cm for every metre at 2.6 degrees. So the test's 2 mm bounded no gap between the faces, and
what it took depended on where an object's origin was: near the origin it could take two faces with air between
them, and far from it it refused faces that touch.

The reviewer's case: a wood block of 2.7 by 2 by 0.8 m with its centre 3.5 m from its object's origin, not turned,
broken fourteen times. Two pieces got three bonds through faces 2.20 degrees from opposite whose offsets differ by
1.8 mm, while every point of the one face is 6.05 to 8.14 cm beyond the other's plane; the exact weld test joins the
two only at a margin of 4,647 grid units (7.1 cm). The engine's own validator (`lpWorld_ValidateBondGeometry`: the
pieces of every bond within 3.5 cm by the exact test) failed on that world, 1 of 1,440 in the reviewer's probe with
the block 2 m out, none at 100 m.

**The fix.** The gap is measured where the faces overlap: B's plane at the centroid of the patch, a point of A's
face inside both faces (`src/poly.c`, in `lpShapeContact`, after the patch is clipped). The tolerance, 2 mm, and the
angle are as they were; the exact contact (`lpShape_ContactExact`, a job's own bonds) is untouched. A bond by a
shared face now joins pieces that come within 2 mm of each other at a point of both faces, wherever the object's
origin is, so the validator's 3.5 cm holds for face bonds by construction (its comment said it did, `src/world.c`;
it says why now). The other way to mend it, a face bond only on exact plane identity with the weld test taking the
tilted pairs, is the owner's open question on the keeper merge and stays unbuilt.

**What it changes, counted in the run as it was** (the old measure deciding, both measures counted for every pair of
faces with a patch of 1 cm^2, twelve rungs, creation and step). The old measure erred both ways, and mostly by
refusing faces that touch:

| | pairs of faces | by rung | the worst |
|---|---|---|---|
| taken by the old measure, refused now | 14 | walls 1, tower 4, barrage 1, siege 8 | 1.46 cm apart at the patch |
| refused by the old measure, taken now | 250 | walls 16, town 2, tower 93, yard 1, keep 2, barrage 56, siege 80 | offsets 52 cm apart at the origin, the faces within 2 mm where they meet |

The 250 were not left unbonded before: they went on to the weld test, which took them as welds at a nominal area in
place of the measured patch. None of either kind on pile, lumber, ruins, track or the mech.

**The hashes.** Seven rungs change, the five without such a pair keep theirs (state and solver hashes, every count):

| rung | state hash before | after | solver hash | fractures | cells | most pieces |
|---|---|---|---|---|---|---|
| walls | ed9c0974868b2acb | c6b1a0e92135da2e | changes | 171 to 159 | 1,578 to 1,581 | 1,449 to 1,464 |
| town | 049404e8d6af3767 | 50587ccfe684fb30 | the same | 580 | 6,608 | 7,178 |
| tower | 8e1c51e7c2e690ac | 5ac80bcc114cdea6 | changes | 375 to 372 | 2,681 to 2,670 | 2,408 to 2,400 |
| yard | 5f6dcfef08194281 | 80f5c3f35193739a | the same | 69 | 349 | 310 |
| keep | d611949685c24e39 | ccd08f737e0d7a7b | changes | 268 to 253 | 2,229 to 2,195 | 3,934 to 3,915 |
| barrage | 57c54f58792d0d17 | 157f44c77a426507 | changes | 2,039 | 18,180 | 16,615 |
| siege | 9d0d4ada5f2d1dff | 637db8d2200c8675 | changes | 685 to 680 | 5,271 to 5,249 | 6,559 to 6,542 |

Town, yard and barrage count the same fractures, cells and pieces as before: on them a few bonds changed their kind
and area and the run did not part from the old one in anything counted (on town and yard no stress solve read the
difference either). Walls, tower, keep and siege are other runs of the same rungs, as after any change of a bond.
Pile, lumber, ruins, track and mech: unchanged.

**The census again** (`--check-welds`, twelve rungs, 600 ticks, in the step; before is the tree at R4, where C8d's
numbers still held):

| in the step | before | after |
|---|---|---|
| pairs tried | 41,817 | 41,609 |
| bonded by a shared face | 25,114 | 25,048 |
| of those, on exactly opposite planes | 24,103 | 23,917 |
| a grid unit apart; turned by 2^-23 | 192; 778 | 192; 778 |
| tilted | 41 (walls 4, tower 11, barrage 11, siege 15) | 161 (walls 7, town 2, tower 62, yard 1, keep 4, barrage 32, siege 53) |
| examined by the weld test | 16,703 | 16,561 |
| welded | 9,405 | 9,275 |
| within the margin and refused | 0 | 0 |
| welds across more than 0.1 mm, the parent holding by a face / a touching weld / a weld across a gap | 1,380 / 188 / 627 | 1,390 / 187 / 617 |

At creation nothing changes (the same 17,617 shared faces of the twelve rungs' scenes, none tilted). The tilted face
bonds are four times as many because the pairs the old measure refused are counted where they belong: faces that
meet within 2 mm at an angle, which were welds before. What C8d found of the 41 (each a face the keeper merge
bridged, against a neighbour's own) holds for the 161 too: measured with B2, below. Each would be welded if the face
test refused it, since they are within 2 mm of each other at a point.

**The tests.** `TestContactAtOverlap` (two boxes, one tilted 2 degrees, its face 0, 1, 5 and 68 mm from the other's
where they overlap, at the origin, at (2, 2, 2) and 100 m out: a shared face at 0 and 1 mm and nowhere else; the old
measure refused the touching pair at (2, 2, 2)). `TestFaceBondIsNear`: the reviewer's world, validated after each of
its fourteen shots; without the fix it fails where the reviewer's did. The reviewer's probe: 0 invalid worlds in
1,440 at 2 m and in 1,440 at 100 m (1 and 0 before).

**S5** (the tower's hash changes, so the 108 perturbed runs were made again, the seventh set): down in 108 of 108.
Seed 99 leaves its stump of 7.98 m as in the sixth set (flagged then, the limit not raised); the fastest body 33.1
m/s, the largest gain in a step 16.0 m/s. The contract holds as it is (119 tests), the four oracle tests of the
stress solver pass, the exit check passes (`check-fractures.py --all --strict`: no job changes, the fix is in
bonding; in the runs B1 makes one cell of the twelve `--growth` cases passes the merge's bound in its exact form,
the 132 edges of the section above, the largest hull 114 edges), and step times do not move (medians of seven
fragment scales at one worker, before / after, ms: walls 0.52 / 0.55, keep 3.27 / 3.30, barrage 6.65 / 6.64, siege
8.63 / 8.90 inside one range of 7.7 to 9.1, town 1.95 / 1.95, tower 1.66 / 1.64).

### B2: one bond for a pair of pieces (a reviewer's bug 3, older than 11a; ten hashes change)

**The fault.** Two pieces could hold several bonds, and one contact was then counted several times. It began in a
job with a keeper merge: a piece the merge makes of two cells has, against a neighbour of both, a facet from each,
on different planes, and `lpFindCellBonds` bonded the pair once per facet (through the faces' tags). Those were
parts of one contact, each with its own area. The copies came after: when one of the two pieces broke again,
`lpIntegrateFractureJob` listed its neighbour once per bond and tried each of its cells against the neighbour once
per entry, and every try that found the contact bonded it again over the whole patch, same area and centroid to the
bit. A joint grew to as many times its patch's strength and stiffness as its parent had bonds, up to five. It is
older than 11a (the reviewer found it at a46ceea, before the milestone), but 11a's counts of bonds and welds per
pair included the copies.

**How much** (the reviewer's probe on the twelve rungs at 600 ticks, the tree at B1; live bonds at the end, those in
a pair bonded more than once, and those with a twin identical in pair, area and centroid):

| rung | live bonds | in pairs bonded more than once | with an identical twin | most copies | after: live bonds, repeats |
|---|---|---|---|---|---|
| tower | 1,983 | 609 | 451 | 4 | 1,315, 0 |
| barrage | 6,333 | 594 | 305 | 5 | 6,230, 0 |
| siege | 10,597 | 422 | 223 | 4 | 10,172, 0 |
| keep | 9,269 | 315 | 69 | 3 | 9,082, 0 |
| town | 4,483 | 150 | 52 | 2 | 4,294, 0 |
| walls | 378 | 97 | 57 | 4 | 325, 0 |
| pile | 96 | 50 | 12 | 5 | 58, 0 |
| lumber | 141 | 18 | 12 | 2 | 128, 0 |
| ruins | 27 | 12 | 10 | 2 | 17, 0 |
| yard | 64 | 6 | 2 | 2 | 81, 0 |
| track, mech | 85, 44 | 0 | 0 | 1 | 85 and 44, 0 |

("After" is another run of the rung wherever its hash changes, so its bonds are not the same bonds less the copies.)

**The fix, in two places and a check.** (1) A job bonds a pair of its cells once: every face of a cell that lies
against one neighbour is one patch (`lpFacetsContact` in `src/fracture.c`, measured by `lpShape_FacesContact`,
`src/poly.c`: the areas summed, the centroid weighted by them, the normal of the largest facet, the extents of all
their vertices, which is how `lpShape_Contact` has always measured a contact of several patches; one face alone is
measured as before, to the bit). The least area of a bond (1 cm^2) is asked of the sum. The facets are counted
(`bondFacetsJoined`, printed by `--check-fractures`). (2) `lpIntegrateFractureJob` lists each neighbour of the
broken piece once. With (1) in place (2) finds nothing to skip, since no pair has two bonds any more: the test below
passes with (1) alone and fails with (2) alone; it stays as the guard at the place the copies were made. (3)
`lpWorld_ValidateBondGeometry` fails on two live bonds of one pair: the new invariant, checked after every shot of
the tests that call it.

**The joined facets are one bent patch.** The facets of one pair lie on different planes, so the patch is bent where
they meet, and it is given one area (the sum), one centroid and one normal (the largest facet's), as a contact of
several patches always was. Measured on eight rungs (walls, town, pile, lumber, tower, keep, barrage, siege; 5,500
bonds joined of two facets or more, 87% of them of two): the sum of the facets' areas is 860 m^2 and the length of
the sum of their area vectors 797 m^2, so the one normal overstates the patch by 7% over all. By bond, the vector is
within 1% of the sum for 1,331 (24%), within 10% for 3,022 more (55%), within 30% for 970 (18%), and under 70% of it
for 177 (3%); in 294 (5%) a facet lies more than 90 degrees from the largest. The sum is what the pair's bonds held
together before the copies, so joining them does not itself weaken or strengthen a pair; a bond that carried each
facet's own normal, or the area as a vector, would be another model of a bent contact, and is not built.

**The hashes.** Ten rungs change, state and solver hashes both; track and mech keep theirs (no job of theirs has a
pair with two facets: their 47 and 5 recorded jobs replay to the old digests, and no pair of theirs was ever bonded
twice).

| rung | state hash before (B1) | after | fractures | cells | most pieces | stress solves |
|---|---|---|---|---|---|---|
| walls | c6b1a0e92135da2e | f065af3af54909a7 | 159 to 178 | 1,581 to 1,629 | 1,464 to 1,493 | 144 to 137 |
| town | 50587ccfe684fb30 | 966fa9560f6876fb | 580 to 607 | 6,608 to 6,729 | 7,178 to 7,272 | 635 to 697 |
| pile | 8aa121a58991f0a5 | f8a63699ab4abb0f | 312 to 311 | 1,768 to 1,811 | 1,969 to 2,013 | 0 |
| lumber | 87873e4f8d219acf | 3e1974f0da22026c | 50 to 48 | 199 to 194 | 230 to 227 | 9 |
| tower | 5ac80bcc114cdea6 | b110ee62cc292f73 | 372 to 342 | 2,670 to 2,552 | 2,400 to 2,312 | 131 to 109 |
| ruins | fe458fc0706c4acb | ce006f575147a391 | 20 | 144 | 146 | 28 to 29 |
| yard | 80f5c3f35193739a | 3611ea9fd1c29f0c | 69 | 349 to 363 | 310 to 324 | 33 to 37 |
| keep | ccd08f737e0d7a7b | 000577bdf9575fcb | 253 to 264 | 2,195 to 2,219 | 3,915 to 3,928 | 580 to 581 |
| barrage | 157f44c77a426507 | 626c39e744565438 | 2,039 to 2,042 | 18,180 to 18,582 | 16,615 to 16,605 | 3,125 to 2,943 |
| siege | 637db8d2200c8675 | 668ff1c61d64aee1 | 680 to 682 | 5,249 to 5,246 | 6,542 to 6,537 | 597 to 596 |

The jobs themselves change where a pair had two facets: of the jobs recorded before, 36 of 254 on walls, 168 of 584
on keep, 489 of 3,231 on barrage (the reviewer's 489 jobs with a repeated pair), 366 of 2,035 on siege, 111 of 766
on town and 11 of 95 on yard give another digest (their bonds), none of track's 47. The 14 recordings were made
again.

**The weld census without the copies** (`--check-welds`, twelve rungs, 600 ticks, in the step; before is B1's table
above). The copies were nearly all welds where the pieces touch: a fifth of the welds go, and the welds across a gap
hardly move.

| in the step | before (B1) | after |
|---|---|---|
| pairs tried | 41,609 | 39,618 |
| bonded by a shared face | 25,048 | 25,089 |
| of those, on exactly opposite planes | 23,917 | 24,116 |
| a grid unit apart; farther apart; turned by 2^-23 | 192; 0; 778 | 171; 1; 698 |
| tilted | 161 | 103 (walls 7, town 2, pile 1, tower 38, yard 1, keep 1, barrage 19, siege 34) |
| examined by the weld test | 16,561 | 14,529 |
| welded | 9,275 | 7,586 |
| welded, by rung | walls 248, town 1,075, pile 68, lumber 159, tower 1,148, ruins 24, yard 7, keep 837, barrage 3,274, siege 2,432, track 2, mech 1 | walls 205, town 1,045, pile 33, lumber 131, tower 623, ruins 16, yard 10, keep 773, barrage 2,704, siege 2,043, track 2, mech 1 |
| within the margin and refused | 0 | 0 |
| welds across more than 0.1 mm | 2,194 | 2,088 |

**The welds across a gap, recounted for the owner's question** (C7a's table, each pair once; `lpTryBond` tries a
cell against a neighbour once now, so the parent's hold is the pair's one bond):

| the parent held the neighbour by | welds across a gap | to 1 mm | to 1 cm | to 3 cm | farther |
|---|---|---|---|---|---|
| a shared face | 1,335 (64%) | 50 | 361 | 849 | 75 |
| a weld where they touch (within 0.1 mm) | 147 (7%) | 5 | 28 | 104 | 10 |
| a weld across more than 0.1 mm | 606 (29%) | 16 | 167 | 397 | 26 |

2,088 of the step's 7,586 welds join pieces more than 0.1 mm apart (2,231 of 9,565 at C7a, copies counted). The
shares are what they were, 64 / 7 / 29% against 63 / 8 / 29%: "a child welds across a gap only where its parent was
welded across one" keeps 606 of them, 753 (36%) if any weld of the parent counts. By rung, face / touching weld /
weld across a gap: walls 19 / 4 / 3, town 72 / 18 / 46, lumber 0 / 2 / 32, tower 65 / 13 / 17, ruins 2 / 1 / 1, yard
5 / 0 / 0, keep 280 / 17 / 106, barrage 215 / 51 / 99, siege 675 / 41 / 302, track 2 / 0 / 0. The question is as
open as it was; only its numbers are these now.

**The tilted face bonds are the merge's bridges, measured again** (C8d found it of 41; B1 made them 161 and this
commit 103). On the tree at B1 and on this one, every tilted pair the census can name by its two planes (160 of B1's
161, 99 of the 103; for the rest the float test pairs no single face of the neighbour) has on one side a face whose
normal is a snapped one, its largest component a power of two (both sides for one pair on pile): a plane made by
`lpIPlane_MakeSupport`, the merge's bridge, against a neighbour's own bisector. The angles run from 0.001 to 2.53
degrees. And with the merge switched off in a scratch build no tilted pair is left on any of walls, town, pile,
tower, yard, keep, barrage or siege, at B1 and here. So C8d's finding holds for all of them: no tilted face bond
without the merge.

**The structures are weaker by the copies, and the contract holds.** The four oracle tests of the stress solver pass
and the 119 contract tests pass as they are, nothing retuned. The tower rung shows it most (a third of its bonds
were in repeated pairs): over seven fragment scales it breaks into more (fractures 292 to 375 before, 342 to 425
after; most pieces 1,943 to 2,490 before, 2,312 to 2,741 after) and its step costs more for it, 1.60 to 2.02 ms at
one worker (the worst tick 7.5 to 9.2). Pile rises 1.24 to 1.32 the same way, keep falls 3.23 to 2.95, walls,
barrage, siege, town and lumber do not move (`docs/perf-log.md`). On the contact sheets (tower and barrage rungs and
S5's script, the same frames before and after) the tower rung's tower is hollowed at its foot and drops where it
stood instead of leaning over as a slab, S5's falls the same way to the same heap with smaller blocks, and on the
barrage a roof that hung on at tick 600 slides off its walls; nothing floats and nothing hangs by a bond.

**S5** (the eighth set of 108 perturbed runs): down in 108 of 108. Highest stone 7.18 m (seed 3), none over 7.5 m
(seed 99's stump of the last two sets is gone), seven over 5 m; fastest 32.5 m/s; largest gain in a step 14.9 m/s.
At 20 s nothing moves in 107 runs, and in one (seed 6) four bodies do, which is the limit: flagged, the limit not
changed.

**The test.** `TestOneBondPerPair`: a 6 x 3 x 3 m stone block struck twelve times on its largest piece, the
validator after every shot: 44 jobs with 76 merges, 985 bonds between their cells with 168 facets joined into them,
no pair bonded twice in a job, 245 live bonds at the end, one a pair. With the facets not joined it fails at the
first shot (18 pairs bonded twice in the first job). The reviewer's probe: no pair bonded more than once on any
rung. The exit check passes (`check-fractures.py --all --strict`, gcc and clang).

### The simplifications (both reviewers; no hash changes)

Each is its own commit, and none changes a hash or a count: the 24 hashes, the exit check's output and the
recordings' digests are the same after each. The core's size is `tools/size.py`'s (`src/` and `include/lpf/`).

- **The fracture checks leave the engine.** `fcheck.c/.h` (2,409 lines: job snapshots, the validators, the census of
  parts) was compiled into the core, which used two functions of it, the digests asked around a fracture hook. It is
  now `check/`, a library of its own (`lpf_check`) that `lpf_test` and `lpf_bench` link (2,213 lines); `src/`,
  `scenes/` and `app/` do not have its directory to include from. The digests (`lpFractureJob_Digest`,
  `_InputDigest`) are beside the job in `src/fracture.c` (190 lines), and `xvoronoi.c`'s include of `fcheck.h`,
  which it needed for nothing, is gone. The core: 53 files and 31,908 lines before, 51 and 29,700 after.

- **The float validators go.** The checks had a second form for cells without an exact form (a clipper in double,
  volumes from float vertices, a float cell's topology and convexity, the cut-face test against a float parent),
  kept alive by one test: no piece has such a shape since C8. They are deleted, and `check/fcheck.c/.h` is 1,672
  lines for 2,213. Every check is made on the exact form (a shape without one is an assert), and what a violation's
  floats show only sizes it (how far, how much). `lpFractureCheck_Tiling` and `_Siblings` are the exact ones (the
  `Exact` suffix dropped); the counters `degenerateFaces` and `convexViolations`, which only the float form set,
  leave the output (text, JSON, and the tool's column, now "invalid"). `TestCheckCatchesFaults` injects its faults
  on exact shapes: the gap, the overlap, the face 1/1024 m short (4 near, 2 covered), a keeper outside its cell,
  chips with a gap, and two that are new, an exact form that is no polyhedron (two vertices' triples exchanged:
  invalid) and a float vertex moved while the exact form is whole (measured, no violation). The exit check's JSON is
  the same but for the two keys. Of the branches for a shape without planes that the reviewer listed, the chips'
  goes (an assert); the shape's digest, `lpShape_ToXPoly`'s answer and the hull's asserts stay, because the tests
  still make float shapes (`lpShape_Create`, 16 places: hulls of quickhull's polyhedra against ours, and the float
  face test).

- **The weld census leaves the engine.** It was in `world.c` (its tallies, its own run of the weld test, its
  timers), with a byte on every bond (`lpBond.weld`, whose value depended on whether a census was attached) and an
  array in the fracture integration that only it read. The engine now has a hook (`lpWorld_SetBondHook`: what
  `lpTryBond` did with each pair it tried: the pieces, the bond, a shared face with its contact or a weld, and
  whether the pair is a broken piece's cell and neighbour), and `lpTryBond` reads as what it decides. The census is
  `check/wcensus.c/.h` in `lpf_check`, where the test that runs it (`TestWeldCensus`) reaches it as the bench does:
  it asks Box3D's GJK and names the shared faces' kinds itself (no callbacks), remembers how each bond was made by
  the bond's slot and generation, and takes how a breaking piece holds its neighbours in the fracture hook, before
  the piece goes (`lpf_bench`'s own fracture hook calls the one set before it). It also counts where its own run of
  the weld test and the engine's disagree: none. Its counts on the twelve rungs are the same number for number as
  before the move, at creation and in the step, and the hashes are the runs' without it. The core: 29,700 lines to
  29,540.

- **Dead code.** Deleted, each with no caller or no reader anywhere: `lpXCell_Copy`, `lpPhys_CreateHullOfPoints`,
  `lpTaskPool_WorkerCount`, the `lpMergeTags` type with the deleted float merge's comment; the Voronoi stage's
  instrumentation (the `profile` timers that nothing set, its count of jobs and cells, its own histograms and maxima
  of faces and vertices, the pool's moves, `work->siteCount`: the job tallies its output itself, and the counters
  that go into `lpFractureStats` stay) and the merge's (`profile` and its two timers, `repeated`, `bridgesMade`, the
  `exact` scratch array, the `merged` tally); `lpXClipStats.unchanged`. The core: 29,540 lines to 29,416.

- **Duplicates.** `lpHullGcd` and `lpHullAbs` (`xhull.c`) were `lpGcd64` and `lpAbs64` (`geom.c`) again, Euclid's
  loop for Stein's: a gcd is unique, so a hull face's plane is the same. `geom.h` gives the two now.
  `lpComparePoints` (`xhull.c`) and `lpXComparePoints` (`xmerge.c`) are one `lpGeom_ComparePoints` in `xhull.h`. The
  core: 29,416 lines to 29,391.

- **Test-only wrappers.** Four functions of the core that only tests called, and that need nothing private, are the
  tests' own now: `lpXMerge_Pair` (`MergePair` in `test_xhull.c`; the engine calls `lpXMerge_PairSorted`),
  `lpIMetric_Make` (`MetricMake` in `test_geom.c`; the engine calls `lpIMetric_MakeAxis` with a piece's snapped
  axis), `lpIPlane_Compare` (`ComparePlanes` there) and `lpXPoly_FromPoly` (`PolyFromFloat` in `test_xpoly.c`).
  `lpWorld_SetObjectHook` stays in the core: its hook is called from inside `lpCreateObject`, which a test cannot
  reach. The core: 29,391 lines to 29,314.

- **`LP_HULL_WELD` is the hull's own constant.** It was written as `LP_FACET_WELD`, the render mesh's weld, and
  `whull.h` included `facet.h` for that alone. It is `1e-4f` in its own right now (the same 0.1 mm; the two need not
  agree), and the physics hull's header no longer includes the render mesh's.

### The float shapes the tests still make (for a later pass)

No piece of a world has a shape without its exact form, and three places in the core still answer for one, because
tests make them with `lpShape_Create`: the shape digest's branch on `planes != NULL` (`src/poly.c`),
`lpShape_ToXPoly`'s false answer (`src/xpoly.c`) and the two hull asserts that are skipped for a shape without planes
(`src/whull.c`, in `lpShape_CreateHull`). The 16 places, by test:

- `test/test_poly.c`, `TestContactArea`: three (two boxes that share a face, and the second made again apart). The
  float face test, `lpShape_Contact`.
- `test/test_poly.c`, `TestContactAtOverlap`: two (B1's pair of boxes, far from the frame's origin).
- `test/test_poly.c`, `TestShapeDigest`: four (a box twice, a box of another size, a box in another place). This is
  the test that runs the digest's float branch.
- `test/test_poly.c`, `TestHullFromFaces`: three (boxes, prisms up to the edge limit and one over it, quickhull's
  polyhedra of random points; each through `CheckHullFromFaces`, the hull from a shape's own faces).
- `test/test_poly.c`, `TestWeldedHull`: two (a box, and the prism of 43 sides whose 129 edges no hull holds), and
  `ShapeFromPoints`: one, the fallback to quickhull's polyhedron when a point set cannot be made exact (for
  `TestWeldedHull` and `TestWeldedHullThin`).
- `test/test_xhull.c`, `ShapeOf`: one, the float shape of an exact polyhedron, whose vertices `TestGrownFuzz` hands
  to Box3D's GJK for the true distance.

The boxes can be exact ones as they are (`lpXPoly_MakeBox`, as `TestCheckCatchesFaults` took them in this review),
and `ShapeOf` needs only the rounded vertices, not a shape. The prisms and quickhull's polyhedra need an exact maker
(`lpXPoly_FromPoints`) or go with the branches: not tried here. Then `lpShape_Create` and the three branches can
leave the core.

### What was refused

- **Retuning.** No limit and no tolerance moved in the review: S5's limits (8 m, 40 m/s, 25 m/s, four bodies), the
  face test's 2 mm and 2.6 degrees (B1 changed where it measures, not what it allows), the weld margin, the default
  N of full jobs. The structures are weaker by B2's copies and the contract holds as it was written. Seed 6 of S5's
  eighth set sits exactly at the four-body limit: flagged, not tuned.
- **A convergence test in Box3D's GJK.** The stall against the 120 m slab stays a known issue in
  `extern/box3d/PATCHES.md`; the engine has not called GJK since C8, and milestone 12 brings its own.
- **Anything on the owner's open questions** beyond their numbers: gap welds (Q5: B2 recounted them with each pair
  once, 2,088 of 7,586, the shares as before), the keeper merge's overlap at birth and with it the face test's
  tolerance (so "a face bond only on exact plane identity", a reviewer's second proposal for B1, was not taken: B1
  measures at the patch's centroid), the default N, the corner cuts.
- **A rule that refuses a cut whose cell would pass 128 exact edges.** Found while building B1 (one plaster cell of
  132 edges, its hull 98): the limit that matters is the hull's, so the growth check and F22 ask the hulls, and the
  exact form is counted and left alone.
- **A bond per normal, or a bond's area as a vector, for a bent patch.** B2 joins a pair's facets with their summed
  area and the largest facet's normal; the vector area is 93% of the sum over all joined bonds and under 70% for 3%.
  It is a question for milestone 12 (roadmap), not built.
- **The ghost edge** at a seam between static pieces: milestone 12's contacts, as before the review.
- **Of the simplifications:** the three float-shape branches above, while tests make float shapes, and
  `lpWorld_SetObjectHook`, which a test cannot replace from outside `lpCreateObject`. Everything else on both lists
  was done.

### The review closed (2026-11-28)

Fifteen commits on the closing record (0a5f782), in order: R1 `753eaa4`, R2 `7237188`, R3 `0f7a4c6`, R4 `765474b`,
R3's test asking the guard itself `a5eeaa9`, the growth check `1103c75`, B1 `90d0080` (seven hashes), B2 `e79ea03`
(ten hashes, state and solver), and the simplifications: the checks out of the engine `73c98cb`, the float
validators `5101453`, the weld census `3c93882`, dead code `4352e07`, duplicates `802fc41`, test-only wrappers
`5abc710`, the hull's weld constant `6058e3a`. Every reviewer's bug was fixed, each with a test that fails without
its fix; what was refused is above. Every commit passed the same gate: the 24 hashes the same, or each change named
(B1's and B2's sections); the exit check (`tools/check-fractures.py --all --strict`, glass in it since R1) with gcc
and clang, the two outputs identical; the catalogue with 0 problems (219 tests, 119 in the contract); gcc, clang,
the portable int128 and ASan with UBSan; the asserts build; 1, 4 and 8 workers identical; the 14 recordings
replaying to their digests on three builds; and `lpf_test` on potato-pc.

At the last of them (6058e3a):

- The exit check: on the twelve rungs and S5's script 9,741 jobs and 43,955 cells, and under `--growth` (twelve
  cases, glass among them) 118,033 jobs of two cells or more and 906,628 cells (tiling within 1.7e-15): 0
  violations, every hull from its cell's faces, none reduced. The output is byte for byte B2's but for the column
  the float validators' going renamed. - The hashes are B2's (`bench/hashes.json`). potato-pc (the i5-4670, Windows,
  clang-cl): `lpf_test` passes, and its ladder at 1, 2 and 4 workers gives the Spark's 36 hashes; its timings are in
  `bench/timings/potato-pc.json` and the perf log. - Step times: nothing moved but what B2 changed in the simulation
  (the perf log's entry for the review: the tower rung, which breaks into more without its copied bonds, 1.60 ->
  2.02 ms at one worker). - The core by `tools/size.py`: 31,908 lines in 53 files at B2, 29,315 in 51 now (31,356 in
  53 at 11a's close, 28,898 in 48 at the start of C5). `check/`, which the engine does not link: 1,987 lines.

## What is left, and the owner's decisions for it (2026-10-07; written down 2026-11-27)

These decisions lived only in a session's private notes until the move to the Spark. Steps C5 to C8 are as planned
before C0; the plan file itself was lost with the laptop's scratch, so this list is the plan now.

### The masonry fix (its own commit, before C5): done 2026-11-27 (above, "The masonry fix: band zones")

The bug (C0, walls job 7): a masonry job over the 128-cell limit silently dropped 23% of the wall's volume. The owner's
fix is the band approach:
- Two noisy ovals around the impact, following the mortar lines. Inside the inner one, bricks come loose. In the
  outer, wider one, bonded bands crack, and the cracks end irregularly. Beyond it nothing changes.
- When the plan exceeds 128 cells, bands are cut inside the outer zone only and refractured through the deferred-job
  queue.
- No seam may run from the blast zone far beyond it. New bonds take their damage at the seam's centroid (impact.c,
  about line 316).
- Volume is never dropped silently. Only the named rules may delete volume, each counted by rule (Teardown-style
  obliteration at the epicentre is fine; accidental loss is a bug).
- A new catalogue outcome, "a blast's effects stay local": a contract test on a very long wall (the far pieces
  bit-identical) and a contact sheet. This is about geometry, the blast's cuts and bonds. It promises nothing about
  independence from load elsewhere, which the owner allows (goals.md, "The aims"); the test runs in a calm world.

### C5: the switch to exact fracture (hashes change): done 2026-11-28 (above, "C5: exact fracture in the engine")

The exact Voronoi, grain and merge stages replace the float ones in the engine. The early-out options are listed under
C2b above.
- **Option 3, fewer draws where they keep missing: taken outright.** The owner's note said "give up after 32 refused
  draws" in a row. Built at C5c (2026-11-28) as "a loop of draws that has placed no site gives up after 64 draws": the
  lead chose it on measurement (the table under "C5c" above: four rules on the recorded C5b2 jobs, each replayed alone,
  best of 3), because 32 in a row turned out to halve the fracture of stone, not to trim wasted draws.
  **Proposed to the owner, not built in C5: "coarser fracture under load".** Rule A of that table (32 refused in a row)
  halves the job time (-46 to -69%) for 10 to 57% fewer cells: larger pieces at the rim of every blast, the same
  pieces at its centre. It could ride option 1's load switch (the first N jobs of a step draw in full, the rest by A),
  so that a quiet scene never shows it.
- **Option 1, a blast that ejects nothing leaves the piece whole: taken under load** (built at C5d, 2026-11-28: see
  "C5d" above, with the evidence on making it the only behaviour, which is the owner's to decide). The load threshold
  is a count, and a session-wide world setting, never per machine (lockstep). A session may set it to always-cheap. A
  piece left whole gets a "weakened" level: a byte, no extra compute, hashed because game logic may read it. Games take
  the location from the impact they already see, e.g. to crack the texture. Optionally the piece's bonds weaken too, so
  a later hit or stress check finishes it. If this goes well, option 1 may become the only behaviour.
  **A question for the owner: the default N.** 16 was chosen so that one blast is always in full; 8, 4 and 0 are the
  alternatives, and "C5d" has their table. At 16 a single blast never changes and the gain is on steps that hold
  several (siege's worst tick 28.5 to 19.4 ms). At 0 the keep's worst tick falls from 14.8 to 9.6 ms and its average
  by a third, every contract test still passes and what a blast throws out is the same to the bit; what changes is
  visible on the keep (less loose plate and rubble at the wall's foot after 300 ticks) and structural (the fracture
  count halves on stone, so the rim around a crater is stronger and later collapses start elsewhere).
- **Option 2, skipping pieces wholly beyond the break radius: taken as option 1's early test** (the lead,
  2026-11-27). It is a subset of option 1 decided before the pattern, so under the same load switch it changes nothing
  that option 1 would not, and it saves the pattern too. The owner had passed it over on 2026-10-07 as an always-on
  rule, which is a different thing.
- **Grain** lands here: |g_i| <= 16, Q = 64, the axis snapped once per piece at object creation (C1's section).
- **Range:** grounds reach 120 m from the origin, near the ±128 m limit; test there.
- **Speed gate:** an interleaved A/B against the C0 build (4e52fbe) on the same machine, not the stale bench baseline.
  Done against c897ee8 (where C5 started) and 4e52fbe both: "C5 closed" above.
- The brief also proposes further behaviour-changing corner cuts, each with what changes and how it would look. Since
  2026-11-27 these are welcome by default (goals.md, "The aims").
- C3's notes apply: point parts carry +87% vertices (clusters, micro-edges of about 1e-10 m: weld or measure them
  before C6). Exact merged pieces carry +10% vertices (barrage's maximum is 120 of 128).

### C6: physics hulls from the exact cells (hashes change)

Box3D hulls are built straight from the exact cells' faces (C4's `b3CreateHullFromFaces`) instead of quickhull. The
limit is V + F - 2 <= 128 edges. Hull order, contact features and mass properties change.
The design, with its measurements and the lead's review, is under "C6: the design" above (2026-11-28): the faces with
the vertices of one corner welded along edges under 0.1 mm, a hull of fewer of the cell's vertices as the counted
fallback, quickhull out of the step for exact shapes.
- **C6a, done 2026-11-28 (no hash change):** `lpShape_CreateHullWelded` (`src/whull.h`), its tests and the hull
  census in `--check-fractures`; called by nothing in the engine yet. "C6a" above.
- **C6b, done 2026-11-28 (every hash changed):** `lpShape_CreateHull` takes that path for exact shapes, cells and
  authored parts alike; no hull reduced, none refused, the hull stage at 40% of its cost. "C6b" above, with the
  evidence the review asked for.
- **Left by C8d, with the merge's question:** the float face test between former neighbours stays in `lpTryBond`.
  What keeps it is the keeper merge's bridged faces (41 tilted bonds of 25,114 in the step on the ladder, "C8d"
  above); with a merge that bridges nothing over a neighbour, two measured rules on authored input (a turned normal
  near an axis snapped to it; of two antiparallel planes a unit apart in one object, the later part takes the
  earlier one's) would leave every shared face on one exact plane.
- **Left by C8b, for milestone 12:** what slides on its hull across a seam between static pieces can catch on it
  (the ghost edge; "C8b, after the commit" above, catalogue S15, the roadmap's milestone 12). Not an 11a item: the
  seam between two ground objects is no worse than the seam between two parts of one.
- **Left by C6b, for the owner or a later commit:**
  - The keeper merge makes pieces that overlap their neighbours (a merged keeper is the hull of its cells and may
    cover any part of an ejected cell but its centre): 6% of the contact points between one job's cells at birth
    are deeper than 5 mm, up to a metre. It is the overlap at birth that is left, the hulls have none. A merge that
    refuses a piece reaching into a cell it does not take would end it, at the price of the look and every hash.
  - R9: a mech with two legs off one side makes headway only when it stalls long enough to crawl, and since C6b it
    does not stall. A stall judged over a window (the headway of 90 steps summed, in place of 90 stalled steps on
    end) was tried the same night and refused by the lead: it sets the mech on its belly at step 179 every time,
    with the face hulls and with quickhull for the authored parts alike, but the crawl itself nets about nothing
    in 10 s (over 0.02 m/s in 57 of 64 starting places in each; over 30 s in 63 and 62), and it made a five-legged
    mech crawl in 7 of 64 places with quickhull's boxes (0.17 to 0.32 m/s, under the quarter of its pace R9
    asks). So R9 keeps its wording of C6b, its row carries the numbers, and the crawl is a roadmap item ("The
    crawl with one leg left on a side"), outside 11a.
  - V10: a pass over the crates' wreckage at 14 m/s tears a wheel or two off a car (14 cars of 150 perturbed
    passes, before C6b and after alike); the outcome asks for two cars of three until that is looked at.
  - The squeezed block again (S5's seed 83 of the fifth set; a wheel under its own car on the track): roadmap,
    "A block squeezed out from under a collapse".
- **Needles, closed 2026-11-28 (every hash changed):** needles more than 4000 times as long as wide could be refused
  by Box3D's float mass sums, whoever built their faces; the sums are in double now and none is ("C6a", "The limit
  that is left"; `extern/box3d/PATCHES.md`).

### C7: welds by the grown-plane test (hashes change)

The grown-plane test replaces the GJK distance test when welding pieces (C3's exact coincidence). Designed and
reviewed 2026-11-28 ("C7: the design" above, with the lead's five answers at its end).
- **C7a, done 2026-11-28, no hash change** ("C7a" above): grown planes both ways on two shapes' exact forms, with an
  exact check on vertices in front of the clip (0 disagreements in 2,000,027 fuzzed pairs, and in 1,500,019 with
  the clip asserted behind every check); the weld census (`lpf_bench --check-welds`); a job's bonds by exact plane
  identity (14,356 recorded jobs replay to their digests). Nothing in the step asks the exact weld test yet.
- **C7b, done 2026-11-28, eight hashes change** ("C7b" above): `lpTryBond` asks the exact test of two exact pieces,
  the validator with it at 3.5 cm; a pair with a float piece keeps the float test. Walls, town, lumber, tower,
  ruins, keep, barrage and siege change; pile, yard, track and mech keep theirs. On the runs as they are now 9,405
  welds in the step, 60 the float test would refuse and 56 it would have taken, all beyond 3 cm; the farthest weld
  is 5.0 cm (10.7 by the float test). The ladder does not move; S5 holds in 108 of 108 (seed 99 leaves a stump of
  7.98 m, under the limit by 2 cm: flagged).
- **For the owner, counted in C7a and not changed:** 2,231 of the step's 9,565 welds join pieces more than 0.1 mm
  apart; the fractured parent held that neighbour by a face for 1,404 of them, by a touching weld for 185, by a weld
  across a gap for 642. A rule "a child welds across a gap only where its parent was welded across one" keeps 29%.
  Recounted after the review's B2, each pair once (C7a's counts included pairs bonded several times): 2,088 of the
  step's 7,586 welds; by a face 1,335 (64%), by a touching weld 147 (7%), by a weld across a gap 606 (29%). The rule
  keeps 29% as before.

### C8: close-out

Planned 2026-11-28 ("C8: the plan" above: each item with its measurements, the order of commits, which change
hashes, and the lead's answers at its end). The commits:

- C8a, done 2026-11-28, no hash changes ("C8a" above): a points part's extents from the exact form, the census's
  distance handed in, the bounds filter of a job's exact bonds at a grid unit, the bond's least area named.
- C8b, done 2026-11-28, no hash changes ("C8b" above): every piece exact (an object with a part that cannot be made
  exact is refused when it is made); the float fracture path, the float clip with its plane shift, the float weld
  test and their tests and bench modes are gone; quickhull and GJK left `phys.h` for a header of backend extras
  that only tests and the bench include.
- C8c, done 2026-11-28 ("C8c" above): which kept cells stay anchored, by the exact plane (the piece carries its
  anchor as an `lpIPlane`). All 24 hashes change in state, for the field's form; no decision, solver hash or count
  changes.
- C8d, done 2026-11-28, no hash changes ("C8d" above): authored parts' shared faces measured, and nothing built. Two
  rules at creation fix all 804, but in the step 41 of 25,114 shared-face bonds join faces that are not parallel (a
  face the keeper merge bridged against a neighbour's own), which no rule at creation reaches. The float face test
  in `lpTryBond` (`lpShape_Contact`: 2.6 degrees, 2 mm) is the one tolerance left, in bonding; `--check-welds`
  counts what it takes. (The review's B1 measures the 2 mm where the faces overlap and no longer at the origin: 161
  of 25,048 are tilted since.)
- C8e, done 2026-11-28, no hash changes ("C8e" above): the exit check as one command (`check-fractures.py --all
  --strict`: twelve rungs, S5's script and `--growth` at 1 and 8 workers, no violation, every hull from its faces),
  the recorded jobs replayed with gcc, clang, the portable integers and on potato-pc, the long fuzzes, a step in the
  CI, the numbers that stay with file and line, the record. Then the review: Fable plus a second reviewer.
- The review, done 2026-11-28 ("The review" above): eight commits of fixes, two of which change hashes (B1 seven,
  B2 ten), and seven of simplifications that change none; what was refused, and the float shapes the tests still
  make, are at its end.

Decided and not built in 11a: mass and inertia from the exact form (Box3D's mass and the pieces' own agree to
2.2e-5 at worst; milestone 12's core weighs the exact cell), and a patch to Box3D's GJK (the two candidates move
nearly every hash and trade a centimetre against the 120 m slab for something worse; `PATCHES.md`).

The list as it stood before the plan:

- Every tolerance and the plane-shift workaround go from fracture. The contact tolerances of a job's bonds are gone
  since C7a (exact cells share a face where they hold one plane); `lpShape_Contact`'s three stay in `lpTryBond`.
- Authored parts' shared faces (C7's question 4): measure snapping neighbouring parts' faces to one integer plane
  when an object is made: how many of the 804 face bonds that are not on exactly opposite planes it fixes (keep 672,
  a grid unit apart; town 132, a turned part's normal off an axis by 2^-23), and whether a turned part's normal can
  be made exact. Decide with those numbers; not taken if a tolerance stays in `lpTryBond` anyway.
- Quickhull and GJK move from the physics backend into a geometry module of our own. Since C7b only a pair with a
  float piece asks GJK for a weld; whether float pieces weld by the vertex tests alone is decided here.
- Box3D's GJK: the false zero for two solids well apart (found by C7a's fuzz) is closed (307fa24,
  `b3SolveSimplex4`; `extern/box3d/PATCHES.md`, local patches). What is left is its missing convergence test (one
  order of two shapes can overestimate the distance: 8 of 1.8 million calls on the ladder, all in CCD's time of
  impact, the worst 7.1 cm against 6.0): C8 measures a convergence test, which would likely change hashes, or
  leaves it recorded in `PATCHES.md`'s known issues.
- C8 decides whether mass and inertia come from the exact form (`b3Body_SetMassData`), so the weld never touches
  mass. The refusal half of that question is answered: Box3D's sums are in double since 2026-11-28, so no hull is
  refused for its mass. What is left for C8 is whose solid is weighed: the welded hull's, as now (within 7.8e-5 of
  the cell's on the runs), or the exact cell's.
- The record, the perf log, and the review: Fable plus a second reviewer.
- The exit check: recorded blasts fracture exactly (`--check-fractures` with exactness violations failing).

C9 (double arenas) was only for a failed spike gate, which passed, so there is no C9.
