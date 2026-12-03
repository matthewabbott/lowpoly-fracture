# lowpoly-fracture: agent map

A destruction-first engine: low-poly convex pieces instead of voxels, on vendored Box3D (behind one interface,
`src/phys.h`). Priorities: agent-friendliness, then performance, then everything else. Determinism is mandatory
(docs/determinism-rules.md).

## Read this, skip that

First-party code is too large to read whole (`tools/size.py --all` gives the sizes by area): read what a task needs.
`extern/` (sokol, imgui, Box3D) and `app/sandbox/shaders/generated/` and `lab/gpu/gen/` are vendored or generated: never
read them whole. The Box3D API is in `extern/box3d/include/box3d/*.h`; our patches and known Box3D issues are in
`extern/box3d/PATCHES.md` (sokol's few in `extern/sokol/PATCHES.md`).
`docs/research/` holds five dated records: exact fracture's (m11a), cutting's (m11b), the integer core's design
(m7-gpu-integer), the GPU lab's (m11-gpu-lab) and debris at scale's (debris-at-scale: the 780 Ti, Box3D's knee, the
tiers). Milestone 7's other reports are archived: multiplayer-research.md lists each with its conclusion, read with
`git show docs-archive-2026-11:docs/research/<report>.md`.

## Map

| path | what it is |
|---|---|
| `include/lpf/lpf.h` | the whole public API: materials, world and object defs, links, vehicles, rigs, impacts, pulls, commands, stats, queries |
| `include/lpf/lplab.h` | the two-world lab for experiments, never a game: causal units, injected desyncs, the hash followed down between two worlds, repair by unit |
| `include/lpf/lpmath.h`, `src/lpmath.c` | vector maths (`lpVec3`, `lpQuat`, `lpTransform`, `lpPos`, ...), Box3D's own taken over with each operation kept; the trig is hand coded for determinism |
| `src/core.h/.c` | asserts, growable arrays (`LP_ARRAY`), PCG32 random, `lpMix64`, `lpCbrt`, `lpFloatToInt`, a radix sort, the timer (`lpGetTicks`), the floating-point guard (`lpFpGuard`) and the determinism self-test |
| `src/poly.h/.c` | the float convex polyhedron (`lpPoly`: a polyhedron's rounded floats, for mass, bounds, distances and render meshes; nothing is cut in floats), `lpShape` (a piece's compact immutable copy, with its exact form), the face two shapes share (`lpShape_ContactExact`, and the float `lpShape_Contact` that `lpTryBond` still asks); a shape's section by a plane (`lpShape_Section`); 2D polygons (`lpHull2`, `lpClipPolygon2`, `lpPolygonArea2`, shared by contacts, cuts and rigs) |
| `src/int128.h` | `lpI128`: signed 128-bit integers, one layout everywhere; the native path (`__int128`, MSVC's `_umul128` / `__umulh`) and the portable 32-bit-limb reference it is tested against (`LPF_INT128_PORTABLE` builds on it) |
| `src/geom.h/.c` | exact geometry on the 2^-16 m grid: canonical integer planes (`lpIPlane`) from four range-checked constructors (bisector, grain's metric bisector, snapped normal, plane about an axis), vertices of three planes (`lpIVertex`, homogeneous int128) and their classification, a rational rounded exactly to the nearest grid point or float; the bit budget proved in the header |
| `src/xpoly.h/.c` | the exact working polyhedron (`lpXPoly`): faces on `lpIPlane`s, vertices as face triples with their cached point; the exact clip (no tolerance, no shift), half-space intersection, boxes and float polyhedra converted, canonical floats, masses, the exact validator; which side of an exact plane a shape lies on (`lpShape_Side`); a piece's `lpShape` to and from it (`lpShape_CreateExact`, `lpShape_ToXPoly`: the shape carries its planes and face triples); the weld test (grown planes both ways: `lpXPoly_NearlyOverlap`, and on two shapes with an exact check on vertices in front of the clip, `lpShape_NearlyOverlapExact`) |
| `src/xvoronoi.h/.c` | the exact Voronoi stage (`lpXVoronoi_Run`: impact sites snapped to the grid and bisected, or the grain's lattice sites and metric bisectors; sliver absorption) |
| `src/xhull.h/.c` | exact convex hulls of grid points (`lpGeom_Hull`), and authored parts made exact with them when their object is made (`lpXPoly_FromPart`) |
| `src/xmerge.h/.c` | the keeper merge on exact cells (`lpXMerge_Cells`): the exact hull of a pair decides, the merged piece keeps the cells' own faces and bridges the rest; a piece of more than `LP_MERGE_MAX_EDGES` (128) edges is refused, so pieces do not grow past a physics hull over generations |
| `src/whull.h/.c` | a piece's physics hull (`lpShape_CreateHull`, for fracture cells and authored parts): the shape's own faces with the vertices of one corner welded (`LP_HULL_WELD`, 0.1 mm), else a hull of fewer of its vertices through the exact hull (counted for fracture cells, `lpFractureStats.hullsReduced`, none expected; an authored part's is allowed and not counted); no quickhull; `lpPhysHull_Measure` (a hull's planes and convexity against its shape) |
| `src/xpattern.h/.c` | the other exact patterns (masonry on fracture.c's plan, radial, snap, chips) and the exact job's entry (`lpXFracture`), with the per-worker scratch (`lpFractureWork`); its header says what stays in floats and why |
| `src/phys.h`, `src/phys_box3d.c` | the physics interface: every rigid-body operation the core uses (bodies, hull shapes from given faces, joints and motors, contacts, hits, moves, overlap and casts) on opaque handles, reports in piece and body indices and in our order; the Box3D backend is the only file that sees Box3D's headers (the build enforces it) |
| `src/phys_extra.h` | Box3D services the engine does not call: the GJK distance (`lpPhys_HullDistance`), for tests and the weld census, and the step profile and contact visit (`lpPhys_GetProfile`, `lpPhys_VisitContacts`) for bench/debris.c; nothing under `src/`, `scenes/` or `app/` may include it (the build enforces it) |
| `src/icore/` | milestone 12's integer core (docs/research/m12-integer-core.md), not yet called: the kernel subset (`lpk.h`: C and Slang from one source; `lpk_check.hpp`, its C++ check build), the V4 helpers (`lpnum.h`), the narrowphase for spheres and boxes with recycling (`narrow.c`), Box3D's contact solve with the soft step, the birth allowance and a 1 m/s cap (`contact.c`); `src/iworld.c` is step 2a's host world over them (serial solve), `check/ictwin.h` one scene on it or on Box3D, `test/test_iworld.c` the push experiment's reproductions and the range tests, `test/test_ihub.c` the hub tests (Box3D's bars pinned). `check/battery.c` runs the helpers on every leg (`lpf_bench --battery`), `check/icrows.h` makes contact rows, `test/icore/prove.c` holds CBMC's proofs; `tools/kernels.py` builds the SPIR-V and audits it (`--prove`: CBMC); `lab/gpu/icore/` runs the rows on GPUs against the twin |
| `src/fracture.h/.c` | the fracture job (`lpFracture_RunJob`, `_RunJobIn` with a worker's scratch: a snapshot in, classified cells, hulls and bonds out, world-free; `lpFractureStats`: what it did, counted and never hashed), a job's snapshot as bytes (`lpFractureJob_Write`; its checksum is `_InputDigest`, what the job was given) and the digest of what it made (`lpFractureJob_Digest`), the site draws and the masonry plan (in floats: they choose where to cut, the exact stages cut), cell bonds, classification. Every piece is exact (an object with a part that cannot be made exact is refused by `lpCreateObject`) and the patterns are xpattern's |
| `src/facet.h/.c` | flat-shaded render meshes per piece, interior colours |
| `src/tasks.h/.c` | thread pool with a blocking parallel-for (fracture jobs; `lpTaskPool_ParallelForWorkers` tells each call its worker, for per-worker scratch) |
| `src/world.h` | internal layout of `lpWorld` and the core's shared internals, used by tests too |
| `src/world.c` | materials table, world, objects, pieces, bodies, bonds, piece queries, stats, validation |
| `src/command.c` | commands: the tick-stamped queue (`lpWorld_Submit`), applied in (peer, seq) order as the step begins; who controls a vehicle or rig; templates for spawns |
| `src/hash.c` | the state hash: an element per body, piece, stress state, link, ...; categories as order-free sums, kept per slot and rehashed where marked; the descent API and `lpWorld_CheckHash` |
| `src/session.c` | what machines that play together must agree on, as "key value" lines (`lpWorld_DescribeSession`: the def by field, digests of materials, joints and templates, the self-test, the hash), and `lpSessionCompare`, which names the first key that differs |
| `src/units.c` | causal units: union-find over bodies joined by contacts (not through anchored pieces or rubble), links, vehicles, rigs, the ground under wheels and feet, shared detonators and pools; each element of the hash mapped to its unit (for the two-world lab) |
| `src/lab.c` | the two-world lab: injected desyncs (a velocity, a warm start), `lpLab_Diff` (the hash followed down to elements), repair by unit (motion, warm starts, sleep timers); `bench/twin.c` runs it (`lpf_bench --twin warm:200 --repair motion,warm,sleep@4 --cone path`) |
| `src/cut.c` | cuts (`lpWorld_AddCut`): the pieces an edge crosses in the order it reaches them, what stops it (too hard, too wide, short, spent, the job budget), each body's exact plane; the jobs are impact.c's (`lpXCutBy` in xpattern.c), a cut's halves never welded back across it; ropes it crosses part; reports |
| `src/impact.c` | impacts: choosing the pieces and integrating their fracture jobs, bond damage, detonators and fuses, blast forces, collision hits |
| `src/split.c` | splitting bodies into components (tiered by volume); structures are queued for the stress check |
| `src/solve.h/.c` | a structure's stress system and its math, world-free: beam kernel, K·x, block-Jacobi, conjugate gradient (whole, or on a region with the rest held) |
| `src/stress.c` | the stress check per structure (and per moving body that asks for it: inertia relief): scheduling and budgets, loads, building systems (kept per body while solving), the speed of propagation (region solves that grow `stressHopsPerTick` bonds a step), judging joints and slender pieces, strain, settling at load |
| `src/link.c` | links: physics joints between objects that break under load or blasts and follow their pieces; motors (servos toward a target, capped by health and supply, jammed by damage) |
| `src/wheel.c` | vehicles: wheels are links with no joint (a shape-cast suspension and an impulse solve for grip per chassis body), controls, wheels that come off |
| `src/rig.c` | rigs (walkers): limbs as chains of motorised hinges, the kinematic model from link frames and angles, IK, capability per limb, the rig's centre of mass and support margin, reaching and touching, a game's own walking (`lp_walkerNone`: foot targets and a pose), state |
| `src/gait.c` | the built-in walker (`lpWalkRig`, tuned by `lpRigDef.gait`): desired pose, free gait with a balance check, swings and foothold casts, holds, crawling when maimed, strikes |
| `src/supply.c` | supply channels: which pieces each channel's sources reach over carrier bonds and links (fuel to the engine, power to the wheels), recomputed when carriers change, its changes travelling `supplyHopsPerTick` carriers a step (the supply wave); pools (hydraulic fluid) and their leaks |
| `src/step.c` | pulls, wakes, freezing rubble, and the order of `lpWorld_Step` |
| `src/debris.c` | debris tiers: ghosts, scrap, light and full debris, loose grid, shove, budget ladder, filters |
| `src/blow.c` | the blower (`lpWorld_Blow`, `lp_commandBlow`): air in a cone that moves loose things by drag over friction, the light first; its strength `moveMass`, nearest first, wakes and bodies capped by count, shielded by a ray each |
| `scenes/` | procedural scenes (walls, house, town, tower, pile, lumber, ruins, yard, keep, track, mech, contraption, overpass: a demolition), the car kit (`lpAddCar`), a crane (`lpAddCrane`), the hexapod mech (`lpAddHexapod`), scripted bombardment and drivers (`lpSceneDrive`: laps, the mech's patrol, the crane; the scene's commands); `lpBuildScene` settles their structures. `script.c`: the replay scripts (commands as text: read, write, submit; the sandbox's tools live here), `dump.c`: a world's state as JSON |
| `app/net/` | lockstep co-op, outside the core: transports (`net.c`: TCP, in memory, and `lpFault`: a link delayed or stalled, for tests) and the protocol (`lockstep.c`: session handshake, the host's clock, one packet a tick, hash reports, a mismatch followed down over the wire); `bench/pair.c` runs it headless (`lpf_bench --host 7777` / `--join host:7777`, `--inject-desync`, `--net-delay ms,jitter`, `--net-stall tick,ms`, `--leave-at tick`) |
| `check/` | what the tests and the bench check with, a library of its own (`lpf_check`) that they link and the engine does not. `fcheck.h/.c`, fracture jobs checked: a job's snapshot read back (`lpFractureJob_Read`), the validators of "fractures exactly" (tiling, overlap, sibling faces, validity, merge containment, chips, the census of coordinates and close vertices) and the census of a scene's parts; tools see each job through `lpWorld_SetFractureHook` (world.h), which cannot change the simulation. `check/grower.h`: one block broken generation after generation (`lpGrowth_Run`, for `lpf_bench --growth` and `TestMergedPiecesBounded`). `check/wcensus.h/.c`: the weld census (`lpf_bench --check-welds`, below), and `lpWorld_ValidateBondGeometry` (every bond's pieces touch, one bond a pair) |
| `bench/main.c` | headless benchmark: `lpf_bench --scene town --workers 1,8 --json out.json` (`--check-hash`: the kept hash against a full one every tick; `--full-jobs N`: fracture under load from the step's Nth job on, 0 always, 48 never; `--finer s`, `--split-cap n`: finer fragments' setting and splits per step; `--frag-census path`: every fracture cell, summed up by `tools/frag-census.py`) |
| `bench/fractures.c` | the bench's fracture tools (check/fcheck.h does the work): `--check-fractures` validates every job of a run and counts what they did (exit 5 on an exactness violation, 6 when worker counts disagree; the jobs' hulls counted by path), `--record-fractures path` writes every job's snapshot and digest, `--replay-fractures path [--job k] [--repeat n]` runs recorded jobs alone (same or differs, stage times best of n, the slowest jobs) |
| `bench/iscene.c` | the integer core's scenes (`lpf_bench --iscene`: stack10, pile200, the seam, the rock pile, the joints, the car; their hashes at 1 worker, exit 2 when 8 differ), the determinism legs' iscene row; the GPU lab runs the joints |
| `bench/growth.c` | `lpf_bench --growth stone:6,3,3 [--hit radius,energy] [--lineages n] [--generations n] [--workers 1,8] [--check-fractures]` (check/grower.h's run): the cells' vertices, faces and edges and the job's time per generation (cells past `LP_MERGE_MAX_EDGES` counted, no fault); exit 5 when a physics hull has more edges than one holds (`LP_PHYS_MAX_HULL_EDGES`, on the hull) or a cell is left without a hull or with a reduced one, or (`--check-fractures`: every job validated) on a violation or a hull not from its cell's faces; 6 when worker counts make other jobs |
| `bench/debris.c` | debris at scale, measured (milestones 12 and 15 rerun it): `--debris-log path` (a line a tick: the step, Box3D's profile, bodies by tier, touching contacts by tier pair), `--predict path --hexapod x,z` (the bubble under demolition: the units rig 0's swept bounds reach at 4, 8, 12 ticks, crossings, re-step cost), `--rain N[,span]` (N rocks in flight over a ground instead of the scene); `lpPhys_GetProfile` and `lpPhys_VisitContacts` (phys.h) serve it, measurement only |
| `lpf_bench --check-welds` | `lpf_bench --scene keep --period 4 --check-welds`: the weld census of a run (check/wcensus.h, through `lpWorld_SetBondHook`, world.h; it counts and never decides): every pair `lpTryBond` tries, the shared faces by their exact planes, the welds by their true distance (Box3D's GJK: `src/phys_extra.h`), what decided the weld test and its cost, the step's welds across a gap by how the parent was bonded; exit 5 when a pair within the margin is refused, 6 when worker counts disagree |
| `test/` | `lpf_test` runs everything; `lpf_test stress` runs one suite (`poly`, `fracture`, `world`, `debris`, `stress`, `links`, `vehicles`, `systems`, `rigs`, `geom`, `cuts`), `lpf_test stress TestKeepBreach` one test. Each test has a kind (outcome, determinism: the contract; mechanism; the rules in docs/catalogue.md): `--contract`, `--kind k`, `--list`, `--check-catalogue docs/catalogue.md`. `test_pattern.h`: the cells of a pattern on a test's own polyhedron (the job a piece would give); `test_geomfuzz.h`: the exact-geometry tests' random inputs. `test/coop/*.py`: co-op scenarios in sandbox windows, driven by agents' tools (`python3 tools/coop.py test`) |
| `app/sandbox/` | sokol + imgui sandbox (GL 4.3 core on X11 on Linux, D3D11 on Windows, no macOS): tools (the sword and the axe among them), record and replay, co-op (`--host 7777` / `--join host:7777`, lockstep through app/net), driving and walking (`drive.cpp`: keys to recorded controls, chase camera, a mech's strikes and grabs), renderer (vertex pulling; wheels drawn from their state), PNG screenshots; the control port (`control.h`, `--control 0`): an agent drives a window over loopback, one request a line, JSON back (docs/architecture.md) |
| `tools/` | Python 3.10+, stdlib only, Linux and Windows (`lpftools.py`: presets, `.exe`, the MSVC environment from vswhere): `build.py` (configure, build, `--test`, `--shaders`), `shaders.py` (sokol-shdc; `--check` reports a stale header), `check.py` (fast, `--full` the gate before a commit, `--commit REV`, `--stats`; stage times in `build/metrics/`; `--fractures`: the fracture check alone, `--strict`, `--record`, `--all` 11a's exit check, a CI step), `bench.py` (the ladder, the rungs' one list; importable for remote results), `timed.py` (a timing run: the timing lock, pinned to the big cores; `bench.py` and `remote.py bench` take it too), `check-determinism.py` (headless), `perturb-script.py` (a script's shots moved a few cm, by seed: a run's neighbours; `s5-neighbours.py` runs S5's 108), `frag-census.py` (fragment sizes by material and pattern, from `lpf_bench --frag-census`), `catalogue-shots.py` (the catalogue's contact sheets), `ref-frames.py` (reference clips beside them), `size.py` (the core in tokens, `--all` every area), `coop.py` (agent-driven co-op, one sandbox window a player, under Xvfb without a display; `python3 tools/coop.py help`), `remote.py` (Windows test machines, cross-built at a commit: setup / build / test / bench / shot / run / fetch / info / quiet; its header says how) |
| `cmake/windows-clangcl-xwin.cmake` | the cross toolchain: Windows x64 binaries built here with clang-cl and lld-link against the MSVC CRT and SDK that xwin splats (`tools/remote.py setup`) |
| `lab/gpu/` | the GPU lab: research for milestone 11's arithmetic decision (float dialect or block-scaled integers), outside the engine, its build and its CI; read only for GPU work (`lab/gpu/README.md`; `lab.py` builds and runs it, locally or over ssh; the record in `docs/research/m11-gpu-lab.md`) |
| `bench/hashes.json`, `bench/timings/` | the ladder's baseline (`tools/bench.py`): hashes and counts, the same on every machine; timings per machine (`<machine>.json`: `spark-d683` the dev box, `laptop` the old i7-10870H, `potato-pc` the floor machine, docs/goals.md) |
| `scripts/` | replay scripts of commands for the sandbox and `lpf_bench --script` (`tick[:peer] tool origin dir`, `tick drive vehicle throttle brake steer handbrake`, `tick walk rig forward strafe turn crouch`, `tick reach rig limb active x y z`, `tick grab rig limb`, `tick impact origin dir radius energy [impulse]`, `tick cut start edge sweep energy hardness wedge`; the full list in `scenes/script.h`) |
| `docs/` | the docs, by question below ("Where to find what"); `docs/catalogue/` holds the catalogue's contact sheets |

## Where to find what

| you want | read |
|---|---|
| what the engine is for: the owner's aims, the floor machine, the games it serves, the feel | `docs/goals.md` |
| what must keep working (the contract) | `docs/catalogue.md`; `lpf_test --contract` |
| what must stay deterministic, and how CI checks it | `docs/determinism-rules.md` ("How it is checked") |
| how a subsystem works now, and a tunable's value | `docs/architecture.md`, by subsystem; the defaults are `lpDefaultWorldDef` (`src/world.c`) |
| what is next, what is open, what the owner must decide | `docs/roadmap.md` ("Order", "Open questions for the owner", the milestones) |
| why lockstep, why integers on the GPU, and the gates before Box3D goes | `docs/multiplayer-research.md` |
| a fracture constant or bound, and why fracture is exact | the header that defines it first (`src/geom.h`: the grid, `LP_GRID_RANGE`; `src/whull.h`: `LP_HULL_WELD`; `src/xmerge.h`: `LP_MERGE_MAX_EDGES`; `src/phys.h`: `LP_PHYS_MAX_HULL_EDGES`; `src/world.h`: `LP_WELD_MARGIN_GRID`), then `docs/research/m11a-exact-fracture.md` for the why |
| a material's properties and starting values | `docs/materials.md` |
| how fast it is, how timings are taken, what a change cost | `bench/timings/<machine>.json`; `docs/perf-log.md` |
| clips to aspire to | `docs/references.md` |
| Box3D's patches and known issues | `extern/box3d/PATCHES.md` |
| the history of a decision | `git log`; archived docs at tag `docs-archive-2026-11` |

## Commands (bash; run from the repo root)

Development happens on Linux (the Spark, `spark-d683`); Windows machines are test targets, reached by cross-built
binaries over ssh. On Windows the same Python tools work (`python tools/build.py` builds `msvc-release`, `.exe` paths).

```bash
python3 tools/check.py                          # the inner loop, ~25 s: gcc's tests, fourteen rungs fracture-checked, 28 hashes
python3 tools/check.py --full                   # the gate before a commit, ~45 s (--commit REV in a worktree, --potato, --stats)
python3 tools/build.py --test                   # build gcc-release, run all tests (presets: gcc-debug, clang-release, gcc-portable, gcc-assert)
python3 tools/build.py --preset gcc-asan --test # ASan + UBSan (UB fails the test), lpf asserts on; clang-asan too
python3 tools/shaders.py                        # after editing app/sandbox/shaders/scene.glsl (or build.py --shaders)
build/gcc-release/bin/lpf_test --contract                 # the outcome catalogue's tests (docs/catalogue.md)
build/gcc-release/bin/lpf_bench --scene mech --script scripts/mech_arms.txt --period 0 --ticks 900 --dump 600:build/s.json
python3 tools/bench.py --repeat 3               # perf ladder (locked, pinned) vs bench/; exit 3 if a hash changed
python3 tools/bench.py --accept-hashes --update  # an intended hash change, accepted and recorded in one run
python3 tools/check.py --fractures --record     # fracture checks on four rungs; recordings in build/fractures/ (--all: 11a's exit check)
python3 tools/timed.py -- build/gcc-release/bin/lpf_bench --replay-fractures build/fractures/barrage.lpfr --repeat 3   # timed alone
build/gcc-release/bin/lpf_bench --scene town --period 3 --ticks 300 --check-hash   # the kept hash against a full one
build/gcc-release/bin/lpf_bench --scene town --ticks 300 --host 7777   # then, in a second shell: --join 127.0.0.1:7777
python3 tools/coop.py launch --scene track --players 2   # co-op windows, held; then p1 key V tap, step 30, shot, stop
python3 tools/coop.py test                               # the co-op scenarios in test/coop
python3 tools/remote.py test potato-pc                    # lpf_test on the floor machine (Windows), cross-built at HEAD (-c REV)
python3 tools/remote.py bench potato-pc --workers 1,2,4 --repeat 3   # its ladder, compared here (--update: bench/timings/potato-pc.json)
python3 tools/remote.py shot potato-pc --scene town      # -> build/remote/potato-pc/<commit>/out/shot/
xvfb-run -a -s "-screen 0 1920x1080x24" build/gcc-release/bin/sandbox --scene lumber --script scripts/lumber_demo.txt --frames 120 --screenshot build/shots/x.png --hide-ui
```

Visual checks: run the sandbox with `--frames N --screenshot path --hide-ui` (optionally
`--camera x,y,z,yawDeg,pitchDeg`) and look at the PNG; on the Spark, under `xvfb-run` as above (Mesa's llvmpipe; the
Spark has no desktop). The Linux presets build the sandbox when the X11/GL -dev packages are there (on the Spark);
without them CMake warns, naming what is missing, and skips it (after installing them run `cmake --preset <name>`
again). Multiplayer checks: `python3 tools/coop.py launch`, then drive each player's window by its requests
(`coop.py help` says how the sandbox plays), step the shared clock, and read `coop.py shot` and `coop.py all state`;
several agents can each play one player with `coop.py turn pK N`.

## Rules of the house

- Determinism (docs/determinism-rules.md; bit-identical across worker counts, compilers, OSes, x64 and ARM64): no FMA
  or fast-math, no C-library transcendentals in simulation or scene code (`lpCbrt`, `lpAtan2`, `lpComputeCosSin`),
  PCG32 seeded from state, index-order iteration, total-order sorts, what the physics engine reports acted on in our
  own order, no side effects inside one call's arguments or one initializer, `lpFloatToInt` for unbounded
  conversions, pure parallel jobs, nothing reads the camera or the clock. A refactor that is meant to be
  behaviour-preserving must keep the `lpf_bench` hashes identical, the stress solver's too (`tools/check.py` checks
  them). The `determinism` CI (GitHub Actions, on every push to `sandbox`, `master` and `m*-wip`; its legs in
  docs/determinism-rules.md, "How it is checked") checks every OS, CPU and compiler; read a run with `gh run list` /
  `gh run view`.
- Performance: every per-step cap is a count, never a time budget. Log before and after numbers in docs/perf-log.md.
- Stress solver changes: the oracle tests (`lpf_test stress TestKeepLocalHit`, `TestDriftSmallStructures`,
  `TestKeepHoleOracle`) check every judgement on a reduced system against an exact solve.
- Gotchas: the agent harness turns `\n` inside Bash heredocs and inline python strings into real newlines, so write C
  string escapes with the Edit or Write tools. Windows: the tools set up MSVC themselves, but a hand-run
  msvc-asan binary needs the MSVC runtime on PATH (a developer prompt); a sandbox started over ssh has no desktop and
  crashes, so start it through a one-shot scheduled task in the logged-on session (`remote.py shot`). potato-pc signs
  itself in with a 1920x1080 virtual display on the 780 Ti, so this needs nobody there. It is for lowpoly-fracture
  testing only: change what serves the tests (display, resolution, power, a reboot), nothing that needs someone at the
  machine to undo. `C:\Users\Matthew\agent\desk.ps1` (status, run, shot of the desktop) is there too.
- Cut freely: research reports, null results, ideas set aside, and docs or code that is content (not consolidation)
  go to the sibling `../lowpoly-fracture-graveyard` (its README says where), not here. The repo says what the engine
  does and will do, not what it won't.
- Never commit `.env` (API keys), `refs/` (third-party reference art), `build/` or `tools/bin/`.
- The engine is MIT. The games live in their own repositories under their own, more restrictive licences: never put
  game code, game assets, game-specific policy or game pitches here (docs name the games only neutrally, e.g. "a
  rigging-race game"). The kits in `scenes/` are example content. The game designs are in the private sibling repo
  `lowpoly-games` (at `../lowpoly-games` when checked out, `docs/games.md`): read it for context, never copy from it.
