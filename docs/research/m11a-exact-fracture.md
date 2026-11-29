# Milestone 11a: exact fracture geometry

Closed 2026-11-28 and reviewed the same day. Fracture's float geometry was replaced by exact integer geometry, with no
plane shift and no tolerance left in fracture. This is what a later milestone needs of it: what was built and why,
the bounds and rules that bind, what stays in floats, the known issues, and what was left. The step-by-step record (C0
to C8e and the review, with every measurement, design and the lead's answers) is behind the tag:
`git show docs-archive-2026-11:docs/research/m11a-exact-fracture.md` (the sections that code comments cite by name,
such as "C2", "C5c", "C6a" and "C8: the plan", are there). How the engine works now is
[architecture.md](../architecture.md) ("Geometry", "Pieces and bodies"); the owner's open questions are the roadmap's.

## What was built

- **The grid.** Every piece carries its exact form on a grid of 2^-16 m in its body's frame: faces on canonical
  integer planes (`lpIPlane`, `geom.h`: n.x <= d, gcd 1, so equal planes are equal field by field), each vertex the
  meeting point of three of them (`lpXPoly`, `xpoly.h`), classified in 128-bit integers (`lpI128`, `int128.h`; the
  portable 32-bit-limb path is what every native one is tested against, `LPF_INT128_PORTABLE`).
- **Every piece is exact.** Authored parts are made exact when their object is made (`lpXPoly_FromPart`: a box from
  six snapped planes, a points part through the exact hull); `lpCreateObject` refuses an object with a part that
  cannot be (past ±128 m in its own frame, flat, thinner than 0.1 mm), naming the part and the limit. A template's
  shapes are made once and a spawn copies them.
- **Every cut is an exact clip** (`lpXPoly_Clip`), in every pattern: the exact Voronoi stage for impact and grain
  (`lpXVoronoi_Run`), masonry on the float plan with exact joints, radial about the piece's snapped axis, snaps and
  chips with snapped normals; the keeper merge on exact hulls (`lpXMerge_Cells`). The float patterns, the float clip
  and its plane shift were deleted (C8b).
- **A physics hull is the piece's own faces** with the vertices of one corner welded (`lpShape_CreateHull`,
  `whull.h`); a hull of fewer of its vertices through the exact hull is the counted fallback, never taken on the
  runs. Box3D sums a hull's mass in double, so no needle's hull is refused (`extern/box3d/PATCHES.md`).
- **Bonds, welds and anchors on integers.** A job's cells share a face where they hold one exact plane and its
  negation (`lpShape_ContactExact`); two pieces weld when neither one's faces, pushed out by the margin, separate the
  two (`lpShape_NearlyOverlapExact`: grown planes both ways, decided first on exact vertices, then by the clip); a
  kept cell stays anchored when it has a face on its piece's anchor plane (`lpPiece.anchorPlane`). A pair of pieces
  holds one bond: the facets a merged piece has against one neighbour are joined into one patch (`lpFacetsContact`).
- **Quickhull and GJK left the engine's own code**: they are in `src/phys_extra.h`, which only tests and the bench may
  include (the build refuses another include). Box3D still uses its own inside the step.
- **On the way:** masonry in band zones; fracture under load; site draws that give up; the merge's bound; the checks
  (`check/`), the weld census and the recorder of fracture jobs.

## The bounds of the grid

Proved in `geom.h`'s header and checked by `TestPredicateBudget` against a 256-bit reference:
- normals |n_i| <= A = 2^24 - 1 and grid points within P = 2^23 units (128 m): the classification stays under 2^124.6,
  two bits spare in a signed int128;
- vertices are compared by incidence, never by cross-multiplying (173 bits); a vertex is the same from its three
  planes in any order; the bisector seen from either site is the exact negation;
- an int64 orientation is exact only for points within about 2^20.3 units (20 m) of each other on every axis, and a
  plane through three grid points more than about 4.4 cm apart can exceed A, so bridge and authored faces go through
  the snapped constructor;
- two Voronoi sites get a bisector only when under 2^23 units apart on every axis: in a piece longer than 128 m the
  later site of a pair without one is dropped before any cell is made (`lpXDropUnbisected`), and a partition with a
  cut missing on one side is not used (the piece stays whole);
- a masonry plan's indices stay under `LP_MASONRY_INDEX_MAX` (2^20) and a course's row under `LP_MASONRY_ROW_MAX`
  (4,096 bricks), else the plan answers "the impact pattern instead"; a joint whose nearest point is off the grid's
  cube is put through another point of the joint (`lpXJointPoint`).

## The numbers that stay

None is a tolerance on a geometric predicate of fracture: each is a rule or a choice on exact data or on canonical
floats (each the float nearest an exact point), the same on every machine.

| what | value | where |
|---|---|---|
| a cell thinner than this gets no hull and is dust, counted | 0.1 mm | `LP_HULL_MIN_WIDTH`, `poly.h` |
| a joint or cut this close to the surface does not cut | 2 grid units (30 um) | `LP_XPATTERN_THIN`, `xpattern.c` |
| a loop of site draws gives up | 64 draws without a site | `LP_SITE_FIRST_DRAWS`, `fracture.h` |
| a merged piece's edges | 128 (what a hull holds) | `LP_MERGE_MAX_EDGES`, `xmerge.h` |
| a physics hull's edges | 128 | `LP_PHYS_MAX_HULL_EDGES`, `phys.h` |
| the grain's axis | components up to 16, Q = 64 (within 2.5 degrees) | `LP_GRAIN_AXIS_MAX`, `LP_GRAIN_Q`, `geom.h` |
| a snapped normal | 23 bits | `LP_XPOLY_SNAP_BITS`, `xpoly.h` |
| a points part's near-coplanar hull faces merge | within 4 grid units | `LP_XPART_FLAT`, `xhull.h` |
| the side test's double filter | 2^-47 of the terms' sum, then exact | `LP_SIDE_SLACK`, `geom.h` |
| a bond's least area | 1 cm^2 | `LP_BOND_MIN_AREA`, `poly.h` |
| the bounds filter of a job's exact face test | 1 grid unit | `LP_BOND_BOUNDS`, `poly.h` |
| the weld margin; the validator's | 1,967; 2,294 grid units (3; 3.5 cm) | `LP_WELD_MARGIN_GRID`, `_CHECK_GRID` |
| the bounds filter before the weld test | the margin and 2 grid units | `LP_WELD_FILTER`, `world.h` |
| **the face test between former neighbours** | **2.6 degrees; 2 mm where faces overlap** | `lpShapeContact`, `poly.c` |
| the physics hull's corner weld | 0.1 mm along an edge, within 10 um of each face's plane | `LP_HULL_WELD`, `whull.h` |
| the render mesh's weld | 0.1 mm | `LP_FACET_WELD`, `facet.h` |

The face test is the one tolerance left, in bonding and not in fracture. It stays because a keeper merge bridges faces
over a neighbour's own: every tilted face bond on the ladder has a merge's bridge on one side, and none is left with
the merge off. With the review's B1 it measures the 2 mm at the centre of the faces' overlap (it measured at the
frame's origin before, which took faces centimetres apart near the origin and refused touching ones far from it).

## What stays in floats, and why

- **The draws and the plan** (Voronoi sites, wedge angles, ring radii, tilts, chip planes, the masonry plan and its
  noise): choices, not geometry. Any deterministic choice will do, and each is rounded to the grid before it cuts.
- **The fates of cells** (keeper, ejecta, dust; the merge's volume allowance): read from the canonical floats.
- **Mass and inertia** are Box3D's from the hulls, within 2.2e-5 of the exact cells' on the runs. Milestone 12's core
  weighs the cells.
- **The float face test** above, and render meshes.

## Rules that remove volume

Volume is never lost silently: only named rules remove it, each counted (`lpFractureStats`, printed by
`lpf_bench --check-fractures`). They are the dust rule (a cell under 0.1 mm wide), chips smaller than a particle,
sliver absorption (tiny cells outside the damage radius have their sites dropped and the cells made again, so the
tiling stays exact), and the fates of cells by volume. A cell of 0.1 mm or more without a hull would be dust by no
rule, and is counted apart as a failure (0 on every run).

## Fracture under load

`lpWorldDef.fullFractureJobsPerStep` (N, 16; part of the session): a step's first N jobs break their pieces in full,
shared between the step's impacts by distance rank. Past them two rules leave a piece whole where a blast would throw
nothing out of it: the pattern runs and the job stops when no cell's centroid is inside the break radius, and a piece
wholly beyond the break radius gets no job. Only the impact and grain patterns; a snap, a pane and masonry always cut
in full. A piece left whole is marked (`lpPieceInfo.weakened`, a hashed byte its fragments inherit; nothing in the
engine reads it). What a blast throws out is the same under load as in full, to the bit (catalogue F21). The rung is
fixed job by job from counts before any job of an impact runs, so every machine takes the same one. At N = 0 every
contract test passes; the measurements of N = 0, 4, 8 and 16 are in the archived record's "C5d".

## Masonry in band zones

The plan comes from the impact alone (its point on the wall's course grid, its radius, a seed from its fields), so
every piece one impact breaks follows one plan and neighbours agree at their shared faces. Bricks inside a noisy inner
oval about the break radius come loose (shatter within half of it); bands in an outer oval crack at head joints into
bonded pieces of three to six bricks, the zone's edge ragged; beyond it nothing is cut but what convex pieces need,
and no seam runs from the zone along the wall. A plan over 128 cells leaves whole courses (`LP_SITE_REFRACTURE`) for
the same impact to break in the deferred queue, so nothing is dropped. The catalogue's outcome:
F19, a blast's effects stay local.

## The exit check, and what proves exactness

`python3 tools/check.py --fractures --all --strict`: `lpf_bench --check-fractures` on the twelve rungs and S5's script
at 1 and 8 workers, and `lpf_bench --growth --check-fractures` (blocks of stone, plaster, brick, wood, concrete and
glass broken ten generations deep, at two hits). It fails on a violation (the cells of a job tile their piece,
overlap nowhere, share exact planes with their siblings, are valid and convex; a merged piece holds its cells; chips
tile their cell), on a check that ran out of room, on a cell without a hull or with one not from its own faces, and on
worker counts that make other jobs. At the review's close: 9,741 jobs and 43,955 cells on the rungs, 118,033 jobs and
906,628 cells under `--growth`, 0 violations, tiling within 1.7e-15. Four rungs run it in the `determinism` CI.

A job's digest (`lpFractureJob_Digest`) covers everything the simulation reads of its output (rounded geometry,
integer planes and triples, hull points, planes and face loops), and `lpFractureJob_InputDigest` everything its
snapshot holds; the world asks both around a fracture hook, so a hook cannot change the simulation. Recorded jobs
(`lpf_bench --record-fractures`, `--replay-fractures`) replayed to their digests with gcc, clang, the portable
integers and on potato-pc (x64, clang-cl).

## The merge's bound, and growth

The keeper merge refuses a piece of more than 128 edges (V + F - 2). Without it, a block broken again and again grew
pieces generation by generation until a hull failed and stone turned to dust by no rule. With it the largest exact
form levels off at the bound by the third or fourth generation and stays there; a cell cut plainly from a piece at the
bound can pass it by the cut's faces (132 edges seen) and its next merge is refused. That is no fault: the bound is on
what the merge makes, and what must hold is the hull's limit, which `--growth` and F22 check on the hulls (the largest
welded hull seen: 114 edges). Only stone and plaster come near; the other materials' cells stay under 76 edges.

## Known issues and limits

- **The keeper merge's overlap at birth:** a merged keeper is the hull of its cells and may cover any part of an
  ejected neighbour but its centroid, so 6% of the contact points between one job's cells at birth are deeper than 5
  mm, up to a metre (cells that tile never overlap: none deeper than 3 um with the merge off). It feeds the squeezed
  block (roadmap, research queue). An owner question.
- **The ghost edge:** what slides on its hull across a seam between two static hulls that share a face catches on it
  in a large share of slides (catalogue S15). Milestone 12's contacts.
- **Box3D's GJK** has no convergence test (one order of two shapes can overestimate the distance: 8 of 1.8 million
  calls on the ladder, all in CCD); a known issue in `extern/box3d/PATCHES.md`. The engine has not called GJK since C8.
- **A bent bond:** a pair's joined facets are one patch with their areas summed and the largest facet's normal; the
  area vectors sum to 93% of the areas over 5,500 such bonds, under 70% for 3% of them. A question for milestone 12's
  stress model.
- **Structures are weaker since one bond per pair** (the review's B2: copied bonds had made some joints up to five
  times as strong): the tower rung breaks into more and its step costs more for it (perf-log).
- The crawl with one leg left on a side (catalogue R9), wreckage that tears wheels off (V10) and a heap's block that
  rocks on (S12) are in the catalogue's rows and the roadmap's research queue.

## Float shapes the tests still make (for a later pass)

No piece of a world lacks its exact form, but three places in the core still answer for a shape without one, because
tests make float shapes with `lpShape_Create`: the shape digest's branch on `planes != NULL` (`poly.c`),
`lpShape_ToXPoly`'s false answer (`xpoly.c`), and the hull asserts skipped for a shape without planes (`whull.c`).
The tests' boxes could be exact ones (`lpXPoly_MakeBox`); the prisms and quickhull's polyhedra need an exact maker of
a point set, or go with the branches. Then `lpShape_Create` and the three branches can leave the core.

## Considered and not taken

- **A rule refusing a cut whose cell would pass 128 exact edges:** the limit that matters is the hull's, and the rule
  would make pieces that will not break.
- **A face bond only on exact plane identity,** the welds taking the tilted pairs: waits on the merge's overlap.
- **A bond per facet normal, or a bond's area as a vector:** milestone 12.
- **A convergence test in Box3D's GJK:** both candidates move nearly every hash and trade a centimetre against the
  120 m slab for something worse.
- **Mass from the exact cells now:** milestone 12.
- **Retuning to make the review's fixes pass:** no limit and no tolerance moved; the contract held as written.
- **A stall judged over a window** for the mech with two legs off one side: it sets the mech on its belly every time,
  but its crawl nets about nothing; the crawl is the work (roadmap).
- **Coarser fracture under load** (a loop of draws giving up after 32 refused in a row): halves job time for 10 to
  57% fewer cells. Proposed to the owner, not built.

## The steps

Each landed as its own commit, whose message carries its measurements (`git log` on the commits named, or the
archived record).

- C0: the recorder, the validators, the stats, the before-numbers. C1 to C4: 128-bit integers and planes, the exact
  polyhedron and clip, the exact hull, authored parts and the weld test, Box3D hulls from known faces. C2b: pure-win
  speed-ups (0d36d47). No hash changes.
- The masonry fix, band zones (1fbd7ba): walls, town, barrage, yard and track change.
- C5a to C5d: the grain's axis, exact shapes, the exact job (3a91bfb), draws that give up, fracture under load
  (70ffa3b): every rung changes. Then the speed pass (no change) and the merge's bound (9e3f0b0: lumber, keep,
  barrage).
- C6a and C6b: the hull from the piece's own faces (98c20f4) and Box3D's mass sums in double (e146965): every rung.
- C7a and C7b: the exact weld test (ff00a8c), then welds by it (8dc0465): eight rungs.
- C8a to C8e: every piece exact and the float path gone (3868715), the anchor by its exact plane (1512b56: all 24 in
  state only), the face test measured, the exit check (18acd6f).
- The review: R1 radial slivers, R2 the check's holes, R3 the range's edges, R4 the weld filter (no hash changes);
  B1 the face test at the overlap (90d0080: seven rungs), B2 one bond per pair (e79ea03: ten rungs); the
  simplifications, to 6058e3a (none).
