# Milestone 11b: cutting and chopping

Started 2026-11-30 on sandbox 887eead, where the code below is cited. The scope is the roadmap's ("11b. Cutting and
chopping"): a blade that slices cleanly until something is too hard for its edge, an axe that bites a notch until the
tree goes over. Built the same day in the five steps of section 9; where the build changed the plan, the section says
so ("Changed from the plan").

## The plan

A cut is a fracture job whose pattern is one or two given planes: cut exactly, world-free, in parallel, snapshotted,
digested, checked and integrated by the code that exists. What is new is the choice of pieces and planes (floats, like
the site draws: a choice, rounded to the grid before it cuts) and the energy spent along the edge.

### 1. The API

```c
typedef struct lpCutDef
{
	lpPos start;	// the edge's first end, world
	lpVec3 edge;	// to its other end, m
	lpVec3 sweep;	// the edge's travel in the stroke, m: the cut is start + u edge + t sweep, u and t in [0, 1]
	float energy;	// J the edge can spend
	float hardness; // it cuts what is strictly softer (lpMaterialDef.hardness)
	float wedge;	// 0: a slice; > 0: a chop, a notch of this opening (rad), as deep as the energy buys
} lpCutDef;
void lpWorld_AddCut( lpWorld* world, const lpCutDef* cut ); // queued in call order for the next step, like impacts

typedef enum lpCutStop { lp_cutThrough, lp_cutHard, lp_cutSpent, lp_cutWide, lp_cutShort, lp_cutBudget } lpCutStop;
typedef struct lpCutReport
{
	int pieces;			 // pieces cut (their jobs launched)
	float depth;		 // m the edge went (a chop: its bite)
	float energyLeft;	 // J
	uint8_t stop;		 // lpCutStop
	int piece;			 // embedded in (-1: through), and its generation
	uint32_t generation;
	lpPos point;		 // the edge's middle where it stopped (a chop: the apex)
} lpCutReport;
const lpCutReport* lpWorld_GetCutReports( const lpWorld* world, int* count ); // the last step's, in order applied
```

A swing is one command, `lp_commandCut` (`lpCommandCut { lpCutDef def; }`, before `lp_commandKindCount`,
include/lpf/lpf.h:768), applied as `lp_commandImpact` is (src/command.c:157-171); `lpCommand.result` is its report's
index. A parallelogram: the simplest bounded patch, from two vectors a game has (an arc goes by its chord). The
engine holds no blade: to make it stick, a game welds it to `piece` at `point`. `lpMaterialDef` (lpf.h:61-102) gains
`hardness` and `cutResistance` (J/m^2), digested by the session (src/session.c:87).

### 2. The geometry

**The plane.** A slice's plane is spanned by edge and sweep, made once per body crossed, in its frame (pieces keep
their object frame for life: src/world.c:6-10), by constructor c (`lpIPlane_MakeSnapped`, src/geom.h:148) at k = 23
(src/xpoly.h:145) through the grid point nearest the patch's centre: within 8.4e-8 rad and 8 um of the float plane.
A body's pieces share one exact plane, so neighbouring halves' cut faces are coplanar. A point off the grid refuses
that body (its pieces are not reached; nothing counts it).

**Which pieces, in what order.** The candidates are the pieces in the patch's box (`lpQueryPieces`,
src/world.c:1253: pieces with a physics shape, so no ghosts or scrap), rubble woken. Each piece's float section by the
plane (`lpShape_Section`: where the plane crosses its edges, in no order) is taken into patch coordinates (u, t) and
made a convex polygon by `lpHull2` (poly.c's 2D hull, shared with rig.c). A piece is crossed if the patch touches its
section, and the crossed are taken as the edge reaches them: by least t, then piece index; at most 1024 of them, the
nearest first (a count). (Built: the cap after the plane test, not on the box's lowest indices, after review.)

**Through or not at all.** A slice cuts a piece along the whole plane or not at all: a cut ending inside a convex piece
leaves it non-convex. It is cut when its section lies within the patch: u in [0, 1] (no wider than the edge) and t
within the stroke. So no sword halves a 3 m plank in one stroke, whatever its energy: it sticks.

**The cut.** The job clips the exact form by the plane and its negation (the two clips of `lpXSnap`,
src/xpattern.c:218-250, made one helper both use): two halves, both kept (`LP_SITE_KEEP`, which the crumb rule at
src/fracture.c:965-974 leaves alone), unbonded (a slice skips `lpFindCellBonds`, src/fracture.c:1026). Cut faces take
the interior material, hence its colour. A half too small for a hull is dust by the existing rule
(src/impact.c:224-227); a half past `LP_POLY_MAX_FACES` (64) or `LP_PHYS_MAX_HULL_EDGES` (128) is a clip out of room
or a hull failure, already counted: the piece stays whole and the edge goes on. A slice adds one face per half.

**The chop.** The axe's notch is a V: the floor, spanned by edge and sweep (the axe's path), and the roof, through the
apex line (the edge moved `depth` along the sweep's part square to it) at `wedge` from the floor, on the side of
edge x sweep (a game turns the V by the edge's sign; the tilt from `lpComputeCosSin`). Each crossed piece is clipped
three ways: below the floor (A), above it beyond the roof (B), and the chip between. Two pieces and a chip, not the
roadmap's three and a chip: below the floor needs no split, and one fewer piece is one fewer bond to judge. A and B keep
the bond the job finds where the floor holds both, behind the apex: the hinge, which the stress check judges. The chip
is ejected (`LP_SITE_LOOSE`), debris by its volume, kicked away from the job's impact point (src/impact.c:306-308),
which for a chop is the apex: out of the notch. (Changed from the plan when built: a chop's chip is kicked
whatever its tier, at 2 m/s, the top of a ghost chip's kick: a light chip left lying in the notch took the next blow's
energy.)

**A blow near a notch deepens it.** A chop takes as its floor the exact plane of a face of any piece of the body in the
patch's box (before the reach test) within 2 cm of the floor at its middle and 3 degrees of its normal; its apex is
dropped onto that floor, so the hinge is where the energy paid to. The next blow then clips only B: the roof moves in, the hinge
shrinks, and no slab is left between two nearly equal floors.

**Bounds.** Halves tile the piece exactly (`check/fcheck.h` holds as for any job); the patch's sides are clamped to
`maxRayRange`, one step's cone.

### 3. Resistance

A piece costs its opened area times its material's `cutResistance`. An edge cuts only what is strictly softer than its
`hardness` (a Mohs-like 0 to 10); unbreakable materials stop every edge. (Changed after review: a cut is not a
generation, its cells keep the piece's depth, so cut wood still breaks; and a piece below its material's `ghostVolume`,
split.c's floor for loose debris, is passed through, neither cut nor a stop: depth no longer bounds slicing one piece.)

**A slice** walks its crossed pieces in order, spending: the first harder than the edge, wider, past the stroke's end,
or dearer than what is left stops it (`lp_cutHard`, `_Wide`, `_Short`, `_Spent`) at that piece's least t; only pieces
whose section ends before the stop are cut, so flesh beside a bone the edge has not passed stays whole. (Changed after review: the stop that needs no energy is found first, and only pieces ending before it are
paid for; walking and refunding after let a long piece beside the stop spend the energy the next one needed.) (Changed from
the plan: what ends within 1 cm of the stop along the sweep is cut too, `LP_CUT_SLACK`, as a log resting on the ground
sinks into it by the contact's slop and its stroke stops in the ground, K1; and a stop by the step's fracture jobs,
`lp_cutBudget`, keeps what it cut: the budget is no blade.)

**A chop** pays for depth, not for its slanted face: its cost is the area of wood still whole at the floor (the
crossed pieces' section by the floor lifted 1 mm into the notch, where an earlier blow left it open) between the edge's
entry and the apex. The apex is found by 16 bisections on that area, capped by the first harder piece's entry and by
the sweep (the axe's bite). The roof comes free with the chip. Each blow so drives the notch about energy /
(resistance x chord) deeper and never pays twice; charging each new roof's whole area instead would never deepen a
notch, since the energy fixes the roof's area.

Values anchored on two strokes: a sword (150 J, hardness 5.5) halves a 15 cm wooden post (0.018 m^2 at 8 kJ/m^2:
141 J) but sticks in a 30 cm log; an axe (300 J, hardness 5) bites about 7 cm into a 50 cm trunk, so a tree falls in
about half a dozen blows.

| material | hardness | J/m^2 | why |
|---|---|---|---|
| foliage | 0.5 | 300 | any stroke |
| plaster | 2 | 5,000 | soft, crumbly |
| rubber | 2.5 | 25,000 | soft but tough: a tyre resists |
| wood | 3 | 8,000 | the anchor above |
| sheet metal | 4 | 30,000 | thin mild steel: a steel edge cuts it, dearly |
| glass | 5.5 | 20,000 | as hard as steel: a steel edge stops |
| brick, concrete | 6 | 60,000; 120,000 | a steel edge stops; a harder one cuts dearly |
| stone | 6.5 | 150,000 | |
| armor | 7 | 300,000 | hardened plate stops a sword |
| metal, ground | 10 | 1e9 | unbreakable: no edge cuts them |

No built-in flesh or bone: games define their materials (`lpWorldDef.materials`), as the tests do.

### 4. What a cut breaks

- **Bonds.** Integration retires the piece's bonds and tries its halves against its old neighbours (src/impact.c:160,
  :382). The weld test would rejoin what the cut parted: pieces meeting only along an edge on the cut plane are within
  the 3 cm weld margin (src/world.h:379, src/world.c:699). So a half is not tried against a neighbour with no vertex
  strictly on the half's own side of a plane the job opened (one that cut its piece in two), exactly (`lpShape_Side`,
  on vertices). The neighbour lying in the closed opposite half-space is what counts: the halves of a crossed
  neighbour lie on the plane, never strictly beyond it, and an upper half of one brick must not weld to the lower half
  of the next. Only the planes the job opened count: a deepening chop reuses the floor and opens only the roof, and
  against the roof the stump (which reaches past the apex) is tried again, so the hinge bond is found again; measured
  against the floor, the hinge would go at the second blow. The same rule keeps a stump from welding to the trunk part
  above a notch cut near their seam. Bonds between the job's own cells (the hinge) are the job's.
- **Bodies split** later in the step (src/step.c:259, marked at src/impact.c:394): what lost its anchor falls, what
  stays a structure gets the stress check (src/split.c:113), which fells a notched tree. A body sliced in flight splits
  with the rigid motion at each half's centre (src/impact.c:149-154, F18's rule); nothing pushes them apart.
- **Links** follow their pieces (src/link.c:387-440): a hinge stays with the half holding its anchor. **A rope parts**
  where the patch crosses it before the stop (`lpBreakLink`, as a shot does, src/impact.c:743-758), for no energy.
- **A rig's limb** is lost as a shot one is: a tibia cut through leaves a peg (src/rig.c:167-185, R10); a femur cut
  through drops the knee's chain, and the stump is held up (src/rig.c:633-635). No rig code changes.
- **Supply and pools**: halves inherit carriers, sources and pools (src/impact.c:267-275); unbonded, a carrier cut
  through breaks its channel and a pool leaks as its reach drops (src/supply.c:8-13).
- **Detonators**: an armed piece a cut opens goes off (`lpDetonate`, src/impact.c:402).

### 5. Where it runs

A new `src/cut.c` (planned at about 280 lines; built, about 530) chooses, spends and makes the planes, then calls
impact.c's machinery, exposed in world.h: `lpPrepareFractureJob` (src/impact.c:47), the run and integration loop
(`lpRunFractureJobs`, :690-708 made one function), `lpNextJob` and `lpDetonate`; `lpIntegrateFractureJob` stays static. `lpFractureInput` gains `lpIPlane cuts[2]; int cutCount;` (body frame), routed in
`lpXFracture` before the snap (src/xpattern.c:764); the job's impact has zero energy, so it damages no bond. A cut is
always in full. The snapshot (version 6 to 7, src/fracture.h:264) writes the planes, so recording, replay,
`--check-fractures` and the digest cover cut jobs with no new checker.

**The step.** Cuts run after the commands and lost wheels (src/step.c:229), before deferred work (:232) and impacts
(:241): a swing never waits behind a barrage. Each cut chooses serially, in call order; its jobs run in parallel and
integrate in crossing order. **Caps are counts:** cut jobs count toward `maxFractureJobsPerStep` (48) and the step's
full jobs (16); a cut whose next piece finds the budget spent stops there (`lp_cutBudget`), never deferred.

**The hash.** What cuts make is hashed as any piece, bond or body; the only new state is the queue of cuts added
between steps, hashed beside `nextImpacts` (src/hash.c:66-75). Reports are output. The 24 ladder hashes stay until a
rung cuts.

### 6. The sandbox tool and the scripts

**Sword**: press and drag; the edge runs along the press's aim from 0.5 to 4 m from the eye, the sweep is the drag's
far point less the press's, so the plane holds the eye and the line drawn on screen; 150 J, hardness 5.5. **Axe**: a
click; where the aim first hits within 3 m, a 15 cm edge level and square to the aim, swept 25 cm along it, the V
opening upward; 300 J, hardness 5, wedge 0.6 rad. Script lines (scenes/script.h), the tools written back as `cut`
lines as impact tools are as `ray` lines:

```
tick cut sx sy sz ex ey ez wx wy wz energy hardness wedge   exact
```

(Changed from the plan: no `sword` or `axe` lines; the tools are recorded and sent as `cut` lines, made by
`lpScriptSwordCommand` and `lpScriptAxeCommand` in the sandbox, the axe's from the point the aim hit. The blow is level along the aim's heading, its floor 1 cm below
the point, swept up to 60 cm: along a downward aim the floor held the ray, so the next blow's ray grazed the floor's
face and struck where the first had, and a 25 cm sweep from the surface capped the notch; level, every blow at one
point takes the same floor and bites as deep as its energy buys, and the lumber tree falls.)

### 7. The tests and catalogue rows

A catalogue section "Cuts", K1 to K6, outcome tests, each first shown failing on a planted fault:

| id | outcome | test | gauge |
|---|---|---|---|
| K1 | A log sliced through falls in two halves whose cut faces match; a stroke without the energy sticks in it | `TestSliceLog` | 2 pieces on 2 bodies, cut faces on one exact plane and its negation with the same vertices, volumes summing to the log's (1e-5); at half the energy 1 piece, spent, embedded in the log |
| K2 | A sword stopped by a bone: the flesh it passed is cut and the arm hangs by the bone; a harder edge takes it off | `TestSliceStopsAtBone` | an arm hinged at a shoulder, flesh over bone over flesh (the test's materials): only the upper flesh cut, embedded in the bone within 1 cm of its top, the forearm on the arm's body; a harder edge: the forearm its own body, 0.5 m lower within 1 s |
| K3 | A cut rope parts; a stroke stopped short of it does not | `TestSliceRope` | L1's sign on two ropes: a stroke through one breaks it and the sign swings on the other; the same stroke stopped by a plate first leaves both |
| K4 | A tree falls after a set number of axe blows, toward the notch | `TestTreeFelled` | a blow every 0.5 s at one aim: standing (top within 5 cm) after 2 blows; fallen by 12 (the count printed, not asserted), its top over 2 m toward the notch's side and 2 m lower within 8 s of the felling blow; every blow after the first takes the same floor; twice the energy fells it in fewer blows |
| K5 | A body sliced in flight goes on as two | `TestSliceInFlight` | a spinning crate through a stroke: two bodies, masses summing to its (1e-4), each within 0.5 m/s of its rigid motion at its centre; the same hash at 1 and 4 workers |
| K6 | A structure cut through drops what it no longer holds | `TestSliceLintel` | a stone lintel on mortared posts, cut at mid-span by a hard edge: both halves fall within 3 s; uncut, it stands 3 s |

D14, `TestCutDeterminism`: scripted slices and chops in the lumber scene, every tick's hash at 1, 4 and 8 workers and
on replay. Mechanism: `TestCutJob` (cells tile the piece exactly, cut faces on a plane and its negation, no bond
between halves, the hinge a chop's only bond, the snapshot read back digests the same); `TestCutStops` (each stop, the
order's ties, energy left, the budget); `TestCutNoWeldAcross` (two adjacent bricks crossed by one slice: no bond
between an upper and a lower half; a second blow on a notch: the A-B' hinge still bonded). Sheets for K1 and K4.
One rung, `cuts` (lumber with `scripts/lumber_cuts.txt`: logs sliced, a tree felled, a rope cut), fracture-checked
by `tools/check.py` and its hash compared on every CI leg: the proof that cuts are the same on every OS and
compiler. No new scene.

### 8. What it asks of milestone 12

- **Bodies split mid-swing**: up to 48 new bodies a step, born between steps with the parent's motion at their centres.
- **Halves born touching**: dynamic bodies with faces on one exact plane, no gap, at rest against each other with no
  push-out (K1, K5 gauge it).
- **A blade stuck in a body**: a weld to a piece made the step before, its frames in body frames that never move.
- **No swept blade in the solver**: a stroke is geometry at the step's start; nothing of a cut runs in the physics step.

### 9. Steps

Each a commit with its tests and `python3 tools/check.py --full` green; the 24 hashes the same until step 5. Gauges
are outcome bounds, never a tuned count (catalogue.md, "Test rules"): a count is printed, not asserted. Approved by
the lead 2026-11-30 with three amendments, worked in above: the weld rule's two holes (section 4), K4's bounds, and
the merge order (step 1).

1. **The cut job** (about 170 lines, 80 of them tests): the two material fields, table, materials.md and digest; the
   job's planes, the shared two-clip, a chop's three clips, no sibling bonds for a slice; snapshot v7; `lpShape_Side`;
   `TestCutJob`. Edits to fracture.c and xpattern.c stay small and local (the input's fields, the slice's skip of
   `lpFindCellBonds`, the snapshot), as the grain fix in fracture.c's site draws lands first and this branch rebases
   onto it.
2. **Slices** (about 360, 150 tests): the def, call, command, queue and its hash; `lpShape_Section`; src/cut.c; the run
   loop shared with impact.c; no welds across; ropes, detonators, reports, the step's order; K1, K3, K5,
   `TestCutStops`, `TestCutNoWeldAcross`.
3. **Chops** (about 160, 80 tests): the V, the floor's section and bisection, the floor taken from a notch; K4.
4. **The bone and the lintel** (about 110, tests): K2, K6, D14.
5. **Tools, ladder, docs** (about 110): the two tools, three script lines, the `cuts` rung (its hash accepted, the
   others the same), architecture.md's "Cuts", the catalogue's section, 11b to the roadmap's Done, the CLAUDE.md row.

About 910 lines, at the roadmap's top; step 4 shrinks first if the count runs over.

**Left out on purpose:** a cut ending inside a piece (a pocket needs a convex decomposition); grain in the resistance;
a push parting the halves; blades as bodies; cutting wheels; blade wear; deferring a cut; built-in flesh and bone.

### 10. For the owner

Nothing: no change of direction, money or hardware. Two readings of the roadmap are decided here: it says the tree
falls "away from the notch", but a tree notched on one side falls toward its notch, as S4's tower falls toward its
felling cut, so K4 gauges "toward" and step 5 corrects the roadmap; and a chop leaves two pieces and a chip, not three.
