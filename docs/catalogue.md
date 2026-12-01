# The outcome catalogue

What the engine owes its games ([goals.md](goals.md)), written down as outcomes, each pinned by a test with a tolerance
or by reference frames. This is the contract a redesign or a new physics core must meet (milestone 12's integer core
will not give Box3D's numbers): the outcomes, not the bench hashes. The bench hashes still pin exact behaviour for
refactors that mean to change nothing.

**An outcome must hold under small perturbation.** What follows a blast or a crash is chaotic: positions moved by a few
centimetres, or sizes by 1e-5, change which bond breaks first. An outcome that holds for one such run and not for its
neighbours is luck, and a new physics core will not have the same luck. So when a contract test flips, it is run about
nine times with such changes before anything is tuned; an outcome that does not hold in nearly all of them is reworded
to what does, and a number set from perturbed runs says so in its entry (`tools/perturb-script.py` makes a script's
neighbours, by seed). The rule is applied to tests as they flip, not swept over the catalogue.

**The words are the contract; the tests are its gauge.** A test's tolerance is what a different but plausible
simulation should also meet. Where today's number is tighter than the outcome needs, the entry says so ("tight"), and
when a redesign or a new core fails such a test while the outcome in words still holds, the tolerance is re-judged
here, in the entry, not quietly in the test.

**Test rules.** Every test names the fault it catches. Picture two edits: one breaks the promised effect, the other
keeps it with different internals. The test fails on the first and passes on the second.

Every test in `lpf_test` has a kind (test/test_macros.h):
- *outcome*: what a game can observe, through `lpf.h`. It asserts its entry's words and nothing more, and shows that
  its case happened. Every clause of the words has an assert or a sheet, or is struck.
- *determinism*: equal inputs give equal bits across runs, worker counts and machines, checked exactly.
- *mechanism*: a promise a header makes to its callers (an invariant, a cap, a budget), against an independent oracle
  where there is one. It goes with the path it protects. A cap is a count; costs are the bench's.

Outcome and determinism tests are the contract, each named below.

**Numbers.** Prefer a relation (paired runs, a direction, an order, conservation) to a value. Use a value when units,
a cap or a deadline matter. A tolerance has its reason, and is checked on neighbours before it changes. A test sets
what it depends on (def fields, its own bodies and shots), not defaults or a scene's coordinates. The test prints
today's numbers; an entry cites them only as evidence for its tolerance.

**Golden values** are three: the bench hashes (for changes meant to change nothing; a commit that moves one says
why), `LP_SELF_TEST_HASH` (every machine's arithmetic) and E1's tick (until milestone 18 gives it a twin; a scene edit
means reviewing it, not resetting it). Another stored result needs a named consumer.

**Test-only surface.** Use what is public. A hook only tests call stays private and narrow (to inject a fault or
reach a hidden invariant) and goes with its test. `src/phys.h` carries nothing for a test's sake.

**Adding and deleting.** A new or rewritten test is shown failing on a planted fault or an old failing revision.
Deletions and weaker rewrites are inspected together: each fault they alone caught is caught by a kept test, or shown
immaterial by a reviewed counterexample. The clearest gauge of each promise stays.

```
lpf_test --contract                               # the contract only
lpf_test --list                                   # every test with its suite and kind
lpf_test --check-catalogue docs/catalogue.md      # every contract test is named here, and only those (CI runs it)
```

**Visual entries** have contact sheets in [catalogue/](catalogue/), made by `tools/catalogue-shots.py` from
`docs/catalogue/shots.txt`, and judged by eye against the entry's words. **References** to the behaviour an entry
aspires to (clips from other games, real footage) are in [references.md](references.md).

Ids are stable: a retired entry keeps its id, struck through, so the reference corpus and the reviews can cite them.

## Fracture and debris

Serves: "The fracture look", "Mess", "Everything is physical and breaks where it is weak".

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| F1 | An impact breaks an object locally: the cells tile it, smaller near the impact | `TestImpactPattern` | at least 8 cells tile the slab to 1e-5 of its volume (they tile it exactly; the float volumes round); the cells nearest the impact smaller than the rest (on the impact pattern and on wood's grain at eight angles), and on the impact pattern the smallest cell within 0.4 m of it (on a grain it is not, at any angle, on a quarter of seeds); never more cells than the material's `maxCells` (a block struck at several points, with caps it reaches) |
| F2 | Wood splinters along its grain, however the grain lies | `TestGrainPattern` | splinters at least 1.5 times longer along the grain than across, on a slab with its grain along its two axes and at six angles to it (in its plane and out of it), and on a beam with its grain along it turned three ways in its object's frame; each angle breaks into at least three quarters of the cells the grain along the slab's axes (the beam's) does |
| F3 | Glass shatters radially | `TestRadialPattern` | on the struck face the cracks run out from the impact: at least six distinct rays of crack point back at it (within 1 mm), on panes facing along each axis and struck at three points, where the impact pattern's Voronoi cells give at most two; the cells tile the pane |
| F4 | Brick breaks along its mortar | `TestMasonryGrid`, `TestMasonryWallHole` | every cut on a bed or head joint (the band zone's column sides on an even course's head joint), more than 10 cells and no more than a job holds (128), volume conserved; after a grenade every bond left between bricks is mortar, and a wall along z breaks as one along x (brick pieces within twice each other's) |
| F5 | No slivers: the small cells of an impact merge into their neighbours | `TestSliverAbsorption` | no small cell outside the impact's radius; volume conserved |
| F6 | A log shot through leaves two rough ends | `TestLogEnds` | exactly 2 ends of 1 piece each (the count is the outcome), under 60 triangles each |
| F7 | A wall under fire breaks up into pieces and debris | `TestWallDamage` | pieces more than double, over 10 fractures, over 20 debris bodies, no clip failures |
| F8 | Blasts at a house's corners knock a good part of it loose | `TestHouseCollapse` | over 2 m³ loose after two blasts |
| F9 | Fragments are carved from the object and coloured like it, never grey cubes | `TestFragmentColours`; sheet [F9](catalogue/F9.png) | after the walls are shot up and blasted, every face of every piece is the object's colour or its material's cut-face colour, shaded (the same hue within 2%) |
| F10 | Ghost-sized fragments fly as two-way balls and come to rest | `TestBallsLand` | a blast on a glass pane: over 5 balls, after 5 s none still moving, every one on the ground or the wall |
| F11 | Settled rubble is static but fragile: struck, it comes loose | `TestFragileRubble` | rubble within 1.5 s of landing (tight: the physics engine's sleep timer decides it), loose within 1 s of a hit |
| F12 | Rubble lingers after a fight: what was knocked loose stays, settled, not tidied away | `TestRubbleLingers` | after a 10 s barrage on the town and a minute of calm at the default budgets, at least 90% of the loose volume is still there (it grows today: late collapses), and under 1% of what settled is awake |
| F13 | Over budget, debris steps down the ladder (full, light, ghost, scrap) instead of popping out | `TestBudgetLadder` | demotions happen and every cap holds once the ladder has caught up |
| F14 | Light rubble does not slow a heavy crate sliding through it | `TestShove` | the crate ends within 2 cm of where it ends on clear ground (light debris cannot push dynamic bodies, by design) |
| F15 | "Fairy dust": a body's gravity scale, kept by what breaks off it | `TestGravityScale` | a quarter scale falls a quarter as far (±0.02 m); a weightless ghost holds its height; split halves keep the scale |
| F16 | A volatile flask goes off on impact and blows a hole | `TestDetonator` | disarmed, over 20 cells made |
| F17 | The pull tool lifts a loose piece to its target | `TestPull` | within 0.3 m of the target after 2 s |
| F18 | Pieces broken or split off a moving, spinning body leave with the motion it had at their centres | `TestBrokenPiecesKeepMotion` | within 0.5 m/s of the rigid motion, a step on, a ball within its kick away from the impact (up to 2 m/s, debris step 5) more; with and without finer fragments (the fix of 2026-10-02: they once got the spin's velocity about the parent's frame origin again, and chips flew at hundreds of m/s) |
| F19 | A blast's effects stay local: inside an inner ring the bricks come loose, round it the courses crack into bands whose cracks end raggedly, and beyond it nothing is cut | `TestBlastStaysLocal`; sheet [F19](catalogue/F19.png) | on a 40 m brick wall in a calm world: a second grenade 24 m from the first leaves the first's pieces and the bonds between them bit-identical (geometry, cuts, contact, joint, health; not the load they carry); 2 s on, every cut face lies within 4 m of a blast along the wall and the wall beyond stands whole |
| F20 | A volatile object goes off at its own trigger speed, also below the speed where collisions start to damage | `TestDetonatorTrigger` | of two steel crates landing at 3 m/s, the 2.5 m/s trigger goes off and the 3.5 m/s one does not; a trigger below the slowest reported hit (1.5 m/s) is kept as 1.5 |
| F21 | Under load a blast throws out exactly the cells it throws out in full; a block it only cracks, in reach or not, stays whole and is marked weakened, keeping the crumbs it would drop in full: a shortcut that sheds load by breaking less (owner, 2026-11-30) | `TestBlastUnderLoad` | one blast on a wall of stone blocks, in a world never under load and in one always under load (`lpWorldDef.fullFractureJobsPerStep`), block by block against the first: a block broken under load is broken by the same job to the bit, the same pieces (geometry and volume), nothing leaves the wall that does not leave it in full and every cell the job made debris leaves it in both; a block left whole is marked `weakened` where the blast reached it, and its job in full threw out nothing but crumbs; a second blast breaks a marked block, and its fragments carry the mark. The step's full jobs are shared between its impacts by distance rank (a mechanism test: two blasts, six jobs, three each, the same at 1 and 8 workers) |
| F22 | Stone broken again and again loses none of itself for want of a physics hull: no piece's hull grows past what a hull holds | `TestMergedPiecesBounded` | a 6 x 3 x 3 m stone block whose largest piece is hit again, eight generations deep, 16 lineages: no cell's hull has more than the 128 edges a hull holds (the largest about 105), none is left without a hull, and no hull is a reduced one (made of fewer of its cell's vertices: every hull is its cell's own faces, welded, since 11a's C6b). The keeper merge refuses a piece past `LP_MERGE_MAX_EDGES` (128 edges of the exact form; it does so here), which is what stops the growth; a cell cut plainly from a piece at that bound can pass it by the cut's faces (132 seen), so the bound asked of every cell is the hull's, on the hull. Before the bound the largest cell grew generation by generation to 122 vertices and 183 edges, and 4 cells in 90,867 jobs turned to dust, 1.64 m^3 of stone (`lpf_bench --growth stone:6,3,3`: 200 lineages, ten generations, the largest exact form by generation; exit 5 when a hull has more edges than a hull holds, or a cell has no hull or a reduced one) |
| F23 | A fallen deck comes to rest though the stones it crushed never fall asleep in the physics engine, and a blast on it wakes it | `TestFallenDeckRests` | the overpass rung's deck (about 1,900 pieces) is frozen rubble by tick 1200 with under 40 debris bodies awake; a blast on it wakes it the next step |
| F24 | The blower clears loose stones out past half its range, and blocks at its nozzle stay put, of any material | `TestBlowerClears` | four frozen 37 kg stone cubes 0.5 to 3.5 m along the axis lie past 4 m after 5 s of the default blower; a frozen 103 kg stone block 0.4 m before a second blower and a frozen 307 kg wooden one 0.8 m before a third move under 1 cm (no heavier than `moveMass`: by drag alone the wood would slide) |
| F25 | What a wall shields from the blower stays put | `TestBlowerShielded` | a frozen stone 3 m out behind an anchored wall stays rubble, within 1 cm, through 1 s of blowing |

## Structures

Serves: "Breaking in the right place", "Weight and material", "Big events".

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| S1 | Every scene's structures stand under their own weight | `TestStructuresStand` | no volume lost, no late breaks, nothing left unsettled |
| S2 | A cantilever's root carries it: short stands, long snaps, long in low gravity stands | `TestCantileverRoot` | 0.8 m stands, 2 m snaps, 2 m at 0.1 g stands, with the root part given first or last |
| S3 | A plank stands alone and snaps under a stone, which falls | `TestBeamMidspan` | as stated |
| S4 | A tower with a felling cut falls toward the cut, as a whole or in parts | `TestTowerTopples` | cut from the front or from the back, the courses above the cut go over 2.5 m toward it and over 4 m down within 8 s of the cut; the same hash at 1 and 4 workers |
| S5 | A stone tower struck with a felling cut comes down; it is down within 15 s and quiet by the 20th second, and nothing above the ground is thrown faster than the cannon's blast throws it | `TestTowerFelled`; sheet [S5](catalogue/S5.png) | after 15 s no stone above 8 m (of 13); after 20 s at most 4 bodies over 0.5 m/s; no body above the ground ever over 40 m/s, and after the shots none gains over 25 m/s in a step. Dry-laid, it falls as a shower of blocks, not as one column. Which way it goes is not promised (it was, until 11a's C5): ten dry-laid blocks to a ring do not hinge the same way twice. The cut is ten shots (a notch round the front half, four courses high at its middle); with six the tower came down in three runs of four and otherwise stood on its cut. The limits are set from runs with each shot moved up to 4 cm (`tools/s5-neighbours.py`: `tools/perturb-script.py scripts/tower_topple.txt 0-107` through the test), run again whenever a commit changes the tower's hash; eight sets of 108 so far (after `lpShove` lost its spin term, after 11a's C5c, after C5d, after Box3D's mass sums went to double, after C6b, after C7b, and after the two bond fixes of 11a's review, B1 and B2). The tower comes down in 862 of the 864: in one (seed 43, second set) it stands on its cut, in one (seed 56, third set) a stump of 8.8 m is left. Otherwise: highest stone 5.6, 7.0, 6.1, 7.9, 7.8, 8.0, 8.0 and 7.2 m (seeds 44, 55 and 99 of the fourth to seventh sets, seed 99 a stump of 7.98 m twice: close to the limit, which is not raised for them; each is under 5 m in the other sets; under 5 m in 804 runs); still moving at 20 s, none in 847 runs, two bodies at most in the first seven sets and four in one run of the eighth (seed 6: at the limit) (at 15 s one run had 11, a heap still settling: hence the 20th second); fastest above the ground 33.4, 35.7, 36.0, 32.9, 34.0, 34.0, 33.1 and 32.5 m/s, which is blast debris (a fragment in flight when the next shot lands: over 25 m/s in half the runs; the limit covers it), and nothing else over 24.1 m/s but the defects below; largest gain in a step after the shots 15.1, 15.9, 16.8, 15.4, 19.3, 23.1, 16.0 and 14.9 m/s (37.5 before, rubble batted by a spinning block), but for the second defect below. Up to 12 bodies a run leave the ground slab and fall to the kill depth (a third of the runs have any), which is why speed is taken above the ground. **Known defect**, two runs in 864: a block squeezed out from under the collapse by the contact solver. Seed 46 of the first set: a 44 t arc of six blocks, born of a split at rest under the falling tower, reaches 31 m/s in 8 ticks (ticks 105 to 113). Seed 83 of the fifth: a 69 kg block lying under a 29 t section gains 38.6 m/s in one step and leaves at 41.5 m/s when the 285 kg piece under it splits from its body (tick 179), which is over both limits: the outcome fails in that run. The sixth set's 23.1 m/s is the same kind under the limit (seed 24: a 0.1 m^3 block from 4.7 to 27.8 m/s in one step at tick 168). Not tuned away (roadmap, research queue) |
| S6 | A wall shot up settles and stops creaking | `TestDamagedWallSettles` | no stress breaks and nothing unsettled over 2 s of calm |
| S7 | A dry arch stands by compression; without its keystone the span falls and the piers stay | `TestArchKeystone` | stands; under half left without the keystone |
| S8 | A colonnade drops the lintels a lost column carried, and only those | `TestColonnade` | what stands is 3 columns and 1 lintel (to 1e-3 of the volume) |
| S9 | A breach in the keep's wall: the masonry round it gives, the keep stands and settles | `TestKeepBreach` | over 95% stands; settled within 10 s; 1 to 24 joints break (12 today) |
| S10 | A cannon hole in the keep: the cells round it crumble, the keep holds | `TestKeepHole` | over 95% stands; decided within 1 s |
| S11 | A keep under sustained fire is still judged | `TestKeepUnderFire` | under the bench's fire (2 s, a shot every 0.2 s), judged at least 5 times and never 70 steps without a judgement at the full budget, at least once at a quarter of it; under 30 grenades at one side (6 s), judged at least twice at the full budget and at least twice at a quarter of it; the same hash at 1 and 4 workers |
| S12 | A building that lost a support slumps and goes quiet, or gives out, without creaking forever | `TestBuildingGoesQuiet` | a house blasted at two corners: no joint breaks after 15 s, nothing is unsettled after 20 s, and at the 20th and the 30th second at most 4 bodies move faster than 0.5 m/s (today: 1.7 s, and none). Set from perturbed runs (11a, when Box3D's mass sums went to double and the one run flipped): with the blasts moved by up to 4 cm this holds in 311 of 312 runs (156 before that change, 156 after), where "nothing over 5 cm/s after 20 s", the measure until then, held in 139 of 156 before it and 139 after. Defect, not tuned away: in one run in nine a block of the heap is not at rest after 20 s (one of 20 litres rocks at 5 to 15 cm/s for 20 s more; one of 0.2 m³ that lay still for 25 s tips off the heap and takes thirty pieces with it), and in the one run of 312 such a fall breaks joints again at 20 s: the physics engine's resting contact |
| S13 | A body in free fall carries nothing: falling does not break it | `TestReliefFreeFall` | utilisation under 1e-3 |
| S14 | A beam landing across a ridge bends: a short drop holds, a long one snaps it | `TestReliefLandingSnaps` | 0.3 m holds, 4 m snaps |
| S15 | Ground wider than one object may be (an object spans ±128 m in its own frame) is several objects side by side: a body rests across their seam and a car drives over it as on one slab, and the seam is the seam between two parts of one object, no more | `TestGroundOfTwoObjects`, `TestSeamLikeParts` | two static slabs of 60 by 200 m end to end. A car at full throttle over the seam for 5 s, against its twin on one slab: both go the same way to 5 cm, heights within 5 mm and speeds within 0.05 m/s all the way, four wheels on (wheels are shape casts). A crate dropped across the seam rests within 2 mm of its twin's height. A crate and a stone chunk pushed across the seam at 3 and 8 m/s, flat, pitched 3 degrees and yawed, from 24 starts each (264 slides), go as over the seam of two parts of one object: at most one slide in 20 differs by more than 1 cm or 1 cm/s, none by 25 cm (3 of 264, by 1.4 cm at worst; set from perturbed runs, four more sets of 1,067: 10 to 17 differ, by 6.2 cm and 0.10 m/s at worst). **Known defect** (11a's C8, measured by the same test, which does not fail on it): what slides on its hull across a seam between static pieces can catch on it, the ghost edge. Box3D collides a hull with each static hull apart, so a leading edge meets the next hull's side face. Against the same slide on one slab, 115 of the 264 catch: the crate at 3 m/s in 15 of 24 starts flat, 12 pitched, 13 yawed (it stops up to 0.55 m short of a 0.65 m slide and hops at up to 0.73 m/s); at 8 m/s in 6 flat, 7 and 6 pitched, 8 yawed, 2 pitched and yawed (up to 4.45 m short of 4.6 m, up at 2.2 m/s, 4.3 rad/s); the chunk in 10 of 24 at 3 m/s and 18 of 24 at 8 m/s (up to 3.97 m short of 4.3 m, up at 1.9 m/s, 5.4 rad/s, 0.78 m aside). On one slab nothing goes up faster than 0.02 m/s. It is every seam's between static pieces (a floor of parts, ground of several objects), not the range's; the physics core's to fix (roadmap, milestone 12) |

## Links, motors and cranes

Serves: "links: ropes, hinges, welds, winches, motors, cranes" (the rigging-race and hauling games).

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| L1 | A sign on two ropes hangs still, each rope carrying half | `TestSignHangs` | at 2.5 m (±0.05); each rope half the weight (±5%) |
| L2 | A weld holds under its limit, creaks and gives a little over it, snaps far over it | `TestWeldOverload` | 1.5 times its limit gives in 6 to 90 steps; 3.5 times within 6 |
| L3 | A hinged door swings to its limit and stays on its hinge | `TestHingeDoorSwings` | swings 1.0 to 1.25 rad against a 1.2 rad limit (tight: the physics engine's limit overshoot); drifts under 2 cm |
| L4 | A hinge held at its stop carries the arm's weight | `TestHingeTorqueAtLimit` | the arm's weight moment (±10%) |
| L5 | A rope survives its piece splitting off, and still holds | `TestLinkSurvivesSplit` | the block holds at 3.0 m (±0.05) |
| L6 | A blast that blows out a rope's anchor breaks that rope; the other holds | `TestLinkBreaksWhenAnchorEjected` | as stated |
| L7 | A small end torn off by a weld to a heavy stone tears, rather than holding the stone | `TestTinyEndTears` | one break within 10 steps of the split (within 2 today) |
| L8 | One round cuts a rope; the sign swings on the other, a second round drops it | `TestRopeShotSnaps` | as stated |
| L9 | A rifle round 2 m from a metal hinge leaves it; a grenade beside it tears it off | `TestBlastBreaksHinge` | as stated |
| L10 | A winch lifts its load | `TestSetRopeLength` | to 2.5 m (±0.05) |
| L11 | A load hung on a cantilever pulls it down | `TestSignPullsBeam` | falls with the load, stands without |
| L12 | The yard at rest: every link holds, nothing strains | `TestYardAtRest` | no breaks; peak load under half of any limit |
| L13 | The yard's cart, its rope shot, rolls into the wall and its volatile crates go off | `TestYardCart` | rolls over 3 m; at least one crate goes off |
| L14 | A motor holds its target up to its torque, and sags past it | `TestMotorHoldsUntilCap` | holds within 0.03 rad; an undersized one sags |
| L15 | A damaged joint jams: it turns slower, and unpowered it sticks | `TestMotorJams` | 0.3 to 0.55 of the speed; holds unpowered |
| L16 | A motor goes limp when its power is cut; one with a brake holds | `TestMotorLimpUnsupplied` | as stated |
| L17 | A motor survives its end splitting off, rebuilt on the new body | `TestMotorSurvivesSplit` | holds |
| L18 | A ball joint's servo turns its arm to a target | `TestBallServo` | yaw 0.8 rad (±0.05) |
| L19 | A crane's load loads its tower; the slew turns the jib | `TestCraneLoadsTower` | slew 0.6 rad (±0.1); a heavier load gives over 1.5 times the footing load |
| L20 | A crane slews as it would bare with a stone frozen on its jib | `TestCraneSlewsUnderRubble` | the stone freezes on the crane at rest; slewed to within 0.05 rad of the bare crane's angle, the stone loose |

## Vehicles

Serves: "Vehicles. They crumple rather than shatter, and have innards" (the rigging-race game).

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| V1 | A parked car sits on its springs, a quarter of its weight on each, and sleeps | `TestWheelRestHeight` | sag ±5%, load ±30 N; asleep within 2 s (tight: the sleep timer) |
| V2 | At 40 m/s on a straight it stays upright, on course and at speed | `TestWheelHighSpeedStable` | upright; drift under 1 m; bounce under 5 cm |
| V3 | Full lock at 30 m/s slides instead of rolling over | `TestWheelSteerNoFlip` | stays upright (up·y over 0.7) |
| V4 | It climbs a 20 cm kerb at 15 m/s without being launched | `TestWheelKerb` | as stated |
| V5 | The handbrake holds it on a 15 degree slope; released, it rolls | `TestWheelParkedOnSlope` | creeps under 1 cm in 2 s |
| V6 | A 1 m drop keeps its wheels; an 8 m drop tears some off, as wheels | `TestWheelBreaksOnHardLanding` | as stated |
| V7 | A grenade at a wheel's mount: the wheel follows its piece or comes off | `TestWheelFollowsFracture` | at least 2 wheels still on; the world valid |
| V8 | A chassis cut in two: each half keeps its two wheels | `TestWheelSplitHalfRolls` | as stated |
| V9 | Wheels load what they stand on: a truck breaks a plank bridge a light car crosses | `TestWheelLoadsBridge` | the car breaks nothing; the truck breaks it |
| V10 | The track's drivers lap the ring, upright and whole | `TestTrackLap` | at least two of the three cars lap within 30 s, upright and on four wheels. Set from perturbed runs: with the cars' velocities moved by parts in ten thousand at the start, all three do in 36 runs of 50 and two of three in all 50. What stops a car is the wreckage of the crates in the road, which the first car through scatters: a later pass over it at 14 m/s tears a wheel or two off (14 cars of 150); not tuned |
| V11 | The harder a car hits a wall, the worse for both; at 20 m/s most of the car stays one piece, at 30 m/s it is torn up | `TestCarWallCrash` | the car's largest part shrinks with speed: over 60% of it at 20 m/s, over 25% at 30 m/s; power drops; at 30 m/s the wall is breached (over 0.3 m³) |
| V12 | A shot fuel tank goes off and the engine stops | `TestCarTankShot` | the tank goes off; power 0 |
| V13 | A blow knocks an engine block loose; the rest still drives the car at its share | `TestCarEngineShot` | power 0.5 to 0.9 |
| V14 | A crash tears the engine off only when it is hard enough | `TestCrashTearsEngine` | nothing off at 10 m/s, at least one engine piece at 30 m/s; the same hash at 1, 4 and 8 workers |
| V15 | Rubble frozen on a parked car never jams it: a hit on the car or driving off wakes it | `TestCarUnderRubbleFree` | a slab freezes on the car; a stone striking the nose wakes it, and so does the throttle the same step; the car then drives over 3 m in 2 s |
| V16 | Over a row of stone balls at 15 m/s the wheels kick them out at a believable speed, and the car rides on | `TestWheelOverBalls` | no ball faster than the car + 5 m/s; upright, four wheels on |
| V17 | A car that lost its back wheels, loaded, one front wheel on a hinged plank it holds down against a counterweight, comes to rest and stays so | `TestWreckRestsOnPlank` | parked within 5 s and to 10 s; while parked on the awake plank, in its causal unit |
| V18 | Light stones falling in front of a car at 15 m/s bounce off it, and it drives on | `TestCarThroughLightStones` | none faster than the car + 5 m/s; the car over 12 m/s, upright, four wheels on |
| V19 | A light stone at 15 m/s cracks a parked car's windscreen; at 2 m/s it bounces off | `TestLightStoneHitsCar` | at 15 m/s bonds break and the car moves under 5 cm; at 2 m/s none break; neither goes through the glass |
| V20 | A stone a car bounces joins the car's causal unit | `TestStoneBounceUnit` | a stone desynced before the bounce: after it, every element that differs is in the stone's unit (or the world's: the hit) |

## Systems: parts, supply and pools

Serves: "Bodies are systems, not hit points" and the vehicles' innards.

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| Y1 | A part with its own detonator goes off alone; the rest of the object takes the blast | `TestPartDetonatorBlowsOnlyItsPart` | only the tank's pieces go |
| Y2 | A tank torn off its frame stays volatile and goes off once | `TestTankTornOffStaysVolatile` | as stated |
| Y11 | A charge with a fuse goes off a set time after what sets it off, wherever its pieces have gone | `TestDetonatorDelay` | a crate on a 1 s fuse, knocked by a cannonball: it goes off 59 to 61 steps after it is lit, having slid over 0.1 m, on the same tick at 1, 4 and 8 workers |
| Y3 | Cut a pipe and the far side goes dry: the drop runs down the line at `supplyHopsPerTick` carriers a step (16), so a line shorter than that goes dry in the same step | `TestSupplyCut` | a 7-box line: in the same step |
| Y4 | An engine feeds power only while fuel reaches it | `TestSupplyNeeds` | as stated |
| Y5 | Half an engine gives half the power | `TestSupplyShare` | 0.5 (±0.004) |
| Y6 | A hose between two objects carries fuel | `TestSupplyOverLink` | as stated |
| Y7 | Knock the engine off and the car coasts | `TestCutPowerCoasts` | power 0; it slows |
| Y8 | A cut line leaks its pool until its valves close | `TestPoolLeaksWhenCut` | leaks 3/7 of the pool a second (±0.01); the level within 1% of the model; at most 17 supply updates |
| Y9 | A ring cut once does not leak | `TestPoolRingDoesNotLeak` | as stated |
| Y10 | A chipped conduit leaks a little | `TestPoolChippedLineLeaksALittle` | most of the pool kept (0.8 to 1) |

## Rigs: creatures and mechs

Serves: "Creatures and machines. They adapt on their own" and "Bodies taken down by impairment".

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| R1 | A mech stands on its servos, level, and sleeps | `TestKitStands` | settles within 3 cm, tilt under 1 degree, speed under 1 mm/s, asleep within 4 s (tight: the sleep timer), servos under 70%, no joint gapes over 1 cm; built facing +z or turned, its reported up and forward within 1 degree of its torso's |
| R2 | A crouch lowers the torso without moving the feet, then it settles | `TestRigCrouch` | drop as asked (±3 cm); feet still; then asleep |
| R3 | It walks straight at most of its top speed, level, its feet gripping | `TestRigWalksStraight` | at least 85% of top speed; under 0.4 m sideways off its heading over 10 s (about 22 m); tilt rms under 2 degrees; worst planted-foot slip under 12 cm over 84 strides (tight) |
| R4 | It turns in place | `TestRigTurns` | at least 0.5 rad/s, moving under 1 m |
| R5 | It climbs a 15 degree slope | `TestRigClimbsSlope` | at least 60% of its flat speed |
| R6 | It steps up onto a 0.4 m step and down again | `TestRigStepsUpAndDown` | as stated |
| R7 | Stopped from full speed it pulls up, tidies its feet and sleeps | `TestRigStops` | within 1.5 m; asleep within 4 s (tight: the sleep timer) |
| R8 | The mech yard's patrol: round the loop, every leg on | `TestRigPatrols` | reaches the four corners in order; 6 legs able |
| R9 | It walks on five legs, keeps going on four, and drags itself on three | `TestRigLosesLegs` | on five legs at least a quarter of its pace, drifting under 2 m in 10 s; on four with two opposite legs off it gains ground, walking or on its belly (over 0.02 m/s: all 16 of the test's starting places and 61 of 64 at 11a's C6b, where 54 of the 64 stall and take to their bellies; with quickhull's boxes all 64 walked, at 0.20 to 0.25 m/s); with two off one side it stays up (four able legs, never tilted 30°) and moves, forward or crabwise; on three it crawls (over 0.05 m/s). Known defect: on four legs the gait stalls for seconds at a time: a weakness of the free gait, not chaos. And with two legs off one side it does not reliably make headway. Before C6b it stalled, took to its belly and made 0.09 to 0.20 m/s (16 places); since C6b, whose box hulls have the same points and planes in another vertex order, it never stalls for 90 steps on end, stays on its feet and goes crabwise, 2.0 to 2.6 m in 10 s with no headway (16 of 16). A stall judged over a window of 90 steps was tried and not taken: it puts the mech on its belly at step 179 every time, but the crawl with one leg left on a side lurches (single seconds from +0.4 to -0.75 m) and nets about nothing in 10 s (over 0.02 m/s in 57 of 64 places with either kind of hull, the rest backward; over 30 s in 63 and 62 of 64, median 0.20 m/s), and the window also made a five-legged mech crawl in 7 of 64 places with quickhull's boxes. The crawl is the roadmap's ("The crawl with one leg left on a side"); not tuned |
| R10 | A leg shot below the knee walks on its peg; one without a tibia is held up | `TestRigWalksOnAPeg` | the peg at least half speed, level |
| R11 | A weak leg walks lower; a limp leg hangs and the others walk on | `TestRigWeakAndLimpLegs` | as stated |
| R12 | A leg shot off leaks until its valves close; with them stuck open it bleeds dry and slumps | `TestRigBleedsOut` | fluid kept, or drained, slowed and sunk |
| R13 | A leg reaches for a point and steps back into the gait | `TestRigReaches` | within 5 cm in 1 s |
| R14 | A strike that would tip it over waits for balance | `TestRigStrikeWaitsForBalance` | it never reaches and stays up |
| R15 | A whole leg stomps harder than a damaged one | `TestRigStompsHarderWhole` | at least 1.5 times the pieces |
| R16 | A claw grabs a crate, lifts it, and drops it when the claw goes | `TestRigGrabs` | lifted over 0.4 m; dropped |
| R17 | Dropped on its feet, nothing breaks | `TestRigLandsWhole` | no breaks; rebound under 3.5 m/s (tight: the physics engine's contact push-out) |
| R18 | A cracked femur holds standing and snaps on landing, alone | `TestRigCrackedFemurSnaps` | cracked, not broken; standing, nothing breaks; dropped 1.5 m, one break, in that femur, within a quarter second of landing (within 5 steps today); whole, the same drop breaks nothing (R17) |
| R19 | Walking does not break its bones | `TestRigWalkingBones` | no breaks in 10 s, the worst joint under 60% |
| R20 | The look of the gait, and of a crawl on three legs | sheets [R20-gait](catalogue/R20-gait.png) and [R20-crawl](catalogue/R20-crawl.png) (`scripts/mech_crawl.txt`: three legs shot through) | judged by eye: the legs swing in turn, the feet plant where they land, the body level; maimed, it drops onto its belly and drags itself on |
| R21 | A rig a game walks itself (no built-in walker) stands on its foot targets, lifts a foot where it is sent, and its legs push the torso after its pose | `TestRigNoWalker` | sinks under 3 cm with feet within 3 cm of their targets; a foot sent 0.25 m up gets within 4 cm while the others hold within 3 cm; pushed 0.1 m, the torso follows 0.07 to 0.13 m; the same at 1 and 8 workers |

## Cuts

Serves: "cutting and chopping (clean slices stopped by what is too hard, axes that notch)" (the design:
[research/m11b-cutting.md](research/m11b-cutting.md)).

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| K1 | A log sliced through parts in two halves whose cut faces match; a stroke without the energy sticks in it | `TestSliceLog` | a sword stroke into the ground (stopped there, past the log sunk into it by the contact slop) with 1.5 times the section's cost: 2 pieces on 2 bodies, cut faces on one exact plane and its negation with the same corners, volumes summing to the log's (1e-5), both at rest (under 0.5 m/s) 10 ticks after; at 0.75 times, 1 piece, spent, stuck in the log at its top (1 cm); two cuts in one step, the second through the first's half: three pieces, a report each |
| K2 | A sword stopped by a bone: the flesh it passed is cut and the arm hangs on by the bone; a harder edge takes the forearm off | `TestSliceStopsAtBone` | an arm welded at a shoulder, flesh over bone over flesh (the test's materials), a stroke down through it: only the upper flesh cut, stuck in the bone within 1 cm of its top, the forearm on the arm's body and not dropping (5 cm in 1 s); a harder edge: the forearm its own body, 0.5 m lower within 1 s; with a slab of flesh beside the bone reaching past it, dearer than a 20 J stroke has left after the flesh above, that flesh is cut all the same and the stroke stops in the bone |
| K3 | A cut rope parts; a stroke stopped short of it does not | `TestSliceRope` | L1's sign on two ropes: a level stroke through one parts it and the sign hangs on the other (above 1.5 m); the same stroke stopped first by a metal plate leaves both |
| K4 | A tree falls after a set number of axe blows, toward the notch | `TestTreeFelled` | a 0.5 m trunk, 300 J blows every 0.5 s at one aim, each a few mm and a degree off the last: standing (top within 5 cm) after 2 blows; fallen by 12 (5 today, printed, not asserted), its top over 2 m toward the notch's side and 2 m lower 8 s after; while it stands, every blow takes the same floor (the stump and the trunk, no slab between floors); twice the energy fells it in fewer blows; a blow 1.5 cm above the notch's floor hinges within 2 mm of where its energy paid to; after a third blow a 20 kJ blast still breaks the trunk, and a wooden block smaller than a ghost is passed through (not cut, not the stop) |
| K5 | A body sliced in flight goes on as two | `TestSliceInFlight` | a spinning crate through a stroke: two bodies, masses summing to its (1e-4), each within 0.5 m/s of its rigid motion at its centre; the same hash at 1 and 4 workers |
| K6 | A structure cut through drops what it no longer holds | `TestSliceLintel` | a stone lintel 3.2 m long on mortared stone posts, cut at mid-span by a hard edge: both halves below 1 m within 3 s; uncut, it stands 3 s |

## Far events

Serves: "Scale. Big maps, big events, and things left running far away that still happen."

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| E1 | A contraption left running goes off on time: the `contraption` scene, a spiral of giant dominoes set teetering, each frozen as it waits and woken as the run strikes it, ends in dominoes growing to 2.8 m whose tallest comes down on a volatile vial by a brick wall | `TestContraptionOnTime`; sheet [E1](catalogue/E1.png) | the vial goes off on the same tick at 1, 4 and 8 workers, within 10% of its reference tick (a golden until milestone 18: a change that moves it is reviewed, never met by resetting it); every domino falls (none stalls asleep). The window is what physics left running far away, simplified or not, must meet (milestone 18). Each frozen domino is pushed over from rest, so the run is slower than real dominoes: left awake (`freezeRubble` off) the vial goes off in about half the time, a gap milestone 18 must close |

## Determinism

Serves: "Shared by default" and "a simulation that is a pure function of the players' inputs"
([determinism-rules.md](determinism-rules.md)). The 14-leg CI also compares every bench rung across OSes, CPUs and
compilers.

| id | outcome | pinned by | tolerance |
|---|---|---|---|
| D1 | The machine's arithmetic is the one every peer shares | `TestDeterminismSelfTest` | known answers and one hash on every platform |
| D2 | A fracture is the same bytes for the same input | `TestFractureDeterminism` | exact |
| D3 | A bombarded wall is the same state at 1 and 4 workers, and when run again | `TestDeterminism` | every tick's hash |
| D4 | A library switching flush-to-zero on changes nothing | `TestFpGuard` | world and solver hashes; every repair counted |
| D5 | A replay script gives the same state at 1 and 8 workers | `TestScriptReplay` | every tick's hash |
| D6 | The keep's stress solve is the same at 1 and 4 workers | `TestKeepDeterminism` | world and solver hashes |
| D7 | Linked things under a blast | `TestLinkDeterminism` | every tick's hash, 1 and 4 workers |
| D8 | Vehicles driving and blown up | `TestVehicleDeterminism` | 1, 4 and 8 workers |
| D9 | Supply under fire | `TestSupplyDeterminism` | 1, 4 and 8 workers |
| D10 | Pools leaking | `TestPoolDeterminism` | 1 and 4 workers |
| D11 | A rig standing, and walking and turning | `TestRigDeterminism`, `TestRigWalkDeterminism` | 1, 4 and 8 workers |
| D12 | Two worlds side by side stay equal; a one-ulp desync injected into one is named (the body, its generation, its unit), and a repair of that unit stays repaired | `TestTwinWorlds`, `TestDesyncNamed` | every tick's hash; exact names |
| D13 | Two machines in lockstep stay in sync with one's player's commands relayed by the host; a one-ulp desync injected into the peer is named by the host (the body and the first tick) and stops both | `TestLockstepPair` | 240 ticks, every tick's hash; exact names. Over localhost in CI (one Linux leg) |
| D14 | Cuts are the same on any worker count and on replay: `scripts/lumber_cuts.txt` (slices, a sword stroke, axe blows) in the lumber scene | `TestCutDeterminism` | 400 ticks at 1, 4 and 8 workers and with the script written out and read back, every tick's hash; the strokes cut 8 pieces at least |
