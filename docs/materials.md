# Materials

A catalog of what a material is, for the engine now and for the games later. Values are starting points to be
tuned by feel: stone should feel like stone, hardwood like hardwood, dry wood like kindling, plaster and foam like
nothing much. The built-in table lives in `src/world.c` (`lp_materials`, returned by `lpDefaultMaterials`); the struct
is `lpMaterialDef` in `include/lpf/lpf.h`. Every world holds its own copy: a game passes its table in
`lpWorldDef.materials` (and its joints in `.joints`).

## Properties the engine uses

| group | property | meaning |
|---|---|---|
| mass and contact | `density` | kg/m³; drives mass, inertia, momentum in collisions |
| | `friction`, `restitution` | Box3D contact material |
| strength | `bondStrength` | J/m² that breaks a bond between two pieces (how easily chunks come apart) |
| | `fractureEnergy` | J/m² that refractures a piece (how easily a chunk itself shatters) |
| | `tensileStrength`, `compressiveStrength`, `shearStrength` | Pa limits of the solid material in the stress solve |
| | `crush` | share of a collision's energy its crumpling soaks up before anything breaks (the more crushable of the two decides); a crushable hit is also centred on the contact face, not its first corner |
| | `breakable` | false for ground and metal: never fractures, and its own shapes raise no hit events |
| joints | `lpPartDef.joint` | how a part meets its neighbours: mortar, dry, nails, bolts (a few bolts: 3 MPa), mounts (an engine's: 1.5 MPa), weld (a thin shell's seam: 40 MPa) or solid (`lpJointId`; their limits are `lp_joints` in `world.c`, returned by `lpDefaultJoints`) |
| links | `lpLinkDef` | joints between objects (weld, hinge, ball, rope): limits per link, see "Links" below |
| fracture shape | `pattern` | `lpPatternId`: impact Voronoi, grain Voronoi (wood), radial (glass), masonry (brick) |
| | `grainStretch` | wood: splinters this many times longer along the grain |
| | `fragmentSize` | smallest fragments at the impact, metres |
| | `plateSize`, `maxCells` | how few, how big the remaining chunks are; cells per fracture |
| | `mergeSlack` | cells that stay merge while their hull is at most this much bigger (chunky ends) |
| | `courseHeight`, `brickLength` | masonry: the course grid (brick: 15 cm courses of 30 cm bricks) |
| tiers | `particleVolume`, `ghostVolume`, `lightVolume` | size thresholds for puff / ghost / light / full debris |
| cuts | `hardness`, `cutResistance` | an edge cuts only what is strictly softer (a Mohs-like 0 to 10), at `cutResistance` J per m² of section it opens (`lpCutDef`; values below, "Cuts") |
| look | `interiorColor`, `particleKind` | colour of fresh cuts; dust, chip, splinter, leaf or glint particles |

## Properties to add (proposed)

Each is listed with the problem it solves. Add one when a scene or game needs it, not before.

**Hardness vs toughness.** One number per level (`fractureEnergy`, `bondStrength`) decides both whether a hit
does anything and how much it breaks. Real materials separate the two:

- `hitThreshold` (not cuts' `hardness`): energy density below which a hit does nothing at all: no chips, no bond
  damage. High for glass, stone and metal; near zero for plaster and foam.
- `toughness`: how hard it is for damage to spread once it starts. It scales the break radius and the fragment
  count. Low toughness means a hit that gets through shatters the whole piece.
- Glass is **hard and fragile**: high hardness (small knocks bounce off), very low toughness (a real hit shatters
  the pane). Hardwood is medium hardness and high toughness (dents, splinters locally, rarely snaps). Stone is high
  hardness and medium toughness (chips at the rim, breaks in big pieces). Foam and plaster are low and low: they
  crumble.

**Weight feel.** How heavy a thing *feels* is not only density:

- `massScale`: gameplay mass multiplier, for stone that barely moves when shoved even at modest size.
- `inertiaScale`: tumbling resistance; a slow, heavy roll for stone, quick flips for planks and foam.
- `linearDamping`, `angularDamping`: air drag; foam and leaves drift, stone plummets.
- The rule from the design talks: small rocks still plummet like rock. Cheap tiers change what debris can push,
  never how fast it falls.

**Deformation.**

- `ductility`: bends and crumples instead of breaking (metal sheet, car panels). Needs the vehicle crumple lattice
  (roadmap milestone 20, dents).
- `brittleness`: whether a bend turns into a snap past a limit (cast iron vs steel).

**Sound and effects.**

- `soundClass`: thud, crack, clink, shatter, crunch.
- `dustAmount`, `dustColor`: how much fine dust a hit throws up (plaster and dry brick a lot, glass none, wood
  sawdust).

**Alchemy-facing** (the courier game: volatile reagents in contraptions):

- `flammability`: ignition temperature, burn rate, fuel content (dry wood burns fast, hardwood slowly, stone never).
- `heatConductivity`, `heatCapacity`: how fast heat spreads through a crate or a flask.
- `meltingPoint` / `softeningPoint`: ice melts, wax softens, glass sags near a fire.
- `porosity`, `absorbency`: soaks up spilled reagents (wood, plaster, cloth) or sheds them (glass, metal).
- `buoyancy`: follows from density vs the liquid; foam and dry wood float.
- `electricalConductivity`: metal carries current (sparks near a volatile reagent).
- `reactivity` tags: acid-soluble (stone, metal), magnetic (iron), volatile (reagents), inert (glass).

## Cuts

A blade or an axe (`lpCutDef`, docs/research/m11b-cutting.md) cuts a piece whose `hardness` is below its own and
pays `cutResistance` per m² of the section it opens. Anchors: a sword (150 J, hardness 5.5) halves a 15 cm wooden
post but sticks in a 30 cm log; an axe (300 J, hardness 5) fells a tree in about half a dozen blows.

| material | hardness | cutResistance (J/m²) | why |
|---|---|---|---|
| foliage | 0.5 | 300 | any stroke |
| plaster | 2 | 5,000 | soft, crumbly |
| rubber | 2.5 | 25,000 | soft but tough: a tyre resists |
| wood | 3 | 8,000 | the anchors above |
| sheet metal | 4 | 30,000 | thin mild steel: a steel edge cuts it, dearly |
| glass | 5.5 | 20,000 | as hard as steel: a steel edge stops |
| brick, concrete | 6 | 60,000; 120,000 | a steel edge stops; a harder one cuts dearly |
| stone | 6.5 | 150,000 | |
| armor | 7 | 300,000 | hardened plate stops a sword |
| metal, ground | 10 | 1e9 | unbreakable: no edge cuts them |

## Material table (starting values and intended feel)

"Now" rows are in the engine; the rest are candidates. Strengths are relative (1 = plaster), and hardness (the
proposed hit threshold's, not cuts') and toughness are 0 to 5.

| material | density | strength (rel.) | hardness | toughness | pattern | feel |
|---|---|---|---|---|---|---|
| stone (now) | 2400 | 7 | 4 | 3 | impact | heavy, slow to tumble; chips at the rim, big blocks |
| brick (now) | 1900 | 2.5 | 3 | 2 | masonry | chunky, dusty; walls open along the mortar |
| concrete (now) | 2400 | 8 | 4 | 3 | impact | like stone, greyer dust; rebar later (ductile core) |
| plaster (now) | 1200 | 1 | 1 | 1 | impact | crumbles into dust and flakes |
| hardwood | 750 | 2.5 | 2 | 5 | grain | dents, long tough splinters, rarely snaps clean |
| wood / dry softwood (now) | 600 | 1.7 | 1 | 3 | grain | splinters, snaps into two jagged ends |
| rotten wood | 400 | 0.5 | 0 | 1 | grain | punky, crumbles, lots of dust |
| glass (now) | 2500 | 0.25 | 4 | 0 | radial | hard and fragile: shrugs off knocks, then shatters, glints |
| metal (now, unbreakable) | 7800 | n/a | 5 | 5 | none | dents and crumples (ductile), never shatters |
| sheet metal (now) | 1200 | 2 | 3 | 3 | impact | car bodies: thick stand-ins for thin sheet, bolted panels tear off in big plates; crush 0.7 |
| rubber (now) | 900 | 17 | 1 | 5 | impact | tyres and bumpers: very hard to break, barely bounces; crush 0.6 |
| armor (now) | 1200 | 21 | 5 | 4 | impact | welded plate (a mech's hull): stand-ins for a shell like sheet metal, but ten times as strong, so a grenade or a cannon blast only chips it; welded (solid joints); crush 0.5 |
| foam | 30 | 0.1 | 0 | 1 | impact | light, floaty, bounces, shoved by anything |
| ice | 920 | 0.8 | 2 | 1 | radial | slippery (low friction), shatters, melts near heat |
| ceramic | 2000 | 0.6 | 3 | 0 | radial | pots and flasks: clinks, then shatters into shards |
| foliage (now) | 150 | 0.25 | 0 | 1 | impact | leaves and twigs: puffs of leaves |

Glass flasks in the sandbox are the first alchemy object: a detonator part on a glass body.

## Links

Joints between objects (`lpLinkDef`, `src/link.c`). A link breaks when its load stays over `maxForce` or
`maxTorque` (it creaks first; twice the limit snaps it within a few steps), or when blasts use up its `strength`
(J/m², like a bond's). The defaults (`lpDefaultLinkDef`) are starting points:

| link | maxForce (N) | maxTorque (N·m) | strength (J/m²) | as |
|---|---|---|---|---|
| rope | 8000 | none | 3000 | a thick hemp rope; the rifle cuts it within about 16 cm |
| hinge | 40000 | 4000 | 6000 | an iron hinge or axle peg; a grenade within about 0.45 m breaks it |
| ball | 30000 | 3000 | 6000 | an iron ball joint |
| weld | 40000 | 8000 | 8000 | a bolted joint; soften it with `hertz` for wobbly assemblies |

The yard's cart runs its wheels on 6000 N / 800 N·m axle pegs (a crash tears them off), and its flasks hang on
400 N strings. `lpObjectDef.gravityScale` ("fairy dust") lightens a load to carry; everything that breaks off it
keeps the scale.
