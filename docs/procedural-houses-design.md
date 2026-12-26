# Procedural Houses Design

## Overview

Before this design, each `HillChunk` contained 20 hand-placed house instances that looked the same on every chunk cycle. This design replaces 18 of them with houses generated at 24 designated lot nodes (`BuildingLot`); the two corner blocks at the intersection stay. Each house is assembled from the existing modular pieces in `assets/models/Environment/Buildings/`: massing cube, `single_bay`, `window_1`, `door1`, `garage_with_slope`, the dentil moldings and the fire escapes. A seeded facade grammar produces San Francisco row-house facades: bay windows stacked over garages, raised entries with stoops, dentil cornices and belt courses, parapets, and fire escapes on wide apartment buildings. Houses step with the 17° street grade.

The generator is plain C# without engine types: a lot and a seed go in, a blueprint (piece placements, collision boxes, paint) comes out. Each chunk draws its blueprints with one `MultiMesh` per piece mesh and keeps a pool of collision boxes per lot. `ChunkCycler` regenerates a chunk's houses at every chunk placement, immediately before `HillChunk.CycleObstacles()`, so the pedestrian navigation rebake requested there includes the new collision boxes.

A JavaScript reference implementation of the grammar is in `tools/house-grammar-prototype/`. It renders the real GLB pieces with three.js and checks the grammar's invariants, and the figures and numbers in this document come from it.

Status: steps 1 to 5 of the [implementation plan](#implementation-plan) are done; step 6, new pieces from the [art requests](#art-requests), waits for the art. The C# generator is in `assets/Scripts/Buildings/Generation/` with unit tests in `tests/HouseGenerator.Tests/`. The piece catalog, the grammar parameters, the paint shader, the `BuildingLot` node with its editor preview, and `ChunkBuildings` with its collision pool are in `assets/Scripts/Buildings/`, `assets/materials/`, and `house_piece_catalog.tres` and `house_style.tres` in `assets/models/Environment/Buildings/`. `HillChunk.tscn` holds 24 lots, and `ChunkCycler` gives every chunk it places new houses (see [Chunk cycling integration](#chunk-cycling-integration)). Two debug scenes use the same nodes: `assets/Scenes/Debug/BuildingLotPreview.tscn` previews ten lots, and `assets/Scenes/Debug/ChunkBuildingsTest.tscn` shows one `HillChunk` with camera views and reseeding (see [Runtime Realization](#runtime-realization)).

![Street preview](images/procedural-houses/street-preview.jpg)
*Prototype render of the HillChunk layout: 12 lots of 8 m per side on the 17° section, run seed 7. The prototype adds a directional light for legibility. The level had no light nodes when this was rendered (see [Lighting and palette](#lighting-and-palette)).*

## Goals and Non-Goals

Goals:

1. Build every house only from the small piece meshes, at designated nodes placed in `HillChunk.tscn`.
2. Make the houses read as San Francisco row houses: bay windows, dentil cornices, garages under bays, stoops, flat roofs with parapets, and houses stepping down the hill.
3. Be deterministic: a seed fully determines a house, so an editor preview, a runtime chunk and a bug report show the same building.
4. Fit the slope: no floating stairs or garages and no gaps between facade and sidewalk. Tolerances are stated and tested.
5. Regenerate on every chunk cycle without creating nodes, within a per-chunk frame budget.
6. Keep collision and pedestrian navigation consistent with the generated geometry.

Non-goals for this phase: interiors, pitched roofs, corner buildings at the intersection, LOD or impostors, and changes to the GLB files. The art changes this design needs are listed under [Art Requests](#art-requests).

## Baseline

The chunk and the code that the design builds on. [Hand-placed houses](#hand-placed-houses) describes the chunk before step 4; the other subsections describe the current code.

### Chunk geometry

| Item | Value | Source |
|---|---|---|
| Street slope | 17° about X; `Street` basis rows (1, 0, 0), (0, 0.956305, −0.292372), (0, 0.292372, 0.956305) | `HillChunk.tscn` |
| Road | x ∈ [−7.9, 7.9] | `street_apron.glb` |
| Sidewalks | 5 m wide, \|x\| ∈ [7.897, 12.897], top at street-local y = 0.679; the road is about 0.5 m lower | `street_apron.glb` |
| Building line | \|x\| = 12.9 (outer sidewalk edge) | derived |
| Sidewalk top at the building line | y = 0.710 − tan 17° · z, for chunk z ∈ [0, 95.6] | derived: 0.679 / cos 17° = 0.710 |
| Intersection | centre (−0.6, −28.9, 109.7); `ChunkBottom` at (0, −29.245, 123.68), where the road of the next chunk continues this one's | `HillChunk.tscn` |

### Hand-placed houses

Before step 4 each chunk held the 20 houses below. Step 4 removed all of them except the corner blocks `House3` and `House15`.

| Nodes | Scene | Placement |
|---|---|---|
| House4 … House13 (10) | `Prefab/House4.tscn` | left, x = −12, z = 7 … 78, yaw +90° |
| House1, House2 | `Prefab/House1.tscn`, `Prefab/House2.tscn` | right, x = 12.3 |
| sf_house1, sf_house3 | `sf_house1.glb` | right, x = 19 |
| sf_house2 | `sf_house2.glb` | left, x = −15.0 |
| house1, house2 | `house1.glb`, `house2.glb`, each with 3 CSG children | right, x = 19 and 17 |
| sf_house4 | `sf_house3.glb`, scale 0.5 | right, x = 13.7 |
| House3, House15 | `Prefab/House3.tscn` (corner block) | x = ±29, z ≈ 90 (intersection corners) |

The 20 instances contain 765 mesh surfaces and 83 579 triangles; CSG nodes are not counted (`inspect_assets.py surfaces`). The two corner blocks account for 300 surfaces and 35 896 triangles. The [MultiMesh class reference](https://docs.godotengine.org/en/stable/classes/class_multimesh.html) states: "Drawing thousands of MeshInstance3D nodes can be slow, since each object is submitted to the GPU then drawn individually."

### Chunk cycling and navigation

- `ChunkCycler.MoveChunk`, `MoveChunkToPosition` and `ResetChunks` place chunks and call `HillChunk.CycleObstacles()` for every placement (`ChunkCycler.cs:173-208`, `:239-265`). Before step 4, `ChunkCycler._Ready` placed nothing; it now gives the starting chunks their houses (`ChunkCycler.cs:96-102`, see [Chunk cycling integration](#chunk-cycling-integration)).
- `MoveChunk` runs from `ChunkTrigger.BodyExited`, inside an `Area3D` signal callback (`ChunkTrigger.cs:77`, `HillChunk.cs:92-97`).
- `CycleObstacles()` returns cars and pedestrians, then requests a navigation rebake (`HillChunk.cs:61-74`). `PedestrianNavigationRegion.Rebake()` defers the bake with `CallDeferred`, so the bake reads the scene as it is at the end of the frame (`PedestrianNavigationRegion.cs:137-154`).
- The bake cuts the collision shapes of nodes in group `PedestrianObstacles` below the chunk out of the sidewalk corridor. It skips disabled shapes, shapes under an `Area3D`, and shapes whose bounds miss the corridor. It reads the geometry of each `Shape3D` resource once per bake (`PedestrianNavigationRegion.cs:242-356`).

### Lighting and palette

- `level.tscn` has one light, the directional light `Sun`, with shadows up to 160 m in two splits. It shines from the azimuth of `light_direction` in the paint shader (see [Shader](#shader)), at an elevation of 42°. The sun in the sky is at 14°; light from that height would leave half of the road in shadow, against none of it at 42° (ray casts against the collision shapes from 660 points in the first chunk, within 5 m of the centre line). The Compatibility renderer adds a light with shadows after sRGB encoding, so it looks brighter than its energy of 0.2 suggests, and brighter than in Forward+. All materials of the level are cel-shaded (see [cel-shading.md](cel-shading.md)).
- The level `Environment` has uniform, slightly blue ambient light, glow, depth fog and an HDR sky, `assets/thirdparty/sky_23_relit.exr`. `tools/bake_relit_sky.py` makes the sky from the painting `sky_23_2k.png`; its colours, sun and rotation are constants in the script.
- The houses were designed before the `Sun` light was added, when the level had only white ambient light and all shading came from the textures. The measurements in [Shading](#shading) and [Performance](#performance) are from that state unless they say otherwise.
- All building pieces use the same 256 × 256 palette image, stored as 15 identical copies in the buildings folder (MD5 `f980947b356c2059f248c4b5497caeed`). The paint shader uses one more copy, `assets/materials/house_palette.png` (see [Shader](#shader)). The image is an 8 × 8 grid of 32 px cells. Every cell is a vertical gradient: each row is uniform and luminance does not increase from top to bottom (64 of 64 cells, `inspect_assets.py palette`). The cell centre holds the base colour.
- `default_cube.glb` and `single_bay.glb` each map every vertex to one UV point near the top-left corner of cell (3, 4), at in-cell offsets (0.021, 0.018) and (0.026, 0.031). Both points sample the near-white top row of the cell, (255, 255, 216), not its base colour #c19671. The palette is imported with mipmaps (`mipmaps/generate=true`), so from mip level 1 up the sample also mixes in texels of the cells above and to the left.

## Piece Catalog

### Convention and adapters

In piece space the origin is at the bottom centre of the piece, on the facade plane z = 0. +Z points to the street, +X runs along the facade and +Y is up. The massing occupies z < 0. glTF, Godot and three.js all use right-handed Y-up axes, so transforms carry over unchanged.

An adapter is the transform from GLB scene space to piece space. A placement is applied as `T(pos) · R_y(yaw) · S(scale) · Adapter · PartTransform`, where `PartTransform` is the mesh node's transform inside the GLB.

| Id | Source (node filter) | Adapter | Bounds in piece space, x / y / z (m) | Triangles | Surfaces | Palette cells |
|---|---|---|---|---|---|---|
| `cube` | `default_cube.glb` | identity; 2 m cube scaled per instance | ±1 / ±1 / ±1 | 12 | 1 | (3,4) |
| `bay` | `single_bay.glb` | T(0, 0, 1) | ±2.0 / 0 … 3.5 / 0 … 1.0 | 10 | 1 | (3,4) |
| `window` | `window_1.glb` (`Sash`, `Glass`) | T(0.5, 0, 0) · R_y(180°) | ±0.55 / −0.055 … 1.980 / 0.002 … 0.102 | 184 + 4 | 2 | (0,0); `Glass` untextured |
| `door` | `door1.glb` | T(0, 0, −1) · R_y(−90°) | −1.0 … 1.002 / −0.626 … 3.5 / −0.42 … 1.546 | 216 | 1 | (3,4), (0,0), (3,0), (6,4) and 11 minor cells |
| `garage` | `garage_with_slope.glb` (`Garage-col`) | T(0, 0.037, −1.581) | ±2.0 / 0 … 3.5 / −1.958 … 0.050 | 212 | 1 | (2,4), (5,3), (6,3) |
| `dentil` | `dentil_molding_straight.glb` | T(0.073, 0.096, 0) · R_y(−90°) | ±1.0 / 0 … 0.251 / −0.397 … 0.173 | 130 | 1 | (0,0) |
| `dentil_small` | `dentil_molding_small.glb` | T(0.073, 0.167, 0) · R_y(−90°) | ±1.0 / 0 … 0.438 / −0.706 … 0.309 | 130 | 1 | (0,0) |
| `fireescape` | `fireescape.glb` | identity | −1.324 … 1.581 / 0.498 … 5.053 / −0.508 … 0.574 | 874 | 1 | untextured |
| `fireescape_top` | `fireescape_2.glb` | identity | −1.324 … 1.581 / 3.709 … 5.053 / −0.508 … 0.574 | 386 | 1 | untextured |

In Godot the mesh nodes are `Cube`, `Wall_003` (bay), `Sash`, `Glass`, `Doorway`, `Garage`, `DentilMolding`, `DentilMolding_001` and `FIreEscape/Mesh_0`; these are the `MeshNode` paths in the catalog. The importer strips the `-col` suffix of `Garage-col` and gives the node a `StaticBody3D` child, which the catalog does not use.

Raw bounds, triangles and materials come from `inspect_assets.py bounds`, palette cells from `inspect_assets.py uv`. Each adapter was checked by rendering its piece against a wall at z = 0 and measuring the result (`render.html?view=catalog`). Despite its name, `dentil_molding_small` has the larger profile of the two moldings.

### Module dimensions

| Module | Value | Derived from |
|---|---|---|
| Storey height | 3.5 m | `single_bay` height, `Garage-col` height, `door1` top above the threshold |
| Bay | 4.0 m at the wall, 2.0 m front face, 1.0 m projection, 45° sides | `single_bay` |
| Window | 1.1 × 2.035 m frame; sill 0.8 m above the storey floor | `window_1`; sill as in the `House1` and `House4` prefabs |
| Entry | 2.0 m wide; landing +0.03 m; treads at −0.09, −0.21 and −0.349 m; plinth down to −0.626 m; stoop projects 1.546 m; door panel 0.42 m behind the facade | `door1` |
| Garage | 4.0 × 3.5 m; door panels 0.29 to 0.31 m behind the facade | `Garage-col` |
| Dentil segment | 2.0 m long | both moldings |
| Fire escape | 2.9 m wide; platform 3.8 m above the origin | `fireescape` |

The prefabs use a 3.3 m storey pitch (`House1.tscn` has bays at y = 4.1 and 7.4). The grammar uses 3.5 m so that bays, garages and doors stack without gaps.

### Pieces not used

- `bay_dentil_molding.glb`: its footprint narrows from 4.06 m at the back to 2.35 m at the front, it is 2.285 m deep, and its sides are about 69° from the wall. It does not fit `single_bay` (45°, 1.0 m deep), so bay cornices are built from three straight dentil segments.
- `driveway-col` and `retainingwall-col` in `garage_with_slope.glb`: the driveway falls 1.26 m over 3.6 m toward the street, so it was made for a lot above the sidewalk. Chunk sidewalks are level across their width, so only `Garage-col` is used.
- The whole-house GLBs (`sf_house*.glb`, `house1.glb`, `house2.glb`) and the four prefabs, which the generated houses replace.

## Building Lots

### BuildingLot node

`BuildingLot : Marker3D`, `[Tool]`, `[GlobalClass]`, is the designated building node, one per house site.

The lot frame has its origin at the centre of the front lot line, at sidewalk grade. +Z points to the street (the facade normal), +X runs along the street and +Y is up. Along the front lot line the sidewalk height is y = tan(GradeDegrees) · x. The node's scale must be 1; otherwise the node shows a configuration warning.

| Export | Type | Default | Meaning |
|---|---|---|---|
| `LotWidth` | float | 8 | Facade width (m), measured horizontally |
| `LotDepth` | float | 10 | Massing depth behind the facade (m) |
| `GradeDegrees` | float | 0 | Sidewalk grade along +X; positive means the sidewalk rises toward +X |
| `Archetypes` | flags | all | Archetypes allowed on this lot |
| `AllowGarage` | bool | true | Allows garage modules |
| `SeedSalt` | int | 0 | Mixed into the lot seed; changes this lot only |
| `LockSeed` | bool | false | Uses `PreviewSeed` at runtime, for a fixed landmark house |
| `PreviewSeed` | int | 1 | Seed of the editor preview |
| `ShowPreview` | bool | true | Builds the preview house in the editor |
| `ShowOutline` | bool | true | Draws the lot outline, grade line and facade plane in the editor, and in a running game when `PreviewInGame` is set |
| `PreviewInGame` | bool | false | Builds the preview house in a running game, for debug scenes |
| `Catalog` | `HousePieceCatalog` | empty | Catalog of the preview; `house_piece_catalog.tres` when empty |
| `Style` | `HouseStyleResource` | empty | Grammar parameters of the preview; `house_style.tres` when empty (see [Style resource](#style-resource)) |

The last five exports are in the inspector group "Preview"; below a `ChunkBuildings` node the chunk's `Catalog` and `Style` apply. `ToLotSpec()` returns the lot as the generator reads it and `ResolveSeed(chunkSeed, lotIndex)` the seed of its house (see [Determinism and Seeding](#determinism-and-seeding)). In the editor the node draws its lot outline, grade line and facade plane, and builds a preview house (see [Editor preview](#editor-preview)).

### HillChunk layout

| Side | Lots | Position | Yaw | GradeDegrees |
|---|---|---|---|---|
| Left (x < 0) | 12 × 8 m | x = −12.9; z = 4, 12, …, 92; y = 0.710 − tan 17° · z | +90°: lot +Z → world +X, lot +X → world −Z (uphill) | +17 |
| Right (x > 0) | 12 × 8 m | x = +12.9; same z and y | −90°: lot +Z → world −X, lot +X → world +Z (downhill) | −17 |

The 24 lots replace the 18 houses that are not on the intersection corners. House3 and House15 stay hand-placed until a corner archetype exists. Lot widths are horizontal, so an 8 m lot measures 8.37 m along the sloped sidewalk. The last lot ends at z = 96, 0.4 m past the end of the slope at z = 95.6. Over that 0.4 m the sidewalk is up to 0.12 m higher than the grade the lot assumes. The facade strips start 0.3 m below the assumed grade, so no gap opens.

## Facade Grammar

### Pipeline

```
BuildingLot (width, depth, grade, constraints) + lot seed
  └─ HouseGenerator.Generate                       plain C#, no engine types
       1. archetype and facade variant
       2. column layout from the downhill end
       3. house parameters
       4. ground storey modules and main floor F1
       5. massing tiles
       6. ground storey pieces
       7. upper storeys
       8. cornice and belt course
  └─ HouseBlueprint: piece placements, collision boxes, paint, metrics
       └─ ChunkBuildings: MultiMesh instances, pooled collision boxes
```

Random numbers are drawn in step order. Changing the order or the number of draws changes every house for a given seed.

The parameters in the tables below are those of `HouseStyle.CreateDefault()`. The game reads them from `house_style.tres`, which holds the same values (see [Style resource](#style-resource)).

![Facade grammar reference lines](images/procedural-houses/facade-diagram.jpg)
*Reference lines of one generated house: two-bay flats on an 11 m lot, 17° grade, seed 4238501877.*

### 1. Archetype and facade variant

A facade variant is a sequence of columns, listed from the downhill end. A variant is eligible when the sum of its column minimum widths is at most the lot width. An archetype is eligible when the lot width is at most its maximum and at least one of its variants is eligible. The archetype is drawn by weight among the eligible ones, then the variant uniformly among that archetype's eligible variants.

| Archetype | Max lot width | Upper storeys | Variants, downhill → uphill | Garage chance | Parapet | Weight |
|---|---|---|---|---|---|---|
| `RowHouse` | 9.5 m | 2–3 | bay · entry | 0.75 | 0–1.2 m | 6 |
| `TwoBayFlats` | 13 m | 2–3 | bay · entry · bay; bay · bay · entry | 0.6 | 0.3–1.2 m | 3 |
| `Apartment` | 20 m | 3–4 | bay · fire · entry · bay; bay · fire · entry · fire · bay | 0 | 0.6–1.5 m | 2 |

Column minimum widths are 4.0 m for a bay, 2.4 m for an entry (door plus 0.4 m) and 3.2 m for a fire column (fire escape plus 0.3 m). With these values an 8 m lot always produces a `RowHouse`, an 11 m lot a `TwoBayFlats` and a 16 to 18 m lot an `Apartment`. A quarter of houses get no parapet; the others get a height drawn uniformly from the archetype's range.

### 2. Column layout

Columns are laid out from the downhill end of the lot, the lower end of the sidewalk; flat lots start from a random end. The slack (lot width minus the sum of the column minimums) is split into piers: n + 1 gaps, at both ends and between columns, with random shares in [0.6, 1.4].

### 3. House parameters

| Parameter | Values |
|---|---|
| Upper storeys | archetype range, uniform |
| Parapet height | see above |
| Depth | `LotDepth` |
| Paint scheme | weighted, see [Paint](#paint) |
| Cornice vertical scale s | 1.0, 1.5 or 2.0 |
| Cornice molding | `dentil` 70%, `dentil_small` 30% |
| Belt course | 50% |
| Paired windows in entry columns | 50%, for columns at least 2.6 m wide |

### 4. Ground storey and main floor

Each column gets one ground module:

| Module | Columns | Base | Top |
|---|---|---|---|
| Garage | bay columns, drawn with the garage chance: on a grade only the downhill-most bay column, on a flat lot any bay column | grade at the column centre | base + 3.5 |
| Entry | entry columns | lowest grade under the column − 0.05 (plinth bottom); threshold = base + 0.626 | threshold + 3.5 |
| Basement | all other bay and fire columns | — | — |

The main floor is **F1 = max(module tops, highest grade under the facade + 0.6)**. The roof line is F1 + 3.5 × upper storeys, with the parapet above it.

Results over 5 000 seeds per lot type (`check.mjs`):

| Lot | Archetype | Garage share | F1 above lowest facade grade, min / mean / max | Pieces per house, min / mean / max |
|---|---|---|---|---|
| 8 m, ±17° | RowHouse | 75% | 5.53 / 5.63 / 5.70 m | 25 / 31.3 / 36 |
| 7 m, 17° | RowHouse | 75% | 5.39 / 5.42 / 5.45 m | 23 / 28.3 / 34 |
| 11 m, 17° | TwoBayFlats | 60% | 5.36 / 6.01 / 6.68 m | 36 / 44.0 / 51 |
| 8 m, flat | RowHouse | 74% | 4.08 m | 25 / 31.3 / 36 |
| 11 m, flat | TwoBayFlats | 84% | 4.08 m | 38 / 46.2 / 53 |
| 16 m, flat | Apartment | 0% | 4.08 m | 63 / 73.1 / 83 |
| 18 m, flat | Apartment | 0% | 4.08 m | 65 / 79.8 / 97 |

On the slope the entry module sets F1: F1 = lowest grade under the entry column + 4.076 m (0.576 m threshold height plus the 3.5 m door storey). The entry column lies uphill of the downhill lot end, so F1 is 5.4 to 6.7 m above the lowest point of the facade. On a grade only the downhill-most bay column may hold a garage, because a garage uphill of the entry would raise F1: its top follows the grade at its centre.

### 5. Massing

The facade between the grade and the roof line is tiled with scaled `cube` instances:

- Tiles are cut around the garage opening (4.0 × 3.5 m) and the door opening (2.0 × 3.5 m above the threshold). The door panel is 0.42 m and the garage panels 0.29 to 0.31 m behind the facade plane, so a single cube would cover them.
- Strips are at most 2.0 m wide. Each strip starts 0.3 m below the lowest grade under it, so the foundation steps with the slope.
- Tiles reach from z = 0 back to z = −LotDepth.
- The parapet is one 0.3 m thick cube on the roof line.

### 6. Ground storey pieces

- Garage: `garage` at (column x, base, 0).
- Entry: `door` at (column x, threshold, 0).
- Basement: windows with their sill at F1 − 3.5 + 0.8 m, two at ±0.9 m in columns at least 3.6 m wide, otherwise one. A window is placed only where its frame clears the grade under it by at least 0.15 m.

### 7. Upper storeys

For each upper storey s, with floor height F1 + 3.5 s:

- Bay column: `bay` at (x, floor, 0); front window at (x, floor + 0.8, 1.0); side windows at (x ∓ 1.5, floor + 0.8, 0.5), yaw ∓45°.
- Entry column: one window at x, or a pair at x ± 0.7.
- Fire column: a pair of windows at x ± 0.7; `fireescape_top` on the first upper storey and `fireescape` above it, at (x, floor − 3.8 + 0.05, 0.53).

### 8. Cornice and belt course

- The cornice sits at the roof line − 0.35 s.
- Flat facade segments between bays get n = round(run / 2.0) segments, each scaled to run / n along X.
- Each bay gets one segment across its 2.0 m front at z = 1.0, and one per side face at (x ∓ 1.5, z = 0.5), yaw ∓45°, scaled to √2 m.
- Belt course: `dentil` across the flat segments at F1 − 0.2, vertical scale 0.8.

### Invariants

`checkBlueprint` in the prototype and `HouseBlueprintValidator` in C# check invariants 1 to 5 for a generated house; the C# unit tests also check invariant 6:

1. Every piece lies within the lot width.
2. The entry plinth reaches the lowest grade under its column, so the stair never floats, and the lowest tread is buried at most 0.6 m.
3. A garage deviates from the grade under its column by at most 0.62 m and does not reach above F1.
4. F1 is at least 0.6 m above the highest facade grade.
5. Every facade point between the grade and the roof line is covered by exactly one massing tile or one opening (sampled every 0.1 m).
6. The same lot and seed produce an identical blueprint.

Result, in the prototype (`check.mjs`) and in the C# tests (`HouseInvariantTests`) alike: no violations in 40 000 houses (8 lot types × 5 000 seeds) and no mismatches in 1 000 regenerations.

![Slope elevation](images/procedural-houses/slope-elevation.jpg)
*Eight 8 m lots on a 17° grade, orthographic elevation, run seed 7.*

![Slope row](images/procedural-houses/slope-row.jpg)
*The same row in perspective: bays, stoops and garage recesses.*

![Flat-lot variants](images/procedural-houses/flat-variants.jpg)
*Flat lots of 8, 11, 16 and 18 m: row houses, two-bay flats with one or two garages, and apartments with fire escapes.*

## Paint

### Schemes

| Scheme | Body cell | Trim cell | Weight |
|---|---|---|---|
| cream | (4,3) #dbbca1 | (0,0) #f5f5f5 | 3 |
| sand | (2,4) #dba580 | (0,0) | 2 |
| peach | (1,4) #f2bfad | (0,0) | 2 |
| butter | (4,2) #f9f4aa | (0,0) | 2 |
| sky | (0,1) #c4ebff | (0,0) | 2 |
| sage | (4,1) #d5eaaa | (0,0) | 2 |
| mist | (0,7) #c7dbe2 | (0,0) | 2 |
| grey | (2,0) #d0d0d0 | (0,0) | 2 |
| lilac | (4,5) #d5b2f7 | (0,0) | 1 |
| rose | (0,2) #fbb7a5 | (0,0) | 1 |
| slate | (2,7) #697d84 | (0,0) | 1 |
| navy | (3,1) #195a7b | (0,0) | 1 |
| brick | (2,2) #af3d1e | (1,0) #e5e5e5 | 1 |
| white | (0,0) #f5f5f5 | (3,0) #b4b4b4 | 1 |

Cells are given as (column, row) of the palette; colours are the cell centres.

Step 5 kept the weights. With the facade shade rows of [Shading](#shading), two adjacent houses on one side of the street look alike (ΔE76 < 10 between their facade colours, ΔE76 as defined there) with probability 0.157 on the lit side and 0.081 on the shaded side: 2.62 of the 22 neighbour pairs per chunk. The similar pairs on the lit side are cream–peach (7.69), peach–rose (5.70), butter–sage (9.95), sky–mist (8.09) and mist–grey (6.51); the shaded side has none, so only equal schemes look alike there. Halving the weights of peach and mist gives 2.44 pairs per chunk, uniform weights give 2.13 but raise the share of the dark schemes (slate, navy, brick) from 13% to 21%. Avoiding look-alike neighbours altogether would need a draw that depends on the neighbouring lot, so a lot's house would no longer depend only on its own seed (see [Determinism and Seeding](#determinism-and-seeding)).

### Shader

All palette-textured pieces use one `ShaderMaterial`, `assets/materials/house_paint.tres` with `house_paint.gdshader`, and one shared copy of the palette texture, `assets/materials/house_palette.png`.

- The shared copy is imported lossless with mipmaps and with 3D detection off (`compress/mode=0`, `mipmaps/generate=true`, `detect_3d/compress_to=0`). The copies extracted from the GLBs are VRAM-compressed (S3TC on desktop). Decoded, such a copy differs from the PNG by up to 16 of 255 per channel (mean 4.6), and by up to 15 at the cell-centre texels that the shade rows sample.
- Per-instance paint goes in `INSTANCE_CUSTOM`: x = body cell, y = trim cell; z and w are reserved, for example for a per-house shade offset. This requires `use_custom_data`. The class reference states that the Compatibility renderer packs each component into 16 bits but does not name the format, so a cell index i is stored as (i + 0.5) / 64 and decoded with floor(value · 64); this stays exact under both half-float and 16-bit normalized storage (`HousePaint`, unit-tested for all 64 cells). `INSTANCE_CUSTOM` is a vertex built-in; it is passed to the fragment stage in a `flat` varying.
- In the fragment stage, the source cell is floor(UV · 8), modulo 8 as the sampler repeats. The uniform bit masks `body_cells` and `trim_cells` select the source cells replaced by the body and the trim cell: bit row · 8 + column, in x for cells 0 to 31 and in y for cells 32 to 63. Defaults: (3,4) → body, (0,0) → trim. Both cells have the same role in every current piece, so one material serves all palette-textured parts. A part that needs other roles gets a `ShaderMaterial` of its own with the same shader, through its catalog material override. All other cells keep their authored texels: door panels, steps, the garage surround and door ((2,4), (5,3), (6,3)).
- Replaced cells are sampled at the cell's horizontal centre and at a shade row, with `textureLod(…, 0.0)`, so texels of neighbouring cells are never mixed in, at any distance. The authored texels are sampled with `texture()` outside any branch, which keeps its implicit derivatives defined.
- The shade row is v = mix(v_lit, v_dark, 0.5 − 0.5 · dot(N, normalize(L))), where N is the world normal, L the uniform `light_direction`, and v_lit and v_dark the uniforms `shade_lit` and `shade_dark`. Under ambient-only lighting this gives facades, side walls and bay faces different tones, and shades the two sides of the street differently, as a sun would. The shader defaults, which `house_paint.tres` does not override, are L = (0.416, 0.174, 0.893), v_lit = 0.30 and v_dark = 0.80 since step 5 (see [Shading](#shading)); step 2 started with L = (0.6, 0.7, 0.4), v_lit = 0.35 and v_dark = 0.75.
- Render values: double-sided (`cull_disabled`), as the imported materials, and metallic 0. The light is cel-shaded by `toon_lighting.gdshaderinc` (see [cel-shading.md](cel-shading.md)). `roughness` 0.4 and `specular` control only the reflection of the sky, which is off (`specular` 0); it was on, with 0.5, before the cel shading.
- The window `Glass` part keeps the material imported with its mesh, which the import settings map to `assets/materials/toon_glass.tres`: albedo 0.906 grey, metallic 1.0, roughness 0.08, as in the GLB, which reflects the sky. The fire escapes use `assets/materials/house_fire_escape.tres` (albedo (0.16, 0.165, 0.17), metallic 0.5, roughness 0.6) in place of their GLB material, which is white and untextured, with metallic 1.0 and roughness 1.0.
- Check in the engine: flat test quads with UVs in cell (3,4), (0,0) and the authored cell (5,3), drawn for all 14 schemes with specular 0 under white ambient light, match the palette texel at the expected shade row within 2.9 of 255 per channel with the step 2 values, and within 2.1 with the step 5 values (42 quads, Compatibility renderer on Mesa llvmpipe).

### Shading

Step 5 set the three shading uniforms from measurements. The play camera looks downhill (+Z). On each side of the street it sees the facades and, of each bay, the front and the angled face that looks uphill. The angled faces that look downhill face away from the camera, except on bays that are less far ahead of it than to its side. The bay front is parallel to the facade and gets the same shade row, so a bay stands out from its facade through the uphill angled face:

| Street side | Facade normal | Visible angled bay face, normal |
|---|---|---|
| x < 0 | +X | (0.707, 0, −0.707) |
| x > 0 | −X | (−0.707, 0, −0.707) |

Colour differences are ΔE76, the Euclidean distance in CIELAB, between palette colours sampled as the shader samples them: at the cell's horizontal centre and the face's shade row, interpolated between texel rows in linear colour space, as the GPU filters the sRGB texture. Criteria:

1. Bay contrast: the facade and the visible angled bay face differ by at least 5, for the 13 coloured schemes on both sides (26 cases). White is reported apart: its cell runs only from L* 100 to 93.
2. Neighbours: the probability that adjacent houses look alike (see [Schemes](#schemes)) does not increase on either side.
3. Street sides: the median difference between a scheme's facades on the two sides stays at least 20, so one side still reads as lit and the other as shaded.
4. 0.2 ≤ v_lit < v_dark ≤ 0.8, away from the ends of the cell gradients: the top row is white (L* 100) in 11 of the 14 body cells, and the bottom row is black (L* 0) in the slate and navy cells.

The search covered azimuths of 30 to 90° from +X toward +Z in steps of 5°, elevations of 0 to 60° in steps of 10°, v_lit from 0.20 to 0.50 and v_dark from 0.55 to 0.80 in steps of 0.05. Of the combinations that meet criteria 2 to 4, azimuth 65°, elevation 0° and 0.30 to 0.80 gave the largest smallest bay contrast, 5.48. The chosen elevation of 10° gives 5.42: at 0° faces pointing up and down, such as the tops and undersides of bays, get the same row (0.55); at 10° the upward faces get 0.507 and the downward faces 0.593. Keeping the median street-side difference at 24, the starting value, would cap the smallest bay contrast at 3.80. Without criterion 2 the best combination is azimuth 70°, elevation 0° and 0.20 to 0.80, with a smallest bay contrast of 7.15, but its look-alike probabilities are 0.195 on the lit side and 0.089 on the shaded side, against 0.157 and 0.081.

| | Step 2 start | Step 5 |
|---|---|---|
| L | (0.6, 0.7, 0.4): azimuth 33.7°, elevation 44.1° | (0.416, 0.174, 0.893): azimuth 65°, elevation 10° |
| v_lit, v_dark | 0.35, 0.75 | 0.30, 0.80 |
| Shade rows, facade / visible bay face, x < 0 | 0.431 / 0.522 | 0.446 / 0.634 |
| Shade rows, facade / visible bay face, x > 0 | 0.669 / 0.691 | 0.654 / 0.781 |
| Bay contrast, smallest / median of 26 | 0.81 (grey, x > 0) / 3.36 | 5.42 (mist, x > 0) / 14.67 |
| Bay contrast below 5 | 16 of 26 cases, 13 of them on the x > 0 side | none |
| Bay contrast of white, smallest | 0.24 | 1.07 |
| Street sides, median difference | 24.02 | 20.78 |
| Look-alike neighbour pairs per chunk | 2.62 | 2.62 |
| Rendered: bay contrast smallest / median; street sides median | 0.69 / 3.36; 23.67 | 5.61 / 14.94; 20.87 |

Other faces: side walls facing uphill (−Z) get row 0.773 and those facing downhill 0.327 (were 0.630 and 0.470), roofs 0.507 (were 0.411).

The rendered values come from flat quads drawn with the paint shader for the 14 schemes and the four faces listed at the start of this section, with specular 0 under white ambient light (Compatibility renderer, Mesa llvmpipe). With the step 5 values, of their 168 channel values, the 163 whose computed value is at least 20 of 255 differ from it by at most 4.08, the 5 darker ones by up to 7.50; the mean difference is 0.56.

![Shading before and after](images/procedural-houses/shading-before-after.jpg)
*`ChunkBuildingsTest.tscn`, chunk seed 1, with the step 2 values (left) and the step 5 values (right). Each side is seen across the street from 1.6 m above the opposite sidewalk, at z = 40. Top: the x > 0 side, in the shade; bottom: the x < 0 side, lit. With the step 2 values, the bays on the x > 0 side differ little from their facades.*

## Determinism and Seeding

- PRNG: xoshiro128**, seeded through splitmix32. `HouseHash.Combine` mixes integers into a seed. Godot's `RandomNumberGenerator` is not used: its class reference states that "the underlying algorithm is an implementation detail and should not be depended upon". A PRNG implemented in the project keeps sequences stable across engine versions and identical between the prototype and the C# code.
- Chunk seed = `HouseHash.Combine(ActiveRunSeed, PlacementIndex)`; lot seed = `HouseHash.Combine(chunk seed, LotIndex, SeedSalt)`. `Combine` takes `uint`; signed values are cast with `unchecked((uint)value)`, which matches the prototype's `v >>> 0`. `RunSeed` is an export on `ChunkCycler`. `ActiveRunSeed` is `RunSeed`, or a seed drawn with `GD.Randi()` at startup when `RunSeed` is 0; the cycler prints it as `Run seed N`, so setting `RunSeed` to N reproduces the run's houses. `PlacementIndex` is a counter in `ChunkCycler` (`_placementIndex`), incremented for every chunk placement: at startup and in `MoveChunk`, `MoveChunkToPosition` and `ResetChunks`; the first placement has index 1. `LotIndex` is the lot's position among the `BuildingLot` children of `ChunkBuildings`. `BuildingLot.ResolveSeed(chunkSeed, lotIndex)` computes the lot seed, or returns `PreviewSeed` when `LockSeed` is set.
- The placement order is deterministic: at startup the chunks in Z order, then the order of the chunk cycles and respawns, so the same run seed and the same sequence of cycles give the same houses. With `RunSeed` 4242 the three starting chunks got chunk seeds 2826923964, 1056158018 and 4227442152 (737, 743 and 733 pieces) in every run made for this document, and the seven cycles of a 1000 m run got the same seven chunk seeds with and without pedestrians.
- A respawn (`ResetChunks`) assigns new placement indices, so it shows new houses. To keep the respawn chunk's houses instead, reuse that chunk's previous index.
- Reference values for the C# port: `HouseRandom(42)` returns 2837322924, 544945897, 479756282, 3500138142 as its first four outputs; `HouseHash.Combine(1, 2, 3)` = 2120372186 (`check.mjs`).
- The C# generator draws its random numbers in the prototype's order and uses the same `double` arithmetic. On the test machine (Linux x64, .NET 8) the two agree bit for bit: the aggregate sums over 22 000 houses in the fixture match exactly. The tests allow a relative difference of 1e-9 in the sums, because `Math.Tan` may differ from V8's in the last bit on other platforms.

## Runtime Realization

### Architecture

```
HillChunk (HillChunk)
├── Buildings (ChunkBuildings)
│   ├── [Houses]           (Node3D)
│   │   └── Cube, Bay, WindowSash, WindowGlass, Door, Garage,
│   │       Dentil, DentilSmall, FireEscape, FireEscapeTop
│   │                      (MultiMeshInstance3D, one per catalog part)
│   ├── LotL00 … LotL11    (BuildingLot)
│   │   └── [Collision]    (StaticBody3D, group PedestrianObstacles)
│   │       └── Box0 … Box3 (CollisionShape3D, each with its own BoxShape3D)
│   └── LotR00 … LotR11    (BuildingLot)
├── HumanNpcSpawner
│   └── NavigationRegion3D (PedestrianNavigationRegion)
└── ...
```

Nodes in brackets are created on the first regeneration as internal children (`InternalMode.Back`) without owner. The scene tree dock does not list them, `GetChildren()` does not return them, and they are never saved; `ChunkBuildings` collects its lots with `GetChildren()` without seeing its `Houses` node.

![Generated chunk](images/procedural-houses/chunk-street.jpg)
*`ChunkBuildingsTest.tscn` in a running game: 24 generated houses on the `HillChunk` lot layout, chunk seed 1, seen from 1.5 m above the road, 1 m into the chunk. The corner blocks at the intersection are the hand-placed `House3` and `House15`.*

### ChunkBuildings

`ChunkBuildings : Node3D`, `[Tool]`, `[GlobalClass]`, holds the houses of one chunk. Its `BuildingLot` children are the lots.

| Export | Type | Default | Meaning |
|---|---|---|---|
| `ChunkSeed` | int | 1 | Seed of the houses built when the node is ready, and of the editor preview |
| `ShowPreview` | bool | true | Previews the houses in the editor |
| `Catalog` | `HousePieceCatalog` | empty | Catalog of the pieces; `house_piece_catalog.tres` when empty |
| `Style` | `HouseStyleResource` | empty | Grammar parameters; `house_style.tres` when empty, and `HouseStyle.CreateDefault()` when that file does not exist either (see [Style resource](#style-resource)) |
| `ObstacleGroup` | string | `PedestrianObstacles` | Group of the lots' collision bodies, the default `ObstacleGroup` of `PedestrianNavigationRegion` |

- The first regeneration collects the `BuildingLot` children in tree order and compiles the catalog with `HousePieceCatalog.GetPartSet()`, which caches the result on the resource, so all chunks share it. It creates the `Houses` node with one `MultiMeshInstance3D` per catalog part through `HousePartBatches`, and, outside the editor, one `HouseCollision` per lot. At runtime the lot list is read only then; lots added later are ignored.
- Outside the editor, `_Ready` calls `Regenerate(ChunkSeed)` unless `Regenerate` has run already. `ChunkCycler` calls `Regenerate` through `HillChunk.RegenerateBuildings` for every chunk placement (see [Chunk cycling integration](#chunk-cycling-integration)).
- `Regenerate(uint chunkSeed)` generates the blueprint of each lot with the seed `lot.ResolveSeed(chunkSeed, lotIndex)`, queues its pieces with `HousePartBatches.AddHouse(blueprint, lot.Transform)`, fits the lot's collision boxes and merges the house's bounds. It then sets the culling box and uploads the instances with `Commit()`. The style resource holds one `HouseGenerator`, which serves all chunks that use the style (without `house_style.tres`, one static generator serves the built-in style), so `Regenerate` must run on the main thread. Once the part buffers and the collision pools have grown, it creates and frees no nodes.
- A lot that no archetype fits keeps no house and no active collision box. The generator's message becomes the lot's configuration warning and is printed when it first appears (`BuildingLot.SetHouseError`). `HasHouse(index)` tells whether a lot got a house. An unusable catalog or style leaves the chunk empty, with the error as a configuration warning of `ChunkBuildings`. Checked in a running game: with `LotR11` 3 m wide, chunk seed 7 gives 727 pieces instead of 760, `HasHouse(23)` is false, the lot has no active box, and its warning reads "No allowed archetype has a facade variant that fits a lot 3 m wide."; back at 8 m, the house and its three boxes return.
- `LastSeed`, `LastPieceCount` and `LastRegenerationUsec` (from `Time.GetTicksUsec()`) describe the last regeneration; `Lots`, `Blueprints`, `Batches` and `Collision` expose its state for debug scenes and tests.

### Instance buffers

- `HousePartBatches` writes the instances of each part into a float array in the layout of `MultiMesh.Buffer`. `Commit()` uploads each part's array with one `Buffer` assignment and sets `visible_instance_count`. This replaces the `SetInstanceTransform` and `SetInstanceCustomData` calls of step 2, about 1 750 interop calls per chunk.
- Layout, checked by reading the buffer back after `SetInstanceTransform` and `SetInstanceCustomData`: per instance, 12 floats for the transform as a row-major 3 × 4 matrix (X.x, Y.x, Z.x, origin.x, X.y, Y.y, Z.y, origin.y, X.z, Y.z, Z.z, origin.z), then 4 floats of custom data when `use_custom_data` is set. The array must hold exactly `instance_count` instances. The class reference does not document the layout.
- An instance transform is lot transform · placement · adapter · part transform, all relative to the `Houses` node. The products use a private 3 × 4 float type instead of `Transform3D`. In a game started from the editor, GodotSharp loads from `GodotSharp/Api/Debug/`, whose `DebuggableAttribute` disables the JIT optimizer, and a `Transform3D` product took 283 ns there against 8 to 15 ns with the Release assembly. With `Transform3D`, writing the instances of a chunk took 930 µs in that configuration; with the private type it takes 146 µs (see [Performance](#performance)). The private type multiplies in the operation order of `Transform3D` and `Basis`: for chunk seeds 1, 2499 and 7, all 15 056, 14 560 and 15 184 buffer floats are bit-identical to the `Transform3D` results, with either GodotSharp assembly.
- Capacity: a part's `instance_count` starts at 0. When a regeneration needs more instances, it grows to 1.25 times the need, which reallocates that buffer. Instances past `visible_instance_count` keep stale data. A part without instances is hidden: a MultiMesh without visible instances still passes culling and counts as a rendered object.
- The culling box (`custom_aabb`) of every part is the union of the house boxes in chunk space: the lot width, from the bottom of the massing collider to 1 m above the parapet top, and from the back of the massing to 2 m in front of the facade (stoops project 1.546 m, cornices rise up to 0.18 m above the roof line). It is set before the upload, so the engine never computes it from the instances. Each part is culled as one object, so culling works per chunk and part.
- Moving a chunk needs no update, because instance transforms are relative to the `Houses` node.

### Collision and pedestrian navigation

Each lot gets a `HouseCollision`: an internal `StaticBody3D` named `Collision` in `ObstacleGroup`, with a pool of `CollisionShape3D` nodes, each with its own `BoxShape3D`. The pool starts with four boxes, the most a house of the default style needs (massing, stoop and two bay stacks), and grows when a blueprint has more colliders. The boxes:

| Box | Extent in lot space |
|---|---|
| Massing | x ±W/2; y from lowest grade − 0.6 up to the roof line; z from 0 to −LotDepth |
| Stoop, one per entry | 2.0 m wide; from the plinth bottom up to the landing; z from 0 to 1.546 |
| Bay stack, one per bay column | 4.0 m wide; from F1 up to the roof line; z from 0 to 1.0 |

An 8 m lot always holds a `RowHouse` with one bay column and one entry, so each house uses three boxes: 72 active boxes of 96 per chunk, 24 massing boxes, 24 stoops and 24 bay stacks.

- Box sizes are set through `BoxShape3D.Size`, never through node scale. The `CollisionShape3D` reference warns: "A non-uniformly scaled CollisionShape3D will likely not behave as expected."
- Unused pool boxes are parked rather than disabled: size 0.01 m, 500 m below the lot. The class reference says `disabled` "should be changed with set_deferred", and regeneration runs inside the `BodyExited` callback. A deferred change could also land after the deferred navigation bake. Parked boxes lie outside every corridor, so the bake skips them.
- Stoops project 1.546 m into the 5 m sidewalk and are cut out of the pedestrian corridor. Massing boxes end at the building line. Bay boxes start at F1, above the agent-height band, so they do not change the corridor. On the slope the corridor of `HillChunk` covers only the right-hand sidewalk (x > 0), so the left-hand stoops do not change it either.

![Collision boxes](images/procedural-houses/chunk-collision.jpg)
*The right-hand houses of chunk seed 1 seen from the left sidewalk, with Godot's visible collision shapes (cyan outlines): one massing box, one stoop and one bay stack per house.*

Checked in `ChunkBuildingsTest.tscn`:

- Physics point queries at the centres of all 72 active boxes find each box. After a regeneration inside an `Area3D.body_exited` callback, which runs during the physics step (`Engine.IsInPhysicsFrame()` returns true; Jolt Physics), all 72 are found again at their new positions, and no error is printed. `MoveChunk` therefore does not need to be deferred.
- The navigation bake counts 25 obstructions with the generated houses, 1 when the lots' bodies are left out of the obstacle group, and 10 with the hand-placed houses that step 4 removed. One of them in each count, here and in the counts below, is a tree that then stood in every chunk; trees are now placed by the obstacle pool ([obstacles.md](obstacles.md)), and the chunk alone counts 24.
- For each right-hand stoop, the distance D from the box centre to the closest point of the navigation mesh (`NavigationServer3D.MapGetClosestPoint`) exceeds half the box diagonal R by at least 0.348 m, over chunk seeds 1, 7, 4242 and 123456789. The distance to the mesh changes by at most the distance moved, so every point of the box is at least D − R from the mesh: no point of a stoop box lies on it.

### Chunk cycling integration

`ChunkCycler` gives a chunk new houses at every placement (step 4):

```csharp
// ChunkCycler
[Export]
public uint RunSeed;

private uint _placementIndex;

public uint ActiveRunSeed { get; private set; }

private void PlaceContent(HillChunk chunk)
{
	_placementIndex++;
	chunk.RegenerateBuildings(HouseHash.Combine(ActiveRunSeed, _placementIndex));
}

// HillChunk
[Export]
public ChunkBuildings Buildings;

public void RegenerateBuildings(uint chunkSeed)
{
	Buildings?.Regenerate(chunkSeed);
}
```

- `ChunkCycler._Ready` sets `ActiveRunSeed` (see [Determinism and Seeding](#determinism-and-seeding)), then calls `PlaceContent` for each chunk of the pool in Z order. Each navigation region's initial bake is deferred to later in the same frame, so it includes the houses.
- `MoveChunk`, `MoveChunkToPosition` and `ResetChunks` call `PlaceContent(chunk)` immediately before `chunk.CycleObstacles()`, so the rebake requested there reads the new collision boxes. `ChunkBuildingsTest.Reseed` uses the same order. `ResetChunks` places every chunk again, so a respawn shows new houses on all chunks.
- `HillChunk.tscn` has a `Buildings` node (`ChunkBuildings`) with the 24 lots of the [HillChunk layout](#hillchunk-layout), and the chunk's `Buildings` export points to it. The 18 hand-placed houses that the lots replace, and the resources only they used, are removed. `RegenerateBuildings` does nothing while the export is empty.
- `ChunkBuildings._Ready` builds the houses of `ChunkSeed` unless `Regenerate` has run already, so a chunk without a cycler shows houses, as in `ChunkBuildingsTest.tscn`. In `level.tscn` the chunks are children of the cycler's node, `HillChunks`, and Godot readies children before their parent: before the `Regenerate` check existed, the three chunks ended with the cycler's chunk seeds, so their own build had run first. Every chunk is therefore built twice at startup, with `ChunkSeed` and by `PlaceContent`; the second build took 0.81 to 1.26 ms per chunk (see [Level startup](#level-startup)). A chunk that becomes ready after the cycler, for example one that follows the cycler's node in tree order, keeps the cycler's houses. Checked by moving the three chunks of `level.tscn` behind the cycler's node, as children of the level root, before adding the level to the tree: with `RunSeed` 4242 they keep chunk seeds 2826923964, 1056158018 and 4227442152; with the `Regenerate` check removed from `_Ready`, all three showed chunk seed 1 instead.

Checked in `level.tscn` with Godot 4.6 .NET, the Compatibility renderer and Mesa llvmpipe. A probe moved the player down the street at 15 m/s, one step per physics frame, with the player's own physics off, so that the chunk triggers cycle the chunks as in a run:

- Houses change on every cycle. Over 1 000 m with `RunSeed` 4242, the three starting placements and the seven cycles gave ten distinct chunk seeds with 733 to 764 pieces per chunk; the cycles: 2473392200, 2344394849, 481396600, 3172579500, 4008672200, 3090007074 and 3336540662.
- Navigation. With pedestrians and traffic on, the probe waited 30 s, drove 1 000 m and then triggered a respawn. After each of the 13 placements (3 at startup, 7 cycles, 3 at the respawn) the rebake of the placed chunk counted 25 obstructions, as in `ChunkBuildingsTest.tscn`, and each of its 12 right-hand stoops lay off the navigation mesh by D − R ≥ 0.335 m (`RunSeed` 4242) and ≥ 0.339 m (`RunSeed` 99), with D and R as in [Collision and pedestrian navigation](#collision-and-pedestrian-navigation). The respawn gave all three chunks new chunk seeds.
- Pedestrians walk around the stoops. In the same two runs, the horizontal distance from each walking pedestrian to the footprint of every house collision box that overlaps the 2 m above the pedestrian was recorded every physics frame: 15 pedestrians and 57 166 samples in one run, 15 and 54 594 in the other. No sample lay inside a footprint; the smallest distances, 0.589 m and 0.596 m, were to stoops. The height condition leaves out the bay stacks, which project 1.0 m over the sidewalk from F1 up.
- Physics errors. Jolt Physics printed `Condition "ref_count <= 0" is true` (`jolt_area_3d.cpp:159`, in `_flush_events`) in 6 of 20 runs before step 4 and in 4 of 20 runs after it (30 s with pedestrians and traffic, then 1 000 m). It did not occur in 900 fast chunk cycles after step 4, 300 each without pedestrians and traffic, with pedestrians only and with traffic only, nor in two 3 000 m runs with 23 cycles each. The error predates the houses; its cause was not investigated.
- `ball_level.tscn` assigns no `playerController` to its cycler, so `ChunkCycler._Ready` throws a `NullReferenceException` where it subscribes to `PlayerRespawned`, as it did before step 4. `PlaceContent` runs before that line, so its three chunks still get houses (720, 724 and 727 pieces, three chunk seeds).
- Editor: with `HillChunk.tscn`, `level.tscn` or `ChunkBuildingsTest.tscn` open, each chunk previewed its 24 lots with 10 part nodes and 1 005 instances (749 pieces, `ChunkSeed` 1), without configuration warnings. The committed scenes and the catalog are as the editor saves them: saving them again changed no byte.

![Level before step 4](images/procedural-houses/level-before.jpg)
*`level.tscn` before step 4, 60 m into the run, HUD hidden: the hand-placed houses.*

![Level after step 4](images/procedural-houses/level-after.jpg)
*The same view after step 4, `RunSeed` 4242: generated houses on the lots. The corner blocks at the intersection, `House3` and `House15`, are hand-placed in both images.*

### Editor preview

`BuildingLot` is a `[Tool]` script. In the editor, and in a running game when `PreviewInGame` is set, it builds a preview of its house with the realization code that `ChunkBuildings` uses:

- `HousePieceCatalog.GetPartSet()` instantiates each source scene once and returns a `HousePartSet`: per part, the mesh, the transform adapter · node transform and the material. The set stays cached until the catalog, one of its pieces or one of their parts emits `changed`.
- `HousePartBatches` creates one `MultiMeshInstance3D` per part. Parts whose material has the shader of the catalog's paint material get custom data (`HousePart.UsesPaint`). `AddHouse(blueprint, lotTransform)` queues the placements; `Commit()` uploads them, one buffer per part (see [Instance buffers](#instance-buffers)). The preview therefore takes paint from `INSTANCE_CUSTOM`, as the runtime does. This replaces the shader variant with per-instance uniforms planned before step 2, which would have needed a second paint path.
- The preview nodes are internal children of the lot (`InternalMode.Back`) without owner. The scene tree dock does not list them, `GetChildren()` does not return them, and `PackedScene.Pack` leaves them out, so they are never saved.
- A change to an export that the preview reads (all but `SeedSalt` and `LockSeed`), and a `changed` signal of the catalog or the style, queue a deferred rebuild; changes made before it runs share one rebuild. Entering the tree also queues one.
- The editor reloads the C# assembly when it is rebuilt, also by `dotnet build` outside the editor. The serialization code that Godot's source generators emit restores the script's fields of Godot types, such as `_previewRoot` and `_outline`, but not the others, such as `_batches`, and it calls the export setters, which queue a rebuild. That rebuild therefore frees the children of the preview root, not the nodes listed in `_batches`. The `changed` connections between catalog, pieces, parts and lots use callables made from an object and a method name. These compare equal across a reload, unlike callables made from delegates, so the setters that the reload calls find the connection and do not add a second one. The reload restores string fields that were null as empty strings, because a Variant string cannot be null; the error fields of `BuildingLot` and `ChunkBuildings` therefore count an empty string as no error. The checks compared with null until step 5, whose editor check found `ChunkBuildings` and each of its lots showing empty configuration warnings after a reload.
- The house seed is `PreviewSeed`, the seed `ResolveSeed` returns at runtime when `LockSeed` is set. The style is `Style`, or `house_style.tres` when it is empty (see [Style resource](#style-resource)).
- Errors appear as a configuration warning on the node and, when an error first appears or changes, as a warning in the output: a lot that no archetype fits, an invalid lot, a missing catalog, a catalog entry that names a missing node or material, or an unusable style. The house is hidden while the error lasts; the outline stays.
- The outline is an `ImmediateMesh` drawn with the depth test: the lot outline at grade (yellow), the grade line (red) and a facade frame three storeys high (blue). It is lifted 0.03 m off the ground and moved 0.05 m off the facade and the back wall, so the house does not hide it where they coincide.

The debug scene `assets/Scenes/Debug/BuildingLotPreview.tscn` has flat lots of 8, 11, 16 and 18 m and six 8 m lots on a 17° slope, under the level's environment. Its lots set `PreviewInGame`; while it runs, Space draws new seeds.

![Editor preview](images/procedural-houses/editor-preview.jpg)
*The debug scene in the Godot 4.6 editor with the Compatibility renderer: flat lots of 8, 11, 16 and 18 m, preview seeds 1 to 4.*

`ChunkBuildings` is also a `[Tool]` script and previews its whole chunk: in the editor it builds the houses of `ChunkSeed` into its `Houses` node with `Regenerate`, without collision bodies. A lot below a `ChunkBuildings` node builds no preview of its own and only draws its outline. A rebuild of the chunk preview is queued, deferred as for the lots, by a change of `ChunkSeed`, `ShowPreview`, `Catalog` or `Style`, a `changed` signal of the catalog or the style, a change of a lot's exports or transform, a lot entering or leaving the tree, and a change of the lots' order, which enters their seeds. Lot errors appear on the lot, catalog and style errors on `ChunkBuildings`. The C# assembly reload is handled as for the lots: `CreateBatches` frees the children of the restored `Houses` node, and a `Houses` node left without a reference by an earlier script instance is freed.

Checked in the editor with `ChunkBuildingsTest.tscn` open, with a probe that printed the preview state every second:

- The chunk preview held 10 part nodes with 1 005 instances (749 pieces, chunk seed 1). The lots had no previews of their own and drew 24 outlines; no collision body existed. `ChunkSeed` = 7 rebuilt it with 1 012 instances (760 pieces).
- A 3 m wide `LotR11` showed its configuration warning and lost its house (967 instances); restoring the width restored it. `ShowPreview` hid and showed the houses.
- Removing `LotL00` rebuilt the preview for 23 lots, and adding it back at index 0 restored the 1 012 instances. Moving `LotR00` to index 0 changed the cube buffer (compared by hash), and moving it back restored it.
- A catalog part naming a missing mesh node hid the houses with the warning "Piece Cube: res://assets/models/default_cube.glb has no MeshInstance3D with a mesh at "Missing"." on `ChunkBuildings`; correcting it showed them again.
- After a rebuild of the C# assembly while the editor was open, the chunk held one `Houses` node with 10 part nodes and one connection to the catalog's `changed` signal, and `ChunkSeed` = 9 rebuilt the preview (1 014 instances).

### Style resource

`HouseStyleResource : Resource`, `[Tool]`, `[GlobalClass]`, holds the grammar parameters of `HouseStyle` for tuning in the inspector (step 5). `assets/models/Environment/Buildings/house_style.tres` holds the values of `HouseStyle.CreateDefault()`, as listed in [Facade Grammar](#facade-grammar) and [Paint](#paint).

| Property | Inspector group | Content |
|---|---|---|
| `Archetypes` | — | `ArchetypeStyleResource` entries: `Archetype`, `MaxWidth`, `MinUpperStoreys`, `MaxUpperStoreys`, `Variants`, `GarageChance`, `MinParapet`, `MaxParapet`, `Weight` |
| `BayColumnWidth`, `EntryColumnWidth`, `FireColumnWidth`, `MinPierShare`, `MaxPierShare` | Columns | column minimum widths and the range of the pier shares ([2. Column layout](#2-column-layout)) |
| `NoParapetChance`, `SmallDentilChance`, `BeltCourseChance`, `PairedWindowsChance`, `CorniceScales` | Details | the chances and cornice scales of [3. House parameters](#3-house-parameters) |
| `PaintSchemes` | Paint | `PaintSchemeResource` entries: `Name`, `Body` and `Trim` (palette cells as (column, row)), `Weight` |

- A facade variant is text: column names separated by commas or white space, such as "Bay, Entry, Bay". The names are those of `ColumnKind` (`Bay`, `Entry`, `Fire`), in any letter case (`HouseStyle.ParseColumns` and `FormatColumns`).
- The order of the entries matters: the weighted draws walk the lists in order, so reordering archetypes or paint schemes changes the houses of a seed.
- `ChunkBuildings.Style` and, for a lot outside a chunk, `BuildingLot.Style` select the style. When the export is empty, `HouseStyleResource.OrDefault` loads `house_style.tres` (`DefaultPath`); when that file does not exist either, `GeneratorFor` returns a generator for `HouseStyle.CreateDefault()`.
- `GetGenerator` builds a `HouseStyle` from the properties (`ToStyle()`) and a `HouseGenerator`, whose constructor validates the style (`HouseStyle.Validate()`), and caches the generator on the resource. The setters emit `changed`, the style forwards the `changed` signals of its entries, and each `changed` drops the cached generator. In the editor the chunks and lots that use the style rebuild their previews, as for the catalog.
- A style that cannot drive the generator, because of an empty entry, an unknown column name or values that `Validate()` rejects, leaves the chunk without houses and active collision boxes. The message, prefixed with the style's path, is a configuration warning of `ChunkBuildings`, for example `House style res://assets/models/Environment/Buildings/house_style.tres: RowHouse, variant 0: Unknown column "Door"; use Bay, Entry, Fire.`; a lot outside a chunk shows it on the lot. The style caches only its generator, which an assembly reload drops, and not the message, which the reload would turn from null into an empty string.
- Archetype weights and detail chances keep the prototype's values. All 24 lots of `HillChunk` are 8 m wide, where only `RowHouse` fits (two-bay flats need 10.4 m), so the archetype weights do not affect the game. Step 5 defined no criterion for the detail chances. For the paint weights see [Schemes](#schemes).

Property defaults: the editor takes the default value of a C# script property from the initializer of its field or property; a value assigned in a constructor is invisible to it. When saving, the editor leaves out every property whose value equals that default. The first version of `HouseStyleResource` assigned its scalars in the constructor, so the editor took 0 and an empty array as their defaults: a style saved with `NoParapetChance` = 0 had no `NoParapetChance` line and loaded back with 0.25. The fields are now initialized from a `HouseStyle` with its default values. `house_style.tres`, as the editor saves it, therefore lists only the archetypes and paint schemes, and a value of 0 saves and loads back as 0. For all 53 exported properties of the eight scripts with exports in `assets/Scripts/Buildings/`, the editor's default equals the value of a new instance.

Checked with Godot 4.6 .NET, the Compatibility renderer and Mesa llvmpipe:

- Parity: two chunks were regenerated for 200 chunk seeds each, the `HillChunk` lots (24 lots of 8 m) and a test chunk of 16 lots of 5 to 22 m, flat and sloped, with different archetype masks and garage flags, on which every archetype and facade variant is eligible. A SHA-256 digest covered the visible instance data of every part, the lot warnings, the house flags and the collision boxes. The digests are the same with `house_style.tres` and with the file removed, that is with `HouseStyle.CreateDefault()`: 150 095 pieces in 4 800 houses for the `HillChunk` lots, 152 470 pieces in 2 800 houses for the test chunk, whose 5 m and 22 m lots fit no archetype. With one paint scheme's weight raised to 40, both digests change and the piece counts stay. The 95 properties of the saved style and its entries equal those of a new resource after `ResetToDefault()`.
- Editor, `ChunkBuildingsTest.tscn`: the chunk preview held 1 005 instances (749 pieces). The style's `changed` signal had one connection, to the chunk, and the first archetype and first paint scheme one each, to the style. Raising the first paint scheme's weight to 40, or `BayColumnWidth` by 0.25 m, rebuilt the preview with a different instance buffer (compared by hash); restoring the value restored the hash. The variant "Bay, Door", and `MinPierShare` = 2 above `MaxPierShare`, removed all houses and showed the error on `ChunkBuildings` and none on the lots; restoring the value restored the houses. After a rebuild of the C# assembly the chunk showed the same hash without configuration warnings, each connection existed once, and a weight change rebuilt the preview.
- Editor, `BuildingLotPreview.tscn`: the ten lots outside a chunk held 593 instances, and the style's `changed` signal had ten connections, one per lot. The same edits rebuilt all ten previews; the two errors hid all ten houses and showed the error on each lot.
- Saving the style from the editor twice gave the same bytes; `house_style.tres` is that file.
- `level.tscn` with `RunSeed` 4242 gives the three starting chunks the chunk seeds and piece counts of step 4 (see [Determinism and Seeding](#determinism-and-seeding)).

## Performance

| Per chunk | Hand-placed, 20 houses | Generated, 24 lots of 8 m |
|---|---|---|
| Draw calls of the houses, in four views | 109 to 471, plus the corner blocks | 8, plus the corner blocks |
| Triangles at full detail | 83 579, of which 35 896 in the corner blocks | 83 614 for chunk seed 1; plus 35 896 for the corner blocks |
| Pieces | — | 749 for seed 1; 705 to 799 over 500 seeds |
| Collision boxes | not counted | 72 active of 96 |
| Regeneration | — | 0.41 ms mean, 0.76 ms max (optimized); 0.59 ms mean, 1.0 ms max (Debug); in the level 0.81 to 2.06 ms, median 1.05 ms (Debug) |
| Nodes created per regeneration | — | 0 after the first |

Along a 1 000 m run of the level, the mean draw calls of the whole frame fall by about half (see [Along the run](#along-the-run)).

### Measured in the engine

Setup: `ChunkBuildingsTest.tscn` with pedestrians off, chunk seed 1, 1280 × 720; Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe under Xvfb, a 4-core 2.1 GHz Xeon. Draw calls, objects and primitives come from the rendering monitors (`Performance.Monitor.RenderTotal*InFrame`) and were identical in repeated runs. The views are the four cameras of the scene (keys 1 to 4): the start and the middle of the run at street level, an overview from above the chunk start, and the right-hand facades from the left sidewalk. "No houses" is the generated chunk with its `Houses` node hidden, which keeps the corner blocks; the last two rows subtract it.

| Draw calls | View 1 | View 2 | View 3 | View 4 |
|---|---|---|---|---|
| Hand-placed houses (the chunk before step 4) | 770 | 436 | 807 | 193 |
| Generated houses | 344 | 335 | 344 | 60 |
| No houses, corner blocks kept | 336 | 327 | 336 | 52 |
| Hand-placed houses alone | 434 | 109 | 471 | 141 |
| Generated houses alone | 8 | 8 | 8 | 8 |

- The generated houses take one draw call per part with instances: 8 for 24 row houses, 10 when fire escapes occur, which 8 m lots never have. Objects equal draw calls in every view. The draw calls of the whole frame drop by 55%, 23%, 57% and 69%.
- A MultiMesh "can draw thousands of instances with a single draw call" (class reference). Shadow passes of a light draw the instances again (see [Along the run](#along-the-run)).

Triangles:

- At full detail the houses of seed 1 have 83 614 triangles: the index-array triangles of each part mesh times its visible instances (cube 12 × 210, bay 10 × 60, window sash 184 × 256, window glass 4 × 256, door 216 × 24, garage 212 × 16, dentil 130 × 135, dentil_small 130 × 48). The 18 hand-placed houses they replace have 47 683 (see [Hand-placed houses](#hand-placed-houses)). The prototype gives a mean of 83 028 and a maximum of 89 478 per chunk.
- With LOD disabled (`mesh_lod_threshold` = 0) the primitives monitor counts exactly these numbers, part by part (each part hidden in turn).
- With LOD enabled, the default, the monitor counts a MultiMesh drawn through the LOD path as a single instance: door 216, garage 212, dentil 130 and dentil_small 130 primitives, whatever their instance counts. The generated houses therefore read 51 936 primitives in every view. With the camera moved back and up along the street, 15 to 615 m before the start of the chunk, the door's count stays at 216 up to 165 m and drops to 154 from 315 m on: the monitor reports the per-instance triangles of the LOD in use. A MultiMesh uses one LOD for all its instances, chosen from its culling box, which spans the whole chunk; in all four views the parts drew at full detail. The window sash stays at 184 triangles per instance at every distance, so it has no LOD in use.
- Disabling LOD changes 95 of 921 600 pixels in view 1 and none in view 4.
- Windows (sash and glass) make up 58% of the full-detail triangles and dentil moldings 28%. A lower-detail window sash is the main lever if the triangle count needs to come down.

Regeneration time, from `LastRegenerationUsec`, over 500 chunk seeds (2000 to 2499), after 1.5 s of warm-up regenerations so that the tiered JIT has replaced its first-tier code:

| Configuration | Mean | Median | 95th percentile | Max |
|---|---|---|---|---|
| Debug assembly, Debug GodotSharp: a game started from the editor | 586 µs | 587 µs | 640 µs | 1 011 µs |
| Optimized assembly (`-p:Optimize=true`), Release GodotSharp: as in an exported game | 413 µs | 412 µs | 443 µs | 759 µs |

A second run of the Debug configuration gave a mean of 622 µs, a median of 613 µs, a 95th percentile of 680 µs and a maximum of 994 µs. Mean cost of each step over 300 seeds:

| Step | Debug | Optimized |
|---|---|---|
| 24 blueprints (`HouseGenerator.Generate`) | 91.5 µs | 26.3 µs |
| Instance transforms and paint (`AddHouse`) | 146.3 µs | 32.3 µs |
| Culling box and upload (`SetCustomAabb`, `Commit`) | 27.3 µs | 21.6 µs |
| 72 collision boxes (`HouseCollision.Apply`) | 295.1 µs | 308.5 µs |

- The collision boxes take 53% of the time in the Debug configuration and 79% in the optimized one. Their cost lies in the engine: it does not change with the C# configuration.
- Regenerating once per physics frame while the scene renders, the regeneration took a median of 974 µs (Debug) and 714 µs (optimized). The rest of that physics iteration, up to the next process frame, took a median of 93 µs and 84 µs longer than in iterations without a regeneration: 1 030 against 937 µs, and 1 052 against 968 µs.
- The first regeneration of a chunk, which also creates its nodes and, for the first chunk, compiles the catalog, took 2.5 to 3.9 ms.
- Over the 500 seeds a chunk had 705 to 799 pieces, 748.8 on average; the prototype gives a mean of 750 and a maximum of 788 over its 500 seeds. From the capacities set by seed 1 (cube 263, bay 75, window sash and glass 320 each, door 30, garage 20, dentil 169, dentil_small 60), three parts grew during the warm-up regenerations or at the first seed of the series, to garage 28, dentil 214 and dentil_small 113, identically in three runs of 2 427 to 3 392 warm-up regenerations. No part grew during the remaining 499 seeds.
- The target of 2 ms per chunk on the main thread is met in this scene: the slowest regeneration took 1.0 ms in the Debug configuration and 0.76 ms in the optimized one. In the level one regeneration took 2.06 ms (see [Along the run](#along-the-run)).

### Along the run

Setup: `level.tscn` at 1280 × 720 on the machine and renderer above, Debug assemblies. The probe of [Chunk cycling integration](#chunk-cycling-integration) moved the player 1 000 m down the street at 15 m/s and read the rendering monitors in every rendered frame (714 to 944 frames per run). "Before" is the commit before step 4, "after" this step with `RunSeed` 4242. `HumanNpcSpawner` and `TrafficSpawner` draw spawn intervals and speeds from a `RandomNumberGenerator` that they do not seed, so the rows with pedestrians and traffic compare runs with different pedestrians and cars.

| Per frame, 1 000 m | Before: mean / median / 95th percentile / max | After: mean / median / 95th percentile / max | Change of the mean |
|---|---|---|---|
| Draw calls, no pedestrians or traffic | 1 220 / 1 204 / 1 963 / 2 388 | 597 / 687 / 1 030 / 1 044 | −51% |
| Objects, no pedestrians or traffic | 1 378 / 1 362 / 2 121 / 2 547 | 755 / 845 / 1 188 / 1 203 | −45% |
| Primitives, no pedestrians or traffic | 132 686 / 133 058 / 203 377 / 238 503 | 169 892 / 184 574 / 266 150 / 271 852 | +28% |
| Draw calls, with pedestrians and traffic | 1 287 / 1 289 / 2 057 / 2 388 | 656 / 733 / 1 043 / 1 096 | −49% |
| Objects, with pedestrians and traffic | 1 445 / 1 447 / 2 215 / 2 547 | 814 / 891 / 1 201 / 1 254 | −44% |
| Primitives, with pedestrians and traffic | 149 346 / 150 708 / 220 147 / 238 503 | 186 709 / 198 967 / 269 222 / 285 804 | +25% |

- Averaged over each 25 m of the run, draw calls without pedestrians or traffic were 2 327 before and 1 042 after over the first 25 m, and 841 to 1 541 before and 381 to 699 after from 200 m on. With pedestrians and traffic: 2 331 and 1 042 over the first 25 m, 888 to 1 565 and 429 to 752 from 200 m on.
- Two 3 000 m runs after step 4 at 640 × 360 (`RunSeed` 99, 23 cycles each) kept the same level: draw calls mean 568, 95th percentile 700, max 1 044 without pedestrians or traffic; mean 624, 95th percentile 761, max 1 099 with them.
- With the `Sun` light, added later, the whole frame has about twice the draw calls: 1 782 against 920 on average, and 548 000 against 243 000 primitives, over four frames of a ride with pedestrians and traffic (at 2, 6, 11 and 17 s, `RunSeed` 777). With its shadows off, the draw calls are those without the light (1 043 at 2 s).
- Primitives rise. The generated houses of a chunk have 83 614 triangles at full detail (chunk seed 1) against 47 683 for the 18 hand-placed houses they replace (see [Measured in the engine](#measured-in-the-engine)).
- In the level a placement's regeneration (`LastRegenerationUsec`), inside the chunk trigger's `BodyExited` callback, took 0.81 to 2.06 ms over the 14 cycles of the two 1 000 m runs, median 1.05 ms. In `ChunkBuildingsTest.tscn` a regeneration in every physics frame of a rendering scene took a median of 0.97 ms with the same assemblies. One regeneration of the 14 exceeded the 2 ms target, by 0.06 ms. The optimized assemblies were not measured in the level.

### Level startup

Startup of `level.tscn` in a probe that loads the scene, instantiates it, adds it to the tree and waits two frames; 1280 × 720, Debug assemblies, four runs each:

| Phase | Before step 4 | After step 4 |
|---|---|---|
| Load | 269 to 351 ms | 254 to 337 ms |
| Instantiate | 53 to 83 ms | 56 to 60 ms |
| Add to the tree (all `_Ready` calls, house builds included) | 75 to 117 ms | 169 to 210 ms |
| First two frames | 274 to 334 ms | 338 to 693 ms |
| Total | 693 to 885 ms, median 731 ms | 862 to 1 180 ms, median 980 ms |

- After step 4 the second build of each chunk, by `PlaceContent`, took 0.81 to 1.26 ms.
- A second probe split the cost of the houses, three runs: loading the catalog with its source scenes took 88 to 94 ms, and adding one `HillChunk` alone took 92 to 94 ms, of which 36 to 37 ms were its first build: the first use of the generator code, the catalog compile and the creation of the chunk's nodes. Added afterwards, the level took 48 ms to add to the tree. The catalog load and the first use of the generator occur at the first build; chunk cycles and respawns reuse the loaded catalog and the chunks' nodes.
- The longer first two frames were not broken down further.

### Prototype statistics

Instances per part over 500 run seeds (`chunkstats.mjs`):

| Part | Mean | Max |
|---|---|---|
| cube | 215.7 | 233 |
| window (sash and glass) | 252.2 | 286 |
| dentil | 136.6 | 177 |
| dentil_small | 43.7 | 84 |
| bay | 60.0 | 67 |
| door | 24.0 | 24 |
| garage | 17.9 | 23 |
| fireescape, fireescape_top | 0 | 0 (8 m lots hold only row houses) |

- Measured for the blueprints alone, outside Godot: 33 µs per chunk (24 lots of 8 m on ±17°, mean 750 pieces), 1.4 µs per house; Release build, .NET 8, one thread of a 2.1 GHz Xeon.
- Measured for the editor preview, Debug build in Godot on the same machine: the catalog compiles in 8.3 ms on first use. The first build of a lot takes 0.14 to 0.58 ms, node creation included; the first lot of a run takes 23 ms, one-time costs included. A warm rebuild takes 0.07 to 0.2 ms per house of 26 to 94 pieces, generation and `MultiMesh` writes included (step 2, with `SetInstanceTransform` calls).

### Open points

- The level takes longer to start: a median of 980 ms against 731 ms (see [Level startup](#level-startup)). Loading the catalog takes 88 to 94 ms and the first build 36 to 37 ms, both before the first chunk shows houses; the longer first two frames were not broken down.
- In the level one regeneration of 14 took 2.06 ms with the Debug assemblies, above the 2 ms target; the optimized assemblies, as in an exported game, were not measured there.
- A MultiMesh is one object for the maximum-lights-per-object limit (class reference). This does not matter while the level has one light, but must be revisited if street lights are added.

## Data Types

Generator code without engine types, in namespace `HillBomb3d.Buildings.Generation` (`assets/Scripts/Buildings/Generation/`):

| Type | Kind | Content |
|---|---|---|
| `HouseHash` | static class | `Combine` for 1 to 4 values or a span; `SplitMix32` |
| `HouseRandom` | struct | xoshiro128** state; `NextUInt`, `NextDouble`, `Range`, `RangeInt`, `Chance`, `Index` and `WeightedIndex`, each with the draws of its prototype counterpart. A mutable struct: pass it by reference |
| `HouseModules` | static class | measured module dimensions |
| `HouseStyle`, `ArchetypeStyle`, `PaintScheme`, `PaletteCell` | classes, struct | grammar parameters as plain data. `HouseStyle.CreateDefault()` returns the prototype's values; `Validate()` rejects data the generator cannot use; `ParseColumns` and `FormatColumns` convert a facade variant from and to text |
| `LotSpec` | readonly struct | width, depth, grade, `ArchetypeMask`, `AllowGarage`; `GroundAt(x)` |
| `HouseGenerator` | class | holds a style and scratch buffers; one instance per thread |
| `HouseBlueprint` | class | the drawn parameters, F1, roof line, top and bottom; lists of columns, ground modules, openings, pieces and colliders |
| `PiecePlacement`, `BoxCollider`, `FacadeColumn`, `GroundModule`, `FacadeRect` | readonly structs | blueprint elements |
| `PieceId`, `PieceRole`, `ColumnKind`, `GroundModuleKind`, `ColliderKind`, `HouseArchetype`, `ArchetypeMask` | enums | |
| `HouseBlueprintValidator` | static class | invariants 1 to 5; a port of `checkBlueprint` |
| `HousePaint` | static class | `EncodeCell`, `DecodeCell`: a palette cell as an `INSTANCE_CUSTOM` component, (index + 0.5) / 64 (see [Shader](#shader)) |

```csharp
public sealed class HouseGenerator
{
	public HouseGenerator(HouseStyle style);

	// Clears result and fills it. Throws ArgumentOutOfRangeException for an
	// invalid lot and ArgumentException when no allowed archetype fits it.
	public void Generate(in LotSpec lot, uint seed, HouseBlueprint result);
}

public readonly struct PiecePlacement
{
	public PieceId Piece { get; }
	public PieceRole Role { get; }    // Detail, Massing or Parapet
	public double X { get; }          // lot space, metres
	public double Y { get; }
	public double Z { get; }
	public double Yaw { get; }        // radians about +Y
	public double ScaleX { get; }
	public double ScaleY { get; }
	public double ScaleZ { get; }
}

public readonly struct BoxCollider
{
	public ColliderKind Kind { get; } // Massing, Stoop or BayStack
	public double CenterX { get; }
	public double CenterY { get; }
	public double CenterZ { get; }
	public double SizeX { get; }
	public double SizeY { get; }
	public double SizeZ { get; }
}
```

- Values are `double`, as in the prototype, so both produce the same numbers. `HousePartBatches` and `HouseCollision` convert them to `float` when they write transforms and box sizes.
- A blueprint is reused: `Generate` clears and refills its lists. Generation allocates nothing once the lists and the generator's buffers have grown (test `GenerationAllocatesNothingOnceWarm`).
- `LotSpec` holds the `BuildingLot` exports the grammar reads. `SeedSalt`, `LockSeed` and `PreviewSeed` only select the seed and stay outside the generator.

Engine-facing types, in namespace `HillBomb3d.Buildings` (`assets/Scripts/Buildings/`), steps 2, 3 and 5:

| Type | Kind | Content |
|---|---|---|
| `HousePieceCatalog` | `Resource`, `[Tool]`, `[GlobalClass]` | `PaintMaterial`; `Pieces`, one `HousePieceDef` per `PieceId`; `GetPartSet()`; `DefaultPath`; `OrDefault(catalog)` |
| `HousePieceDef` | `Resource`, `[Tool]`, `[GlobalClass]` | `Piece`, `Source` (`PackedScene`), `Adapter` (`Transform3D`), `Parts` |
| `HousePartDef` | `Resource`, `[Tool]`, `[GlobalClass]` | `Label` (appended to the piece name), `MeshNode` (path in the source scene), `Shading` (`Paint`, `Imported` or `Override`), `MaterialOverride` |
| `HousePartSet`, `HousePart` | classes | the compiled catalog: mesh, adapter · node transform, material and `UsesPaint` per part; `PartsOf(PieceId)`. `Compile` requires one entry with at least one part per `PieceId`, distinct part names, and nodes and materials that exist |
| `HousePartBatches` | class | one `MultiMeshInstance3D` per part, with custom data for the parts with paint; `Clear`, `AddHouse`, `SetCustomAabb`, `Commit`, `CountOf`, `CapacityOf`, `Nodes`, `FreeNodes`. Writes `MultiMesh.Buffer` (see [Instance buffers](#instance-buffers)) |
| `BuildingLot` | `Marker3D`, `[Tool]`, `[GlobalClass]` | lot exports, `ToLotSpec()`, `ResolveSeed(chunkSeed, lotIndex)`, outline and preview; below a `ChunkBuildings` node the chunk builds its house |
| `ChunkBuildings` | `Node3D`, `[Tool]`, `[GlobalClass]` | `ChunkSeed`, `ShowPreview`, `Catalog`, `Style`, `ObstacleGroup`; `Regenerate(chunkSeed)`, `HasHouse(index)`; `Lots`, `Blueprints`, `Batches`, `Collision`, `LastSeed`, `LastPieceCount`, `LastRegenerationUsec`; chunk preview |
| `HouseCollision` | class | the collision of one lot: an internal `StaticBody3D` with a pool of boxes that grows on demand; `Apply(blueprint)`, `Clear()`, `Body`, `PoolSize`, `ActiveCount` |
| `HouseStyleResource` | `Resource`, `[Tool]`, `[GlobalClass]` | the properties of `HouseStyle`; `DefaultPath`, `OrDefault(style)`, `GeneratorFor(style, out error)`, `GetGenerator(out error)`, `ToStyle()`, `CopyFrom(style)`, `ResetToDefault()` (see [Style resource](#style-resource)) |
| `ArchetypeStyleResource` | `Resource`, `[Tool]`, `[GlobalClass]` | the properties of `ArchetypeStyle`, with the facade variants as text; `ToArchetypeStyle()`, `CopyFrom(style)` |
| `PaintSchemeResource` | `Resource`, `[Tool]`, `[GlobalClass]` | `Name`, `Body`, `Trim` (`Vector2I` palette cells), `Weight`; `ToPaintScheme()`, `CopyFrom(scheme)` |
| `ChangedSignal` | internal static class | `Rewatch` and `WatchAll`: connections to the `changed` signal of resources that a C# assembly reload does not duplicate |

- `assets/models/Environment/Buildings/house_piece_catalog.tres` holds the nine pieces of the [catalog table](#convention-and-adapters) as ten parts: the window has `Sash` (paint) and `Glass` (imported material); the fire escapes use the material override. `house_style.tres` in the same folder holds the default style.
- Setters of the six resource types emit `changed`, and the catalog, its pieces and the style forward the `changed` signals of the resources in their arrays, so an edit anywhere in the catalog or the style reaches the lots and chunks that use it. The connections survive C# assembly reloads without duplicates (see [Editor preview](#editor-preview)).
- Unit tests: `tests/HouseGenerator.Tests/` (xUnit, net8.0) compiles the generator sources directly. Neither `HillBomb3d.sln` nor `HillBomb3d.csproj` references it, so Godot builds do not build it. The SDK's default compile items include every `.cs` file below the project directory, so `HillBomb3d.csproj` has `<Compile Remove="tests/**" />`, and `tests/` has a `.gdignore`.

## Art Requests

| Request | Reason |
|---|---|
| Bay cornice that fits `single_bay` (45°, 1.0 m projection, 4.0 m / 2.0 m widths) | `bay_dentil_molding.glb` does not fit; three straight segments leave unmitred corners |
| Curb cut or driveway apron for a level sidewalk | garages open onto the 0.5 m curb drop |
| Cornice brackets and bay corbels | typical Italianate details |
| Window hoods or pediments | variety between houses |
| Parapet cap molding | the parapet is a plain cube |
| Stoop extension with more treads | entries on steep lots could start lower and bury less of the stair |
| Fire escape with a texture or a dark material | the GLB material is untextured; the override `house_fire_escape.tres` stands in |
| Massing cube and bay with UVs at the cell centre | current UVs sample the near-white top row of the cell; the paint shader works around this, other materials on these meshes do not |

## Known Limitations

- Garages follow the grade only at their centre. On a 17° lot each end of the 4.0 m garage is 0.61 m off the sidewalk: above it on the downhill side, below it on the uphill side.
- On 17° lots the uphill end of the entry threshold is 0.10 m below the sidewalk (2.2 · tan 17° − 0.576 m).
- The downhill side of each house shows a base of 5.4 to 6.7 m below the first upper storey (table in [4. Ground storey and main floor](#4-ground-storey-and-main-floor)).
- Side walls above lower neighbours are plain massing without windows. Rear facades are not modelled.
- Bay cornices are three straight segments with unmitred corners.
- Paint variety is limited to the 64 palette cells.
- Paint schemes are drawn independently per lot, so neighbours can look alike: 2.62 of the 22 neighbour pairs per chunk on average (see [Schemes](#schemes)).
- The garage keeps its authored colours: its surround does not follow the trim colour.
- All instances of a part in a chunk share one LOD, chosen from the chunk-wide culling box, so the houses of the chunk the camera is in always draw at full detail.
- At runtime `ChunkBuildings` reads its lots once, on its first regeneration.
- Under `ChunkCycler` every chunk is built twice at startup: with `ChunkSeed` when it is ready, then by `PlaceContent`, 0.81 to 1.26 ms per chunk (see [Chunk cycling integration](#chunk-cycling-integration)).

## Verification Plan

Unit tests, without the engine: `dotnet test tests/HouseGenerator.Tests` (323 tests, about 20 s).

1. `HouseRandom` and `HouseHash`: the reference values above, and the prototype's output sequences, helper results and hashes (`HouseRandomTests`).
2. Invariants 1 to 5 over 5 000 seeds for each lot type in the table of [4. Ground storey and main floor](#4-ground-storey-and-main-floor), plus structural checks: one ground module per column; one massing box, one stoop per entry and one stack per bay; bay, fire escape, door and garage counts; columns inside the lot and in layout order; finite values and positive scales. The `HOUSE_TEST_SEEDS` environment variable sets the seed count. Invariant 6 over 1 000 regenerations (`HouseInvariantTests`).
3. Prototype parity (`PrototypeParityTests`): 55 blueprints (11 lot types × 5 seeds) equal to the prototype's within 1e-6 m, and counts and sums equal over 2 000 seeds for each of the 11 lot types. The fixture `tests/HouseGenerator.Tests/Fixtures/prototype-blueprints.json` is written by `tools/house-grammar-prototype/export_fixtures.mjs`; regenerate it whenever `grammar.js` changes.
4. Edge cases (`HouseGeneratorTests`): archetype by lot width, lots that no archetype fits, archetype masks, `AllowGarage`, the downhill end, blueprint reuse, no allocation once warm, invalid lots and styles.
5. Paint encoding (`HousePaintTests`): every cell index survives encoding and storage as a float, a half float and a 16-bit normalized value; the default schemes encode.
6. Facade variant text (`HouseStyleTests`): `ParseColumns` reads column names in any letter case, separated by commas, spaces or tabs; it rejects null, empty text, separators only, unknown names, numbers and other separators, and names the unknown column in its message; the variants of the default style survive `FormatColumns` and `ParseColumns`.

In the engine, done in step 2 with Godot 4.6 .NET, the Compatibility renderer and Mesa llvmpipe under Xvfb:

- Paint output: the 42 test quads of [Shader](#shader) match the palette within 2.9 of 255.
- Preview: in a running game the debug scene builds all ten lots. Lot08 with seed 1 has a blueprint of 28 pieces and draws 36 instances: one per piece, plus one window glass per window sash (8). Only the parts with the paint material have custom data. Setting `PreviewSeed` while the game runs rebuilds the lot. The editor shows the previews (image in [Editor preview](#editor-preview)).
- Errors: a 5 m lot, and a catalog entry with a missing node, hide the house and show a configuration warning. Correcting either restores the house; the catalog fix arrives through the `changed` signals of part, piece and catalog.
- Assembly reload, in the editor with the debug scene open: a probe printed every second the preview nodes of each lot and the connections of the `changed` signals, then the assembly was rebuilt with `dotnet build`. Before the fix in [Editor preview](#editor-preview), each lot's preview root held 20 MultiMesh nodes after the reload instead of 10, and the `changed` signals of a catalog piece and of its part held two connections instead of one. With the fix, the counts stay at 10 and one, and an edit to a catalog part made after the reload hides and restores all ten previews.
- Saving: packed with `PackedScene.Pack` while the previews exist, the debug scene holds its 17 authored nodes and no preview node. `GetChildCount()` of a lot returns 0, `GetChildCount(true)` 2.

In the engine, done in step 3 with the same setup and `ChunkBuildingsTest.tscn`:

6. Draw calls before and after, from the rendering monitor: 8 for the generated houses against 109 to 471 for the hand-placed ones, in four views (table in [Performance](#performance)).
7. Regeneration time per chunk against the 2 ms target: mean 0.41 ms and maximum 0.76 ms with optimized assemblies, mean 0.59 ms and maximum 1.0 ms in a game started from the editor, over 500 seeds ([Performance](#performance)).
8. After a rebake, no point inside a stoop box lies on the pedestrian navigation mesh: the closest mesh point (`NavigationServer3D.MapGetClosestPoint`) to each stoop centre lies at least 0.348 m farther away than half the box diagonal, over four chunk seeds ([Collision and pedestrian navigation](#collision-and-pedestrian-navigation)).
9. No physics server errors when regenerating from an `Area3D.body_exited` callback, and every active box is found by a point query afterwards. Deferring `MoveChunk` is not needed.
10. The private transform math of `HousePartBatches` gives bit-identical buffers to `Transform3D` for three chunk seeds, and the step 2 debug scene renders pixel-identical before and after the step 3 changes to `HousePartBatches` (8 screenshots, 0 differing pixels).
11. Editor: the chunk preview, its rebuilds and errors, and the C# assembly reload (list in [Editor preview](#editor-preview)).

In the engine, done in step 4 with the same setup and `level.tscn` (details in [Chunk cycling integration](#chunk-cycling-integration)):

12. Houses change on every chunk cycle: ten placements of a 1 000 m run gave ten distinct chunk seeds, and a respawn gave all chunks new ones. The same run seed gave the same chunk seeds in every run made for this document.
13. Pedestrians walk around the stoops: after each of 13 placements per run seed the rebake counts 25 obstructions and no stoop box point lies on the navigation mesh (D − R ≥ 0.335 m); over 111 760 samples of 15 pedestrians per run in two runs, none stood inside a house collision box.
14. Draw calls along the run, before and after, from the rendering monitor: the mean falls from 1 220 to 597 per frame without pedestrians or traffic and from 1 287 to 656 with them ([Along the run](#along-the-run)).
15. Regeneration in the level: 0.81 to 2.06 ms, median 1.05 ms, over 14 cycles with Debug assemblies; one exceeds the 2 ms target.
16. Start order: chunks below the cycler's node and chunks after it both keep the cycler's houses; a chunk without a cycler builds `ChunkSeed`.
17. Editor: the chunk previews in `HillChunk.tscn`, `level.tscn` and `ChunkBuildingsTest.tscn`; a second save changes no byte of the committed scenes and the catalog.

In the engine, done in step 5 with the same setup (details in [Style resource](#style-resource) and [Shading](#shading)):

18. Style parity: over 200 chunk seeds, the `HillChunk` lots and a test chunk on which every archetype and facade variant is eligible give the same digest of instance data, warnings, house flags and collision boxes with `house_style.tres` as with `HouseStyle.CreateDefault()`; a changed paint weight changes both digests. The saved style equals `ResetToDefault()` in all 95 properties.
19. Editor: style edits rebuild the chunk preview and the previews of lots outside a chunk; an unknown column and an invalid pier range hide the houses with a configuration warning until corrected; after a C# assembly reload there are no empty warnings and no duplicate connections. Two saves of the style from the editor give the same bytes.
20. Property defaults: for the 53 exported properties of the building scripts, the editor's default equals the value of a new instance; a style with zero chances saves and loads back with zeros.
21. Shading: rendered quads give a smallest facade to bay-face difference of 5.61 ΔE76 with the step 5 values, against 0.69 with the step 2 values; the 42 paint quads of [Shader](#shader) match the palette within 2.1 of 255.
22. Level: with `RunSeed` 4242 the three starting chunks keep the chunk seeds and piece counts of step 4, with the chunks below and after the cycler's node.

## Implementation Plan

| Step | Content | Done when | Status |
|---|---|---|---|
| 1 | Generator port: `HouseRandom`, `HouseHash`, `HouseGenerator`, blueprint and style types; unit tests | reference values and invariants pass; the fixture matches the prototype | done |
| 2 | Catalog resource, paint shader, editor preview on `BuildingLot` | a lot previews in the editor with paint and shading | done |
| 3 | `ChunkBuildings`: MultiMesh realization and collision pool | one chunk shows generated houses; draw calls measured | done |
| 4 | Chunk integration: seeds in `ChunkCycler`, `HillChunk.RegenerateBuildings`, 24 lots in `HillChunk.tscn`, hand-placed houses removed except the corners | houses change on every cycle; pedestrians walk around stoops | done |
| 5 | Tuning: `HouseStyleResource`, shade values, weights | the style resource gives the same houses as `HouseStyle.CreateDefault()`, and editing it rebuilds the editor previews; every visible angled bay face differs from its facade by at least 5 ΔE76, without more look-alike neighbours; the weights are decided by measurement | done |
| 6 | Art pass: new pieces from the [art requests](#art-requests) as they arrive | each new piece has a catalog entry, a measured adapter, grammar rules, invariant checks and an engine check | waits for the art |

## File Index

| File | Status | Purpose |
|---|---|---|
| `docs/procedural-houses-design.md` | new | this document |
| `docs/images/procedural-houses/*.jpg` | new | prototype renders; `editor-preview.jpg`, `chunk-street.jpg`, `chunk-collision.jpg`, `level-before.jpg`, `level-after.jpg` and `shading-before-after.jpg` from the engine |
| `tools/house-grammar-prototype/` | new | reference grammar, invariant checks, chunk statistics, renderer, asset measurements, test fixture export; see its `README.md` |
| `assets/Scripts/Buildings/Generation/*.cs` | new | generator, validator and paint encoding, without engine types |
| `tests/HouseGenerator.Tests/` | new | unit tests and the prototype fixture |
| `tests/.gdignore`, `tests/.gitignore` | new | keep Godot and git away from test builds |
| `HillBomb3d.csproj` | changed | excludes `tests/**` from the game assembly |
| `assets/Scripts/Buildings/BuildingLot.cs` | new | lot node, outline, editor preview; defers to a `ChunkBuildings` parent |
| `assets/Scripts/Buildings/HousePieceCatalog.cs`, `HousePieceDef.cs`, `HousePartDef.cs` | new | catalog resources |
| `assets/Scripts/Buildings/HousePartSet.cs`, `HousePartBatches.cs` | new | compiled catalog; MultiMesh buffer writer shared by `BuildingLot` and `ChunkBuildings` |
| `assets/Scripts/Buildings/ChunkBuildings.cs`, `HouseCollision.cs` | new | houses of one chunk: MultiMesh realization, collision box pool, chunk preview; builds `ChunkSeed` when ready unless a cycler placed the chunk first |
| `assets/Scripts/Buildings/**/*.cs.uid`, `assets/materials/house_paint.gdshader.uid`, `assets/Scenes/Debug/BuildingLotPreview.cs.uid`, `ChunkBuildingsTest.cs.uid` | new | Godot uids |
| `assets/materials/house_paint.gdshader`, `house_paint.tres` | new | palette remap and shading |
| `assets/materials/house_palette.png` | new | lossless copy of the palette for the paint shader |
| `assets/materials/house_fire_escape.tres` | new | dark metal for the fire escapes |
| `assets/models/Environment/Buildings/house_piece_catalog.tres` | new | piece catalog |
| `assets/Scenes/Debug/BuildingLotPreview.tscn`, `BuildingLotPreview.cs` | new | debug scene for lot previews |
| `assets/Scenes/Debug/ChunkBuildingsTest.tscn`, `ChunkBuildingsTest.cs` | new | debug scene: one `HillChunk` with its 24 generated houses, camera views, reseeding and rendering counts |
| `assets/Scripts/ChunkCycler.cs` | changed | `RunSeed`, `ActiveRunSeed`, placement counter; `PlaceContent` at startup and before every `CycleObstacles` |
| `assets/Scripts/HillChunk.cs` | changed | `Buildings` export and `RegenerateBuildings` |
| `assets/Scenes/HillChunk.tscn` | changed | `Buildings` node with 24 `BuildingLot` nodes in place of 18 hand-placed houses |
| `assets/Scripts/Buildings/HouseStyleResource.cs`, `ArchetypeStyleResource.cs`, `PaintSchemeResource.cs` | new | grammar parameters as resources, for tuning in the inspector |
| `assets/Scripts/Buildings/ChangedSignal.cs` | new | `changed` connections shared by the catalog, the style, the lots and the chunks |
| `assets/models/Environment/Buildings/house_style.tres` | new | the default style |
