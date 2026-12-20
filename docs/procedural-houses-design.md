# Procedural Houses Design

## Overview

Each `HillChunk` currently contains 20 hand-placed house instances that look the same on every chunk cycle. This design replaces them with houses generated at designated lot nodes (`BuildingLot`). Each house is assembled from the existing modular pieces in `assets/models/Environment/Buildings/`: massing cube, `single_bay`, `window_1`, `door1`, `garage_with_slope`, the dentil moldings and the fire escapes. A seeded facade grammar produces San Francisco row-house facades: bay windows stacked over garages, raised entries with stoops, dentil cornices and belt courses, parapets, and fire escapes on wide apartment buildings. Houses step with the 17° street grade.

The generator is plain C# without engine types: a lot and a seed go in, a blueprint (piece placements, collision boxes, paint) comes out. Each chunk draws its blueprints with one `MultiMesh` per piece mesh and keeps a fixed pool of collision boxes per lot. Houses are regenerated in `HillChunk.CycleObstacles()`, in the same frame as the pedestrian navigation rebake that already runs there.

A JavaScript reference implementation of the grammar is in `tools/house-grammar-prototype/`. It renders the real GLB pieces with three.js and checks the grammar's invariants, and the figures and numbers in this document come from it.

Status: steps 1 and 2 of the [implementation plan](#implementation-plan) are done. The C# generator is in `assets/Scripts/Buildings/Generation/` with unit tests in `tests/HouseGenerator.Tests/`. The piece catalog, the paint shader and the `BuildingLot` node with its editor preview are in `assets/Scripts/Buildings/`, `assets/materials/` and `assets/models/Environment/Buildings/house_piece_catalog.tres`. The debug scene `assets/Scenes/Debug/BuildingLotPreview.tscn` previews ten lots; no game scene uses lots yet.

![Street preview](images/procedural-houses/street-preview.jpg)
*Prototype render of the HillChunk layout: 12 lots of 8 m per side on the 17° section, run seed 7. The prototype adds a directional light for legibility. The level has no light nodes (see [Lighting and palette](#lighting-and-palette)).*

## Goals and Non-Goals

Goals:

1. Build every house only from the small piece meshes, at designated nodes placed in `HillChunk.tscn`.
2. Make the houses read as San Francisco row houses: bay windows, dentil cornices, garages under bays, stoops, flat roofs with parapets, and houses stepping down the hill.
3. Be deterministic: a seed fully determines a house, so an editor preview, a runtime chunk and a bug report show the same building.
4. Fit the slope: no floating stairs or garages and no gaps between facade and sidewalk. Tolerances are stated and tested.
5. Regenerate on every chunk cycle without creating nodes, within a per-chunk frame budget.
6. Keep collision and pedestrian navigation consistent with the generated geometry.

Non-goals for this phase: interiors, pitched roofs, corner buildings at the intersection, LOD or impostors, and changes to the GLB files. The art changes this design needs are listed under [Art Requests](#art-requests).

## Current State

### Chunk geometry

| Item | Value | Source |
|---|---|---|
| Street slope | 17° about X; `Street` basis rows (1, 0, 0), (0, 0.956305, −0.292372), (0, 0.292372, 0.956305) | `HillChunk.tscn` |
| Road | x ∈ [−7.9, 7.9] | `street_apron.glb` |
| Sidewalks | 5 m wide, \|x\| ∈ [7.897, 12.897], top at street-local y = 0.679; the road is about 0.5 m lower | `street_apron.glb` |
| Building line | \|x\| = 12.9 (outer sidewalk edge) | derived |
| Sidewalk top at the building line | y = 0.710 − tan 17° · z, for chunk z ∈ [0, 95.6] | derived: 0.679 / cos 17° = 0.710 |
| Intersection | centre (−0.6, −28.9, 109.7); `ChunkBottom` at (0, −29.1, 123.7) | `HillChunk.tscn` |

### Hand-placed houses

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

- `ChunkCycler.MoveChunk`, `MoveChunkToPosition` and `ResetChunks` place chunks and call `HillChunk.CycleObstacles()` for every placement (`ChunkCycler.cs:137-167`, `:199-223`). `ChunkCycler._Ready` places nothing.
- `MoveChunk` runs from `ChunkTrigger.BodyExited`, inside an `Area3D` signal callback (`ChunkTrigger.cs:77`, `HillChunk.cs:79-84`).
- `CycleObstacles()` returns cars and pedestrians, then requests a navigation rebake (`HillChunk.cs:48-61`). `PedestrianNavigationRegion.Rebake()` defers the bake with `CallDeferred`, so the bake reads the scene as it is at the end of the frame (`PedestrianNavigationRegion.cs:137-154`).
- The bake cuts the collision shapes of nodes in group `PedestrianObstacles` below the chunk out of the sidewalk corridor. It skips disabled shapes, shapes under an `Area3D`, and shapes whose bounds miss the corridor. It reads the geometry of each `Shape3D` resource once per bake (`PedestrianNavigationRegion.cs:242-356`).

### Lighting and palette

- No scene used by the game contains a light node (only `assets/Scenes/Debug/` scenes do). The level `Environment` has white ambient light and a procedural sky background (`level.tscn`). Ambient light is uniform, so every face receives the same diffuse light; apart from sky reflections, shading comes from the textures.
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

The last four exports are in the inspector group "Preview". `ToLotSpec()` returns the lot as the generator reads it and `ResolveSeed(chunkSeed, lotIndex)` the seed of its house (see [Determinism and Seeding](#determinism-and-seeding)). In the editor the node draws its lot outline, grade line and facade plane, and builds a preview house (see [Editor preview](#editor-preview)).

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

### Shader

All palette-textured pieces use one `ShaderMaterial`, `assets/materials/house_paint.tres` with `house_paint.gdshader`, and one shared copy of the palette texture, `assets/materials/house_palette.png`.

- The shared copy is imported lossless with mipmaps and with 3D detection off (`compress/mode=0`, `mipmaps/generate=true`, `detect_3d/compress_to=0`). The copies extracted from the GLBs are VRAM-compressed (S3TC on desktop). Decoded, such a copy differs from the PNG by up to 16 of 255 per channel (mean 4.6), and by up to 15 at the cell-centre texels that the shade rows sample.
- Per-instance paint goes in `INSTANCE_CUSTOM`: x = body cell, y = trim cell; z and w are reserved, for example for a per-house shade offset. This requires `use_custom_data`. The class reference states that the Compatibility renderer packs each component into 16 bits but does not name the format, so a cell index i is stored as (i + 0.5) / 64 and decoded with floor(value · 64); this stays exact under both half-float and 16-bit normalized storage (`HousePaint`, unit-tested for all 64 cells). `INSTANCE_CUSTOM` is a vertex built-in; it is passed to the fragment stage in a `flat` varying.
- In the fragment stage, the source cell is floor(UV · 8), modulo 8 as the sampler repeats. The uniform bit masks `body_cells` and `trim_cells` select the source cells replaced by the body and the trim cell: bit row · 8 + column, in x for cells 0 to 31 and in y for cells 32 to 63. Defaults: (3,4) → body, (0,0) → trim. Both cells have the same role in every current piece, so one material serves all palette-textured parts. A part that needs other roles gets a `ShaderMaterial` of its own with the same shader, through its catalog material override. All other cells keep their authored texels: door panels, steps, the garage surround and door ((2,4), (5,3), (6,3)).
- Replaced cells are sampled at the cell's horizontal centre and at a shade row, with `textureLod(…, 0.0)`, so texels of neighbouring cells are never mixed in, at any distance. The authored texels are sampled with `texture()` outside any branch, which keeps its implicit derivatives defined.
- The shade row is v = mix(v_lit, v_dark, 0.5 − 0.5 · dot(N, L)), where N is the world normal and L the uniform `light_direction`. Under ambient-only lighting this gives facades, side walls and bay faces different tones, and shades the two sides of the street differently, as a sun would. Starting values: L = (0.6, 0.7, 0.4), v_lit = 0.35, v_dark = 0.75, to be tuned in step 5.
- Render values match the imported materials: double-sided (`cull_disabled`), roughness 0.4, specular 0.5, metallic 0. `door1` has roughness 0.5 in its GLB; the shared material uses 0.4 for it too.
- The window `Glass` part keeps its imported material: albedo 0.906 grey, metallic 1.0, roughness 0.08, which reflects the sky. The fire escapes use `assets/materials/house_fire_escape.tres` (albedo (0.16, 0.165, 0.17), metallic 0.5, roughness 0.6) in place of their GLB material, which is white and untextured, with metallic 1.0 and roughness 1.0.
- Check in the engine: flat test quads with UVs in cell (3,4), (0,0) and the authored cell (5,3), drawn for all 14 schemes with specular 0 under white ambient light, match the palette texel at the expected shade row within 2.9 of 255 per channel (42 quads, Compatibility renderer on Mesa llvmpipe).

## Determinism and Seeding

- PRNG: xoshiro128**, seeded through splitmix32. `HouseHash.Combine` mixes integers into a seed. Godot's `RandomNumberGenerator` is not used: its class reference states that "the underlying algorithm is an implementation detail and should not be depended upon". A PRNG implemented in the project keeps sequences stable across engine versions and identical between the prototype and the C# code.
- Chunk seed = `HouseHash.Combine(RunSeed, PlacementIndex)`; lot seed = `HouseHash.Combine(chunk seed, LotIndex, SeedSalt)`. `Combine` takes `uint`; signed values are cast with `unchecked((uint)value)`, which matches the prototype's `v >>> 0`. `RunSeed` is an export on `ChunkCycler`; 0 means random at startup. `PlacementIndex` is a counter in `ChunkCycler`, incremented for every chunk placement: at startup and in `MoveChunk`, `MoveChunkToPosition` and `ResetChunks`. `LotIndex` is the lot's position among the `BuildingLot` children of `ChunkBuildings`. `BuildingLot.ResolveSeed(chunkSeed, lotIndex)` computes the lot seed, or returns `PreviewSeed` when `LockSeed` is set.
- A respawn (`ResetChunks`) assigns new placement indices, so it shows new houses. To keep the respawn chunk's houses instead, reuse that chunk's previous index.
- Reference values for the C# port: `HouseRandom(42)` returns 2837322924, 544945897, 479756282, 3500138142 as its first four outputs; `HouseHash.Combine(1, 2, 3)` = 2120372186 (`check.mjs`).
- The C# generator draws its random numbers in the prototype's order and uses the same `double` arithmetic. On the test machine (Linux x64, .NET 8) the two agree bit for bit: the aggregate sums over 22 000 houses in the fixture match exactly. The tests allow a relative difference of 1e-9 in the sums, because `Math.Tan` may differ from V8's in the last bit on other platforms.

## Runtime Realization

### Architecture

```
HillChunk (HillChunk)
├── Buildings (ChunkBuildings)
│   ├── Cube, Bay, WindowSash, WindowGlass, Door, Garage,
│   │   Dentil, DentilSmall, FireEscape, FireEscapeTop
│   │                     (MultiMeshInstance3D, one per catalog part, created in _Ready)
│   ├── LotL00 … LotL11   (BuildingLot)
│   │   └── Collision     (StaticBody3D, group PedestrianObstacles)
│   │       └── Box0 … BoxN (CollisionShape3D, each with its own BoxShape3D)
│   └── LotR00 … LotR11   (BuildingLot)
├── NavigationRegion3D    (PedestrianNavigationRegion)
├── HumanNpcSpawner
└── ...
```

### ChunkBuildings

- `_Ready` collects the `BuildingLot` children in tree order and loads the catalog resource. For each catalog part it creates a `MultiMeshInstance3D` (with `HousePartBatches` from step 2, extended by a capacity reservation and `custom_aabb`) whose `MultiMesh` has a 3D transform format and, for the parts with paint, `use_custom_data = true` (set while `instance_count` is 0, as the class reference requires). `instance_count` is set to the part's capacity, `visible_instance_count` to 0, and `custom_aabb` to the union of the lot bounds, which avoids recomputing the AABB after each change.
- `Regenerate(uint chunkSeed)` generates the blueprint of each lot and writes every part instance with `SetInstanceTransform` and, for the parts with paint, `SetInstanceCustomData`. The transform is the lot transform relative to `ChunkBuildings` · placement · adapter · part transform. It then updates the lot's collision boxes and sets `visible_instance_count` per part. It creates and frees no nodes.
- Initial capacity per part is the maximum measured for the chunk's lot set (see [Performance](#performance)) plus 25%. If a regeneration needs more, the part's `instance_count` is raised, which reallocates that buffer once.
- Moving a chunk needs no update, because instance transforms are relative to the `MultiMeshInstance3D`.
- Culling works per chunk, because a MultiMesh is culled as a single object.

### Collision and pedestrian navigation

Each lot has a `StaticBody3D` in group `PedestrianObstacles` with a fixed pool of `CollisionShape3D` nodes, each with its own `BoxShape3D`:

| Box | Extent in lot space |
|---|---|
| Massing | x ±W/2; y from lowest grade − 0.6 up to the roof line; z from 0 to −LotDepth |
| Stoop, one per entry | 2.0 m wide; from the plinth bottom up to the landing; z from 0 to 1.546 |
| Bay stack, one per bay column | 4.0 m wide; from F1 up to the roof line; z from 0 to 1.0 |

That makes 72 boxes per chunk: 24 massing boxes, 24 stoops and 24 bay stacks.

- Box sizes are set through `BoxShape3D.Size`, never through node scale. The `CollisionShape3D` reference warns: "A non-uniformly scaled CollisionShape3D will likely not behave as expected."
- Unused pool boxes are parked rather than disabled: size 0.01 m, 500 m below the lot. The class reference says `disabled` "should be changed with set_deferred", and regeneration runs inside the `BodyExited` callback. A deferred change could also land after the deferred navigation bake. Parked boxes lie outside every corridor, so the bake skips them.
- Stoops project 1.546 m into the 5 m sidewalk and are cut out of the pedestrian corridor. Massing boxes end at the building line. Bay boxes start at F1, above the agent-height band, so they do not change the corridor.

### Chunk cycling integration

Planned changes:

```csharp
// ChunkCycler
[Export]
public uint RunSeed;

private uint _placementIndex;

private void PlaceContent(HillChunk chunk)
{
	_placementIndex++;
	chunk.RegenerateBuildings(HouseHash.Combine(RunSeed, _placementIndex));
}

// HillChunk
[Export]
public ChunkBuildings Buildings;

public void RegenerateBuildings(uint chunkSeed)
{
	Buildings?.Regenerate(chunkSeed);
}
```

- `ChunkCycler._Ready`: after collecting the pool, call `PlaceContent` for each chunk in Z order. Each navigation region's initial bake is deferred to later in the same frame, so it includes the houses.
- `MoveChunk`, `MoveChunkToPosition` and `ResetChunks`: call `PlaceContent(chunk)` immediately before `chunk.CycleObstacles()`. The rebake requested there then reads the new collision boxes.

### Editor preview

`BuildingLot` is a `[Tool]` script. In the editor, and in a running game when `PreviewInGame` is set, it builds a preview of its house with the realization code that `ChunkBuildings` will use:

- `HousePieceCatalog.GetPartSet()` instantiates each source scene once and returns a `HousePartSet`: per part, the mesh, the transform adapter · node transform and the material. The set stays cached until the catalog, one of its pieces or one of their parts emits `changed`.
- `HousePartBatches` creates one `MultiMeshInstance3D` per part. Parts whose material is a `ShaderMaterial`, such as the paint material, get custom data (`HousePart.UsesPaint`). `AddHouse(blueprint, lotTransform)` queues the placements; `Commit()` writes them with `SetInstanceTransform` and, for the parts with paint, `SetInstanceCustomData`, and sets `visible_instance_count`. The preview therefore takes paint from `INSTANCE_CUSTOM`, as the runtime does. This replaces the shader variant with per-instance uniforms planned before step 2, which would have needed a second paint path.
- The preview nodes are internal children of the lot (`InternalMode.Back`) without owner. The scene tree dock does not list them, `GetChildren()` does not return them, and `PackedScene.Pack` leaves them out, so they are never saved.
- A change to an export that the preview reads (all but `SeedSalt` and `LockSeed`), and a `changed` signal of the catalog, queue a deferred rebuild; changes made before it runs share one rebuild. Entering the tree also queues one.
- The editor reloads the C# assembly when it is rebuilt, also by `dotnet build` outside the editor. The serialization code that Godot's source generators emit restores the script's fields of Godot types, such as `_previewRoot` and `_outline`, but not the others, such as `_batches`, and it calls the export setters, which queue a rebuild. That rebuild therefore frees the children of the preview root, not the nodes listed in `_batches`. The `changed` connections between catalog, pieces, parts and lots use callables made from an object and a method name. These compare equal across a reload, unlike callables made from delegates, so the setters that the reload calls find the connection and do not add a second one.
- The house seed is `PreviewSeed`, the seed `ResolveSeed` returns at runtime when `LockSeed` is set. The style is `HouseStyle.CreateDefault()`; a `HouseStyleResource` for inspector tuning is deferred to step 5.
- Errors appear as a configuration warning on the node and, when an error first appears or changes, as a warning in the output: a lot that no archetype fits, an invalid lot, a missing catalog, or a catalog entry that names a missing node or material. The house is hidden while the error lasts; the outline stays.
- The outline is an `ImmediateMesh` drawn with the depth test: the lot outline at grade (yellow), the grade line (red) and a facade frame three storeys high (blue). It is lifted 0.03 m off the ground and moved 0.05 m off the facade and the back wall, so the house does not hide it where they coincide.

The debug scene `assets/Scenes/Debug/BuildingLotPreview.tscn` has flat lots of 8, 11, 16 and 18 m and six 8 m lots on a 17° slope, under the level's environment. Its lots set `PreviewInGame`; while it runs, Space draws new seeds.

![Editor preview](images/procedural-houses/editor-preview.jpg)
*The debug scene in the Godot 4.6 editor with the Compatibility renderer: flat lots of 8, 11, 16 and 18 m, preview seeds 1 to 4.*

`ChunkBuildings` (step 3) is to preview a whole chunk for a given chunk seed.

## Performance

| Per chunk | Current, 20 houses | Procedural, 24 lots of 8 m |
|---|---|---|
| Draws in the opaque pass | 765 mesh surfaces | 8 MultiMesh draws (10 when fire escapes occur); plus 300 surfaces for the 2 corner blocks that stay |
| Triangles | 83 579, of which 35 896 in the corner blocks | mean 83 028, max 89 478; plus 35 896 for the corner blocks |
| Piece instances | — | mean 750, max 788 |
| Collision boxes | not counted | 72 |
| Nodes created per regeneration | — | 0 |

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

- A MultiMesh "can draw thousands of instances with a single draw call" (class reference). Without light nodes no shadow passes are drawn.
- Windows make up 57% of the procedural triangles (252.2 × 188) and dentil moldings 28%. A lower-detail window sash is the main lever if the triangle count needs to come down.
- Regeneration target: under 2 ms per chunk on the main thread, covering 24 blueprints, about 1 750 `SetInstance*` calls and 72 box updates. The 1 750 calls are a transform for each of the 1 002 part instances (a window is two parts) and paint for the 750 palette-textured ones. Measure it with `Time.GetTicksUsec()` around `Regenerate`. If the interop calls dominate, write `MultiMesh.Buffer` in one call instead; its layout is not documented in the class reference and must be verified first.
- Measured for the blueprints alone: 33 µs per chunk (24 lots of 8 m on ±17°, mean 750 pieces), 1.4 µs per house; Release build, .NET 8, one thread of a 2.1 GHz Xeon. The rest of the budget is left for the `MultiMesh` and collision updates.
- Measured for the editor preview, Debug build in Godot on the same machine: the catalog compiles in 8.3 ms on first use. The first build of a lot takes 0.14 to 0.58 ms, node creation included; the first lot of a run takes 23 ms, one-time costs included. A warm rebuild takes 0.07 to 0.2 ms per house of 26 to 94 pieces, generation and `MultiMesh` writes included. Houses on the 8 m chunk lots have about 31 pieces (750 per chunk of 24), at the low end of that range: 24 rebuilds at 0.07 ms take 1.7 ms. Step 3 measures `Regenerate` in a Release build against the 2 ms target.
- Acceptance: compare `Performance.Monitor.RenderTotalDrawCallsInFrame` before and after the change along the same camera path.
- A MultiMesh is one object for the maximum-lights-per-object limit (class reference). This does not matter while the level has no lights, but must be revisited if street lights are added.

## Data Types

Generator code without engine types, in namespace `HillBomb3d.Buildings.Generation` (`assets/Scripts/Buildings/Generation/`):

| Type | Kind | Content |
|---|---|---|
| `HouseHash` | static class | `Combine` for 1 to 4 values or a span; `SplitMix32` |
| `HouseRandom` | struct | xoshiro128** state; `NextUInt`, `NextDouble`, `Range`, `RangeInt`, `Chance`, `Index` and `WeightedIndex`, each with the draws of its prototype counterpart. A mutable struct: pass it by reference |
| `HouseModules` | static class | measured module dimensions |
| `HouseStyle`, `ArchetypeStyle`, `PaintScheme`, `PaletteCell` | classes, struct | grammar parameters as plain data. `HouseStyle.CreateDefault()` returns the prototype's values; `Validate()` rejects data the generator cannot use |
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

- Values are `double`, as in the prototype, so both produce the same numbers. `ChunkBuildings` converts them to `float` when it writes transforms.
- A blueprint is reused: `Generate` clears and refills its lists. Generation allocates nothing once the lists and the generator's buffers have grown (test `GenerationAllocatesNothingOnceWarm`).
- `LotSpec` holds the `BuildingLot` exports the grammar reads. `SeedSalt`, `LockSeed` and `PreviewSeed` only select the seed and stay outside the generator.

Engine-facing types, in namespace `HillBomb3d.Buildings` (`assets/Scripts/Buildings/`), step 2:

| Type | Kind | Content |
|---|---|---|
| `HousePieceCatalog` | `Resource`, `[Tool]`, `[GlobalClass]` | `PaintMaterial`; `Pieces`, one `HousePieceDef` per `PieceId`; `GetPartSet()`; `DefaultPath` |
| `HousePieceDef` | `Resource`, `[Tool]`, `[GlobalClass]` | `Piece`, `Source` (`PackedScene`), `Adapter` (`Transform3D`), `Parts` |
| `HousePartDef` | `Resource`, `[Tool]`, `[GlobalClass]` | `Label` (appended to the piece name), `MeshNode` (path in the source scene), `Shading` (`Paint`, `Imported` or `Override`), `MaterialOverride` |
| `HousePartSet`, `HousePart` | classes | the compiled catalog: mesh, adapter · node transform, material and `UsesPaint` per part; `PartsOf(PieceId)`. `Compile` requires one entry with at least one part per `PieceId`, distinct part names, and nodes and materials that exist |
| `HousePartBatches` | class | one `MultiMeshInstance3D` per part, with custom data for the parts with paint; `Clear`, `AddHouse`, `Commit`, `FreeNodes`; `PlacementTransform` |
| `BuildingLot` | `Marker3D`, `[Tool]`, `[GlobalClass]` | lot exports, `ToLotSpec()`, `ResolveSeed(chunkSeed, lotIndex)`, outline and preview |

- `assets/models/Environment/Buildings/house_piece_catalog.tres` holds the nine pieces of the [catalog table](#convention-and-adapters) as ten parts: the window has `Sash` (paint) and `Glass` (imported material); the fire escapes use the material override.
- Setters of the three resource types emit `changed`, and each resource forwards the `changed` signals of the resources in its arrays, so an edit anywhere in the catalog reaches the lots that preview with it. The connections survive C# assembly reloads without duplicates (see [Editor preview](#editor-preview)).
- `HouseStyleResource`, the grammar parameters as a resource for inspector tuning, is deferred to step 5.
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
- The downhill side of each house shows a base of 5.4 to 6.7 m below the first upper storey (table in step 4).
- Side walls above lower neighbours are plain massing without windows. Rear facades are not modelled.
- Bay cornices are three straight segments with unmitred corners.
- Paint variety is limited to the 64 palette cells.
- The garage keeps its authored colours: its surround does not follow the trim colour.

## Verification Plan

Unit tests, without the engine: `dotnet test tests/HouseGenerator.Tests` (311 tests, about 20 s).

1. `HouseRandom` and `HouseHash`: the reference values above, and the prototype's output sequences, helper results and hashes (`HouseRandomTests`).
2. Invariants 1 to 5 over 5 000 seeds for each lot type in the step 4 table, plus structural checks: one ground module per column; one massing box, one stoop per entry and one stack per bay; bay, fire escape, door and garage counts; columns inside the lot and in layout order; finite values and positive scales. The `HOUSE_TEST_SEEDS` environment variable sets the seed count. Invariant 6 over 1 000 regenerations (`HouseInvariantTests`).
3. Prototype parity (`PrototypeParityTests`): 55 blueprints (11 lot types × 5 seeds) equal to the prototype's within 1e-6 m, and counts and sums equal over 2 000 seeds for each of the 11 lot types. The fixture `tests/HouseGenerator.Tests/Fixtures/prototype-blueprints.json` is written by `tools/house-grammar-prototype/export_fixtures.mjs`; regenerate it whenever `grammar.js` changes.
4. Edge cases (`HouseGeneratorTests`): archetype by lot width, lots that no archetype fits, archetype masks, `AllowGarage`, the downhill end, blueprint reuse, no allocation once warm, invalid lots and styles.
5. Paint encoding (`HousePaintTests`): every cell index survives encoding and storage as a float, a half float and a 16-bit normalized value; the default schemes encode.

In the engine, done in step 2 with Godot 4.6 .NET, the Compatibility renderer and Mesa llvmpipe under Xvfb:

- Paint output: the 42 test quads of [Shader](#shader) match the palette within 2.9 of 255.
- Preview: in a running game the debug scene builds all ten lots. Lot08 with seed 1 has a blueprint of 28 pieces and draws 36 instances: one per piece, plus one window glass per window sash (8). Only the parts with the paint material have custom data. Setting `PreviewSeed` while the game runs rebuilds the lot. The editor shows the previews (image in [Editor preview](#editor-preview)).
- Errors: a 5 m lot, and a catalog entry with a missing node, hide the house and show a configuration warning. Correcting either restores the house; the catalog fix arrives through the `changed` signals of part, piece and catalog.
- Assembly reload, in the editor with the debug scene open: a probe printed every second the preview nodes of each lot and the connections of the `changed` signals, then the assembly was rebuilt with `dotnet build`. Before the fix in [Editor preview](#editor-preview), each lot's preview root held 20 MultiMesh nodes after the reload instead of 10, and the `changed` signals of a catalog piece and of its part held two connections instead of one. With the fix, the counts stay at 10 and one, and an edit to a catalog part made after the reload hides and restores all ten previews.
- Saving: packed with `PackedScene.Pack` while the previews exist, the debug scene holds its 17 authored nodes and no preview node. `GetChildCount()` of a lot returns 0, `GetChildCount(true)` 2.

In the engine, steps 3 and 4:

6. Draw calls before and after, from the rendering monitor.
7. Regeneration time per chunk, logged, against the 2 ms target.
8. After a rebake, no point inside a stoop box lies on the pedestrian navigation mesh (checked with `NavigationServer3D.MapGetClosestPoint`).
9. No physics server errors when regenerating from the `BodyExited` callback. If errors appear, defer the whole `MoveChunk` call, which keeps regeneration and rebake in order.

## Implementation Plan

| Step | Content | Done when | Status |
|---|---|---|---|
| 1 | Generator port: `HouseRandom`, `HouseHash`, `HouseGenerator`, blueprint and style types; unit tests | reference values and invariants pass; the fixture matches the prototype | done |
| 2 | Catalog resource, paint shader, editor preview on `BuildingLot` | a lot previews in the editor with paint and shading | done |
| 3 | `ChunkBuildings`: MultiMesh realization and collision pool | one chunk shows generated houses; draw calls measured | |
| 4 | Chunk integration: seeds in `ChunkCycler`, `HillChunk.RegenerateBuildings`, 24 lots in `HillChunk.tscn`, hand-placed houses removed except the corners | houses change on every cycle; pedestrians walk around stoops | |
| 5 | Tuning and art pass: shade values, weights, `HouseStyleResource`, new pieces as they arrive | — | |

## File Index

| File | Status | Purpose |
|---|---|---|
| `docs/procedural-houses-design.md` | new | this document |
| `docs/images/procedural-houses/*.jpg` | new | prototype renders; `editor-preview.jpg` from the engine |
| `tools/house-grammar-prototype/` | new | reference grammar, invariant checks, chunk statistics, renderer, asset measurements, test fixture export; see its `README.md` |
| `assets/Scripts/Buildings/Generation/*.cs` | new | generator, validator and paint encoding, without engine types |
| `tests/HouseGenerator.Tests/` | new | unit tests and the prototype fixture |
| `tests/.gdignore`, `tests/.gitignore` | new | keep Godot and git away from test builds |
| `HillBomb3d.csproj` | changed | excludes `tests/**` from the game assembly |
| `assets/Scripts/Buildings/BuildingLot.cs` | new | lot node, outline, editor preview |
| `assets/Scripts/Buildings/HousePieceCatalog.cs`, `HousePieceDef.cs`, `HousePartDef.cs` | new | catalog resources |
| `assets/Scripts/Buildings/HousePartSet.cs`, `HousePartBatches.cs` | new | compiled catalog; MultiMesh writer shared with `ChunkBuildings` |
| `assets/Scripts/Buildings/**/*.cs.uid`, `assets/materials/house_paint.gdshader.uid`, `assets/Scenes/Debug/BuildingLotPreview.cs.uid` | new | Godot uids |
| `assets/materials/house_paint.gdshader`, `house_paint.tres` | new | palette remap and shading |
| `assets/materials/house_palette.png` | new | lossless copy of the palette for the paint shader |
| `assets/materials/house_fire_escape.tres` | new | dark metal for the fire escapes |
| `assets/models/Environment/Buildings/house_piece_catalog.tres` | new | piece catalog |
| `assets/Scenes/Debug/BuildingLotPreview.tscn`, `BuildingLotPreview.cs` | new | debug scene for lot previews |
| `assets/Scripts/Buildings/ChunkBuildings.cs` | planned | MultiMesh realization, collision pool |
| `assets/Scripts/Buildings/HouseStyleResource.cs` | planned (step 5) | grammar parameters for inspector tuning |
| `assets/Scripts/ChunkCycler.cs`, `assets/Scripts/HillChunk.cs` | planned changes | seeding and regeneration calls |
| `assets/Scenes/HillChunk.tscn` | planned changes | 24 `BuildingLot` nodes replace the hand-placed houses |
