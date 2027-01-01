# Obstacles

Obstacles stand at marked places in the street chunks. Each time a chunk is placed or recycled, it draws how many obstacles of each scene it gets and at which of its spawn points they stand, within [budgets](#budgets) that are set per scene. A pool supplies the obstacles. There are two kinds: movable obstacles, such as the recycling bin and the traffic cone, are knocked away by what hits them; static ones, such as the streetlight and the tree, do not move. Cars and pedestrians have spawners of their own (see [TrafficSystem.md](TrafficSystem.md)). Parked cars are part of the street's layout, which decides which spawn points are free (see [street-layout.md](street-layout.md)).

![Obstacles in the street](images/obstacles/street.jpg)
*A street of `level.tscn` as `HillChunk` fills it, chunk seed 383. Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

## Overview

```
level.tscn
├── HillChunks (ChunkCycler, ObstaclePool = ../ObstaclePool)
│   ├── HillChunk (HillChunk, ObstacleBudgets = [recycling_bin_budget, trash_bin_budget, traffic_cone_budget,
│   │   │                construction_drum_budget, streetlight_budget, tree_budget])
│   │   ├── ObstacleSpawnPoints
│   │   │   ├── SpawnL00 … SpawnR05 (ObstacleSpawnPoint x11, MovableProp)
│   │   │   └── StaticSpawnL00 … StaticSpawnR05 (ObstacleSpawnPoint x12, StaticProp)
│   │   └── placed obstacles
│   ├── HillChunk2 ...
│   └── HillChunk3 ...
└── ObstaclePool (ObstacleScenes = [RecyclingBin.tscn, TrashBin.tscn, TrafficCone.tscn,
    │              ConstructionDrum.tscn, StreetLight.tscn, tree1.tscn], PoolSize = 30)
    └── stored obstacles (hidden, outside the physics space)
```

| File | Purpose |
|---|---|
| `assets/Scripts/Obstacles/ObstacleSpawnPoint.cs` | marks a place where an obstacle may stand |
| `assets/Scripts/Obstacles/ObstacleBudget.cs` | how many obstacles of a scene a chunk gets, and where they mostly stand |
| `assets/Scripts/Obstacles/ObstacleLocation.cs` | parts of the street that the budgets tell apart |
| `assets/Scripts/Obstacles/ObstacleAllocation.cs` | shares the spawn points between the budgets; engine-free |
| `assets/Scripts/Obstacles/ObstaclePool.cs` | creates the obstacles once, places them and takes them back |
| `assets/Scripts/Obstacles/MovableObstacle.cs` | root of an obstacle that can be knocked away |
| `assets/Scripts/Obstacles/StaticObstacle.cs` | root of an obstacle that does not move |
| `assets/Scripts/HillChunk.cs` | `PlaceObstacles`: the draws for one chunk |
| `assets/Scripts/ChunkCycler.cs` | `PlaceContent`: calls it for every placement of a chunk |
| `assets/Scenes/BoardController.cs` | `PushObstacles`: contact with movable obstacles; `CheckForCrash`: impact on static ones |
| `assets/models/Environment/Obstacles/RecyclingBin.tscn` | the recycling bin |
| `assets/models/Environment/Obstacles/TrashBin.tscn` | the trash bin: the recycling bin in blue |
| `assets/models/Environment/Obstacles/TrafficCone.tscn` | the traffic cone |
| `assets/models/Environment/Obstacles/ConstructionDrum.tscn` | the construction drum |
| `assets/models/Environment/Obstacles/StreetLight.tscn` | the streetlight |
| `assets/models/Environment/Obstacles/tree1.tscn` | the tree |
| `assets/models/Environment/Obstacles/*_budget.tres` | the budgets |
| `tests/Obstacles.Tests` | tests of `ObstacleAllocation` |
| `tools/obstacle_check.gd` | headless check |
| `tools/bake_prop.py` | turns a model from Meshy into one in the style of the game |
| `tools/build_construction_drum.py` | builds the model of the construction drum |
| `tools/bake_trash_bin_texture.py` | makes the texture of the trash bin from that of the recycling bin |

## Types

A spawn point names the type of obstacle that may stand there, and `IObstacleType.ObstacleType` gives the type of an obstacle.

| `ObstacleType` | Root node | Obstacles |
|---|---|---|
| `MovableProp` | `MovableObstacle` (`RigidBody3D`) | recycling bin, trash bin, traffic cone, construction drum |
| `StaticProp` | `StaticObstacle` (`StaticBody3D`) | streetlight, tree |
| `Vehicle`, `Human` | | cars and pedestrians, not placed by the pool |

## Budgets

An `ObstacleBudget` is a resource for one scene. `ObstacleBudgets` of the root of `HillChunk.tscn` lists those of a chunk. All chunks of `level.tscn` are instances of that scene; one that is to have other budgets can override the list.

| Export | Default | Effect |
|---|---|---|
| `Scene` | | The obstacle; it has to be in `ObstacleScenes` of the pool |
| `MinPerChunk`, `MaxPerChunk` | 1, 3 | Least and largest number in a chunk; each number between them is equally likely |
| `RoadEdgeWeight`, `SidewalkWeight`, `KerbWeight`, `CornerWeight` | 1 | How common the obstacle is at the spawn points of each `ObstacleLocation`: a point with twice the weight is taken twice as often; 0 keeps the obstacle away from there |

The present budgets, and how often a free point has the obstacle on a street without parked cars (4000 chunk seeds):

| Budget | Per chunk | Weights | A free point has one in |
|---|---|---|---|
| `recycling_bin_budget.tres` | 1–3 | 1 | road edge 21 %, sidewalk 25 % of the chunks |
| `trash_bin_budget.tres` | 1–3 | 1 | road edge 21 %, sidewalk 24 % |
| `traffic_cone_budget.tres` | 0–2 | 1, road edge 3 | road edge 14 %, sidewalk 5 % |
| `construction_drum_budget.tres` | 0–2 | 1, road edge 3 | road edge 13 %, sidewalk 6 % |
| `streetlight_budget.tres` | 2–4 | 1, corner 3 | kerb 22 %, corner 61 % |
| `tree_budget.tres` | 1–3 | 1, corner 0 | kerb 25 %, corner never |

The largest numbers of the four movable obstacles add up to 10; the [grindables](street-layout.md#grindables) leave 9 of the 11 movable points free. On average a chunk gets 6.0 of these obstacles.

The budgets take turns and put one obstacle each on a free point, so that none takes all points before the others get one. Where the points do not suffice for all, the chunk gets fewer.

Parked cars and lanes take further movable points on the road: 3 to 9 of the 11 are free, 4 at the median (1000 chunk seeds). A chunk then has 4.3 movable obstacles on average instead of 6.0, on fewer points: a road edge point has one in 20 % of the chunks, a sidewalk point in 92 %. Of the 12 static points, 10 are free in every chunk.

## Spawn points

`ObstacleSpawnPoint` is a `Marker3D`. Obstacles are placed at these nodes only. To add one, add an `ObstacleSpawnPoint` anywhere below the root of `HillChunk.tscn`, or duplicate one below `ObstacleSpawnPoints`, and set its transform:

- The origin lies on the ground.
- +Y points up from the ground. For a movable obstacle it is at a right angle to the slope, for a static one that stands upright, such as the streetlight, it is vertical.
- +Z points to where the front of the obstacle faces. The present points face the street.

A point stays empty while a parked car or a lane is less than 0.5 m from its origin (`ObstacleMargin` in `HillChunk`). So does one less than 1 m beside the line of a rail or a red kerb, on the whole stretch of the kerb where the grindable stands ([street-layout.md](street-layout.md#grindables)).

| Export | Default | Effect |
|---|---|---|
| `ObstacleType` | `MovableProp` | Type of the obstacles that may stand here |
| `Location` | `RoadEdge` | Part of the street where the point lies, for the weights of the budgets |
| `Scenes` | empty | Scenes that may stand here; empty allows all of the type |
| `MaxTurnDeg` | 10 | Largest turn about +Y to either side, drawn at every placement of the chunk, degrees; 0 at the static points |

| `ObstacleLocation` | Points |
|---|---|
| `RoadEdge` | 8 movable, on the road beside the kerb |
| `Sidewalk` | 3 movable: `SpawnL00`, `SpawnR02`, `SpawnR05` |
| `Kerb` | 10 static, between the driveways |
| `Corner` | 2 static, before the intersection: `StaticSpawnL05`, `StaticSpawnR05` |

The obstacles of a given `RunSeed` change with the points, their locations and the budgets.

### Movable points

Eight of the eleven movable points lie at the edges of the road and three on the sidewalks. Obstacles stand on the collision surface of the ground, which is the visible one: on the slope of the chunk (z 0–95 m) the two agree within 1 mm at all of 5320 places on the road, the kerbs and the sidewalks.

`HillChunk.tscn` still holds the flat pieces of road and sidewalk that `street_apron.tscn` has replaced: `street_flat3` to `street_flat5` below `Street`, and all of `Sidewalk` and `Sidewalk2`. They are hidden, and their `process_mode` is *Disabled*, which takes their bodies out of the physics space. A hidden body collides otherwise: these stood up to 0.5 m above the visible ground, across the lowered kerb of the driveways and on most of the left sidewalk.

### Static points

The twelve static points stand on the kerbs, 7.8 m from the middle of the street, at z 3.5, 19.5, 38.5, 57.5, 76.5 and 93.5 m on either side. The kerb is lowered for driveways every 19 m (z 6–13, 26–33, 45–52, 64–71 and 84–91 m). The points lie between these places.

The two points before the intersection (z 93.5) have the location `Corner`. Streetlights are the most common there, and `CornerWeight` of the tree is 0: trees there would hide the cross traffic: together 46–81 % of the places where the chase camera can see a crossing car, from 77 m to 27 m before the first cross lane. Trees at the two points before them (z 76.5) hide 59 % at 77 m, 8 % at 47 m and nothing from 37 m on.

## Placement and pool

`ChunkCycler.PlaceContent` runs for each chunk at startup, when it is recycled and at every respawn. Once the houses and the street are laid out, it calls `HillChunk.PlaceObstacles(pool, chunkSeed)`, which

1. returns the chunk's obstacles to the pool, wherever they have been knocked;
2. draws the number of obstacles of each budget and their spawn points (`ObstacleAllocation`), without the points that are not free;
3. has the pool put them there, at rest, each turned by a drawn angle.

The draws come from `HouseRandom`, seeded by the chunk seed, so the same `RunSeed` and the same sequence of placements give the same obstacles (see [Determinism and Seeding](procedural-houses-design.md#determinism-and-seeding)). They choose a scene, not one of the stored obstacles, because the order of these depends on the placements before.

The pool creates `PoolSize` instances of each scene in `ObstacleScenes` at startup. Afterwards obstacles only change their parent, so recycling a chunk creates no nodes. A stored obstacle is hidden and disabled, which also takes it out of the physics space. `PoolSize` 30 is enough for all points of a type that can be free at once: ten static ones and nine movable ones in each of the three chunks. If no obstacle is left for a point, the point stays empty and the pool prints a warning once. It also warns about a budget whose scene it does not have.

The placement precedes `CycleObstacles`. The navigation rebake requested there cuts out the places of the nodes in the group `PedestrianObstacles`, so pedestrians walk around the obstacles.

## Movable obstacles

![The movable obstacles](images/obstacles/movable.jpg)
*Recycling bin, trash bin, traffic cone and construction drum in the light of `level.tscn`.*

| Scene | Height | Mass | Centre of mass above the ground | Friction | `continuous_cd` |
|---|---|---|---|---|---|
| `RecyclingBin.tscn`, `TrashBin.tscn` | 1.5 m | 30 kg | 0.6 m | 0.6 | off |
| `TrafficCone.tscn` | 0.9 m | 5 kg | 0.2 m | 0.8 | on |
| `ConstructionDrum.tscn` | 1.2 m | 15 kg | 0.3 m | 0.8 | on |

- `TrashBin.tscn` inherits from `RecyclingBin.tscn` and replaces only the material. A change to the mass or the shape of the recycling bin applies to both.
- Every scene has one convex collision shape. `PushObstacles` acts at each contact, so a hit on an obstacle of several shapes would count several times.
- `continuous_cd` (*Continuous CD*) is on for the light obstacles. The collision surface of the road is a mesh without thickness; with the setting off, one hit in 22 pushed a cone through it and one in 500 a drum (see [Verification](#verification)).
- The collision shape of the drum has the twelve sides of the model and tapers from the rubber ring to the lid. It leaves out the handle, which would reach into the road if a drum stood on its lid; none of 3600 dropped ones came to rest that way.
- `angular_damp` (*Angular Damp*) of the drum is 1, because it rolls when it has fallen over. Without it, 16 of 60 drums that the board had hit were still moving after 20 s; with it, all lay still within 15 s. The other obstacles have the default of 0.

### Collision layers

| Layer | Bodies | Movable obstacles collide with them |
|---|---|---|
| 1 | ground, houses, static obstacles, cars, parked cars, pedestrians, board | yes, except with the board |
| 2 | movable obstacles | yes |
| 3 | cars, besides layer 1 | through layer 1 |
| 5 | the rider's ragdoll | yes |

### Contact with the board

The physics engine does not handle this contact:

- The board's collision mask leaves out layer 2. The board takes surfaces up to 70° for floor (`floor_max_angle`), so a tipped bin would be a ramp.
- Each obstacle has a collision exception with the board. To the engine a `CharacterBody3D` is immovable: it would press an obstacle through the wall behind it, and a respawn would throw the obstacles in its way. The obstacle looks for the board, in the group `Player`, when it becomes ready.

`BoardController.PushObstacles` exchanges momentum instead, before each move:

1. `ObstacleCast`, a shape cast of the rider's capsule against layer 2, finds the obstacles in the way of the step.
2. At each contact with the closing speed v along the normal n, the impulse J = (1 + e) · v / (1/M + 1/m + ((I⁻¹ (r × n)) × r) · n) ends the closing speed and adds the obstacle's bounce e. M is `Mass`, m the obstacle's mass, I its inertia and r the arm from its centre of mass.
3. The obstacle takes J at the contact point, so a hit off its centre turns it. The board takes the reaction: `SkateboardMotion.Bump` changes its speed and direction. On the ground the part along the ground's normal is left out, so a hit does not lift the board.

A hit is a crash when v · M·m / (M + m) reaches `CrashImpactThreshold` (450 kg·m/s). With `Mass` 75 kg:

| Obstacle | Crash from (speed along the contact normal) |
|---|---|
| 5 kg, the traffic cone | 96 m/s, more than the terminal speed |
| 15 kg, the construction drum | 36 m/s, which the board reaches only in the [tuck](board-controller-design.md#push-and-tuck) |
| 30 kg, the recycling bin and the trash bin | 21.0 m/s |
| 75 kg | 12.0 m/s |
| fixed | 6.0 m/s |

### Other contacts

- Cars and pedestrians move kinematically: they push obstacles and are not slowed by them.
- An obstacle that is thrown against a pedestrian knocks the pedestrian down ([pedestrians.md](pedestrians.md#hits)).
- The ragdoll of a crashed rider collides with the obstacles; the loose board does not.
- `CrashReplay` records the obstacles (`RecordObstacles`), which it finds in the group `MovableObstacles`.

## Static obstacles

A static obstacle is on collision layer 1, like the houses. The board collides with it through the physics engine, and `BoardController.CheckForCrash` compares closing speed × `Mass` with `CrashImpactThreshold`: a crash from 6.0 m/s along the contact normal. A slower contact, or one at the edge, lets the board slide past. The ragdoll, the loose board and movable obstacles collide with it as well. Cars move kinematically and would not be stopped by it; the lanes end at the kerb, 0.6 m before the static points. `CrashReplay` does not record static obstacles, since they stay in place.

The board hits the poles of the traffic signals in the same way. They are part of `HillChunk.tscn`, the same in every chunk, and do not come from the pool (see [TrafficSystem.md](TrafficSystem.md#signals)).

`StreetLight.tscn`:

- The origin of the model lies between the post and the lamp. The scene shifts it by 1.17 m, so that the post stands on the spawn point, and turns it, so that the arm points to +Z, over the street.
- The model is lowered by 0.05 m. On the 17° slope the ground falls by 0.04 m from the middle of the post to its lower edge.
- The collision shape is a cylinder around the post, 0.27 m wide and 6.9 m high. The arm, 6.6 m and more above the ground, has none.

`tree1.tscn`:

- The origin of the model lies in the middle of the trunk, whose roots reach 0.7 m to the sides. The scene moves the model back by 0.6 m, so that the roots stay on the kerb, and lowers it by 0.12 m, so that they reach into the ground on the lower side of the slope too.
- The collision shape is a cylinder around the trunk, 0.7 m wide, up to 3.5 m above the ground. The mesh of the trunk does not serve: the board takes the roots for a ramp, which lifted it by up to 0.9 m.
- The canopy has no collision shape. It begins 2.8 m above the road and 2.3 m above the sidewalk; while the board is on the ground, the chase camera is at most 1.8 m above it. Its edge reaches up to 0.2 m into the bays of the houses.

After a hit at less than 6 m/s in the middle of a post or trunk, the board stands still until the rider turns away. The motion model does not take the stop over: it keeps the speed of the hit. While a surface too steep for floor takes more than half of that speed, neither the slope nor `Forward` adds to it (`BoardController.IsHeldByWall`), so the board can be held for any length of time without a crash. The same goes for walls and parked cars. Off the middle the board slides past. Time from the hit until it is 2 m past the middle, on the 17° slope without steering:

| Off the middle of | 0.05 m | 0.1 m | 0.2 m | 0.3 m |
|---|---|---|---|---|
| a post, hit at 3.8 m/s | 2.5 s | 0.7 s | 0.6 s | 0.6 s |
| a post, hit at 0.5 m/s | 1.4 s | 1.3 s | 1.2 s | 1.1 s |
| a trunk, hit at 3.7 m/s | 5.5 s | 2.6 s | 0.8 s | 0.7 s |
| a trunk, hit at 0.4 m/s | 9.2 s | 1.5 s | 1.4 s | 1.3 s |

## Adding an obstacle

### Movable

1. Create a scene like `RecyclingBin.tscn`: the root is a `RigidBody3D` with the script `MovableObstacle.cs`, its origin on the ground below the model, the front toward +Z.
2. Set the mass, the centre of mass, a physics material and one convex collision shape; the collision layer 2 and the mask 1, 2 and 5. Keep the shape simple, without thin edges: a slender post whose shape ended in an edge sank through the road in 51 of 3600 drops. Turn on `continuous_cd` for an obstacle lighter than the bins.
3. Add the root to the group `PedestrianObstacles`.
4. Add the scene to `ObstacleScenes` of `ObstaclePool` in `level.tscn` and in `MainMenu.tscn`.
5. Create an `ObstacleBudget` for it beside the scene, as `recycling_bin_budget.tres`, and add it to `ObstacleBudgets` of `HillChunk.tscn`. The obstacle then shares the spawn points of the type `MovableProp` with the others.

For a variant that differs only in its colour, inherit a scene from the existing one and set *Surface Material Override* on its mesh, as `TrashBin.tscn` does.

### Static

1. Create a scene like `StreetLight.tscn`: the root is a `StaticBody3D` with the script `StaticObstacle.cs`, its origin on the ground below the model, the front toward +Z. Keep the collision layer 1.
2. Add a collision shape for the part that can be hit. If the obstacle stands upright, let the model reach below the origin, so that no gap shows on the lower side.
3. Add the root to the group `PedestrianObstacles`.
4. Add the scene to `ObstacleScenes` of `ObstaclePool` in `level.tscn` and in `MainMenu.tscn`.
5. Create an `ObstacleBudget` for it beside the scene, as `streetlight_budget.tres`, and add it to `ObstacleBudgets` of `HillChunk.tscn`. The obstacle then shares the spawn points of the type `StaticProp` with the others. Set its `CornerWeight` to 0 if it hides the cross street.

## Models

The traffic cone and the construction drum have no texture. Each face has one normal and one colour, from a cell of `assets/materials/house_palette.png`. The material is `toon_scenery.tres`: the import settings put it in place of the material `Prop` of the file.

| Model | Size | Triangles |
|---|---|---|
| `traffic_cone.glb` | 0.56 × 0.55 × 0.90 m | 172 |
| `construction_drum.glb` | 0.75 × 0.75 × 1.20 m | 332 |

### Traffic cone

Meshy generated the shape. `tools/bake_prop.py` turned it into the model: it colours the faces, cuts the mesh at the edges of the coloured bands and leaves out faces that cannot be seen from outside.

Another upright prop in orange, white and black:

1. Generate an image with Meshy (`nano-banana-2-1`, 4 credits) from this prompt. The table shows what stood in place of `<object>`, `<sides>` and `<colours>` for the cone:

   > Low-poly 3D video game model of `<object>`. Simple blocky shape built from large flat planar facets with crisp hard edges: `<sides>`, flat shading, very few polygons. Every part has ONE solid flat colour: `<colours>`. The band edges are straight, level and sharp. No textures, no gradients, no reflections, no logos, no text, no dirt, no scratches, no outlines. Three-quarter front view from slightly above, whole object visible, centred on a plain solid medium grey background, no ground shadow.

   | | Traffic cone |
   |---|---|
   | `<object>` | a classic road traffic cone: a tall truncated cone with a small flat top, standing on a flat square base plate with chamfered corners |
   | `<sides>` | the cone has exactly twelve flat sides |
   | `<colours>` | the cone is solid orange (#FC7239) with two solid white horizontal bands around it, a wide band above the middle and a narrower band below it; the square base plate is solid black |

2. Turn the image into a model (15 credits): model type `smart-topology`, geometry `meshy-t2.5`, texture `meshy-n1`, 500 triangles.
3. Bake it. The arguments are the name of the mesh and the height in metres; `--width` changes the proportions:

   ```
   pip install bpy
   python tools/bake_prop.py meshy.glb assets/models/Environment/Obstacles/traffic_cone.glb TrafficCone 0.9 --width 0.56
   ```

   It prints the number of edges at a hole, which should be 0, and the heights of the bands.
4. In the import settings, give the material `Prop` the external material `toon_scenery.tres`, then add the obstacle as described [above](#movable).

The script tells the parts apart by the colours of the prompt, with `classify` of `tools/bake_vehicle.py` (see [vehicles.md](vehicles.md)).

### Construction drum

`tools/build_construction_drum.py` builds the model from its outline, without Meshy: a barrel with twelve sides on a black rubber ring, in five bands, each set back by 12 mm from the one below it, with a handle on the lid. The constants at the top of the script set the sizes and the bands. After a change, run it and let Godot import the file; if the outline has changed, adapt the collision shape in `ConstructionDrum.tscn` too:

```
pip install bpy
python tools/build_construction_drum.py
```

### Trash bin

The trash bin has the model of the recycling bin with a texture of its own. `tools/bake_trash_bin_texture.py` makes `trash_bin_0.png` from `recycling_bin_0.png`: it removes the recycling symbols on the sides and the drawings on the label of the lid, and turns the greens to blue at the same lightness. `HUE_TURN` and `CHROMA` in the script set the colour:

```
pip install numpy opencv-python
python tools/bake_trash_bin_texture.py
```

## Verification

`dotnet test tests/Obstacles.Tests` tests `ObstacleAllocation` without the engine: numbers, weights and the turns of the kinds.

`tools/obstacle_check.gd` lets the board ride through `level.tscn` until three chunks are recycled and resets it, with the obstacles knocked about, and checks placement, rest, pool, seeds, budgets and locations, the last three on a street without parked cars. Then it lets the board roll into a recycling bin on a slope: in the middle and off it, fast enough to crash, and with the bin against a wall; into a trash bin; and into a traffic cone and a construction drum, also at a speed at which a bin would be a crash. Last it lets the board roll into a streetlight and into a tree, in the middle and at their edge, and past them, 3.5 and 4 cm beside the rider's shape. It makes 123 checks and exits with code 1 if one fails:

```
godot --headless --path . --fixed-fps 60 -s res://tools/obstacle_check.gd
```

`tools/crash_replay_check.gd` checks the replay with a bin thrown at the crash.

Measured with the recycling bin:

| Case | Result |
|---|---|
| 60 s ride with 7 recycled chunks | constant number of nodes; undisturbed obstacles stay within 0.0001 m of their points |
| Placing a chunk's obstacles, 23 points | 0.5 ms |
| 84 hits on a 17° slope at 6.4–24.2 m/s, with a rider's shape of 0.5 m instead of 0.25 m in radius | the board stays on the ground, loses 9–33 % of its speed at the first contact and turns by at most 13°; both together keep 74–93 % of the kinetic energy; crashes only at 24.2 m/s |
| 36 hits on a 17° slope, followed to the end | the bins come to rest within 14 s, at most 110 m away |
| 261 hits at the spawn points of `level.tscn`, nine combinations of speed (4–20.5 m/s) and direction | no bin got stuck in a house or in the ground, or below it |
| Bin between the board and a wall | the bin moves by at most 0.1 m; the board goes on at 0.3 m/s, at last at 0.9 m/s, until the wall holds it |
| Bin 1.4 m before a trunk, as at x 8.6, z 56, 70 hits at 4–19 m/s | the trunk stops the bin; it gets up to 0.15 m into the trunk for a few steps, and none stays there |
| 45 s with 20 cars, 15 pedestrians and a bin at every point | no bin moved; pedestrians kept 1.16 m from the bins' centres and stood still for at most 0.1 s |

Measured with all movable obstacles:

| Case | Recycling bin, trash bin | Traffic cone | Construction drum |
|---|---|---|---|
| Draws, 4000 chunk seeds | 2.01 and 1.99 per chunk | 1.00 per chunk | 0.97 per chunk |
| 60, 55 and 60 hits by the board on a 17° slope, up to 0.45 m off the middle | 6.1–24.2 m/s | 6.1–24.2 m/s | 6.1–24.2 m/s |
| – crashes | 10, all at 21.8 and 24.2 m/s | 0 | 0 |
| – the board loses at the first contact | 9–24 % of its speed | 1–7 % | 6–18 % |
| – and turns by at most | 8.5° | 1.7° | 5.4° |
| – the obstacle comes to rest within | 15.4 s and 105 m | 12.1 s and 105 m | 14.5 s and 98 m |
| 1500 hits at the spawn points of `level.tscn`, 5–36 m/s in four directions: through the road | 0 | 0; with `continuous_cd` off 67 | 0; with `continuous_cd` off 3 |
| – over the edge of the level at 5–20 m/s, at 25–36 m/s | 2, 34 | 3, 24 | 0, 11 |
| 16,200 drops on the road in any pose, at up to 25 m/s and 40 rad/s: through the road | 0 | 2 | 0 |
| – still moving after 12 s | 57 | 72 | 1556, at 2.6 m/s at the most; after 30 s 13 of 1800 |
| Three runs of 45 s with 24 pedestrians and an obstacle at every point | none moved, 1.03 m from the pedestrians' centres at the least | none moved, 1.14 m | none moved, 1.13 m |

The two bins gave the same results. `CrashReplay` takes 0.09 ms per physics step to record the actors of the level, 0.03 ms more than with the recycling bin as the only movable obstacle.

Measured with the static obstacles:

| Case | Streetlight | Tree |
|---|---|---|
| Draws, 4000 chunk seeds | 2.99 per chunk | 2.00 per chunk |
| Hits on a 17° slope that crash in the step of the contact; the obstacle does not move, and the board stays in front of it | up to 0.25 m off the middle, 9.1–24.2 m/s | up to 0.4 m off the middle, 9.1–24.2 m/s |
| Hits near the edge | 0.3 m off: rolls past at 9.1 m/s, crash from 13.6 m/s; 0.35 m off: rolls past up to 13.6 m/s, crash from 18.0 m/s; from 0.4 m on no contact | 0.45 and 0.5 m off: rolls past at 9.1 m/s, crash from 13.6 m/s; 0.55 m off: rolls past up to 13.6 m/s, crash from 18.0 m/s; from 0.6 m on at most a touch |
| Least distance to a car, two runs of 120 s with up to 20 cars | 2.1 m | 2.6 m |

With an obstacle at every point, the pedestrians' path along the whole right sidewalk is complete and keeps at least 0.94 m from posts and trunks (three run seeds, three chunks each, with the scenes as drawn and with trees at all points that allow them).

`backface_collision` is on for the collision shape of the intersection in `HillChunk.tscn`. At two of the corners the triangles of its mesh face down, and Jolt ignores the back of a triangle. Without it, 6 of 120 hits at 17 and 20.5 m/s left a bin stuck or lost there, and the board sank 0.39 m into the sidewalk.

## Limitations

- The navigation mesh is baked when a chunk is placed. Pedestrians do not walk around an obstacle knocked into their way; they push it aside.
- The contact with the board is an impulse per step. During a hit the rider's capsule overlaps the obstacle by up to 0.26 m for up to 0.15 s.
- A car can push an obstacle over the edge of the level: of 30 put into the lanes, 5 to 9 bins or cones and 2 to 10 drums in 40 s. A hit can send one along a cross street and over its open end, mostly at 25 m/s and more. It falls until its chunk is recycled.
- A cone can sink through the road when it hits it at an angle at which the physics engine takes the wrong side of the mesh: 2 of 16,200 drops. It is gone until its chunk is recycled.
