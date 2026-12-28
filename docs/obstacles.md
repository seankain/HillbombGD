# Obstacles

Obstacles stand at marked places in the street chunks. Each time a chunk is placed or recycled, it draws how many obstacles of each scene it gets and at which of its spawn points they stand, within [budgets](#budgets) that are set per scene. A pool supplies the obstacles. There are two kinds: movable obstacles, such as the recycling bin, are knocked away by what hits them; static ones, such as the streetlight and the tree, do not move. Cars and pedestrians have spawners of their own (see [TrafficSystem.md](TrafficSystem.md)). Parked cars are part of the street's layout, which decides which spawn points are free (see [street-layout.md](street-layout.md)).

## Overview

```
level.tscn
├── HillChunks (ChunkCycler, ObstaclePool = ../ObstaclePool)
│   ├── HillChunk (HillChunk, ObstacleBudgets = [recycling_bin_budget, streetlight_budget, tree_budget])
│   │   ├── ObstacleSpawnPoints
│   │   │   ├── SpawnL00 … SpawnR04 (ObstacleSpawnPoint x10, MovableProp)
│   │   │   └── StaticSpawnL00 … StaticSpawnR04 (ObstacleSpawnPoint x10, StaticProp)
│   │   └── placed obstacles
│   ├── HillChunk2 ...
│   └── HillChunk3 ...
└── ObstaclePool (ObstacleScenes = [RecyclingBin.tscn, StreetLight.tscn, tree1.tscn], PoolSize = 30)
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
| `assets/models/Environment/Obstacles/StreetLight.tscn` | the streetlight |
| `assets/models/Environment/Obstacles/tree1.tscn` | the tree |
| `assets/models/Environment/Obstacles/*_budget.tres` | the budgets |
| `tests/Obstacles.Tests` | tests of `ObstacleAllocation` |
| `tools/obstacle_check.gd` | headless check |

## Types

A spawn point names the type of obstacle that may stand there, and `IObstacleType.ObstacleType` gives the type of an obstacle.

| `ObstacleType` | Root node | Obstacles |
|---|---|---|
| `MovableProp` | `MovableObstacle` (`RigidBody3D`) | recycling bin |
| `StaticProp` | `StaticObstacle` (`StaticBody3D`) | streetlight, tree |
| `Vehicle`, `Human` | | cars and pedestrians, not placed by the pool |

## Budgets

An `ObstacleBudget` is a resource for one scene. `ObstacleBudgets` of the root of `HillChunk.tscn` lists those of a chunk. All chunks of `level.tscn` are instances of that scene; one that is to have other budgets can override the list.

| Export | Default | Effect |
|---|---|---|
| `Scene` | | The obstacle; it has to be in `ObstacleScenes` of the pool |
| `MinPerChunk`, `MaxPerChunk` | 1, 3 | Least and largest number in a chunk; each number between them is equally likely |
| `RoadEdgeWeight`, `SidewalkWeight`, `KerbWeight`, `CornerWeight` | 1 | How common the obstacle is at the spawn points of each `ObstacleLocation`: a point with twice the weight is taken twice as often; 0 keeps the obstacle away from there |

The present budgets, and how often a point has the obstacle on a street without parked cars (200 chunk seeds):

| Budget | Per chunk | Weights | A point has one in |
|---|---|---|---|
| `recycling_bin_budget.tres` | 3–7 | 1 | road edge 48 %, sidewalk 50 % of the chunks |
| `streetlight_budget.tres` | 2–4 | 1, corner 3 | kerb 23 %, corner 60 % |
| `tree_budget.tres` | 1–3 | 1, corner 0 | kerb 24 %, corner never |

The budgets take turns and put one obstacle each on a free point, so that none takes all points before the others get one. Where the points do not suffice for all, the chunk gets fewer.

Parked cars and lanes take movable points on the road: 3 to 10 of the 10 are free, 5 at the median (1000 chunk seeds). A chunk then has 3–7 recycling bins as before, but 4.3 instead of 5.0 on average, on fewer points: a road edge point has one in 24 % of the chunks, a sidewalk point in 85 %. The static points on the kerb are always free.

## Spawn points

`ObstacleSpawnPoint` is a `Marker3D`. Obstacles are placed at these nodes only. To add one, add an `ObstacleSpawnPoint` anywhere below the root of `HillChunk.tscn`, or duplicate one below `ObstacleSpawnPoints`, and set its transform:

- The origin lies on the ground.
- +Y points up from the ground. For a movable obstacle it is at a right angle to the slope, for a static one that stands upright, such as the streetlight, it is vertical.
- +Z points to where the front of the obstacle faces. The present points face the street.

A point stays empty while a parked car or a lane is less than 0.5 m from its origin (`ObstacleMargin` in `HillChunk`).

| Export | Default | Effect |
|---|---|---|
| `ObstacleType` | `MovableProp` | Type of the obstacles that may stand here |
| `Location` | `RoadEdge` | Part of the street where the point lies, for the weights of the budgets |
| `Scenes` | empty | Scenes that may stand here; empty allows all of the type |
| `MaxTurnDeg` | 10 | Largest turn about +Y to either side, drawn at every placement of the chunk, degrees; 0 at the static points |

| `ObstacleLocation` | Points |
|---|---|
| `RoadEdge` | 7 movable, on the road beside the kerb |
| `Sidewalk` | 3 movable: `SpawnL00`, `SpawnR01`, `SpawnR04` |
| `Kerb` | 8 static, between the driveways |
| `Corner` | 2 static, before the intersection: `StaticSpawnL04`, `StaticSpawnR04` |

The obstacles of a given `RunSeed` change with the points, their locations and the budgets.

### Movable points

Obstacles stand on the collision surface of the ground, which is not everywhere the visible one. Measured on the slope of the chunk (z 0–95 m, 760 samples per strip):

| Strip | Surfaces within 1 cm of each other | Collision surface above the visible one, median and maximum |
|---|---|---|
| Edges of the road, \|x\| 6.0–7.4 m | 97 % | 0 and 0.38 m |
| Right sidewalk, x 8.3–12.0 m | 76 % | 0.005 and 0.50 m |
| Left sidewalk, x −12.0 to −8.3 m | 18 % | 0.115 and 0.52 m |

The ten movable points, seven at the edges of the road and three on the sidewalks, stand where the surfaces agree within 6 mm. At other places an obstacle can appear to float.

### Static points

The ten static points stand on the kerb, 7.8 m from the middle of the street, where both surfaces agree within 0.1 mm:

| z in the chunk | 3.5 | 19.5 | 38.5 | 57.5 | 76.5 | 93.5 |
|---|---|---|---|---|---|---|
| Left | yes | yes | yes | no: 3 m after the end of the rail | yes | yes |
| Right | yes | no: inside the grind box | yes | yes | yes | yes |

The kerb is lowered for driveways every 19 m (z 6–13, 26–33, 45–52, 64–71 and 84–91 m). The points lie between these places.

The two points before the intersection (z 93.5) have the location `Corner`. Streetlights are the most common there, and `CornerWeight` of the tree is 0: trees there would hide the cross traffic: together 46–81 % of the places where the chase camera can see a crossing car, from 77 m to 27 m before the first cross lane. Trees at the two points before them (z 76.5) hide 59 % at 77 m, 8 % at 47 m and nothing from 37 m on.

## Placement and pool

`ChunkCycler.PlaceContent` runs for each chunk at startup, when it is recycled and at every respawn. Once the houses and the street are laid out, it calls `HillChunk.PlaceObstacles(pool, chunkSeed)`, which

1. returns the chunk's obstacles to the pool, wherever they have been knocked;
2. draws the number of obstacles of each budget and their spawn points (`ObstacleAllocation`), without the points that are not free;
3. has the pool put them there, at rest, each turned by a drawn angle.

The draws come from `HouseRandom`, seeded by the chunk seed, so the same `RunSeed` and the same sequence of placements give the same obstacles (see [Determinism and Seeding](procedural-houses-design.md#determinism-and-seeding)). They choose a scene, not one of the stored obstacles, because the order of these depends on the placements before.

The pool creates `PoolSize` instances of each scene in `ObstacleScenes` at startup. Afterwards obstacles only change their parent, so recycling a chunk creates no nodes. A stored obstacle is hidden and disabled, which also takes it out of the physics space. `PoolSize` 30 equals the number of spawn points of each type in the three chunks. If no obstacle is left for a point, the point stays empty and the pool prints a warning once. It also warns about a budget whose scene it does not have.

The placement precedes `CycleObstacles`. The navigation rebake requested there cuts out the places of the nodes in the group `PedestrianObstacles`, so pedestrians walk around the obstacles.

## Movable obstacles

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
| 10 kg | 51 m/s, more than the terminal speed |
| 30 kg, the recycling bin | 21.0 m/s |
| 75 kg | 12.0 m/s |
| fixed | 6.0 m/s |

### Other contacts

- Cars and pedestrians move kinematically: they push obstacles and are not slowed by them.
- An obstacle that is thrown against a pedestrian knocks the pedestrian down ([pedestrians.md](pedestrians.md#hits)).
- The ragdoll of a crashed rider collides with the obstacles; the loose board does not.
- `CrashReplay` records the obstacles (`RecordObstacles`), which it finds in the group `MovableObstacles`.

## Static obstacles

A static obstacle is on collision layer 1, like the houses. The board collides with it through the physics engine, and `BoardController.CheckForCrash` compares closing speed × `Mass` with `CrashImpactThreshold`: a crash from 6.0 m/s along the contact normal. A slower contact, or one at the edge, lets the board slide past. The ragdoll, the loose board and movable obstacles collide with it as well. Cars move kinematically and would not be stopped by it; the lanes end at the kerb, 0.6 m before the static points. `CrashReplay` does not record static obstacles, since they stay in place.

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
| a post, hit at 3.8 m/s | 6.2 s | 3.0 s | 0.8 s | 0.7 s |
| a post, hit at 0.3 m/s | 2.6 s | 1.5 s | 1.4 s | 1.4 s |
| a trunk, hit at 3.8 m/s | | 5.7 s | 1.4 s | 0.8 s |
| a trunk, hit at 0.3 m/s | | 3.6 s | 1.6 s | 1.5 s |

## Adding an obstacle

### Movable

1. Create a scene like `RecyclingBin.tscn`: the root is a `RigidBody3D` with the script `MovableObstacle.cs`, its origin on the ground below the model, the front toward +Z.
2. Set the mass, the centre of mass, a physics material and a convex collision shape; the collision layer 2 and the mask 1, 2 and 5.
3. Add the root to the group `PedestrianObstacles`.
4. Add the scene to `ObstacleScenes` of `ObstaclePool` in `level.tscn`.
5. Create an `ObstacleBudget` for it beside the scene, as `recycling_bin_budget.tres`, and add it to `ObstacleBudgets` of `HillChunk.tscn`. The obstacle then shares the spawn points of the type `MovableProp` with the others.

### Static

1. Create a scene like `StreetLight.tscn`: the root is a `StaticBody3D` with the script `StaticObstacle.cs`, its origin on the ground below the model, the front toward +Z. Keep the collision layer 1.
2. Add a collision shape for the part that can be hit. If the obstacle stands upright, let the model reach below the origin, so that no gap shows on the lower side.
3. Add the root to the group `PedestrianObstacles`.
4. Add the scene to `ObstacleScenes` of `ObstaclePool` in `level.tscn`.
5. Create an `ObstacleBudget` for it beside the scene, as `streetlight_budget.tres`, and add it to `ObstacleBudgets` of `HillChunk.tscn`. The obstacle then shares the spawn points of the type `StaticProp` with the others. Set its `CornerWeight` to 0 if it hides the cross street.

## Verification

`dotnet test tests/Obstacles.Tests` tests `ObstacleAllocation` without the engine: numbers, weights and the turns of the kinds.

`tools/obstacle_check.gd` lets the board ride through `level.tscn` until three chunks are recycled and resets it, with the obstacles knocked about, and checks placement, rest, pool, seeds, budgets and locations, the last three on a street without parked cars. Then it lets the board roll into a bin on a slope: in the middle and off it, fast enough to crash, and with the bin against a wall. Last it lets the board roll into a streetlight and into a tree, in the middle and at their edge. It makes 83 checks and exits with code 1 if one fails:

```
godot --headless --path . --fixed-fps 60 -s res://tools/obstacle_check.gd
```

`tools/crash_replay_check.gd` checks the replay with a bin thrown at the crash.

Measured with the recycling bin:

| Case | Result |
|---|---|
| Draws, 4000 chunk seeds | 5.02 obstacles per chunk (10 points, budget 3–7), turned by −10° to 10° |
| 60 s ride with 7 recycled chunks | constant number of nodes; undisturbed obstacles stay within 0.0001 m of their points |
| Placing a chunk's obstacles, 20 points | 0.5 ms |
| 84 hits on a 17° slope at 6.4–24.2 m/s | the board stays on the ground, loses 9–33 % of its speed at the first contact and turns by at most 13°; both together keep 74–93 % of the kinetic energy; crashes only at 24.2 m/s |
| 36 hits on a 17° slope, followed to the end | the bins come to rest within 14 s, at most 110 m away |
| 261 hits at the spawn points of `level.tscn`, nine combinations of speed (4–20.5 m/s) and direction | no bin got stuck in a house or in the ground, or below it |
| Bin between the board and a wall | the bin moves by at most 0.1 m; the board goes on at 0.3 m/s or less |
| Bin 1.4 m before a trunk, as at x 8.6, z 56, 70 hits at 4–19 m/s | the trunk stops the bin; it gets up to 0.15 m into the trunk for a few steps, and none stays there |
| 45 s with 20 cars, 15 pedestrians and a bin at every point | no bin moved; pedestrians kept 1.16 m from the bins' centres and stood still for at most 0.1 s |

Measured with the static obstacles:

| Case | Streetlight | Tree |
|---|---|---|
| Draws, 4000 chunk seeds | 2.99 per chunk | 2.00 per chunk |
| Hits on a 17° slope that crash in the step of the contact; the obstacle does not move, and the board stays in front of it | 0, 0.2 and 0.4 m off the middle, 9.0–24.2 m/s | 0, 0.2, 0.4, 0.5 and 0.6 m off the middle, 9.0–22.8 m/s |
| Hits near the edge | 0.5 m off: rolls past at 9.1 m/s, crash from 13.6 m/s; 0.6 m off: rolls past up to 18.0 m/s, crash at 24.2 m/s | 0.7 m off: rolls past at 9.1 m/s, crash from 13.6 m/s; 0.8 m off: rolls past up to 18.0 m/s, crash at 22.8 m/s |
| Least distance to a car, two runs of 120 s with up to 20 cars | 2.1 m | 2.6 m |

With an obstacle at every point, the pedestrians' path along the whole right sidewalk is complete and keeps at least 0.94 m from posts and trunks (three run seeds, three chunks each, with the scenes as drawn and with trees at all points that allow them).

`backface_collision` is on for the collision shape of the intersection in `HillChunk.tscn`. At two of the corners the triangles of its mesh face down, and Jolt ignores the back of a triangle. Without it, 6 of 120 hits at 17 and 20.5 m/s left a bin stuck or lost there, and the board sank 0.39 m into the sidewalk.

## Limitations

- The navigation mesh is baked when a chunk is placed. Pedestrians do not walk around an obstacle knocked into their way; they push it aside.
- The contact with the board is an impulse per step. During a hit the rider's capsule overlaps the obstacle by up to 0.36 m for about 0.2 s.
- A car can press an obstacle through the street where the slope meets the intersection, or push it over the edge of the level: of 30 bins put into the lanes, 2 to 5 and 3 to 5 in 40 s. It falls until its chunk is recycled.
