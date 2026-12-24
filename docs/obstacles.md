# Obstacles

Obstacles stand at marked places in the street chunks. Each time a chunk is placed or recycled, every spawn point in it draws whether an obstacle stands there, and a pool supplies the obstacle. The first obstacle is the recycling bin, a `RigidBody3D` that is knocked away by what hits it. Cars and pedestrians have spawners of their own (see [TrafficSystem.md](TrafficSystem.md)).

## Overview

```
level.tscn
├── HillChunks (ChunkCycler, ObstaclePool = ../ObstaclePool)
│   ├── HillChunk (HillChunk)
│   │   ├── ObstacleSpawnPoints
│   │   │   └── SpawnL00 … SpawnR04 (ObstacleSpawnPoint x10)
│   │   └── placed obstacles
│   ├── HillChunk2 ...
│   └── HillChunk3 ...
└── ObstaclePool (ObstacleScenes = [RecyclingBin.tscn], PoolSize = 30)
    └── stored obstacles (hidden, outside the physics space)
```

| File | Purpose |
|---|---|
| `assets/Scripts/Obstacles/ObstacleSpawnPoint.cs` | marks a place where an obstacle may stand |
| `assets/Scripts/Obstacles/ObstaclePool.cs` | creates the obstacles once, places them and takes them back |
| `assets/Scripts/Obstacles/MovableObstacle.cs` | root of an obstacle that can be knocked away |
| `assets/Scripts/HillChunk.cs` | `PlaceObstacles`: the draws for one chunk |
| `assets/Scripts/ChunkCycler.cs` | `PlaceContent`: calls it for every placement of a chunk |
| `assets/Scenes/BoardController.cs` | `PushObstacles`: contact with the board |
| `assets/models/Environment/Obstacles/RecyclingBin.tscn` | the recycling bin |
| `tools/obstacle_check.gd` | headless check |

## Types

A spawn point names the type of obstacle that may stand there, and `IObstacleType.ObstacleType` gives the type of an obstacle.

| `ObstacleType` | Root node | Obstacles |
|---|---|---|
| `MovableProp` | `MovableObstacle` (`RigidBody3D`) | recycling bin |
| `StaticProp` | none yet, see [Static](#static) | planned: street signs, street lights |
| `Vehicle`, `Human` | | cars and pedestrians, not placed by the pool |

## Spawn points

`ObstacleSpawnPoint` is a `Marker3D`. Obstacles are placed at these nodes only. To add one, add an `ObstacleSpawnPoint` anywhere below the root of `HillChunk.tscn`, or duplicate one below `ObstacleSpawnPoints`, and set its transform:

- The origin lies on the ground.
- +Y points up from the ground, on the slope at a right angle to it.
- +Z points to where the front of the obstacle faces. The present points face the street.

| Export | Default | Effect |
|---|---|---|
| `ObstacleType` | `MovableProp` | Type of the obstacles that may stand here |
| `SpawnChance` | 0.5 | Chance of an obstacle, drawn at every placement of the chunk |
| `MaxTurnDeg` | 10 | Largest turn about +Y to either side, drawn with it, degrees |

Obstacles stand on the collision surface of the ground, which is not everywhere the visible one. Measured on the slope of the chunk (z 0–95 m, 760 samples per strip):

| Strip | Surfaces within 1 cm of each other | Collision surface above the visible one, median and maximum |
|---|---|---|
| Edges of the road, \|x\| 6.0–7.4 m | 97 % | 0 and 0.38 m |
| Right sidewalk, x 8.3–12.0 m | 76 % | 0.005 and 0.50 m |
| Left sidewalk, x −12.0 to −8.3 m | 18 % | 0.115 and 0.52 m |

The ten points, seven at the edges of the road and three on the sidewalks, stand where the surfaces agree within 6 mm. At other places an obstacle can appear to float.

## Placement and pool

`ChunkCycler.PlaceContent` runs for each chunk at startup, when it is recycled and at every respawn. It calls `HillChunk.PlaceObstacles(pool, chunkSeed)`, which

1. returns the chunk's obstacles to the pool, wherever they have been knocked;
2. draws for each spawn point whether an obstacle stands there, how far it is turned and which stored obstacle of the type it is;
3. has the pool put it there, at rest.

The draws come from `HouseRandom`, seeded by the chunk seed and the point's index, so the same `RunSeed` and the same sequence of placements give the same obstacles (see [Determinism and Seeding](procedural-houses-design.md#determinism-and-seeding)).

The pool creates `PoolSize` instances of each scene in `ObstacleScenes` at startup. Afterwards obstacles only change their parent, so recycling a chunk creates no nodes. A stored obstacle is hidden and disabled, which also takes it out of the physics space. `PoolSize` 30 equals the number of spawn points in the three chunks. If no obstacle is left for a point, the point stays empty and the pool prints a warning once.

The placement precedes `CycleObstacles`. The navigation rebake requested there cuts out the places of the nodes in the group `PedestrianObstacles`, so pedestrians walk around the obstacles.

## Movable obstacles

### Collision layers

| Layer | Bodies | Movable obstacles collide with them |
|---|---|---|
| 1 | ground, houses, cars, pedestrians, board | yes, except with the board |
| 2 | movable obstacles | yes |
| 3 | cars, besides layer 1 | through layer 1 |
| 5 | the rider's ragdoll | yes |

### Contact with the board

The physics engine does not handle this contact:

- The board's collision mask leaves out layer 2. The board takes surfaces up to 75° for floor (`floor_max_angle`), so a tipped bin would be a ramp.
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
- The ragdoll of a crashed rider collides with the obstacles; the loose board does not.
- `CrashReplay` records the obstacles (`RecordObstacles`), which it finds in the group `MovableObstacles`.

## Adding an obstacle

### Movable

1. Create a scene like `RecyclingBin.tscn`: the root is a `RigidBody3D` with the script `MovableObstacle.cs`, its origin on the ground below the model, the front toward +Z.
2. Set the mass, the centre of mass, a physics material and a convex collision shape; the collision layer 2 and the mask 1, 2 and 5.
3. Add the root to the group `PedestrianObstacles`.
4. Add the scene to `ObstacleScenes` of `ObstaclePool` in `level.tscn`. The spawn points of the type `MovableProp` then draw from all movable obstacles.

### Static

The pool, the spawn points and the placement take any `Node3D` that implements `IObstacleType`. A static obstacle needs a class for its root:

```csharp
[GlobalClass]
public partial class StaticObstacle : StaticBody3D, IObstacleType
{
	public ObstacleType ObstacleType => ObstacleType.StaticProp;
}
```

Then create its scene on collision layer 1, in the group `PedestrianObstacles`, add it to `ObstacleScenes`, and add spawn points of the type `StaticProp`. A trial with a post on half of the spawn points placed posts and bins at the points of their types only, and the board crashed into a post as into a wall.

One effect to expect: a slower hit stops the board, but the motion model does not take the stop over. On a slope it gains speed while the board stands still, until that counts as a crash: on 17°, 1.8 s after a hit at 1.3 m/s. The same happens at walls.

## Verification

`tools/obstacle_check.gd` lets the board ride through `level.tscn` until three chunks are recycled and resets it, with the obstacles knocked about, and checks placement, rest, pool and seeds. Then it lets the board roll into a bin on a slope: in the middle and off it, fast enough to crash, and with the bin against a wall. It makes 57 checks and exits with code 1 if one fails:

```
godot --headless --path . --fixed-fps 60 -s res://tools/obstacle_check.gd
```

`tools/crash_replay_check.gd` checks the replay with a bin thrown at the crash.

Measured with the recycling bin:

| Case | Result |
|---|---|
| Draws, 4000 chunk seeds | 4.98 obstacles per chunk (10 points, chance 0.5), turned by −10° to 10° |
| 60 s ride with 7 recycled chunks | constant number of nodes; undisturbed obstacles stay within 0.0001 m of their points |
| Placing a chunk's obstacles | 0.3 ms |
| 84 hits on a 17° slope at 6.4–24.2 m/s | the board stays on the ground, loses 9–33 % of its speed at the first contact and turns by at most 13°; both together keep 74–93 % of the kinetic energy; crashes only at 24.2 m/s |
| 36 hits on a 17° slope, followed to the end | the bins come to rest within 14 s, at most 110 m away |
| 261 hits at the spawn points of `level.tscn`, nine combinations of speed (4–20.5 m/s) and direction | no bin got stuck in a house or in the ground, or below it |
| Bin between the board and a wall | the bin moves by at most 0.1 m; the board goes on at 0.3 m/s or less |
| 45 s with 20 cars, 15 pedestrians and a bin at every point | no bin moved; pedestrians kept 1.16 m from the bins' centres and stood still for at most 0.1 s |

`backface_collision` is on for the collision shape of the intersection in `HillChunk.tscn`. At two of the corners the triangles of its mesh face down, and Jolt ignores the back of a triangle. Without it, 6 of 120 hits at 17 and 20.5 m/s left a bin stuck or lost there, and the board sank 0.39 m into the sidewalk.

## Limitations

- The navigation mesh is baked when a chunk is placed. Pedestrians do not walk around an obstacle knocked into their way; they push it aside.
- The contact with the board is an impulse per step. During a hit the rider's capsule overlaps the obstacle by up to 0.36 m for about 0.2 s.
- A car can press an obstacle through the street where the slope meets the intersection, or push it over the edge of the level: of 30 bins put into the lanes, 2 to 5 and 3 to 5 in 40 s. It falls until its chunk is recycled.
