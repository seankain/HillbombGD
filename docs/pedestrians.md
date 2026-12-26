# Pedestrians

Each chunk has a `HumanNpcSpawner` that keeps up to `MaxActive` pedestrians walking between random places. They wait at the crosswalks for the traffic lights and dash out of the way of the skateboarder.

## States

`MobileNpc.State`:

| `PedestrianState` | What the pedestrian does | Ends when | Clip |
|---|---|---|---|
| `Walking` | walks to the destination at a speed of 1 to 2.5 m/s | | `WalkPhone` |
| `WaitingToCross` | stands 0.3 to 1.2 m before the kerb and faces the street | the crosswalk is free, see below | `StandPhone` |
| `Crossing` | walks over the road, faster than usual if time is short | the far kerb is reached | `WalkPhone`, above 3 m/s `PanicRun` |
| `Panicking` | dashes to the side, then cowers | the skateboarder has been away for `CalmDownTime` | `PanicRun`, `PanicStand` |
| `KnockedDown` | lies on the ground as a ragdoll | the spawner uses the pedestrian again | |

Panic takes precedence over walking, waiting and crossing. Afterwards the pedestrian plans the path anew; on the road the crossing goes on. A contact with the board knocks a pedestrian down in every state.

## Crosswalks

`Crosswalk` marks the road between two kerbs and paints the stripes. Its X axis points along the street, its Z axis across. `HillChunk.tscn` has two below `Intersection`, at the ramps of the kerbs:

| Crosswalk | Place in the chunk | Cars that cross it | Pedestrians cross during |
|---|---|---|---|
| `MainStreetCrosswalk` | z 97.7 m, before the junction | `Straight` | the green phase of the side street |
| `SideStreetCrosswalk` | x 11.9 m, right of the main street | `Cross` | the green phase of the main street |

A pedestrian steps onto the road when

1. the cars have red for long enough: `TrafficLightController.GetRedTimeLeft` minus a reserve of 1 s has to suffice at 2.4 m/s (`CrossingPace`). The red phase lasts 12 s, so the first 4.5 s of it or so serve to set out;
2. no car is on the way that could not stop any more: `TrafficSimulator.IsCarOnTheWay`. Cars that wait at their stop line do not count.

On the road the pedestrian walks fast enough to arrive 1 s before the cars get green, and runs if held up by the skateboarder. Cars look at the lights only and do not see pedestrians.

Stop lines have to lie so far back that the car, 1.8 m of which are in front of the waypoint, does not stand on the stripes. For that reason there is no crosswalk on the main street behind the junction: oncoming cars wait there.

## Panic

`Approach` takes the skateboarder's velocity as constant and computes when and how far to the side the pedestrian will be passed. A pedestrian panics if that is less than 2 m, sooner than the pedestrian's own alarm time, and the speed is at least 2 m/s. The alarm time is drawn from `AlarmTimeRange`.

`Dodge` chooses the side: the one that gets the pedestrian farther from the course before the skateboarder is there, up to 2.5 m. So a pedestrian next to a wall runs across the course if there is time. The room to either side is measured on the navigation mesh, which leaves out obstacles; the road counts as blocked for those who are not on it. The choice is made again every 0.25 s while the skateboarder comes closer, because that one steers.

## Where they walk

The hidden planes below `HumanNpcSpawner/NavigationRegion3D` outline the area: the right sidewalk, the two right corners, both crosswalks, the upper left corner and 20 m of the side street's sidewalk behind it. The left sidewalk of the slope is left out, because its collision surface lies up to 0.5 m above the visible one ([obstacles.md](obstacles.md#movable-points)). Nobody is spawned on the road or sent to a place on it.

## Clips

The model comes with `WalkPhone` only. `tools/bake_pedestrian_animations.gd` poses the others and writes them to `assets/models/Npcs`. In `WalkPhone` the soles are 0.062 m above the origin; `HumanNpc.tscn` lowers the model by 0.07 m, which includes the gap below the capsule.

## Tuning

| Parameter | Default | Location | Effect |
|---|---|---|---|
| `AlarmTimeRange` | 0.8 to 1.8 s | MobileNpc | Warning at which pedestrians notice the skateboarder; shorter means more hits |
| `CalmDownTime` | 1.5 s | MobileNpc | Time until they walk on |
| `DangerDistance`, `MinSpeed` | 2.0 m, 2.0 m/s | Approach | What frightens them |
| `Speed`, `Acceleration`, `SafeDistance` | 4.5 m/s, 10 m/s², 2.5 m | Dodge | The dash |
| `BriskWalk`, `Reserve` | 2.4 m/s, 1.0 s | CrossingPace | How late they still set out, and how early they arrive |
| `MaxActive`, `PoolSize` | 5, 8 | HumanNpcSpawner | Pedestrians per chunk |

## Verification

`dotnet test tests/Pedestrians.Tests` tests `CrossingPace`, `Approach` and `Dodge` without the engine.

`tools/pedestrian_check.gd` runs `level.tscn`. `lights` sends pedestrians over the crosswalks in the traffic; `panic` moves the board toward them, and with `calm` they do not see it:

```bash
godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- lights
godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- panic speed=14
godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- panic calm
```

| Case | Result |
|---|---|
| 200 s, 228 crossings | nobody on the road while its cars had green or yellow; nobody touched by a car; longest wait 17.7 s |
| Board at 14 m/s, up to 1.5 m beside the pedestrian, 200 s on the sidewalk | 1 of 53 hit; without panic 16 of 35 |
| Same on the sidewalk and at the crosswalks, 120 s, at 8 and 20 m/s | none of 19 and none of 37 hit |
| Pedestrians used again after a hit | 11 of 11 upright and walking |
| Settings of the game, 150 s | 2.4 crossings of the main street per minute and chunk; someone on that crosswalk 22 % of the time |

## Limitations

- Cars do not brake for pedestrians.
- Pedestrians do not react to the ragdoll of a crashed rider.
- They pass through each other.
