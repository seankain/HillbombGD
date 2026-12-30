# Street layout

Each time a chunk is placed or recycled, it draws where cars are parked along its street: on the left, on the right, on both sides or not at all, along the kerb or at a right angle to it. The two lanes share the width that the parked cars leave, so the middle line, the traffic and the free space for the board shift from chunk to chunk. The model is a street such as Filbert Street in San Francisco, with cars parked at a right angle on one side and a narrow lane beside the other kerb.

![A chunk with cars parked at a right angle on the left](images/street-layout/ride.jpg)
*Pattern 5, "Perpendicular, left". Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

Left and right are those of the rider going down the hill: left is +X, the side of the oncoming lane. Node names such as `SpawnL00` and [obstacles.md](obstacles.md#static-points) call −X left. The code names the sides after their lanes, `Oncoming` and `Outgoing`.

## Patterns

![The eight patterns from above](images/street-layout/patterns.jpg)
*The patterns with one chunk seed, seen from above. The rider comes from below.*

| | Pattern | Weight | Share of the chunks | Stalls | Width of each lane beside the cars | Middle line shifted by |
|---|---|---|---|---|---|---|
| 1 | Open | 1 | 7 % | 0 | 6.0 m | 0 |
| 2 | Parallel, left | 2 | 14 % | 6 | 5.96 m | 1.2 m |
| 3 | Parallel, right | 2 | 14 % | 6 | 5.96 m | 1.2 m |
| 4 | Parallel, both sides | 2 | 14 % | 12 | 4.72 m | 0 |
| 5 | Perpendicular, left | 2.5 | 18 % | 13 | 4.36 m | 2.8 m |
| 6 | Perpendicular, right | 2.5 | 18 % | 9 | 4.36 m | 2.8 m |
| 7 | Perpendicular, left, then right | 1 | 7 % | 9 | 4.36 m | 2.8 m to either side |
| 8 | Perpendicular, right, then left | 1 | 7 % | 9 | 4.36 m | 2.8 m to either side |

The cars of the traffic are 2.9 to 3.2 m wide. For each bay the draw takes a share between 50 and 100 %, and each of its stalls is taken with this probability. It also decides which vehicle each car is, its place in its stall, its turn, its paint and, at a right angle, whether it has been parked backward (20 %).

## Overview

```
level.tscn
└── HillChunks (ChunkCycler)
    └── HillChunk (HillChunk, StreetLayout = StreetLayout)
        ├── OncomingEntry … OutgoingExit (TrafficWaypoint), moved to the side
        ├── OncomingBend0 …, OutgoingBend0 … (TrafficWaypoint, created at runtime)
        └── StreetLayout (StreetLayout, Patterns = [8 StreetPattern])
            ├── OncomingBay0 … 2, OutgoingBay0 … 2 (ParkingBay)
            ├── ParkedCarCar, ParkedSedanCar, ParkedSedanTire … (MultiMeshInstance3D, created at runtime)
            ├── ParkedCars (StaticBody3D, created at runtime)
            └── CentreLine, Stalls (MultiMeshInstance3D, created at runtime)
```

| File | Purpose |
|---|---|
| `assets/Scripts/Street/StreetLayout.cs` | lays out the street of a chunk |
| `assets/Scripts/Street/StreetPattern.cs` | resource: how cars are parked on each side, and the weight of the pattern |
| `assets/Scripts/Street/ParkingBay.cs` | marks a stretch of the kerb where cars can be parked |
| `assets/Scripts/Street/StreetPlanner.cs` | draws the parked cars and lays the lanes past them; engine-free |
| `assets/Scripts/Street/StreetSpec.cs`, `StreetPlan.cs`, `StreetSide.cs`, `ParkingKind.cs` | input and result of the planner; engine-free |
| `assets/Scripts/Street/StreetLane.cs` | moves the waypoints of a lane and adds those of its bends |
| `assets/Scripts/Street/ParkedCarBatch.cs` | draws the parked cars and builds their collision |
| `assets/Scripts/Street/RoadLines.cs` | paints lines on the road |
| `assets/Scripts/HillChunk.cs`, `ChunkCycler.cs` | `RegenerateStreet`, `PlaceContent`: a new layout for every placement of a chunk |
| `assets/models/Environment/Vehicles/Parked*.tscn` | the parked vehicles ([vehicles.md](vehicles.md)) |
| `assets/materials/vehicle_paint.gdshader`, `toon_parked_car.tres`, `vehicle_paints.tres` | their paint ([vehicles.md](vehicles.md#paint)) |
| `assets/materials/centre_line.tres` | the line between the lanes |
| `tests/Street.Tests` | tests of `StreetPlanner` |
| `tools/street_check.gd` | headless check |

## Placement

`ChunkCycler.PlaceContent` runs for each chunk at startup, when it is recycled and at every respawn. It draws, in this order:

1. the houses;
2. the street: `HillChunk.RegenerateStreet(chunkSeed)`;
3. the obstacles, which keep 0.5 m away from the parked cars and the lanes (`StreetLayout.IsFree`, see [obstacles.md](obstacles.md#spawn-points)).

The draws come from `HouseRandom`, seeded by the chunk seed, so the same `RunSeed` and the same sequence of placements give the same streets (see [Determinism and Seeding](procedural-houses-design.md#determinism-and-seeding)). No car drives on a chunk while it is laid out: those on a recycled chunk return to the pool.

## Bays

Cars are parked between the driveways, where the kerb is not lowered. Positions are measured along the slope from the top of the chunk:

| Bay | Left | Right |
|---|---|---|
| 13.6–27.2 m | no: grind box | yes |
| 34.5–47.1 m | yes | yes |
| 54.4–66.9 m | yes | no: rail |
| 74.2–87.8 m | yes | yes |

A `ParkingBay` is a child of `StreetLayout` with its origin at the kerb, in the middle of the stretch; `Length` is its length. The planner divides it into as many stalls as fit and centres them.

| | Along the kerb | At a right angle |
|---|---|---|
| Stall, along the kerb | 6.19 m | 2.58 m |
| Stall, into the street | 2.48 m | 5.69 m |
| Gap between car and kerb | 0.15–0.35 m | 0.15–0.35 m |
| Car off the middle of its stall, at most | 0.25 m | 0.08 m |
| Car out of line, at most | 1° | 2.5° |

Cars parked along the kerb point the way the traffic on their side drives. Those at a right angle begin at 30 m: they take 5.7 m of the 14.4 m, and a rider who comes over the crest of the intersection sees the street behind it late.

## Lanes

- Beside a row of parked cars the lanes share the free width equally, up to `LaneWidth` of the first waypoint of the oncoming lane (6 m).
- They run straight from 2 m before the first stall of a side to 2 m after its last one. Between these places, and between them and the ends of the chunk, they shift evenly.
- At the ends of the chunk both lanes are where the scene has them, so that they meet those of the next chunk.
- `StreetLane` moves the waypoints of the scene to the side and adds one for each bend. The heights stay those of the lane in the scene.
- Each waypoint gets the width of the lane there (`TrafficWaypoint.LaneWidth`), which limits how far drivers drift ([TrafficSystem.md](TrafficSystem.md#drivers)).

`StreetPlanner.FindProblem` rejects a pattern that leaves lanes of less than 3.8 m (`MinLaneWidth`), or in which a lane would shift by more than 0.25 m per metre (`MaxShift`). `StreetLayout` leaves such a pattern out and prints a warning once.

## Markings

The double yellow line between the lanes ends 95 m down the street, before the crosswalk. White lines mark the stalls, taken or not: a T between two cars parked along the kerb, a line of the stall's length at a right angle. All lines of one colour are one `MultiMesh`, 0.02 m above the road.

## Parked cars

Five vehicles are parked, each equally likely: a sedan, a crossover, a cargo van and a pickup ([vehicles.md](vehicles.md)), and `ParkedCar.tscn`, 5.29 × 2.08 m, about the size of a real saloon. The same five drive in the traffic, where they are 1/0.7 as large ([TrafficSystem.md](TrafficSystem.md#vehicles)). There `NpcCar.tscn` is 7.56 m long; at a right angle to the kerb it would take more than half of the road.

- **Stalls:** all have room for the longest and the widest vehicle, 5.29 m and 2.08 m. Each vehicle keeps its distance to the kerb by its own size, so the short ones reach less far into the street.
- **Drawing:** one `MultiMesh` per mesh of each scene, 13 for the five vehicles. Wheels that share a mesh share one. The colour of an instance is the paint, one of `Paints`; `vehicle_paint.gdshader` puts it in place of the palette cell of the car's body. The renderer converts instance colours from sRGB, so `Paints` holds the colours as the inspector shows them.
- **Collision:** a hull for the body and one for the cabin, from the boxes of its scene, in one `StaticBody3D` on layer 1. The upper side of a car on the slope of 17° leans back to 73°. The board takes surfaces up to 70° for floor (`floor_max_angle`); with a limit of 75° it would roll up the car.
- **Pool:** nodes and shapes are created up to the largest number of cars the chunk has had, then reused. Unused shapes lie 500 m below the street, because `Disabled` must not be changed inside a physics callback.

The contact with the board is that with any fixed obstacle: a crash from 6.0 m/s along the contact normal, below it the car stops the board, and at its edge the board slides past (see [obstacles.md](obstacles.md#static-obstacles)). The ragdoll, the loose board and movable obstacles collide with the cars too.

## Changing the layouts

**Another mix:** the exports of `StreetLayout` in `HillChunk.tscn`. All chunks of `level.tscn` are instances of that scene; one that is to have other patterns can override the list.

| Export | Value | Effect |
|---|---|---|
| `Patterns` | 8 | A pattern with twice the `Weight` is drawn twice as often; without any pattern the street stays free |
| `MinOccupancy`, `MaxOccupancy` | 0.5, 1 | Share of the stalls that is taken, drawn for each bay |
| `ParkedCars` | 5 scenes | Each is equally likely; the largest decides the size of the stalls |
| `Paints` | `vehicle_paints.tres`, 8 colours | Each is equally likely; the traffic has the same |
| `OncomingLane`, `OutgoingLane` | | The waypoints of the lanes, in driving order |
| `HalfWidth` | 7.2 m | From the middle of the street to the kerb |
| `LanesEnd` | 122 m | From here on the lanes are where the scene has them |
| `CentreLineEnd` | 95 m | End of the line between the lanes |

**Another pattern:** add a `StreetPattern` to `Patterns`. For each side it holds the kind (`None`, `Parallel`, `Perpendicular`) and the part of the street, `From` and `To`, in which cars are parked. To change sides within a chunk, leave enough length between the rows: 5.7 m to the side need 22.8 m.

**Another bay:** add a `ParkingBay` below `StreetLayout`, keep clear of driveways, rails and obstacle points on the road, and run `tools/street_check.gd`.

**Another vehicle:** create a scene like `ParkedCar.tscn` and add it to `ParkedCars`. The origin lies on the ground below the middle of the car, the front points to +Z, and the collision shapes are boxes, whose size also decides that of the stalls. Keep it below 5.35 m: with a longer one, the bays of 12.5 m hold one car along the kerb instead of two. A model that uses another cell of the palette for its paint needs `paint_cell` in its material.

## Verification

`dotnet test tests/Street.Tests` tests `StreetPlanner` without the engine: stalls, gaps, occupancy, turns, lanes, vehicles, repeatability and the rejected patterns (57 cases).

`tools/street_check.gd` lays out a chunk of `level.tscn` from many seeds, with its obstacles, and checks patterns, vehicles, cars, lanes and repeatability. Then it lets boards roll into parked cars, fast and slowly, and past a row of them. It exits with code 1 if one of its 28 checks fails and takes about 10 s:

```
godot --headless --path . --fixed-fps 60 -s res://tools/street_check.gd
```

`tools/traffic_check.gd` checks that the traffic stays in the lanes and touches no parked car.

| Case | Result |
|---|---|
| Patterns, 1000 chunk seeds | each at most 1.4 percentage points off its weight |
| Layouts, 150 chunk seeds | 141 different; all the same in a second round, which creates no nodes |
| Parked cars in them | 973, at most 13 on a street and 0.002 m off the road; 180 to 204 of each vehicle; none touches another car, the kerb, the rail or an obstacle |
| Lanes in them | at least 4.35 m wide and clear; the ends at most 0.006 m from where the scene has them |
| Time for a layout | 0.4 ms at the median; the first one of a chunk, which creates the nodes, takes about 4 ms, and about 65 ms at the start of the game |
| Hits at 7.6 and 10.6 m/s on the side, the rear and the front of a car | crash in the step of the hit; the board stays in front of the car, on the road |
| Hits at 2.4 and 2.5 m/s | no crash; the board stands still, and 3 s after the rider starts to turn away it is 9.6 m off |
| Ride 0.7 m beside a row of 8 cars at up to 16.8 m/s | no contact |
| Traffic, 14 runs of 240 s | no car touches another or a parked one, 0.30 m at the least; the corners stay at least 0.03 m inside the lane |

## Not covered

- No parked car moves off or opens a door.
- The board cannot grind on a car.
- The traffic follows its lanes and does not look for parked cars. If a lane led through one, so would the traffic.
