# Traffic System Design

## Overview

The traffic system spawns NPC cars from an object pool, drives them along a directed waypoint graph within terrain chunks, and returns them to the pool when they reach a terminal waypoint. Cars serve as the primary mobile obstacle the player must dodge while skateboarding downhill.

A central `TrafficSimulator` keeps the cars apart: every car brakes and accelerates so that it stays a time gap behind the car ahead on its route (see [Spacing](#spacing)). Cars navigate between `TrafficWaypoint` nodes that form a directed graph with branching support — intersection waypoints can route cars straight through or onto turning lanes. Traffic lights at each intersection cycle between straight and cross-traffic phases, and cars stop at designated stop-line waypoints when the light is red.

## Architecture

```
level.tscn
├── HillChunks (ChunkCycler)
│   │   └── TrafficSimulator (created at runtime)
│   ├── HillChunk (HillChunk)
│   │   ├── OncomingEntry       (TrafficWaypoint, spawn, LaneId)
│   │   ├── OncomingStop        (TrafficWaypoint, stop line)
│   │   ├── OncomingFoot        (TrafficWaypoint)
│   │   ├── OncomingMid         (TrafficWaypoint)
│   │   ├── OncomingExit        (TrafficWaypoint, LaneId)
│   │   ├── OutgoingEntry       (TrafficWaypoint, spawn, LaneId)
│   │   ├── OutgoingMid         (TrafficWaypoint)
│   │   ├── OutgoingStop        (TrafficWaypoint, stop line)
│   │   ├── OutgoingFoot        (TrafficWaypoint)
│   │   ├── OutgoingExit        (TrafficWaypoint, LaneId)
│   │   ├── OncomingBend0 …, OutgoingBend0 … (TrafficWaypoint, created by StreetLayout)
│   │   ├── CrossRightEntry     (TrafficWaypoint, spawn)
│   │   ├── CrossRightStop      (TrafficWaypoint, stop line)
│   │   ├── CrossRightCenter    (TrafficWaypoint, branches)
│   │   ├── CrossRightExit      (TrafficWaypoint, sink)
│   │   ├── CrossLeftEntry      (TrafficWaypoint, spawn)
│   │   ├── CrossLeftStop       (TrafficWaypoint, stop line)
│   │   ├── CrossLeftCenter     (TrafficWaypoint, branches)
│   │   ├── CrossLeftExit       (TrafficWaypoint, sink)
│   │   ├── Intersection
│   │   │   ├── OutgoingStraightTrafficSignal  (TrafficLight)
│   │   │   ├── IncomingStraightTrafficSignal  (TrafficLight)
│   │   │   ├── IntersectionRightTrafficSignal (TrafficLight)
│   │   │   ├── IntersectionLeftTrafficSignal  (TrafficLight)
│   │   │   └── TrafficLightController
│   │   └── TrafficSpawner
│   ├── HillChunk2 ...
│   └── HillChunk3 ...
├── TrafficPool (TrafficPool)
│   └── NpcCar x20 (pre-instantiated, disabled; 4 of each vehicle)
├── BoardController (groups: ["Player"])
└── ...
```

## Components

### TrafficWaypoint (`assets/Scripts/TrafficWaypoint.cs`)

**Type:** `Node3D` — a node in a directed graph, placed on the road surface. The front wheels of the cars roll on the straight lines between the waypoints, so there is one wherever the slope of the road changes: at the crest and at the foot of the hill (see [Waypoint Graph Layout Per Chunk](#waypoint-graph-layout-per-chunk)).

**Exports:**
- `TrafficWaypoint[] NextWaypoints` — directed edges to next waypoints. Multiple entries = branching (e.g., intersection center can route straight or turn).
- `bool IsSpawnPoint` — cars can be spawned here by the TrafficSpawner.
- `bool IsStopLine` — cars arriving here check the associated traffic light and stop if red/yellow.
- `TrafficLight StopLight` — which traffic light this stop line obeys.
- `string LaneId` — cross-chunk matching key (e.g., "OncomingThru", "OutgoingThru"). Set on boundary waypoints only.
- `float LaneWidth` — width of the lane here, 6 m by default; between two waypoints it changes evenly. The less room it leaves, the less drivers drift (see [Drivers](#drivers)). `StreetLayout` sets it beside parked cars.
- `Vector3 Approach` — on a spawn point at which the slope changes: the direction in which the road comes to it. The rear wheels of a car that appears there stand on that part of the road.

### NpcCar (`assets/Scripts/NpcCar.cs`)

**Type:** `AnimatableBody3D` — kinematic body that reports velocity to colliding bodies.

**Exports:**
- `float FrontLength`, `float RearLength` — distance from the car's origin to its front and rear bumper. The origin is on the road, below the middle of the front axle. All gaps are measured between bumpers, so each vehicle has its own values (see [Vehicles](#vehicles)).
- `float Wheelbase` — distance from the front axle to the rear axle. The car turns by it when it drifts and in the bends of its lane, and pitches by it where the slope of the road changes.
- `float Width` — width of the car with its mirrors. It decides how far the driver can drift in a lane.

**Key mechanics:**
- Plans its route 80 m ahead (`Route`), across chunk borders, and picks the branches while planning
- Changes its speed each physics step by `TrafficSimulator.ChooseAcceleration()` and moves along the lane to `TargetWaypoint`, up to 1.2 m to the side of its middle (see [Drivers](#drivers))
- The front axle follows the lane, and the rear axle rolls after it (`Drive`). So the car turns within a few metres after a bend and its rear does not swing out of the lane, into parked cars
- The rear axle has the height of the road that the front axle has passed (`TurnTo`), and the driver's drift moves the car straight across the street, which is level in that direction. So all four wheels stay on the road, within 0.02 m, and up to 0.08 m where a turned car crosses the crest or the foot of the hill. At the foot the road bends by 17°, and the bumpers of the two low cars dip into it: those of `NpcCar` by up to 0.15 m, the front one of `NpcSedan` by up to 0.09 m. The other vehicles clear it
- The collision shapes reach 0.1 m below the wheels, so that a car pushes a fallen rider ahead of it. With a gap of 0.17 m `NpcCar` drove over the ragdoll and left limbs in the road in 11 to 12 of 32 cases; without the gap in 3 of 32. The loose board is knocked away and driven over instead, see [Ragdoll](board-controller-design.md#ragdoll)
- The shapes of the newer vehicles are boxes. Boxes are solid, unlike the triangle mesh of `NpcCar`: in 36 head-on crashes with each vehicle at 5 to 15 m/s the body of the rider got into `NpcCar` in 31 and into none of the others
- On arrival at a waypoint it goes on to the next one of the route. At the end of the route → `CarReachedSink` (return to pool)
- `TryActivate()` places the car in the traffic, or returns false if there is no room

### Vehicles

A vehicle of the traffic is a scene with an `NpcCar` at the root. The `TrafficPool` in `level.tscn` lists them in `NpcCarScenes`:

| Scene in `assets/Scenes/` | Model | Length | Width | Wheelbase |
|---|---|---|---|---|
| `NpcCar.tscn` | `shitbox.glb` | 7.56 m | 3.00 m | 4.36 m |
| `NpcSedan.tscn` | `sedan.glb` | 7.00 m | 3.17 m | 4.13 m |
| `NpcCrossover.tscn` | `crossover.glb` | 6.12 m | 3.05 m | 3.66 m |
| `NpcCargoVan.tscn` | `cargo_van.glb` | 6.43 m | 2.87 m | 4.11 m |
| `NpcPickup.tscn` | `pickup.glb` | 7.50 m | 2.88 m | 4.69 m |

![Cargo van, saloon and sedan on their way down the hill](images/vehicles/traffic.jpg)
*The traffic of `level.tscn`, seen up the hill; the vehicles on the right are parked. Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

In the traffic a vehicle is 1/0.7 as large as a parked one, which has its real size: a car of 7.56 m at a right angle to the kerb would take more than half of the road (see [street-layout.md](street-layout.md#parked-cars)). Each has one of the paints of the parked ones, drawn at random (see [vehicles.md](vehicles.md#paint)).

To add one:

1. Create a scene like `NpcSedan.tscn`. Turn the model so that its front points to −Z, scale it by 1.4286 and shift it until its front axle is above the origin. Give its body, the node `Car`, the material `toon_traffic_car.tres`. The collision shapes are children of the root, reach 0.1 m below the road and do not stand out of the model.
2. Add the scene to `NpcCarScenes` in `level.tscn` and in `MainMenu.tscn`.
3. Run `tools/traffic_check.gd`. It prints the measures of the vehicle and fails if `FrontLength`, `RearLength`, `Wheelbase` or `Width` differ from them by 0.05 m or more.

### TrafficSimulator (`assets/Scripts/TrafficSimulator.cs`)

**Type:** `Node` — keeps the cars apart.

**Key mechanics:**
- Maintains a `HashSet<NpcCar>` of all active cars
- `ChooseAcceleration(car)` — the lowest acceleration that the cars ahead on the route and the closed stop lines on it allow
- `CanJoin(car)` — whether a car that is about to be spawned has enough room ahead, behind and to the next closed stop line
- `IsCarOnTheWay(from, to)` — whether a car is on the way of a pedestrian who crosses the street, or cannot stop before it (see [pedestrians.md](pedestrians.md#crosswalks))

### CarFollowing (`assets/Scripts/Traffic/CarFollowing.cs`)

Engine-free. Computes the acceleration from the speeds and the gap with the Intelligent Driver Model, and the braking for a stop line. Holds the tuning of the gaps.

### Driver (`assets/Scripts/Traffic/Driver.cs`)

Engine-free. Each spawned car gets a driver with a seed of its own, who drifts in the lane and varies the cruise speed.

### TrafficPool (`assets/Scripts/TrafficPool.cs`)

**Type:** `Node3D` — object pool of pre-instantiated cars.

**Exports:**
- `PackedScene[] NpcCarScenes` — the vehicles. The pool holds as many of one as of another; one that is listed twice is twice as frequent.
- `ColorPalette Paints` — the colours of the vehicles, each equally likely. A car gets one when the pool creates it and keeps it
- `int PoolSize` — number of cars in the pool, of all vehicles together

**Methods:**
- `Checkout()` → take a random one of the available cars, set simulator; the car stays disabled until `NpcCar.TryActivate()` has placed it
- `Return(car)` → reset, disable, back to available
- `ReturnAll()` → return all active cars (player respawn)
- `ReturnCarsOn(chunk)` → return the cars on a recycled chunk; the others plan their routes anew

### TrafficSpawner (`assets/Scripts/TrafficSpawner.cs`)

**Type:** `Node3D` — per-chunk spawner.

**Exports:**
- `TrafficWaypoint[] SpawnPoints` — waypoints where cars can spawn
- `float MinSpawnInterval/MaxSpawnInterval` — timer range per spawn point
- `float MinCarSpeed/MaxCarSpeed` — speed range
- `float MinPlayerDistance`, `float MinPlayerTime` — how far from the player cars appear (see [Appearance](#appearance))

**Behavior:** On timer expiry, takes a car from the pool and calls `NpcCar.TryActivate()`. Near the player it leaves the car out until the next expiry. If the traffic leaves no room, the car goes back to the pool and the timer starts over.

### TrafficLight (`assets/Scripts/TrafficLight.cs`)

**Type:** `Node3D` — individual signal: its state, and the lens that shows it (see [Signals](#signals)).

**Exports:**
- `MeshInstance3D RedLens`, `YellowLens`, `GreenLens` — the lenses of the model
- `Material LitMaterial` — material of the lens that is lit; the other two keep the dark one of the model

`SetState(state)` changes the state and the lenses. The traffic reads only `State`, so it does not matter to the cars where a signal stands.

### TrafficLightController (`assets/Scripts/TrafficLightController.cs`)

**Type:** `Node3D` — per-intersection light cycle.

**Phase cycle:** StraightGreen(8s) → StraightYellow(2s) → AllRed(1s) → CrossGreen(8s) → CrossYellow(2s) → AllRed(1s) → repeat.

Cars check lights via the `TrafficWaypoint.StopLight` reference — the controller just cycles the phases. Pedestrians ask it with `GetRedTimeLeft(stream)` how long the cars of a street still have red.

## Waypoint Graph Layout Per Chunk

These are the places in the scene. `StreetLayout` moves the waypoints of the two lanes along the street to the side, to where the lanes run past the parked cars, and puts further ones into the bends (see [street-layout.md](street-layout.md#lanes)). At both ends of the chunk the lanes stay where the scene has them.

All of them lie on the road. It leads down at 17° from the crest (z 0.05, y 0.145) to the foot (z 95.7, y −29.1), with y = 0.16 − 0.30573 · z between them, and is level across the junction to the crest of the next chunk (z 123.73). The side streets lie at y −29.133.

### Oncoming lane (X=3, cars travel high Z → low Z)
```
OncomingEntry (3, -29.1, 123.7)  [spawn, LaneId="OncomingThru"]
  → OncomingStop (3, -29.1, 119)  [stop line, IncomingStraightTrafficSignal]
    → OncomingFoot (3, -29.1, 95.7)  [foot of the hill]
      → OncomingMid (3, -15.1, 50)
        → OncomingExit (3, 0.1, 0.05)  [crest, LaneId="OncomingThru", cross-chunk exit]
```

### Outgoing lane (X=-3, cars travel low Z → high Z)
```
OutgoingEntry (-3, 0.1, 0.05)  [crest, spawn, LaneId="OutgoingThru"]
  → OutgoingMid (-3, -15.1, 50)
    → OutgoingStop (-3, -27.4, 90)  [stop line, OutgoingStraightTrafficSignal]
      → OutgoingFoot (-3, -29.1, 95.7)  [foot of the hill]
        → OutgoingExit (-3, -29.1, 122)  [LaneId="OutgoingThru", cross-chunk exit]
```

### Cross-traffic from right (traveling -X, Z=107)
```
CrossRightEntry (50, -29.1, 107)  [spawn]
  → CrossRightStop (16, -29.1, 107)  [stop line, IntersectionLeftTrafficSignal]
    → CrossRightCenter (0, -29.1, 107)
      → CrossRightExit (-50, -29.1, 107)  [sink]
```

### Cross-traffic from left (traveling +X, Z=113)
```
CrossLeftEntry (-50, -29.1, 113)  [spawn]
  → CrossLeftStop (-16, -29.1, 113)  [stop line, IntersectionLeftTrafficSignal]
    → CrossLeftCenter (0, -29.1, 113)
      → CrossLeftExit (50, -29.1, 113)  [sink]
```

## Cross-Chunk Transitions

When a route reaches a boundary waypoint (has `LaneId`, no `NextWaypoints`):
1. While planning its route, NpcCar asks `ChunkCycler.TryGetNeighborChunk()` for the adjacent chunk
2. `ChunkCycler.FindEntryWaypoint()` searches the neighbor for a waypoint with matching `LaneId` and `IsSpawnPoint`
3. The car drives across the gap to that waypoint and continues from there

A car must not jump while it is enabled. The physics engine takes a new transform of an `AnimatableBody3D` for a movement within one step, so a jump throws whatever it touches, such as a recycling bin, at the speed of the jump. For the same reason `TryActivate()` places a car before it enables it, and the cars on a chunk return to the pool when the chunk is recycled.

Direction is determined by the `LaneId`: names containing "Oncoming" → Inbound, others → Outbound.

## Stop Line Behavior

- A stop line is closed while its light is yellow or red, and on green while the junction behind it is not clear: a crossing car is still on it or cannot stop any more, or a car on the own route crawls (< 3 m/s) within 35 m behind the line
- A car brakes for a closed line and stops with its origin at the waypoint
- A car that would have to brake harder than 4 m/s² drives on. From 15 m/s it passes the line at most 1.9 s later, within the 2 s of yellow. Known limit: drivers vary their speed by up to 20 %, and from more than 16 m/s it can take longer than 2 s. The car then passes on red, as 1 of 2,018 did in ten runs of `tools/traffic_check.gd`; the check fails in such a run
- Cars past the stop line do not wait for crossing cars, so two cars on a junction never block each other

## Signals

![A junction with its four signals](images/traffic-signal/junction.jpg)
*A junction of `level.tscn`, seen up the hill. Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

`assets/Scenes/traffic_signal.tscn` is modelled on a signal in San Francisco: a pole, dark green below and grey above, a head with three lenses in front of a black back plate, a pedestrian signal and a button box. It is 4.6 m high and has 624 triangles. Its colours come from `house_palette.png`.

Each approach to the junction has one. It stands on the nearest corner, to the right of the lane, and faces the cars that come:

| Node in `Intersection` | Place in the chunk (x, z) | Faces |
|---|---|---|
| `OutgoingStraightTrafficSignal` | −8.5, 100.6 | the outgoing lane |
| `IncomingStraightTrafficSignal` | 8.6, 118.7 | the oncoming lane |
| `IntersectionLeftTrafficSignal` | 8.5, 100.6 | the cross-traffic from the right |
| `IntersectionRightTrafficSignal` | −8.6, 118.7 | the cross-traffic from the left |

![The signal on red, on yellow and on green](images/traffic-signal/states.jpg)
*The three states.*

- **Lenses:** each is a node of its own. The lit one gets `signal_lens_lit.tres`, which takes no shade, so it is as bright in the shade of a house as in the sun. The other two have `toon_signal_lens.tres`, with the same colours at 35 %. The lenses cast no shadow of their own, which saves 24 to 48 draw calls in a view of the level.
- **Collision:** a cylinder around the pole, 0.24 m wide and 4.4 m high, on collision layer 1. A direct hit from 6 m/s is a crash, as with a streetlight (see [obstacles.md](obstacles.md#static-obstacles)). It is in the group `PedestrianObstacles`, so pedestrians walk around it. The base plate, the pedestrian signal and the edges of the back plate have no collision shape.
- **Visibility:** the camera of a rider sees all three lenses of `OutgoingStraightTrafficSignal` past the trees and streetlights from 71 % of the places 56 to 96 m up the hill, from 96 % of those at 26 to 51 m and from all at 6 to 21 m, measured over 300 chunk seeds.
- **Pedestrian signal:** it stays dark. The pedestrians ask the `TrafficLightController`.

### Model

Meshy generated the shape. `tools/bake_traffic_signal.py` turned it into the model:

1. Generate an image with Meshy (`nano-banana-2-1`, 4 credits) from a photo of a signal and this prompt:

   > Redraw the traffic signal of the reference photo as a low-poly 3D video game model with a cel-shaded look reminiscent of anime and The Legend of Zelda: Breath of the Wild. Simple chunky shapes built from large flat planar facets with crisp hard edges, flat shading, very few polygons. A straight octagonal pole stands on a square base plate with chamfered corners. On top of the pole sits an upright signal head: a box with three large round lenses one above the other, each under a short half-round visor, in front of a large flat rectangular backplate with chamfered corners. Below the head, on the left side of the pole, two short brackets hold a small pedestrian signal, a plain box. Every part has ONE solid flat colour: backplate, housing and visors are solid black; the top lens is solid red, the middle lens solid amber, the bottom lens solid green; the upper part of the pole and the brackets are solid light grey; the lower part of the pole, the base plate and the box of the pedestrian signal are solid dark green, its front is black; where the two parts of the pole meet, three level bands run around it, solid green, white and red. No textures, no gradients, no reflections, no glow, no logos, no text, no dirt, no scratches, no outlines. Three-quarter front view from slightly above, whole object visible from the base to the top, centred on a plain solid light blue background, no ground shadow, nothing else in the picture.

2. Turn the image into a model (15 credits): model type `smart-topology`, geometry `meshy-t2.5`, texture `meshy-n1`, 2000 triangles.
3. Bake it:

   ```
   pip install bpy
   python tools/bake_traffic_signal.py meshy.glb assets/models/Environment/Obstacles/traffic_signal.glb
   ```

   It prints the triangles, the size and the height from which the pole is grey.
4. In the import settings, give the material `Signal` the external material `toon_scenery.tres` and the material `Lens` the external material `toon_signal_lens.tres`.

The script keeps the visors, the brackets and the base plate from Meshy, with fewer triangles. In place of the pole, the housing with its back plate, the lenses, the pedestrian signal and the button box it puts plain shapes of the same size. The input had the colours of the pole only in its texture, no back on the housing, about 240 triangles in each lens and cracks in the pedestrian signal.

Three things differ from the input:

- The pole has no bands. The red, white and green ones of the photo and the prompt are left out, and the dark green goes up to where the pole gets thinner, 2.05 m above the ground.
- The head is 16 % taller, so that the lenses are round.
- The pedestrian signal and the button box are to the left of the pole, as in the photo, instead of in front of it.

The script tells the parts apart by the colours of the prompt. Change them only together with `classify` in the script.

## Spacing

`CarFollowing` implements the Intelligent Driver Model (Treiber, Hennecke and Helbing, 2000). A car at speed `v`, closing in on the car ahead at `Δv`, wants the gap

```
s* = StandingGap + max(0, v · Headway + v · Δv / (2 √(MaxAcceleration · ComfortableBraking)))
```

and accelerates by `MaxAcceleration · (1 − (v / CruiseSpeed)⁴ − (s* / gap)²)`, limited to `−HardestBraking`. At 10 m/s the gap is at least 21 m, in a queue 3 m.

- **Who is ahead:** a car that drives to a waypoint of the own route and is nearer to it, or that has just left one and still has its rear there. Oncoming and crossing cars do not count.
- **Spawning:** a car joins only if neither it nor the car behind it has to brake harder than 1.5 m/s². It may join slower than its cruise speed, but not below 7 m/s, so no cars are added to a lane that is backed up.
- **Capacity:** cars at these gaps need more green time than cars bumper to bumper. If the spawn intervals are shortened or the green phases cut, the lanes fill up and the queues at the lights grow.

## Appearance

A car must not appear on top of the player. Two rules see to it:

- **Place:** `TrafficSpawner` spawns no car at a waypoint that is closer to the player than `MinPlayerDistance`, or from where the car would come up to the player within `MinPlayerTime` if both kept their velocities (`SpawnClearance`). `OutgoingEntry` lies at the top of the chunk, 3.6 m from where the board starts.
- **Moment:** the node of an `AnimatableBody3D` follows its body a physics step later (`sync_to_physics`). Until then it is where the car last was, or at the origin of the pool, which is also next to the start. So `NpcCar` stays hidden for its first step. Its body is at the waypoint from the beginning.

## Drivers

Cars that hold the middle of the lane at a constant speed leave a corridor of about 3 m between the lanes that is always free. `Driver` takes that certainty away:

- **Drift:** the front axle moves smoothly between random positions up to 1.2 m to either side of the middle of the lane. The free corridor varies between about 0.5 m, just the width of the [rider's shape](board-controller-design.md#the-riders-shape), and 5.4 m.
- **Narrow lanes:** a car drifts only as far as the lane leaves 0.3 m to its edges (`EdgeGap`): on a lane of 6 m 1.1 to 1.2 m to either side, depending on the width of the car, on one of 4.4 m beside cars parked at a right angle 0.3 to 0.5 m. In a bend of the lane the corners of a car swing out by up to 0.02 m past the edge.
- **Speed:** the cruise speed moves between random values up to 20 % above and below the car's own.
- **Temper:** each driver uses between half and all of these limits.

`SmoothNoise` makes both movements. A large move takes longer than a small one, so the sideways acceleration stays below 3 m/s², which a player can see coming and react to.

The drift advances with the distance driven, so a standing car does not slide sideways. The rear axle follows the front axle as on a real car, and the car points where it drifts.

`MaxDrift` keeps oncoming cars from touching without either knowing of the other: the lanes are 6 m apart and the widest vehicle 3.17 m wide, so the limit is below 1.4 m. `TrafficSimulator` does not know the drift; it reckons with cars in the middle of the lane. The speed changes go through `CarFollowing` like any other, so the gaps hold.

## Object Lifecycle

```
Pool._Ready()
  └─ Instantiate N cars, the vehicles in turn → Disable() → _available

ChunkCycler._Ready()
  └─ Create TrafficSimulator → Pool.SetSimulator()
  └─ chunk.InitializeTraffic(pool, simulator) for each chunk

SpawnTick() timer expires
  └─ SpawnClearance.IsClear(waypoint, player) → otherwise wait for the next expiry
  └─ Pool.Checkout() → any available car → SetSimulator()
      └─ car.TryActivate(waypoint, speed)
          └─ New Driver with a random seed
          └─ Plan the route
          └─ Simulator.CanJoin(car) → otherwise Pool.Return(car)
          └─ Simulator.Register(car)
          └─ GlobalTransform = spawn waypoint → Enable(), still hidden

Car._PhysicsProcess()
  └─ From the second step on: visible
  └─ Extend the route to 80 m
  └─ Simulator.ChooseAcceleration() → new speed
  └─ Advance along the segment, let the rear axle follow, add the driver's drift
  └─ On arrival: next waypoint of the route

Car reaches the end of the route
  └─ CarReachedSink → Pool.Return(car)
      └─ car.Reset() + Disable()
          └─ Simulator.Unregister(car)

Chunk recycled → chunk.CycleObstacles() → Spawner.ReturnCarsOnChunk() → Pool.ReturnCarsOn(chunk)
Player respawn → TrafficPool.ReturnAll()
```

## Tuning Parameters

| Parameter | Default | Location | Effect |
|-----------|---------|----------|--------|
| `NpcCarScenes` | 5 vehicles | TrafficPool | Vehicles of the traffic, see [Vehicles](#vehicles) |
| `Paints` | 8 colours | TrafficPool | Paints of the vehicles, the same as those of the parked ones |
| `PoolSize` | 20 | TrafficPool | Max concurrent NPC cars, of all vehicles together |
| `MinSpawnInterval` | 2.0s | TrafficSpawner | Minimum time between spawns per point |
| `MaxSpawnInterval` | 5.0s | TrafficSpawner | Maximum time between spawns per point |
| `MinCarSpeed` | 8.0 m/s | TrafficSpawner | Slowest NPC car speed |
| `MaxCarSpeed` | 15.0 m/s | TrafficSpawner | Fastest NPC car speed |
| `MinPlayerDistance` | 40 m | TrafficSpawner | No car appears closer to the player |
| `MinPlayerTime` | 2.5 s | TrafficSpawner | No car appears that would come up to the player sooner |
| `StandingGap` | 3.0 m | CarFollowing | Gap between bumpers in a standing queue |
| `Headway` | 1.8 s | CarFollowing | Time gap to the car ahead, in addition to `StandingGap` |
| `MaxAcceleration` | 2.5 m/s² | CarFollowing | Acceleration from a standstill |
| `ComfortableBraking` | 3.0 m/s² | CarFollowing | Deceleration behind a slower car |
| `StopLineBraking` | 4.0 m/s² | CarFollowing | A car that needs more to stop for a light drives on |
| `HardestBraking` | 8.0 m/s² | CarFollowing | Limit of the deceleration |
| `MaxJoinBraking` | 1.5 m/s² | TrafficSimulator | Braking that a spawned car may cause |
| `MinJoinSpeed` | 7.0 m/s | NpcCar | Lowest speed at which a car is spawned |
| `MaxDrift` | 1.2 m | Driver | Largest distance to the middle of the lane; must stay below 1.4 m |
| `LaneWidth` | 6.0 m | TrafficWaypoint | Width of the lane; `StreetLayout` narrows it beside parked cars |
| `EdgeGap` | 0.3 m | NpcCar | Room that drivers leave to the edges of the lane |
| `MaxSpeedChange` | 0.2 | Driver | Largest change of the cruise speed, as a share of it |
| `Calmest` | 0.5 | Driver | Share of both limits that the calmest driver uses |
| `MinDriftDuration`, `MaxDriftDuration` | 1.6 s, 3.2 s | Driver | Time for a drift by `MaxDrift`; shorter is more abrupt |
| `MinSpeedDuration`, `MaxSpeedDuration` | 2.0 s, 5.0 s | Driver | Time for a speed change by `MaxSpeedChange` |
| `GreenDuration` | 8.0s | TrafficLightController | Green phase length |
| `YellowDuration` | 2.0s | TrafficLightController | Yellow phase length |
| `AllRedDuration` | 1.0s | TrafficLightController | All-red clearance interval |

## Verification

`dotnet test tests/Traffic.Tests` tests `CarFollowing`, `Driver` and `SpawnClearance` without the engine: headway, queues, stops at a line, limits and smoothness of the drift, also on a narrow lane, distances with restless drivers, places near the player.

`tools/traffic_check.gd` runs `level.tscn` for 240 s of game time and measures the bodies of the cars: whether each vehicle appears and has the measures that its scene gives, whether the cars have different paints, overlaps, gaps, headways, trains, jumps, braking, red lights, whether each signal lights the lens of its state, standing times, how far their wheels are off the road, how far cars leave the straight line they were on 2 s before, how close they come to the edges of their lanes and to parked cars, and how far from the board they appear. With `ride` it moves the board down the street, so that chunks are recycled. In 14 runs, half of them with `ride`, 3,065 cars appeared, 606 to 619 of each vehicle. One run takes about 40 s:

```bash
godot --headless --path . --fixed-fps 60 -s res://tools/traffic_check.gd -- ride seed=1
```

## File Index

| File | Purpose |
|------|---------|
| `assets/Scripts/TrafficWaypoint.cs` | Waypoint node: directed graph edges, spawn/stop-line/lane metadata |
| `assets/Scripts/NpcCar.cs` | Vehicle: route planning, movement between waypoints, cross-chunk transitions |
| `assets/Scripts/TrafficSimulator.cs` | Spacing: cars ahead, stop lines, junctions, room for spawned cars |
| `assets/Scripts/Traffic/CarFollowing.cs` | Engine-free following model and its tuning |
| `assets/Scripts/Traffic/Driver.cs` | Engine-free drift in the lane and changes of speed |
| `assets/Scripts/Traffic/SpawnClearance.cs` | Engine-free test whether a car may appear at a distance from the player |
| `assets/Scripts/Traffic/SmoothNoise.cs` | Engine-free smooth random value used by `Driver` |
| `assets/Scripts/TrafficPool.cs` | Object pool: vehicles, checkout, return, simulator wiring |
| `assets/Scripts/TrafficSpawner.cs` | Per-chunk spawner: timer-based spawning at waypoints |
| `assets/Scripts/TrafficLight.cs` | Individual signal: state + lit lens |
| `assets/Scripts/TrafficLightController.cs` | Per-intersection light cycle: phase timing |
| `assets/Scenes/NpcCar.tscn`, `NpcSedan.tscn`, `NpcCrossover.tscn`, `NpcCargoVan.tscn`, `NpcPickup.tscn` | Vehicles: AnimatableBody3D + model + colliders |
| `assets/Scenes/traffic_signal.tscn` | Signal scene: TrafficLight + model + collider of the pole |
| `assets/models/Environment/Obstacles/traffic_signal.glb` | Model of the signal, with a node for each lens |
| `assets/materials/toon_signal_lens.tres`, `signal_lens_lit.tres` | Material of the dark lenses and of the lit one |
| `tools/bake_traffic_signal.py` | Turns a signal from Meshy into the model |
| `assets/Scripts/ChunkCycler.cs` | Chunk recycler: creates simulator, FindEntryWaypoint() |
| `assets/Scripts/HillChunk.cs` | Chunk container: spawner export, traffic initialization |
| `assets/Scenes/HillChunk.tscn` | Chunk scene: 18 waypoints, intersection, traffic signals |
| `assets/Scripts/Street/StreetLayout.cs` | Parked cars, and the lanes past them ([street-layout.md](street-layout.md)) |
| `assets/Scenes/level.tscn` | Level root: TrafficPool, ChunkCycler wiring |
| `tests/Traffic.Tests` | Tests of `CarFollowing`, `Driver` and `SpawnClearance` |
| `tools/traffic_check.gd` | Headless check of the vehicles, their spacing and their appearance in the level |
