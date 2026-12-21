# Board Controller Design

## Overview

The `BoardController` (`assets/Scenes/BoardController.cs`) is the player controller for HillbombGD. It drives a `CharacterBody3D` down procedurally-cycled hill chunks. Its planar motion (speed, direction of travel, board heading, deck tilt, wheel grip, skids, powerslides and speed wobble) comes from an engine-free model, `SkateboardMotion` (`assets/Scripts/Board/Physics/`), driven by the board's equipment: truck tightness, bushing hardness and wheel hardness.

## Design Goals

- Capture the out-of-control feeling of riding a street skateboard down a steep hill: high speed, a board that turns only as hard as the rider can lean and the wheels can grip, and wheels that break loose when asked for too much
- Equipment that changes the handling in the ways a skater would expect: tight or loose trucks, soft or hard bushings, soft or hard wheels
- Natural terrain following — the board hugs slopes and launches off ramps
- Increasing difficulty at high speed via speed wobble
- Physics that can be tested without the engine (`tests/BoardPhysics.Tests`)

## Architecture

### Why CharacterBody3D + MoveAndSlide

The controller uses `CharacterBody3D` with `MoveAndSlide()` rather than `RigidBody3D`. This gives direct control over velocity composition while still getting Godot's built-in floor detection, slope snapping, and collision sliding. A `RigidBody3D` approach was prototyped (`vehicle_board.cs`) but abandoned because it made terrain-following and deterministic speed control difficult.

### Engine-Free Motion Model

| File | Contents |
|------|----------|
| `TruckKinematics.cs` | Steer angle and path curvature of two steering trucks |
| `SkateboardSetup.cs` | The equipment and the physical quantities derived from it |
| `SkateboardTuning.cs` | Rider, air and control parameters that are not equipment |
| `SkateboardMotion.cs` | One grounded or airborne step of the board's planar motion |

Each physics step `BoardController` samples the ground under the board (gravity along and across the direction of travel, and the normal load), calls `StepGrounded` or `StepAirborne`, and builds the `CharacterBody3D` velocity from the result: the direction of travel projected onto the ground plane, times the speed. The model uses no Godot types, so the test project compiles it directly. Run the tests with:

```
dotnet test tests/BoardPhysics.Tests
```

### Internal Speed State

Speed (`SkateboardMotion.Speed`) is tracked as a scalar along the direction of travel rather than derived from `Velocity`. `MoveAndSlide()` projects velocity against collision surfaces and, on the floor, returns it without its vertical component, so reading speed back from `Velocity` would lose `1 − cos(slope)` of it every step (4.4 % on the 17° street). Vertical velocity (`_airVelY`) is synced back from `Velocity.Y` only when airborne, to let MoveAndSlide handle landing collisions. On the ground it holds the vertical speed of the slope, so leaving the ground at a crest continues the slope's motion.

### Direction of Travel and Board Heading

The model keeps two yaw angles: `TravelYaw`, the direction the board moves, and `BoardYaw`, the direction the nose points. They are equal while the wheels grip and the board rolls forward. They differ in a skid (the velocity lags the board), in a powerslide (the board is swung across the direction of travel), after a spin in the air, and when rolling backward (they differ by 180°). Forward is `(sin ψ, 0, cos ψ)`; yaw grows toward +X, which is the rider's left, so a right turn lowers the yaw. Steer input, deck tilt and lean are positive to the right.

## Board Setup

The equipment is a `SkateboardSetupResource` (`assets/Scripts/Board/SkateboardSetupResource.cs`) assigned to `BoardController.Setup`. The resource is read every physics step, so edits in the remote inspector apply while the game runs.

| Parameter | Range | Physical effect | Model |
|-----------|-------|-----------------|-------|
| `TruckTightness` | 0 (loose) – 1 (tight) | Maximum turning angle | Maximum deck tilt 15° → 5°; with the pivot angles this sets the maximum axle steer angle and the minimum turn radius |
| `BushingHardness` | 78A – 100A | Turning rate | Deck tilt follows the target exponentially. Turn-in rate 14 /s → 3 /s (soft tilts fast), return-to-centre rate 3 /s → 14 /s (hard springs back fast) |
| `WheelHardness` | 78A – 101A | Grip | Static friction coefficient 1.00 → 0.55, sliding coefficient 0.85 → 0.45; peak slip angle 10° → 5° (cornering drag) |
| `FrontPivotAngleDeg`, `RearPivotAngleDeg` | 1° – 85° | Truck geometry | Steer angle per deck tilt |
| `Wheelbase` | m | Truck geometry | Curvature per steer angle |

Truck tightness and bushing hardness together also set the speed at which speed wobble starts (see below).

### Presets

The presets are in `assets/models/Character/BoardSetups/`. `street.tres` is assigned in `BoardController.tscn`. The values below are computed by the model on the 17° street with the level's settings (`RollingResistance = 0`, rider lean 35°).

| | Street | Downhill | Cruiser |
|---|---|---|---|
| Trucks / bushings / wheels | 0.50 / 90A / 99A | 0.85 / 96A / 80A | 0.15 / 81A / 83A |
| Pivots, wheelbase | 50° / 50°, 0.40 m | 45° / 40°, 0.58 m | 50° / 50°, 0.36 m |
| Maximum deck tilt | 10.0° | 6.5° | 13.5° |
| Maximum front axle steer angle | 11.7° | 6.5° | 15.5° |
| Minimum turn radius | 0.97 m | 2.79 m | 0.65 m |
| Turn-in / return time constant | 0.125 s / 0.111 s | 0.200 s / 0.083 s | 0.080 s / 0.222 s |
| Static / sliding grip | 0.59 / 0.48 | 0.96 / 0.82 | 0.90 / 0.76 |
| Speed wobble starts at | 18.2 m/s (66 km/h) | 21.6 m/s (78 km/h) | 14.1 m/s (51 km/h) |
| Full input for 1.5 s from 20 m/s down the fall line: peak side acceleration, skid | 0.56 g, skids | 0.82 g, grips | 0.86 g, skids |
| Heading change in those 1.5 s | 16.6° | 25.3° | 25.4° |

## Steering

### Truck Kinematics

A truck's hanger pivots about an axis inclined at the pivot angle λ. When the deck tilts by φ relative to the ground, the axle stays parallel to the ground and yaws by the steer angle δ (Hubbard 1979, "Lateral dynamics and stability of the skateboard"):

```
tan δ = tan λ · sin φ
```

Front and rear axles steer in opposite directions. With both rolling without slip the board follows a path of curvature

```
κ = (tan λ_f + tan λ_r) · sin φ / L
```

and yaws at rolling speed × κ.

### Deck Tilt Target: Rider Lean and Truck Limit

A rider balances a turn by leaning into it; a body lean θ balances a side acceleration `g · tan θ`. Full steer input asks for the rider's largest lean (`RiderMaxLeanDeg`, 35° → 0.70 g), converted to the deck tilt that produces that curvature at the current speed, and capped at the trucks' maximum tilt:

```
φ_target = input · min(φ_max, asin(g·tan θ_max · L / ((tan λ_f + tan λ_r) · v²)))
```

The truck limit binds only below `v = sqrt(g · tan θ_max · R_min)`: 2.6 m/s on the street setup, 4.4 m/s on the downhill setup, 2.1 m/s on the cruiser. Above that speed every setup asks for the same 0.70 g, and the deck tilt needed for it is small (0.2° at 19 m/s on the street setup). Truck tightness therefore decides the turn radius at low speed and, with the bushings, the wobble onset; at speed the turn is limited by the rider's lean and the wheels' grip, as on a real board. Below `MinSteerSpeed` (1 m/s) the board turns as if rolling at that speed, which lets it pivot at a standstill.

### Bushings

The deck tilt follows the target exponentially, with the turn-in rate while the tilt grows toward the target and the return rate while it moves back toward centre:

```
φ ← φ_target + (φ − φ_target) · exp(−rate · dt)
```

The exponential update is exact for any step length. Runs at 60 Hz and 240 Hz agree within 1 % in speed and 1° in heading (`Results_DoNotDependOnTheStepRate`).

### Wheel Grip, Skids and Cornering Drag

Each step the velocity changes by gravity along the ground, air drag and rolling resistance. Then the wheels push sideways to keep the velocity along the board, since they roll freely along it and resist motion along the axles. Up to the static grip (`μ_s · g · cos α`, α = slope) they hold and the velocity turns with the board. Beyond it they skid with the sliding grip `μ_k · g · cos α`: the velocity lags the board and the side force also brakes. A skid ends when the side force needed falls below the sliding grip. While skidding, the rider straightens the board toward the nearer rolling direction at `SlideRecoveryRate`.

Gripping wheels carry their side load at a slip angle that grows to the wheel's peak slip angle at the grip limit. The side force tilted by that angle drags against the motion (`CorneringDrag`), so hard carving scrubs speed: soft wheels grip harder and scrub more, hard wheels break loose sooner.

### Rolling Backward

When the board rolls backward (fakie), the trucks steer the other way. The model mirrors the target tilt so that right input still turns the direction of travel to the right.

### Why Not the Full Academic Model

The lean equation of motion from Rosatello et al. ("The Skateboard Speed Wobble", HAL-01369978, ASME IDETC 2015),

```
I·φ̈ = m·g·h·sin φ − m·v·ψ̇·h·cos φ − c·φ̇ + τ_input
```

was used in an early version. Its centripetal torque grows with v² and at speed overwhelms the input torque, so the board became nearly impossible to steer. The present model keeps the parts that decide what a player feels (truck geometry, bushing rates, lean limit, grip) and replaces the lean dynamics with the rider's balance lean, which a skater controls.

## Powerslide

Holding `SpeedRotate` (Shift) with a steer direction swings the board across the direction of travel to `SlideYawAngleDeg` (75° by default, 90° in `level.tscn`) at `SlideYawSnapSpeed`. The wheels then slide and the braking is the component of the sliding grip along the direction of travel, `μ_k · g · cos α · sin(slide angle)`. On the street setup (99A, μ_k = 0.485) at 90°, travelling down the fall line of the 17° street, this is 4.54 m/s² against 2.87 m/s² of gravity, a net deceleration of 1.68 m/s² before air drag. Soft wheels brake harder: 80A wheels (μ_k = 0.815) give a net 4.78 m/s². In the full controller (`board_sim.gd slide`, street setup) the measured deceleration is 1.678 + 0.00410·v² m/s², against 1.678 + 0.00408·v² predicted with air drag; a 3 s powerslide from 22.7 m/s ends at 13.8 m/s. Releasing the input lets the rider straighten the board; the wheels grip again once the side force needed falls below the sliding grip.

## Speed Wobble

Above an onset speed the board receives an oscillating side acceleration of `WobbleMaxLateralAccel` (3.5 m/s²) at `WobbleFrequency` (8 Hz), ramping in over `WobbleRampSpeed` (10 m/s). The onset is `WobbleSpeedThreshold × (0.7 + 0.6 × stiffness)` with stiffness the mean of truck tightness and normalised bushing hardness, so tight trucks and hard bushings wobble later. The side acceleration is converted into the deck tilt that would produce it, so the wobble steers the board instead of only shaking the view. Visually the deck shimmies by up to `WobbleVisualTiltDeg` (4°), and the camera shakes.

## Jump / Ollie

Jump applies a vertical impulse (`_airVelY = JumpSpeed`) and uses a `jumping` flag to force the airborne velocity path on the same frame. Without this flag, the grounded velocity branch would swallow the impulse, and `MoveAndSlide()` would snap the character back to the floor before the next frame's `IsOnFloor()` check could return false.

When airborne (`StepAirborne`):
- The unloaded bushings recentre the deck at their return rate
- Forward speed experiences only air drag
- Steer input turns the direction of travel at `AirSteerRate`; with `SpeedRotate` held it spins the board at `AirSpinRate` instead, leaving the direction of travel unchanged
- Gravity is applied to `_airVelY` each frame (`FallGravityMultiplier` while falling), and `_airVelY` is synced back from `Velocity.Y` after `MoveAndSlide()` to let the engine handle landing

A landing with the board at an angle to the direction of travel skids until the rider straightens it; a landing more than 90° from the direction of travel straightens to rolling backward.

## Grind

Grinding latches the board onto a rail and rides it, replacing the normal free-movement update while active (`UpdateGrind` returns early from `_PhysicsProcess`, mirroring the crash bail).

Rails are `Path3D` curves on geometry tagged with the `Grindable` group. After `MoveAndSlide`, slide collisions are scanned (`TryEnterGrind`): a grindable contact becomes a grind — taking priority over crash detection — when the board has at least `GrindMinEntrySpeed` and is travelling within `GrindMaxAlignmentAngleDeg` of the rail tangent. The approach-alignment gate is what makes a rail feel grindable when ridden along but solid (crashable) when hit across.

While grinding, the board is pinned to the curve rather than moved by `MoveAndSlide`. `Curve3D.GetClosestOffset` finds where on the rail the board entered; each frame `_grindOffset` advances by `Speed · _grindDir · dt` and the board is snapped to `SampleBaked(offset)` plus `GrindHeightOffset`. The motion model's speed and yaw are set from the rail tangent each frame (`SetRolling`), so exit flows back into the free-movement model — `ExitGrind` converts the rail tangent into the direction of travel and `_airVelY`.

A balance mini-game runs in parallel: `_grindBalance` is an unstable tilt that diverges proportionally to itself (`GrindBalanceInstabilityDeg`) with added noise, and the player counters with lean input (`GrindBalanceControl`). The rider's hips shift by the balance angle (see Rider Leg IK) while the board stays flat on the rail. Exceeding `GrindBalanceLimitDeg` calls `BailGrind`, which drops into the existing crash bail. The grind ends on jump (adds `JumpSpeed`), reaching either rail end, or a bail; `GrindReentryCooldown` blocks immediate re-latching.

## Surface Detection

Two raycasts (`FrontTruckRay`, `RearTruckRay`) sample the terrain normal near the trucks. When both hit, the normals are averaged to produce a smooth surface orientation. This drives:
- **Ground sample**: gravity along and across the direction of travel and the normal load, which also scales the grip
- **Velocity projection**: the direction of travel is projected onto the slope plane so the board follows terrain contours
- **Board orientation**: the body's basis aligns to the surface normal with exponential smoothing

The rays are children of the body at the axle centres: `FrontTruckRayCast` under the nose truck (z = −0.261) and `RearTruckRaycast` under the tail truck (z = +0.216). They start 2.7 cm above the wheels' contact plane and reach 0.2 m down. Before the board was rescaled they started on the contact plane, 1.2 m apart, with the names swapped. In a straight run down `level.tscn` (the setup of `render_frames.gd`, 707 grounded steps, 1414 ray samples) the present rays missed the ground 13 times and the old ones 108 times; when one ray misses, the other ray's normal is used alone. The board was 0.11 m/s (0.5 %) slower 12.1 s into that run with the present rays. On a plane both give the same normal and the same motion.

## Forward Speed Model

On the ground the velocity changes by:
- **Gravity along the ground**: `g · sin(α)` along the direction of travel, and its component across it
- **Aerodynamic drag**: `½ρCdA · v² / m` against the velocity
- **Rolling resistance**: `μr · g · cos(α)` against the rolling direction
- **Wheel side force and cornering drag**: see Steering

Terminal velocity is where drag and rolling resistance balance gravity. On the 17° street with the level's `RollingResistance = 0` it is 26.5 m/s (95 km/h), and the board reaches 20.9 m/s (75 km/h) 10 s after starting from rest. In the headless simulation of the full controller (`board_sim.gd straight`) the measured acceleration between 2.6 and 18 m/s differs from the analytic `2.865 − 0.00408 · v²` m/s² by at most 0.007 m/s². Above the street setup's wobble onset (18.2 m/s, reached after 7.9 s) the wobble adds side accelerations of up to 2.7 m/s² and a heading drift of 0.12°.

## Visuals

The `CharacterBody3D` turns to the board heading on the ground plane and no longer rolls, so the collision capsule and the truck rays stay upright. `UpdateRidingVisuals` then poses three parts of the model:
- **Deck**: the `Deck` mesh and the base plates tilt about the board's long axis by the deck tilt, plus the wobble shimmy
- **Trucks**: hanger, axle and wheels of each truck yaw about the hanger by the truck's steer angle, the front toward the turn and the rear away from it
- **Rider**: the `Rider` node stays upright; the leg IK keeps the feet on the tilting deck and shifts the hips into the turn

### Rider Leg IK

`RiderLegIK` (`assets/Scripts/Rider/RiderLegIK.cs`) is a `SkeletonModifier3D` under the rider's `Skeleton3D`. It runs each frame after the animation has posed the skeleton. `BoardController.PoseRiderLegs` gives it three inputs in skeleton space:
- `FootMotion`: the deck's tilt about its long axis. Both animated feet move with it, so the soles stay on the deck and the ankles rock as it tilts.
- `HipShift`: `HipShiftPerG · tan(lean)`, at most `MaxHipShift`, toward the inside of the turn. The lean is the balance angle of the side force, `atan(a_side / (g · cos α))`, or the deck tilt when that is larger, smoothed at `RiderLeanRate`. The rider stands across the board, so the shift is toward the toes or the heels. The hips move without rotating, so the spine, arms and head keep their animated orientation.
- `Up`: the board's up direction. The hips lower along it when the shift or the deck would stretch a leg beyond its animated length.

Each leg is re-aimed by `LegIK` (`assets/Scripts/Rider/LegIK.cs`, engine-free): a two-bone chain with the animated bone lengths, solved with the law of cosines, the knee bending to the side the animation bends it. With no tilt and no shift the animated pose is unchanged.

At speed the deck barely tilts, so a fast turn shows mainly as the hip shift. In `board_sim.gd`, full input at 23 m/s (`step`, 0.54 g) tilts the deck by at most 0.12° and at 9 m/s (`step_slow`) by 0.83°; the hip shift reaches 0.145 m in both. `HipShiftPerG = 0` leaves only the ankle motion.

`tools/rider_ik_check.gd` checks the modifier through `PoseBoardAndRider`. Measured:

| Case | Result |
|---|---|
| No tilt, no lean | bone positions change by at most 2·10⁻⁷ m, rotations by 0.00002° |
| Deck tilt ±10°, −15° | feet follow the deck to 10⁻⁶ m and 0.00002° |
| Hip shift up to 0.18 m | hips and upper body: rotation change below 0.00001°, the same translation for all bones within 2·10⁻⁷ m; hips lower by up to 0.029 m |
| All cases | bone lengths kept to 10⁻⁵ m; knee bend direction within 12.3° of the animation's |
| Lowest sole vertex above the deck top | within 1.6 mm of its untilted clearance (0.3 mm right foot, 9.6 mm left foot); heel vertices are weighted partly to the shin |

With the feet left at the animated pose, a deck tilt of +10° puts the lowest sole vertices 11 mm (left) and 15 mm (right) below the deck top.

## Chase Camera

`CameraController` (`assets/Scripts/CameraController.cs`) follows the board from behind along its direction of travel, keeps its height above the slope and pitches its view with the slope (`SlopeLookFollow`, default 0.5 of the slope). As speed rises from `SpeedCueStart` to `SpeedCueFull` the vertical field of view widens from 68° to 84°, the camera moves closer (dolly compensation keeps the rider's size on screen) and lower (1.7 m → 1.3 m). It rolls into turns by `RollPerG` degrees per g of side acceleration, and shakes from road rumble (speed), speed wobble, skids, landings and crashes (trauma model with simplex noise). All smoothing is exponential and frame-rate independent.

The pose is computed relative to the target in `_PhysicsProcess` and applied in `_Process` at process priority 100, after `ChunkCycler` has applied its world origin shift, so the camera moves with the board through the shift instead of sweeping across it. During a crash bail `Frozen` holds the camera's position while it keeps aiming at the rider. The camera reads the board through `IChaseCameraTarget`; any other `Node3D` is followed along its velocity.

The effect of the camera on visible motion is measured in [speed-feel.md](speed-feel.md).

## Scene Structure

```
BoardController (CharacterBody3D, Setup = street.tres)
├── skateboard_deck (GLB model scaled by 0.41; +X is the nose, +Z the board's right)
│   ├── Deck, TruckBasePlate1/2 (tilted by the deck tilt)
│   └── TruckHanger1/2, Axel1/2, Wheels1/2 (steered; "2" is the front truck)
├── FrontTruckRayCast, RearTruckRaycast (under the nose and tail axles)
├── Rider (Node3D, rotated +90° about Y so the left foot points along travel)
│   ├── hilldude_v4 (FBX character, Meshy rig)
│   │   └── Armature/Skeleton3D
│   │       └── RiderLegIK (feet on the deck, upright torso)
│   └── RiderAnimationPlayer (Ride / Ollie / Ollie_001, autoplays Ride)
├── CollisionShape3D (capsule at COM height)
├── DeckCollisionShape, FrontTruckCollisionShape, FrontTruckCollisionShape2 (box and cylinders, disabled)
└── CameraController (chase camera, top level)
    └── Camera3D
```

### Proportions

The rider stands 1.70 m from the deck top to the top of the head in the `Ride` pose (1.75 m in the T-pose). The deck model was 1.98 m long. It is scaled by 0.41 to a deck 0.81 m long and 0.24 m wide, with 54 mm wheels and the trucks 0.48 m apart. Typical street decks are 0.80–0.83 m long and 0.20–0.22 m wide, with 52–56 mm wheels and about 0.36 m between the trucks. The wheels touch the capsule's ground contact (body y = −0.1) and the deck top is 6.6 cm above it. The steering model uses the setup's wheelbase (0.40 m on the street setup), not the model's.

### Rider animations

The rider clips in `HillDudeV4AnimationLibrary.tres` are baked from the metarig animations (`hilldude_animations.fbx`, `ollie_1.fbx`) by `tools/bake_rider_animations.gd`. The metarig and the Meshy rig of `hilldude_v4.fbx` use different bone names, and the metarig files' exported rest pose is not a T-pose, so Godot's import-time humanoid retargeting gives wrong poses. The tool instead uses each file's `0TPose` clip as the reference pose. Re-run it after changing the source animations:

```
godot --headless --path . -s res://tools/bake_rider_animations.gd
```

`Ride` is the first frame of the Ollie clip held as a static stance. `PlayRiderOllie()` plays `Ollie` on a jump and queues `Ride`. The Ollie clip is 2.7 s long and includes its own vertical motion, so it is not synchronized with the physics jump: on the 17° slope in `level.tscn` the board lands within 0.75 s of the jump, while the clip's airborne phase peaks at about 1.5 s.

## Tuning Guide

Equipment is tuned in the setup resource (see Board Setup). `BoardController` exports:

| Parameter | Default | Effect |
|-----------|---------|--------|
| `RiderMaxLeanDeg` | 35 | Side acceleration full input asks for: g·tan(lean), 0.70 g at 35°. Higher = sharper turns at speed, until the wheels skid |
| `MinSteerSpeed` | 1 | The board turns as if rolling at least this fast; lets it pivot at a standstill |
| `RiderLeanRate` | 10 | How fast the rider's balance lean follows the turn, 1/s (visual only) |
| `HipShiftPerG` | 0.3 | Hip shift toward the inside of a turn per g of side acceleration, m (visual only); 0 keeps the hips over the board |
| `MaxHipShift` | 0.18 | Largest hip shift, m (visual only) |
| `WobbleSpeedThreshold` | 18 | Wobble onset for a board of medium stiffness, m/s; the setup scales it by 0.7–1.3 |
| `WobbleRampSpeed` | 10 | Speed above the onset at which the wobble reaches full strength |
| `WobbleMaxLateralAccel` | 3.5 | Side acceleration amplitude of a full wobble, m/s² |
| `WobbleFrequency` | 8 | Wobble frequency, Hz |
| `WobbleVisualTiltDeg` | 4 | Deck shimmy at full wobble (visual only) |
| `SlideYawAngleDeg` | 75 | Board angle to the direction of travel in a powerslide; 90 brakes hardest |
| `SlideYawSnapSpeed` | 10 | How fast the board swings into a powerslide, 1/s |
| `SlideRecoveryRate` | 6 | How fast the rider straightens a skidding board, 1/s |
| `JumpSpeed` | 5 | Vertical impulse in m/s. 5 gives roughly 1.25 m peak height |
| `DragCoefficient` | 1.0 | Higher = lower terminal velocity. Tucking could reduce this |
| `RollingResistance` | 0.01 | Higher = more speed bleed on flat/uphill. Surface-type dependent |

## Verification

- `dotnet test tests/BoardPhysics.Tests`: 47 tests. 35 of them test the kinematics, the setup mapping and the motion model, among them the analytic terminal speed, the truck-limited radius at tightness 0, 0.5 and 1, the rider-limited side force at speed, grip never exceeded and skid at the sliding grip, soft wheels holding a full-input turn at speed where hard wheels skid, bushing time constants at 78A, 90A and 100A, powerslide deceleration equal to μ_k·g at 78A and 101A and regrip after release, wobble onset by stiffness, agreement between 60 Hz and 240 Hz steps, cornering drag, rolling backward, air spin and a sideways landing. The other 12 test the leg IK: the ankle on a reachable target with the bone lengths kept, the knee bending toward the pole, the leg straightening toward a target out of reach, the shortest rotation between two directions, the animated pose kept when nothing moves, the bone rotations carrying the animated bones onto the solution, the bend side kept, and the hip drop.
- `tools/rider_ik_check.gd`: the leg IK in `BoardController.tscn` under fixed deck tilts and leans (see Rider Leg IK); exits with code 1 if a check fails. Run with `godot --headless --path . -s res://tools/rider_ik_check.gd`.
- `tools/speed_feel/board_sim.gd`: the full controller on a synthetic 17° slope with scripted input (straight, step, step_slow, tap, slalom, slide); writes a CSV per physics step, which `step_metrics.py` summarises. `render_frames.gd` and `optical_flow.py` measure the visible motion of camera setups. See [speed-feel.md](speed-feel.md).
