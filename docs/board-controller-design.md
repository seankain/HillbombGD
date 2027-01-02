# Board Controller Design

## Overview

The `BoardController` (`assets/Scenes/BoardController.cs`) is the player controller for HillbombGD. It drives a `CharacterBody3D` down procedurally-cycled hill chunks. Its planar motion (speed, direction of travel, board heading, deck tilt, wheel grip, skids, powerslides, pushes, the tuck and speed wobble) comes from an engine-free model, `SkateboardMotion` (`assets/Scripts/Board/Physics/`), driven by the board's equipment: truck tightness, bushing hardness and wheel hardness.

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

The truck limit binds only below `v = sqrt(g · tan θ_max · R_min)`: 2.6 m/s on the street setup, 4.4 m/s on the downhill setup, 2.1 m/s on the cruiser. Above that speed every setup asks for the same 0.70 g, and the deck tilt needed for it is small (0.2° at 19 m/s on the street setup). Truck tightness therefore decides the turn radius at low speed and, with the bushings, the wobble onset; at speed the turn is limited by the rider's lean and the wheels' grip, as on a real board. Below `MinSteerSpeed` (1 m/s) the board turns as if rolling at that speed, which lets it pivot at a standstill. In a tuck the whole range, `min(φ_max, …)`, is multiplied by `TuckSteerFactor` (see Push and Tuck).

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

The rider faces the end of the board that leads; `SkateboardMotion.Fakie` is true while that is the tail. The rider turns around once the other end is 10° nearer to the direction of travel than sideways (`LeadMargin`), so half a turn in the air turns the rider before the landing, and a powerslide does not. Below 1 m/s the rider turns around only to start a push, toward the nose, or a tuck, toward the direction of travel. A push is finished facing the way it started. The clips all face the nose; `RiderMirror` turns them around (see [Rider Mirror](#rider-mirror)).

### Why Not the Full Academic Model

The lean equation of motion from Rosatello et al. ("The Skateboard Speed Wobble", HAL-01369978, ASME IDETC 2015),

```
I·φ̈ = m·g·h·sin φ − m·v·ψ̇·h·cos φ − c·φ̇ + τ_input
```

was used in an early version. Its centripetal torque grows with v² and at speed overwhelms the input torque, so the board became nearly impossible to steer. The present model keeps the parts that decide what a player feels (truck geometry, bushing rates, lean limit, grip) and replaces the lean dynamics with the rider's balance lean, which a skater controls.

## Powerslide

Holding `SpeedRotate` (Shift) with a steer direction swings the board across the direction of travel to `SlideYawAngleDeg` (75° by default, 90° in `level.tscn`) at `SlideYawSnapSpeed`. The wheels then slide and the braking is the component of the sliding grip along the direction of travel, `μ_k · g · cos α · sin(slide angle)`. On the street setup (99A, μ_k = 0.485) at 90°, travelling down the fall line of the 17° street, this is 4.54 m/s² against 2.87 m/s² of gravity, a net deceleration of 1.68 m/s² before air drag. Soft wheels brake harder: 80A wheels (μ_k = 0.815) give a net 4.78 m/s². In the full controller (`board_sim.gd slide`, street setup) the measured deceleration is 1.678 + 0.00410·v² m/s², against 1.678 + 0.00408·v² predicted with air drag; a 3 s powerslide from 22.7 m/s ends at 13.8 m/s. Releasing the input lets the rider straighten the board; the wheels grip again once the side force needed falls below the sliding grip. The board takes the shorter way back: with `SlideYawAngleDeg` at 90° it ends up 0.1° past sideways after 0.75 s, so a slide held that long leaves it rolling backward, and one held for 0.5 s nose first. At 85° and at 75° it came out nose first after every duration tried, up to 2 s.

The rider faces the board's right side, so a slide to the left shows the chest downhill and one to the right the back, whichever end of the board leads. The clips are described under [Rider animations](#rider-animations). Below 1.5 m/s no slide is shown, and one that is shown ends at 0.5 m/s.

## Push and Tuck

`Forward` (W) drives the board. The slope along the direction of travel and the speed decide how:

| | Below `PushMaxSpeed` (6 m/s) | From `PushMaxSpeed` on |
|---|---|---|
| Flat, uphill, or less than `TuckMinSlopeDeg` (5°) downhill | push | tuck |
| Downhill | tuck | tuck |

**Push.** A push takes `PushDuration` (1 s) and adds `PushSpeedGain` (1.5 m/s), all of it while the foot is on the ground, between 0.30 and 0.65 of the push. A push that has started is finished, so a tap gives one push; while the input is held the next one follows at once. From rest on the flat the board does 1.50, 2.97, 4.41, 5.80 and 7.13 m/s after the first five pushes, and then the rider tucks. Steering is as without the push. When the board rolls backward at 1 m/s or faster, the rider faces the tail and pushes with the left foot, which speeds up the roll; slower, a push drives the nose forward.

**Tuck.** The rider crouches while the input is held. This adds `TuckAcceleration` (1.5 m/s²) along the direction of travel, multiplies the air drag by `TuckDragFactor` (0.7) and the steering range by `TuckSteerFactor` (0.5). On the flat it accelerates the board up to 22.9 m/s (82 km/h) with the level's `RollingResistance = 0`. In the full controller on the 17° street (street setup, `board_sim.gd straight` and `tuck`):

| Time from rest | 5 s | 10 s | 19.9 s | Terminal (analytic) |
|---|---|---|---|---|
| Upright | 12.9 m/s | 20.9 m/s | 25.6 m/s | 26.5 m/s (95 km/h) |
| Tucked | 19.5 m/s | 31.1 m/s | 37.7 m/s | 39.1 m/s (141 km/h) |

Halving the range halves the turn only where the wheels hold the upright one. The hard wheels of the street setup skid in it, so it loses less. Heading change 3 s after the start of 1.5 s of full input on the 17° street, computed with the motion model without wobble, upright → tucked:

| Speed at input | Street | Downhill | Cruiser |
|---|---|---|---|
| 8 m/s | 36.3° → 28.6° (−21 %) | 58.8° → 26.5° (−55 %) | 62.4° → 33.2° (−47 %) |
| 15 m/s | 23.3° → 17.1° (−27 %) | 34.7° → 15.9° (−54 %) | 40.9° → 19.4° (−53 %) |
| 22.7 m/s | 17.0° → 12.0° (−29 %) | 23.9° → 11.2° (−53 %) | 28.6° → 13.5° (−53 %) |
| 35 m/s | 12.1° → 8.3° (−32 %) | 16.1° → 7.7° (−52 %) | 19.5° → 9.1° (−53 %) |

A powerslide, a crash and a grind end a push or a tuck; so does a wall that takes more than half of the board's speed (`IsHeldByWall`). The motion model keeps its speed at a wall, so driving on would raise it until it counts as a crash (see [obstacles.md](obstacles.md#static-obstacles)); for the same reason the slope adds no speed there. A wall is any contact steeper than `floor_max_angle` (70°). On the 17° street the limit has to stay below 73°, the angle of the side that a standing car turns up the hill: with 75° the engine took that side for floor and the board climbed up to 2.3 m on it. The board still pivots there, so the player can turn away and push on.

`BoardController.Stance`, `PushProgress` and `Fakie` report the state; the debug HUD (`~`) shows them. The clips are described under Rider animations.

## Speed Wobble

Above an onset speed the board receives an oscillating side acceleration of `WobbleMaxLateralAccel` (3.5 m/s²) at `WobbleFrequency` (8 Hz), ramping in over `WobbleRampSpeed` (10 m/s). The onset is `WobbleSpeedThreshold × (0.7 + 0.6 × stiffness)` with stiffness the mean of truck tightness and normalised bushing hardness, so tight trucks and hard bushings wobble later. The side acceleration is converted into the deck tilt that would produce it, so the wobble steers the board instead of only shaking the view. Visually the deck shimmies by up to `WobbleVisualTiltDeg` (4°). The camera does not swing with it: its roll leaves out `BoardStepReport.WobbleLateralAccel`, the wobble's part of the side acceleration.

## Jump / Ollie

Jump applies a vertical impulse (`_airVelY = JumpSpeed`) and uses a `jumping` flag to force the airborne velocity path on the same frame. Without this flag, the grounded velocity branch would swallow the impulse, and `MoveAndSlide()` would snap the character back to the floor before the next frame's `IsOnFloor()` check could return false.

When airborne (`StepAirborne`):
- The unloaded bushings recentre the deck at their return rate
- Forward speed experiences only air drag
- A push ends. A tuck lasts while `Forward` is held, with its lower drag and its share of the steering but without its acceleration; none starts before the landing
- Steer input turns the direction of travel at `AirSteerRate`; with `SpeedRotate` held it spins the board at `AirSpinRate` instead, leaving the direction of travel unchanged
- Gravity (times `FallGravityMultiplier` while falling) and the pull toward a falling street (see below) are applied to `_airVelY` each frame, and `_airVelY` is synced back from `Velocity.Y` after `MoveAndSlide()` to let the engine handle landing

A landing with the board at an angle to the direction of travel skids until the rider straightens it; a landing more than 90° from the direction of travel straightens to rolling backward, with the rider facing the tail (see [Rolling Backward](#rolling-backward)).

### Flight down the street

With gravity alone, a flight downhill lasts longer the faster the board goes, because the street falls away under it at `v · tan(α)`. In the air `BoardController` therefore adds a pull that grows by the same measure (`JumpArc.DownhillPull`, engine-free): `DownhillPull` (2.5 /s) times the speed at which the street under the board falls away, measured with `LandingRay` straight down.
- Over level and rising ground, off a ramp too, the pull is 0 and a flight is as before. Off a ramp that stands on a street it is shorter: 0.92 s instead of 1.95 s at 20 m/s off one of 40°. Surfaces steeper than 35°, such as the back of a ramp or a windscreen, do not count as a street.
- The speed at which the board itself went down when it left the ground or a rail (`_takeoffSink`) is subtracted: off a rail down the street the board keeps up with the street without a pull. An ollie starts from the ground at `JumpSpeed` upward, whatever the slope, so nothing is subtracted.
- A board that rolls off a crest is back on the street in less than `2 / DownhillPull` = 0.8 s at any speed.

Time in the air and length of an ollie, measured by `tools/crest_check.gd` on a level stretch with a 17° street behind it; "crest" is the longest of four ollies, popped 1 to 12 m before the edge:

| Speed | On the flat | Crest, gravity alone | Crest, with the pull | Down the street, gravity alone | Down the street, with the pull |
|---|---|---|---|---|---|
| 15 m/s | 0.85 s, 12.8 m | 1.27 s, 19.0 m | 0.93 s, 14.0 m | 1.33 s, 22.6 m | 0.70 s, 11.9 m |
| 25 m/s | 0.85 s, 21.2 m | 1.53 s, 38.3 m | 0.97 s, 24.2 m | 1.58 s, 41.5 m | 0.70 s, 18.4 m |
| 38 m/s | 0.85 s, 32.3 m | 1.88 s, 71.6 m | 0.92 s, 34.8 m | 1.92 s, 74.4 m | 0.70 s, 27.2 m |

At 38 m/s the board gets up to 3.3 m above the street with the pull and 10.4 m without it, against 1.3 m on the flat. Half a turn in the air takes 0.52 s.

### How the ollie is shown

A jump is shown as an ollie: the rider pops the tail onto the ground, the nose shoots up, the front foot slides up to the front bolts and levels the board under folded legs, the legs reach for the ground, and the knees take the landing. The feet stay on the deck all the while. The pitch moves only the model, and the flight is that of the impulse above; the collision shape turns only with the body before the landing (see below), which moves the touchdown by at most one physics step (16 jumps on slopes of 0° to 20°).

`OllieMotion` (`assets/Scripts/Board/Physics/OllieMotion.cs`, engine-free) fits the pitch of the board and the rider's clip to the flight:
- **Pop**: the board pitches to `OlliePitchDeg` (42°) within 0.04 s, about the middle of the deck, and is level again when the legs are folded, 0.38 s after the pop. It never pitches further than until the wheels or the end of the deck touch the ground (`MaxPitch`), whose distance the truck ray measures (`MaxDeckPitch`). A board that rolls backward pops its nose, the end that trails then.
- **Flight**: `PredictLanding` follows the flight path (`JumpArc`, engine-free) for up to 1.5 s with `LandingRay`, in 15 straight pieces, and returns the time until it meets the ground and the normal there. The legs stay folded until that time is what the reach for the ground takes (0.25 s), so the clip ends at the touchdown, whether the flight takes 0.55 s (up from a rail that goes down the street), 0.70 s (down the street), 0.85 s (on the flat) or 1.03 s (from a ledge 4 m above the street). When the flight is too short for the whole clip, all that follows the pop runs faster, at most three times as fast.
- **Landing**: in the last 0.25 s the body turns to the normal of the ground it will land on, so that all wheels touch down together. The clip `Land` begins at the moment of the touchdown, which lies somewhere within a physics step, and a push or a tuck waits until its marker `absorbed` (0.12 s after the touchdown). A landing on a rail is shown the same way.

Falls without a jump, such as rolling off a ledge, keep the riding pose. The phases of the clips are markers in the animation library, described under [Rider animations](#rider-animations); how the feet follow the pitching deck is described under [Rider Leg IK](#rider-leg-ik).

## Grind

Grinding latches the board onto a rail and rides it, replacing the normal free-movement update while active (`UpdateGrind` returns early from `_PhysicsProcess`, mirroring the crash bail).

Rails are `Path3D` curves on geometry tagged with the `Grindable` group. After `MoveAndSlide`, the slide collisions and what both trucks stand on are looked at (`TryEnterGrind`): contact with a grindable becomes a grind — taking priority over crash detection — when the board has at least `GrindMinEntrySpeed` and is travelling within `GrindMaxAlignmentAngleDeg` of the rail tangent. The approach-alignment gate is what makes a rail feel grindable when ridden along but solid (crashable) when hit across.

The rider's capsule has to touch the rail, so the board gets onto it from up to 0.25 m beside it. Of 448 boards that rolled at the red kerb or the railing at 5 to 35° and 6 to 22 m/s, 423 got into a grind, against 438 with the capsule of 0.5 m; of 1344 that popped an ollie 0.2 to 0.5 s before it, 522 against 613.

The red kerb is level with the sidewalk behind it. Rolling onto it from there is no collision, so the rays below the trucks decide: the grind begins once both hit the same grindable. Of 280 boards that did this at 0 to 30° and 5 to 18 m/s, all got into a grind within 0.6 m.

While grinding, the board is pinned to the curve rather than moved by `MoveAndSlide`. `Curve3D.GetClosestOffset` finds where on the rail the board entered; each frame `_grindOffset` advances by `Speed · _grindDir · dt` and the board is snapped to `SampleBaked(offset)` plus `GrindHeightOffset`. The motion model's speed and yaw are set from the rail tangent each frame (`SetRolling`), so exit flows back into the free-movement model — `ExitGrind` converts the rail tangent into the direction of travel and `_airVelY`.

A balance mini-game runs in parallel: `_grindBalance` is an unstable tilt that diverges proportionally to itself (`GrindBalanceInstabilityDeg`) with added noise, and the player counters with lean input (`GrindBalanceControl`). The rider's hips shift by the balance angle (see Rider Leg IK) while the board lies along the rail, flat across it. Exceeding `GrindBalanceLimitDeg` calls `BailGrind`, which drops into the existing crash bail. The grind ends on jump (adds `JumpSpeed`, shown as an ollie), reaching either rail end, or a bail; `GrindReentryCooldown` blocks immediate re-latching.

`ExitGrind` moves the board off the rail in the same step, without floor snapping. The board is not moved by `MoveAndSlide` on the rail, so `IsOnFloor()` still reports the contact with which the grind began: the next step would ride on the rail as if it were the ground and cancel the jump.

## Surface Detection

Two raycasts (`FrontTruckRay`, `RearTruckRay`) sample the terrain normal near the trucks. When both hit, the normals are averaged to produce a smooth surface orientation. A surface steeper than 45° is a wall and counts as no hit. The normal drives:
- **Ground sample**: gravity along and across the direction of travel and the normal load, which also scales the grip
- **Velocity projection**: the direction of travel is projected onto the slope plane so the board follows terrain contours
- **Board orientation**: the body's basis aligns to the surface normal with exponential smoothing

The rays are children of the body at the axle centres: `FrontTruckRayCast` under the nose truck (z = −0.261) and `RearTruckRaycast` under the tail truck (z = +0.216). They start 2.7 cm above the wheels' contact plane and reach 0.2 m down. Before the board was rescaled they started on the contact plane, 1.2 m apart, with the names swapped. In a straight run down `level.tscn` (the setup of `render_frames.gd`, 707 grounded steps, 1414 ray samples) the present rays missed the ground 13 times and the old ones 108 times. The board was 0.11 m/s (0.5 %) slower 12.1 s into that run with the present rays. On a plane both give the same normal and the same motion.

When a ray misses, `GetSurfaceNormal` takes the first of these that there is: the ground behind an edge ahead that the rider's capsule has run up on (`TouchesEdgeAhead`, 2 cm behind the contact), the other ray's normal alone, and the normal of the capsule's contact.

Ground behind an edge does not count when it rises against the ground of the step before. It is the side of a ramp then, and carries the board only once a truck is on it. The capsule, 0.5 m wide, touches such ramps while the board, 0.25 m wide, is still beside them: the curb ramps at the corners of the intersections, for example. The edge itself is no ground either: when neither truck has any, the board goes on as in the step before. A ramp straight ahead counts at once, because the capsule touches its surface there and not an edge. Of 78 boards that rolled along such a corner at 18 to 30 m/s, 6.8 to 7.1 m from the middle of the road, none goes up any more. Before the changes described here, 57 of them had left the ground, at up to 8 m/s upward.

### The rider's shape

While the rider is on the board, the body collides with an upright capsule, 0.25 m in radius and 1.75 m high (`CollisionShape3D`; `ObstacleCast` uses the same one). It ends at the height of the rider's head in `Ride`. Across the travel the rider's mesh reaches 0.16 to 0.22 m to the sides in `Ride` and 0.25 to 0.35 m in the tuck; in the crouch at speed 90 % of its vertices lie within 0.3 m, and only the hands reach 0.44 m. The capsule had a radius of 0.5 m and a height of 2 m before, and the board hit what the rider passed by 0.2 m.

The slimmer the capsule, the farther it leans back from the same edge: the normal of a contact with an edge of height h rises by 1 − h/r, so that with 0.25 m an edge of 8 cm would count as a wall (`CrashWallNormalMaxY`, 0.7). `IsLowEdge` therefore looks at the ground 0.1 m behind the contact. When it is at most 0.17 m above the wheels (`LowEdgeHeight`), the contact is no crash. Where the contact is on a steep face, such as that of a driveway's lip, that ground also counts as the ground ahead, and not the face.

| | Radius 0.5 m | Radius 0.25 m |
|---|---|---|
| Passes the post of a streetlight without a contact | from 0.64 m off its middle | from 0.39 m |
| Passes the trunk of a tree without a contact | from 0.85 m off its middle | from 0.60 m |
| Edge on level ground that it rolls over at 4 to 30 m/s and up to 70° askew | up to 0.14 m | up to 0.17 m |
| Edge that it climbs at 4 m/s, straight ahead | up to 0.33 m | up to 0.17 m |
| Lip of a driveway, 15 cm high and 53° steep, at 4, 12 and 25 m/s | flies 0.7, 1.5 and 6.5 m high | stays on the ground |
| 820 rides from the road of `level.tscn` onto its sidewalks, across driveways and corners at 15 to 90° and 4 to 18 m/s: on the sidewalk, crash, held at the kerb | 444, 316, 60 | 491, 244, 85 |

At 4 m/s the wide capsule climbed more of the kerb beside the driveways.

### Crests

Each chunk ends with a level intersection, behind which the street of the next one drops off by 17°. The board has to stay on the street there. Floor snapping (`floor_snap_length`, 0.35 m) does that up to about 68 m/s, above the 39.1 m/s a tuck can reach, as long as the velocity on the ground does not point up. Three things made it point up and threw the board into the air at 8 to 20 m/s:
- **An edge between the chunks**: `ChunkBottom` was level with the intersection, but the road of a chunk begins 14 cm above the chunk's origin, so every street began with an edge 14 cm high. `ChunkBottom` is now where the two roads meet, to within 0.5 mm. On the sidewalks a step of 10 cm is left, because the curb of the street is higher than that of the intersection; before, it was 24 cm. The board now rolls over it without leaving the ground (60 crossings at up to 36 m/s), where it had crashed in 19 of 25.
- **The end face of the street's slab**, 73° steep: the rear ray, which reaches into the intersection's slab for a step behind the crest, could hit it even without an edge, and the mean of its normal and the street's leans back by 28°. It now counts as a wall.
- **The capsule's contact with an edge**, which leans back by up to 45°, was used when both rays missed. Now the ground behind the edge is.

Within a step the engine slides the capsule up along its contact with an edge, more steeply the slimmer it is, and behind a crest the ground falls away besides. With a snap length of 0.26 m, which was enough for the wide capsule, 14 of 112 boards left the ground at 38 m/s behind crests with edges of 2 to 14 cm; with 0.35 m none does up to 42 m/s.

In rides of 60 s straight down `level.tscn`, at up to 24 m/s and in a tuck at up to 35 m/s, the board had flown 39 to 49 m and 46 to 115 m far, 10 to 42 m high, at every second crest. It now stays on the ground at all of them.

## Movable Obstacles

Obstacles that give way, such as recycling bins, are left out of the board's collisions. `PushObstacles` finds them with the shape cast `ObstacleCast` before each move and exchanges momentum with them: the obstacle is knocked away, the board loses speed and turns (`SkateboardMotion.Bump`). Whether a hit is a crash depends on the obstacle's mass. See [obstacles.md](obstacles.md#contact-with-the-board).

## Forward Speed Model

On the ground the velocity changes by:
- **Gravity along the ground**: `g · sin(α)` along the direction of travel, and its component across it
- **Push or tuck**: an acceleration along the direction of travel (see Push and Tuck)
- **Aerodynamic drag**: `½ρCdA · v² / m` against the velocity, times `TuckDragFactor` in a tuck
- **Rolling resistance**: `μr · g · cos(α)` against the rolling direction
- **Wheel side force and cornering drag**: see Steering

Terminal velocity is where drag and rolling resistance balance gravity. On the 17° street with the level's `RollingResistance = 0` it is 26.5 m/s (95 km/h), and the board reaches 20.9 m/s (75 km/h) 10 s after starting from rest. In the headless simulation of the full controller (`board_sim.gd straight`) the measured acceleration between 2.6 and 18 m/s differs from the analytic `2.865 − 0.00408 · v²` m/s² by at most 0.007 m/s². Above the street setup's wobble onset (18.2 m/s, reached after 7.9 s) the wobble adds side accelerations of up to 2.7 m/s² and a heading drift of 0.12°.

## Visuals

The `CharacterBody3D` turns to the board heading on the ground plane and no longer rolls, so the collision capsule and the truck rays stay upright. `UpdateRidingVisuals` then poses four parts of the model:
- **Deck**: the `Deck` mesh and the base plates tilt about the board's long axis by the deck tilt, plus the wobble shimmy
- **Trucks**: hanger, axle and wheels of each truck yaw about the hanger by the truck's steer angle, the front toward the turn and the rear away from it
- **Board**: in an ollie the whole model pitches about the middle of the deck (see [Jump / Ollie](#how-the-ollie-is-shown)). A board that comes down pitched, or loses its rider in a crash, drops level at 12 rad/s
- **Rider**: the `Rider` node stays upright; the mirror turns the rider toward the end of the board that leads, and the leg IK keeps the feet on the tilting and pitching deck and shifts the hips into the turn

### Rider Mirror

The rider stands sideways on the board, and every clip looks, leans and pushes toward the nose. Mirrored left to right, the same pose faces the tail. `RiderMirror` (`assets/Scripts/Rider/RiderMirror.cs`) is a `SkeletonModifier3D` under the rider's `Skeleton3D` that does this for a board that rolls backward. It runs each frame after the animation has posed the skeleton and before `RiderLegIK`. `BoardController` moves its `Weight` to 1 while `Fakie` is true and back to 0 otherwise, in 0.3 s (`RiderTurnTime`).
- **Bones**: each bone turns from its rest orientation as its partner on the other side of the body does, mirrored (`PoseMirror`, engine-free), so the bones keep their lengths. While the rider turns around, each joint takes the shorter way from the animated to the mirrored rotation.
- **Feet**: their places on the deck, taken from the riding stance in `_Ready` (`CaptureStance`), are not alike: the ball of the right foot is 4 cm farther toward the board's right. A foot therefore stands in its own place while its partner stands in the clip. Once the partner has stepped off, 0.12 m away from its place, the foot follows the partner's mirrored path, at the same distance from the board and the ground. The legs are re-aimed at the feet with `LegIK`, as below.
- **Turning around in a push**: halfway through the turn both feet are on the deck, since a foot that stands in either of the two poses is in its place there.

After half a turn in the air on a 17° slope the rider looks along the direction of travel as before it (cosine 0.88 in the riding stance and 1.00 in the tuck) and leans that way in the tuck, with the neck 0.37 m ahead of the hips. No bone moves more than 0.119 m in a physics step while the rider turns around in a jump, as in any other jump (`tools/push_tuck_check.gd`).

### Rider Leg IK

`RiderLegIK` (`assets/Scripts/Rider/RiderLegIK.cs`) is a `SkeletonModifier3D` under the rider's `Skeleton3D`. It runs each frame after `RiderMirror`. `BoardController.PoseRiderLegs` gives it the first four inputs, the first three of them in skeleton space, and `PoseBoardAndRider` the last two:
- `FootMotion`: the deck's tilt about its long axis and its pitch. Both animated feet move with it, so the soles stay on the deck and the ankles rock as it moves.
- `HipShift`: `HipShiftPerG · tan(lean)`, at most `MaxHipShift`, toward the inside of the turn. The lean is the balance angle of the side force, `atan(a_side / (g · cos α))`, or the deck tilt when that is larger, smoothed at `RiderLeanRate`. The rider stands across the board, so the shift is toward the toes or the heels. The hips move without rotating, so the spine, arms and head keep their animated orientation.
- `Up`: the board's up direction. The hips lower along it when the shift or the deck would stretch a leg beyond its animated length.
- `Straighten`: 0 on a level board; it goes to 1 within the first 10° of pitch and lets a leg get longer than animated, up to almost straight, before the hips lower. The back leg follows the tail to the ground that way.
- `LeftFootOnDeck`, `RightFootOnDeck`: how far each foot keeps to the deck, that is its share of `FootMotion` and of the sole lock below. It is 1 on the deck and goes to 0 while the foot pushes, so that a tilting deck does not move the foot on the ground.

**Sole lock**: a foot on the deck is also moved up or down until its sole touches the deck. In a cross-fade of two clips, or halfway through a turn of the mirror, each joint is blended on its own, so a foot that is on the deck in both poses would lift off it or sink into it in between. With the lock it slides along the deck instead. `CaptureStance` reads the soles once in `_Ready` from the rider's mesh in the riding stance (`FootSole`): the lowest vertices of each foot, skinned as the renderer does. The clips put the soles on the deck themselves, so outside of blends the lock moves a foot by 3 mm at most.

Each leg is re-aimed by `LegIK` (`assets/Scripts/Rider/LegIK.cs`, engine-free): a two-bone chain with the animated bone lengths, solved with the law of cosines, the knee bending to the side the animation bends it. With no tilt and no shift the pose is unchanged.

At speed the deck barely tilts, so a fast turn shows mainly as the hip shift. In `board_sim.gd`, full input at 23 m/s (`step`, 0.54 g) tilts the deck by at most 0.12° and at 9 m/s (`step_slow`) by 0.83°; the hip shift reaches 0.145 m in both. `HipShiftPerG = 0` leaves only the ankle motion.

`tools/rider_ik_check.gd` checks both modifiers through `PoseBoardAndRider`. Measured, with the rider as animated, turned around and halfway:

| Case | Result |
|---|---|
| Riding, no tilt, no lean | bone positions change by at most 0.3 mm and rotations by 0.05°, as the lock puts the soles down |
| Deck tilt ±10°, −15°; board pitched by 42° | feet follow the deck to 10⁻⁶ m and 0.0001° |
| Hip shift up to 0.18 m | hips and upper body: rotation change below 0.00001°, the same translation for all bones within 2·10⁻⁷ m; hips lower by up to 0.029 m, 0.063 m in a push, 0.066 m in a powerslide and 0.088 m in the tuck |
| All cases | bone lengths kept to 10⁻⁵ m; knee bend direction within 12.3° of the animation's when riding, 19.1° in the tuck, 18.4° in a powerslide, 21.1° in an ollie and 30.0° for the almost straight leg at the end of a push |
| Lowest sole vertex above the deck top | −1.6 to 2.5 mm for every foot on the deck, riding, tucked, pushing, sliding and in an ollie, against 0.1 mm in the riding stance; heel vertices are weighted partly to the shin |
| Lowest sole vertex of the pushing foot | −0.4 to 5.7 mm above the ground, with the deck level and tilted by +10° and −15° |
| Turned around | looks toward the tail as far as the animated rider toward the nose (cosine 0.94 riding, 0.98 tucked, 0.95 pushing, 0.83 to 0.92 in an ollie); bone lengths kept to 10⁻⁶ m; feet in their places to 0.1 mm, except for the 16 mm by which one foot pivots in the tuck; the pushing left foot on the right one's mirrored path to 0.1 mm |
| Not turned around | the mirror leaves the animated pose unchanged |

With the feet left at the animated pose, a deck tilt of +10° puts the lowest sole vertices 21 mm (left) and 15 mm (right) below the deck top.

## Chase Camera

`CameraController` (`assets/Scripts/CameraController.cs`) follows the board from behind along its direction of travel, keeps its height above the slope and pitches its view with the slope (`SlopeLookFollow`, default 0.5 of the slope). As speed rises from `SpeedCueStart` to `SpeedCueFull` the vertical field of view widens from 68° to 84°, the camera moves closer (dolly compensation keeps the rider's size on screen) and lower (1.7 m → 1.3 m). It rolls into turns by `RollPerG` degrees per g of side acceleration. It shakes on landings and in crashes (trauma model with simplex noise), and in skids while the rider neither pushes nor tucks; speed alone does not shake it. All smoothing is exponential and frame-rate independent.

`SpeedBlur` (`assets/Scripts/SpeedBlur.cs`) shows speed by tunnel vision: it blurs and darkens the edges of the view. It is a `CanvasLayer` below the HUD and above the 3D view, with a rectangle over the whole screen whose shader, `assets/materials/speed_blur.gdshader`, takes 12 samples of the screen from each pixel toward the point ahead. `CameraController` sets its strength by speed, and the two points on the screen between which the view stays sharp: the board, and the point toward which it moves. After a crash the blur ends within a second. While it cannot be seen, below 16 m/s, the layer is hidden.

| Parameter | Default | Effect |
|---|---|---|
| `CameraController.BlurStartSpeed`, `BlurFullSpeed` | 15, 35 | Speeds at which the blur begins and has its full strength, m/s |
| `CameraController.Blur` | `SpeedBlur` | The blur; without it the view stays sharp |
| `CameraController.SkidShakeDeg` | 0.5 | Shake in a skid, degrees; 0 leaves only that of landings and crashes |
| `streak`, in the material of `SpeedBlur/Overlay` | 0.15 | Longest streaks, as a share of the distance to the point ahead |
| `darkening`, in the same material | 0.3 | How much of the light the edges lose; 0 only blurs them |
| `sharp_radius`, `blurred_radius`, in the same material | 0.2, 0.8 | Distances from the line between the two points up to which the view is sharp, and from which on it is blurred most, in screen heights |

The pose is computed relative to the target in `_PhysicsProcess` and applied in `_Process` at process priority 100, after `ChunkCycler` has applied its world origin shift, so the camera moves with the board through the shift instead of sweeping across it. During a crash bail `Frozen` holds the camera's position and turns its aim toward `LookTarget`, the ragdoll's pelvis, at `CrashLookRate` (6/s); when the pelvis ends up more than `CrashFollowDistance` (7 m) away, the camera closes in along the line of sight. The camera reads the board through `IChaseCameraTarget`; any other `Node3D` is followed along its velocity.

The effect of the camera on visible motion is measured in [speed-feel.md](speed-feel.md).

## Crash Ragdoll and Replay

On a crash or a grind bail, `EnterCrash` turns the rider into a ragdoll and raises `Crashed`. `CrashReplay` records the last seconds of riding and the fall, then pauses the game, fades the view to black and back, and plays the recording in a loop until the player presses Reset (R). Until the player looks or moves, the replay camera stands at the crash site and pans and zooms to keep the rider framed; then it flies freely. This restores the crash ragdoll of the Unity version, Hillbomb3D. The construction follows mullet-time: one rigid body per body segment with a hull fitted to the skinned mesh, and a ring buffer of per-step frames played back with the physics paused.

### Ragdoll

`RiderRagdoll` (`assets/Scripts/Rider/RiderRagdoll.cs`) builds the ragdoll on `Activate` and removes it on `Deactivate`, which `Respawn` calls. The segments are listed in `RiderRagdollRig` (`RagdollRig.cs`, engine-free): pelvis, abdomen, chest, head, upper arms, forearms, thighs, shins and feet, 14 in all. Their masses are adult segment shares (Dempster) of `TotalMass` (70 kg).

- **Bodies**: plain `RigidBody3D` nodes, created on activation as children of `RiderRagdoll`. Each has a convex hull fitted once to the skinned mesh in its rest pose: the vertices skinned mostly to the segment's bones, reduced to their extreme points in `HullDirections` (96) directions. The segments collide with the world and with movable obstacles, not with each other or with the board. The inertia comes from the hull, but about each axis it is at least that of a radius of gyration of `MinGyrationRadius` (0.1 m). The hulls of the feet, shins, forearms and head have 0.04 to 0.1 m, so little that the heavy segments press these joints far past their limits in the impact.
- **Start**: the bodies start in the pose last shown, leg IK included. Each starts with the board's velocity after the impact plus a share of the velocity the impact took away: `FeetMomentumFraction` (0.6) at the feet, rising to all of it at the head, so the upper body carries on over the obstacle.
- **Joints**: frames and limits are taken from the rest pose (`RagdollMath`), so the limits are the same whatever pose the rider crashes in. Spine, neck, shoulders, hips and ankles are six-DOF joints with twist and swing ranges. Elbows and knees are hinge joints: under load a hinge holds its two other rotations far more firmly than a six-DOF joint with a narrow range. The animations bend the elbows about axes between forward and up, so each hinge first turns its frame about the limb until the bend of the crash pose lies in the hinge's plane (`RagdollMath.HingeRoll`). A limit that the crash pose already exceeds is widened to include it, plus `LimitMarginDeg` (3°). Each joint resists turning with `JointFrictionPerKg` (0.6 N·m per kg of the segment it carries).
- **Flail**: in a fall at speed the joints' motors open the body out of the crash pose and swing the arms and legs (`RagdollFlail`, engine-free). Friction and gravity alone leave a rider who crashes out of the tuck in the tuck. Each joint is driven toward an angle that swings about an open pose at `FlailRate` (1.5 Hz): the arms circle, the thighs kick through 60°, the knees and elbows follow, and the right side does the same half a swing after the left. The torque about an axis is at most 0.1 N·m (ankles) to 1.2 N·m (hips) per kg of the whole mass, times `FlailStrength` (1; 0 lets the body fall limp). The motors turn the segments against each other only, so they do not change the course of the body through the air. `FlailFade` sets the strength over the fall. It grows with the crash speed, from nothing at 3 m/s to all of it at 9 m/s, and sets in over 0.15 s, since at full strength in the impact the legs press the feet out of their joints: in the crash check an ankle goes up to 23° past its limit, 34° without the onset, 38° with the hulls' own inertia and 52° with neither. It lasts while the pelvis moves at 3 m/s or faster, at least 0.6 s and at most 2.5 s after the crash, and then fades over 1.5 s; a quicker fade drops the body on its limbs and leaves them wedged under it.
- **Skin**: each physics step (priority 50) the bone poses are set from the bodies, and the `Rider` node, top level while the ragdoll is active, follows the pelvis. The animation player, the mirror and the leg IK are stopped while the ragdoll is active and restart on `Deactivate`.

During the bail the board collides with its deck and truck shapes only (`UseBoardColliders`), and chunk triggers ignore it (`ChunkTrigger.IsRidingPlayer`), so no chunk is recycled during the bail or its replay.

A car whose front runs into the board knocks it away at 1.1 times the closing speed (`Strike.Bounce`, as with a pedestrian), and then drives over it: `GiveWayToCars` excludes each car that has got into the board from its collisions until the reset. Without this a car pushed the board through the road, because it moves kinematically and nothing slows it down. All that moved the board was that `MoveAndSlide` pushed it out of the car, and the road is solid from above only:

- The shortest way out led downward once the bumper was 0.16 m over the trucks: the shape of a car ends 0.1 m below the road, so its underside was nearer than its front. At 15 m/s a car moves by 0.25 m per step.
- Where the car drives toward rising ground, up from the level or down onto it, the push ahead led into the road.

Of the boards that the traffic of `level.tscn` ran into, 147 of 679 fell through the road, and in head-on crashes with each vehicle at 5 to 15 m/s 13 to 18 of 36. Now none do. With a board more than 1 m above the road (`MaxHeightBelowCar`) the car collides as before, so one that hits the windshield after a jump still comes to lie on the car. The shape of `NpcCar` is hollow: from 15 m/s on its bumper can pass a board that lies across its way, and is only 0.25 m wide, within a step. The car then drives over the board without moving it.

### Replay

`CrashReplay` (`assets/Scripts/Replay/CrashReplay.cs`) appends one frame of floats to a ring buffer (`ReplayBuffer`) every physics step, after the board and the ragdoll have moved (physics priority 100). Each channel writes its part of the frame:

| Channel | Recorded per frame |
|---|---|
| `RiderReplayChannel` | the board's transform, its shown deck tilt and pitch; the `Rider` node's transform; every rider bone's final pose |
| `RigidActorReplayChannel` | every car, and in a second channel every movable obstacle, in the group `MovableObstacles`: visibility and transform |
| `SkinnedActorReplayChannel` | every pedestrian in `MovableObstacles`: visibility, transform and final bone poses |

Bone poses produced by skeleton modifiers (the rider's mirror and leg IK, a pedestrian's physical bones) exist only during the skeleton update that follows a physics step. `SkeletonPoseTap` copies them in `skeleton_updated`, and the channels write them into the newest frame then.

The replay has four states:
1. **Riding**: the buffer keeps the last `PreCrashSeconds` (4 s: 241 frames at 60 Hz).
2. **Falling**: from `Crashed` on the buffer keeps every frame, for at most `MaxFallSeconds` (10 s). The fall ends when every body has stayed slower than `RestLinearSpeed` (0.3 m/s) and `RestAngularSpeed` (1.5 rad/s) for `RestSeconds` (0.75 s), or every body sleeps, but not before `MinFallSeconds` (1.5 s) (`RestDetector`).
3. **FadingOut**: recording stops, the scene tree pauses and the view fades to black over `FadeOutSeconds` (0.5 s), at a constant rate (`ScreenFade`, engine-free). `ReplayHud` draws the black under its text, so the reset key and then the replay time stay readable.
4. **Replaying**: at full black the spectator camera takes over and the recording loops, while the view fades back in over `FadeInSeconds` (0.6 s). The playhead advances with real time and interpolates between the two frames around it (lerp for positions, slerp for rotations); the last frame stays for `LoopHoldSeconds` (1 s). Playback sets the recorded state directly: car `sync_to_physics` is off and pedestrian skeleton modifiers have zero influence until the replay ends. `FreeFlyCamera` takes over the view from the current camera, and `ReplayHud` shows the replay time and the controls.

The spectator camera stands where the view was at the crash: the chase camera's position in the physics step of the impact (`CrashViewPosition`), moved `CrashViewAside` (2.5 m), level and across the board's travel before the impact (`ReplayViewPosition`). The chase camera is behind the rider on its line, so the rider rides through that position just before the impact: in the check below the rider's hips or head pass 0.25 m from it, and 2.45 m from the camera moved aside. The camera moves to the side the view is already on. In the step of the impact a ray along the move stops it 0.3 m short of anything in the way; when that leaves less than the full distance, the other side is taken if it has more room.

From there the camera only turns, without rolling, and zooms (`PanZoomView`, engine-free). It starts looking at the rider at rest, the last thing in view before the fade, with the chase camera's field of view, and pans over to the rider's hips as the replay shows them in `PanSeconds` (1.2 s), easing in and out, the shorter way round. The view it pans to aims at the hips, easing at `TrackRate` (15/s), and zooms so that `SubjectHeight` (1.8 m) fills `Framing` (0.35) of the view height, between `MinFov` (12°) and `MaxFov` (70°); after the pan the camera shows that view. The zoom eases at `ZoomRate` (8/s) in the logarithm of tan(fov/2), in which equal steps change the rider's size on screen by equal factors at any zoom. When the replay starts over the camera pans over to the rider again from where it looks. The first look (right mouse button, arrow keys) or move (W A S D, Q, E) hands the camera to the player where it is, for the rest of that replay, and the view zooms back out to the chase camera's field of view at `ZoomOutRate` (4/s); pausing, the wheel and Shift do not hand it over, nor does a move key that is still held from the ride, until it is let go and pressed again. The next crash's replay tracks the rider again.

The Reset action ends a fall, the fade or a replay: the scene is shown at the last recorded frame, the settings changed for playback are restored, the view is cleared, the tree unpauses and `BoardController.Respawn` puts the rider back on the board, animated. With `CrashReplay` in the scene `BoardController.HoldBailUntilRespawn` is set, so a bail lasts until the reset instead of `CrashBailDuration`.

The fade and the replay run in the paused tree (`ProcessMode` is Always from `StartReplay` to `EndReplay`). While the player has paused the ride or the fall (see [Pause](#pause)), the node stands still like the rest of the game: nothing is recorded, the time of the fall does not run, and Reset does nothing.

| Parameter (`CrashReplay`) | Default | Effect |
|---|---|---|
| `PreCrashSeconds` | 4 | Riding kept before the crash, s |
| `MaxFallSeconds` | 10 | Longest fall recorded; the replay then starts even if the ragdoll still moves, s |
| `RecordTraffic`, `RecordPedestrians`, `RecordObstacles` | true | Record the cars, pedestrians and movable obstacles in `MovableObstacles` |
| `RestLinearSpeed`, `RestAngularSpeed` | 0.3, 1.5 | Speeds below which a body counts as still, m/s and rad/s |
| `RestSeconds` | 0.75 | Time every body must stay still, s |
| `MinFallSeconds` | 1.5 | Shortest fall before the replay starts, s |
| `LoopHoldSeconds` | 1 | Time the last frame stays before the replay starts over, s |
| `FadeOutSeconds`, `FadeInSeconds` | 0.5, 0.6 | Fade to black after the fall and back in as the replay starts, s; 0 cuts |
| `CrashViewAside` | 2.5 | Distance the replay camera stands aside of the view position at the crash, across the board's travel, m |

| Parameter (`FreeFlyCamera`) | Default | Effect |
|---|---|---|
| `SubjectHeight` | 1.8 | Height kept in frame while tracking, m |
| `Framing` | 0.35 | Fraction of the view height the rider fills |
| `MinFov`, `MaxFov` | 12, 70 | Range of the vertical field of view while tracking, degrees |
| `PanSeconds` | 1.2 | Pan over to the rider, s; 0 turns to it at once |
| `TrackRate` | 15 | How fast the aim follows the hips, 1/s; 0 keeps them centred |
| `ZoomRate` | 8 | How fast the zoom follows their distance, 1/s; 0 keeps it exact |
| `ZoomOutRate` | 4 | How fast the view zooms back out once the player has the camera, 1/s |
| `MoveSpeed`, `FastMultiplier` | 5, 4 | Free camera speed, m/s, and its factor while FreeCamFast is held; the wheel scales the speed by 1.25 between 0.5 and 80 m/s |
| `LookSensitivity`, `LookSpeed` | 0.003, 2 | Turn with the mouse, rad per pixel, and with the look actions (arrow keys), rad/s |

Limitations:
- Cars, pedestrians and movable obstacles are collected from `MovableObstacles` at the first physics step. `TrafficPool`, `HumanNpcSpawner` and `ObstaclePool` create their pools by the end of `_Ready`, so pooled actors are recorded; an actor added to the group later is not.
- A world origin shift by `ChunkCycler` inside the recorded seconds is not compensated: frames before the shift show the board and the actors at their positions before it.
- Under a hard impact the solver lets joints give for a few steps; see Verification.
- In a crash in mid-ollie the arm that the rider holds out in front often hits the wall first, with the body behind it, which presses the elbow sideways: of 66 such crashes, at 10 and 16 m/s and 1.5 to 10.5 m after the pop, 45 had a joint more than 45° past its limit in the impact, by 105° at most (46 and 103° with the capsule of 0.5 m). It is back after about 0.2 s; see Verification.
- The rider can come to rest on a folded limb with a joint pressed past its limit. Of 120 crashes at 7.5 to 20 m/s on a 14° slope, upright and tucked, into a wall and into a box of a car's size, 4 ended with a joint more than 5° past its limit, by 7.6° at most. Without the flail and the raised inertia it was 63, by 47° at most; 58 of them were crashes out of the tuck, after which the rider lay crouched on folded legs. These figures come from the capsule of 0.5 m. The slim one lets the rider's front reach up to 0.3 m into a wall before the crash, which makes no difference: of 390 crashes at 7.5 to 25 m/s, up to 36° askew, into a wall, a box of a car's size and a post, 8 ended with a joint more than 5° past its limit, by 11° at most, against 11 of 390, by 33° at most, with the wide capsule.
- The flail lengthens the fall: in the same crashes the bodies came to rest after a median of 3.0 to 3.1 s, against 1.5 to 2.1 s without it, and the replay starts that much later.

## Pause

`Pause.tscn` in `level.tscn` holds `PauseController`, a `FreeFlyCamera` of its own and the text on the screen. The Pause action (Esc) pauses the scene tree, which stops the board, the traffic, the pedestrians and the physics, and gives the view to the free camera; the next one gives it back to the camera that had it and unpauses. The chase camera stands still in the pause, so the view returns to exactly where it was, and the ride goes on as if there had been no pause.

- The free camera starts with the place, direction, roll and field of view of the chase camera. It loses the roll, up to 8° in a turn, at 4/s, so there is no jump.
- Move keys that are held when the pause starts, such as W in the tuck, do not move it until all of them are let go.
- `SpeedBlur` hides when the tree pauses, since it blurs the edges for the chase camera only; the first frame after the pause shows it again.
- The crash replay pauses the tree for itself. The Pause action does nothing in its fade and pauses the playback in the replay, as ReplayPause (P) does.
- The debug HUD can be shown and hidden in the pause too.

## Scene Structure

```
BoardController (CharacterBody3D, Setup = street.tres)
├── skateboard_deck (GLB model scaled by 0.41; +X is the nose, +Z the board's right)
│   ├── Deck, TruckBasePlate1/2 (tilted by the deck tilt)
│   └── TruckHanger1/2, Axel1/2, Wheels1/2 (steered; "2" is the front truck)
├── FrontTruckRayCast, RearTruckRaycast (under the nose and tail axles)
├── ObstacleCast (ShapeCast3D, the rider's capsule against the movable obstacles)
├── LandingRay (RayCast3D, top level; cast by code along the flight path of an ollie)
├── Rider (Node3D, rotated +90° about Y so the left foot points along travel)
│   ├── hilldude_v4 (FBX character, Meshy rig)
│   │   └── Armature/Skeleton3D
│   │       ├── RiderMirror (turned toward the end of the board that leads)
│   │       └── RiderLegIK (feet on the deck, upright torso)
│   └── RiderAnimationPlayer (Ride / Ollie / Land / Ollie_001 / Push / Tuck, autoplays Ride)
├── CollisionShape3D (capsule, 0.5 m wide and as high as the rider; disabled during a bail)
├── CameraController (chase camera, top level)
│   ├── Camera3D
│   └── SpeedBlur (CanvasLayer below the HUD)
│       └── Overlay (ColorRect over the whole screen, speed_blur.gdshader)
├── DeckCollisionShape, FrontTruckCollisionShape, FrontTruckCollisionShape2 (box and cylinders; enabled during a bail only)
├── RiderRagdoll (Rider = ../Rider; holds the segment bodies during a bail)
└── CrashReplay (records, then replays the crash while the tree is paused)
    ├── SpectatorCamera (Camera3D, FreeFlyCamera, top level)
    └── ReplayHud (CanvasLayer)
```

### Proportions

The rider stands 1.70 m from the deck top to the top of the head in the `Ride` pose (1.75 m in the T-pose). The deck model was 1.98 m long. It is scaled by 0.41 to a deck 0.81 m long and 0.24 m wide, with 54 mm wheels and the trucks 0.48 m apart. Typical street decks are 0.80–0.83 m long and 0.20–0.22 m wide, with 52–56 mm wheels and about 0.36 m between the trucks. The wheels touch the capsule's ground contact (body y = −0.1) and the deck top is 6.6 cm above it. The steering model uses the setup's wheelbase (0.40 m on the street setup), not the model's.

### Rider animations

The rider clips in `HillDudeV4AnimationLibrary.tres` are baked from the metarig animations (`hilldude_animations.fbx`, `ollie_1.fbx`) by `tools/bake_rider_animations.gd`. The metarig and the Meshy rig of `hilldude_v4.fbx` use different bone names, and the metarig files' exported rest pose is not a T-pose, so Godot's import-time humanoid retargeting gives wrong poses. The tool instead uses each file's `0TPose` clip as the reference pose. Re-run it after changing the source animations:

```
godot --headless --path . -s res://tools/bake_rider_animations.gd
```

`Ride` is the first frame of the source's Ollie clip held as a static stance. In the source the left foot hovers 9 mm over the deck; the tool puts its sole down.

`Push` (1 s, loops), `Tuck` (0.4 s), `Ollie` (0.75 s) and `Land` (0.67 s) are posed by the same tool on top of `Ride`, from the keys in `tools/rider_pose_clips.gd`: hips, spine, head, arms and the balls of the feet, with the legs solved by a two-bone IK. The sources have no pushing or tucking clip, and their ollies do not fit: the feet leave the board, and the longer one takes 2.7 s with a vertical motion of its own, against the 0.85 s of a jump on the flat. All clips but `Land` start from the `Ride` pose, and `Push` and `Land` end in it. The right foot pushes, the left one when the rider is turned around; it is on the ground from 0.30 to 0.65 of the clip, as in `SkateboardMotion`. In the tuck the head is 0.58 m lower than in `Ride`.

`Ollie` runs from the pop to the touchdown. `BoardController` pitches the board; the clip gives the feet for a level one and puts their soles on the deck in every key. The back foot goes 0.16 m to the tail and pops it off its ball, the front foot slides 0.15 m up to the front bolts, and the hips come 0.40 m closer to the deck. The back arm goes up, and the front arm stays at the height of the chest with the hand in front of the body. Its markers end the phases: `popped` (0.10 s), `tucked` (0.38 s) and `reach` (0.50 s); from `tucked` to `reach` the clip is stretched over the flight. `Land` starts in the pose in which `Ollie` ends: the hips come down with the speed of the fall and are caught by the knees until `absorbed`, then the rider stands up and the feet move back to their places. Its first pose is held for a physics step before the marker `touchdown`, so that the clip can start at any moment within the step in which the board lands.

`Cruise` and the powerslide clips are keyed by hand in the same way from footage of a hill bomb filmed from uphill ([GX1000: Adrenaline Junkie](https://youtu.be/cgiFHll1tBk?t=43)). One camera shows no depth, so how far the body leans along the hill is an estimate.

| Clip | Length | Shows |
|---|---|---|
| `Cruise` | 3.2 s, loops | Riding at speed: knees bent, back rounded, shoulders turned open to the way ahead, arms hanging; the rider sinks deeper once per loop |
| `SlideFrontside` | 0.42 s | Into a slide with the chest downhill: drops, winds up, and both arms go up while the board turns under the shoulders |
| `SlideFrontsideHold` | 1.2 s, loops | The slide: the arms go through three poses of the footage, one arm raised, one elbow bent, both forearms up |
| `SlideBackside`, `SlideBacksideHold` | 0.42 s and 1.2 s, loops | The same with the back downhill, looking over the shoulder. The footage has no such slide; its arms are those of the other one with the sides exchanged |
| `SlideRecover` | 1.1 s | Out of either slide: a deep crouch while the wheels grip, then up into `Cruise` |

`Sit` (12 s, loops) is the idle on the staircase in the [main menu](main-menu.md#the-stoop), which `BoardController` does not play. The seat is 0.38 m above the step with the feet, and the hands rest on the thighs. The rider breathes every 4 s and looks 43° up the hill, and once per loop for 2 s 15° down the hill. The arms are solved for both ends of a breath, so that the hands stay in their places.

The board's turn and the shift of the hips uphill are not in the slide clips; they come from `BoardController`.

From `CruiseSpeed` on the riding stance is `Cruise` instead of `Ride`, down to 1 m/s below it, with a cross-fade of 0.4 s; on a rail it is `Ride`. At speed the rider gets out of a tuck and out of a landing straight into `Cruise`, without standing up. A slide let go within 0.2 s goes back to `Cruise` without `SlideRecover`. A slide that leaves the ground without a jump is shown until the landing.

`ShowRiderStance` plays the clip of the rider's stance or slide when it changes, with a cross-fade of 0.2 s, or 0.35 s out of a slide, in which the rider may turn around as well. `Push` runs at the pace of `PushDuration`. To stand up at a low speed, `Tuck` plays backward from where it is, and `Ride` follows. A jump plays `Ollie` out of any stance, with a cross-fade of 0.2 s, or 0.1 s out of a push, whose foot has to come back to the board; out of the standing riding pose it needs none. After the landing the rider tucks again if `Forward` is still held, straight out of the bent knees.

## Tuning Guide

Equipment is tuned in the setup resource (see Board Setup). `BoardController` exports:

| Parameter | Default | Effect |
|-----------|---------|--------|
| `RiderMaxLeanDeg` | 35 | Side acceleration full input asks for: g·tan(lean), 0.70 g at 35°. Higher = sharper turns at speed, until the wheels skid |
| `MinSteerSpeed` | 1 | The board turns as if rolling at least this fast; lets it pivot at a standstill |
| `RiderLeanRate` | 10 | How fast the rider's balance lean follows the turn, 1/s (visual only) |
| `HipShiftPerG` | 0.3 | Hip shift toward the inside of a turn per g of side acceleration, m (visual only); 0 keeps the hips over the board |
| `MaxHipShift` | 0.18 | Largest hip shift, m (visual only) |
| `CruiseSpeed` | 5 | Speed from which the rider rides crouched instead of upright, m/s (visual only) |
| `WobbleSpeedThreshold` | 18 | Wobble onset for a board of medium stiffness, m/s; the setup scales it by 0.7–1.3 |
| `WobbleRampSpeed` | 10 | Speed above the onset at which the wobble reaches full strength |
| `WobbleMaxLateralAccel` | 3.5 | Side acceleration amplitude of a full wobble, m/s² |
| `WobbleFrequency` | 8 | Wobble frequency, Hz |
| `WobbleVisualTiltDeg` | 4 | Deck shimmy at full wobble (visual only) |
| `SlideYawAngleDeg` | 75 | Board angle to the direction of travel in a powerslide; 90 brakes hardest |
| `SlideYawSnapSpeed` | 10 | How fast the board swings into a powerslide, 1/s |
| `SlideRecoveryRate` | 6 | How fast the rider straightens a skidding board, 1/s |
| `PushMaxSpeed` | 6 | Speed from which `Forward` tucks on the flat too, m/s; below it the rider pushes there. The last push starts below it and can end above it |
| `PushSpeedGain` | 1.5 | Speed one push adds, m/s |
| `PushDuration` | 1 | Duration of one push, s; the animation keeps pace |
| `TuckMinSlopeDeg` | 5 | Slope along the direction of travel from which `Forward` tucks at any speed, degrees |
| `TuckAcceleration` | 1.5 | Acceleration in the tuck, m/s²; 0 leaves only the lower drag |
| `TuckDragFactor` | 0.7 | Air drag in the tuck, share of the upright drag |
| `TuckSteerFactor` | 0.5 | Steering range in the tuck, share of the upright range; 1 steers as upright |
| `JumpSpeed` | 5 | Vertical impulse in m/s. 5 gives roughly 1.25 m peak height |
| `FallGravityMultiplier` | 2.5 | Gravity on the way down, times 9.8 m/s². Higher = shorter flights everywhere |
| `DownhillPull` | 2.5 | Pull in the air toward a street that falls away, m/s² per m/s at which it does. Higher = shorter and lower flights at crests and down the street; no effect on the flat. 0 leaves gravity alone. At 4 an ollie down the street takes 0.52 to 0.57 s, hardly enough for half a turn |
| `OlliePitchDeg` | 42 | Steepest pitch of the board after the pop of an ollie, degrees (visual only); 0 keeps the board level |
| `DragCoefficient` | 1.0 | Higher = lower terminal velocity. The tuck multiplies the drag by `TuckDragFactor` |
| `RollingResistance` | 0.01 | Higher = more speed bleed on flat/uphill. Surface-type dependent |

## Verification

- `dotnet test tests/BoardPhysics.Tests`: 143 tests. 75 of them test the kinematics, the setup mapping and the motion model, among them the analytic terminal speed, the truck-limited radius at tightness 0, 0.5 and 1, the rider-limited side force at speed, grip never exceeded and skid at the sliding grip, soft wheels holding a full-input turn at speed where hard wheels skid, bushing time constants at 78A, 90A and 100A, powerslide deceleration equal to μ_k·g at 78A and 101A and regrip after release, wobble onset by stiffness, the wobble's part of the side acceleration, agreement between 60 Hz and 240 Hz steps, cornering drag, rolling backward, air spin, a sideways landing, bumps, which add to the velocity and leave the board's heading, pushes, which each add the same speed while the foot is on the ground and are finished after a tap, the choice between push and tuck by slope and speed, and the tuck: its analytic terminal speed, its share of the upright turn, and its end on release and in a powerslide, and the way the rider faces: toward the tail after half a turn in the air and when rolling back down a slope at 1 m/s or faster, unchanged in a powerslide and through a whole push, and toward the nose after a reset. 12 test the leg IK: the ankle on a reachable target with the bone lengths kept, the knee bending toward the pole, the leg straightening toward a target out of reach, the shortest rotation between two directions, the animated pose kept when nothing moves, the bone rotations carrying the animated bones onto the solution, the bend side kept, and the hip drop. 13 test the mirror: the bone on the other side, mirrored points and rotations, a bone that turns as its partner does, a foot that stands in its own place while its partner stands and follows the mirrored path once it has stepped off, without a jump in between, and the feet on the deck halfway through a turn. 29 test the ollie: the height of the flight path against a flight in small steps; the pop, which lifts the leading end at once, also of a board that rolls backward; the pitch, which goes back to level until the legs are folded, stays within the ground's limit and puts the lowest point of the board on the ground at that limit; the clip, which ends at the touchdown of flights of 0.35 to 1.57 s, keeps its own pace until the legs are folded and in the reach, hurries in a short flight, meets ground that comes early with the legs out and slows down over ground that falls away; and the end of the ollie on the ground. 14 test the pull toward a falling street: none over level and rising ground and for a board that goes down as fast itself, otherwise in proportion to the speed at which the street falls away; a roll-off that ends within the same time at any speed; and an ollie down the street that is shorter than one on the flat.
- `tools/rider_ik_check.gd`: the rider's mirror and leg IK in `BoardController.tscn` under fixed deck tilts and leans, in the riding stance, the tuck, three moments of a push, three of an ollie, with the board pitched, and one of its landing, at speed, in both powerslides and out of them, as animated, turned around and halfway (see Rider Mirror and Rider Leg IK); exits with code 1 if a check fails (244 checks). Run with `godot --headless --path . -s res://tools/rider_ik_check.gd`.
- `tools/push_tuck_check.gd`: `Forward` in `BoardController.tscn` on a flat and a 17° plane. It checks the speed and rhythm of the pushes, the clip and the pushing foot against them, the tuck's speed, turn and pose, the way out of the tuck and back through a release, a jump, a powerslide and a crash, that after half a turn in the air the rider looks, tucks and pushes along the direction of travel with the feet in their places, and turns back after another, that holding `Forward` at a wall on the flat does not end in a crash, and that a crash out of the tuck, rolling nose first and backward, opens the legs to less than three quarters of their bend within 1.25 s and keeps the arms and legs moving; exits with code 1 if a check fails (50 checks). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/push_tuck_check.gd`.
- `tools/slide_check.gd`: riding at speed and powerslides in `BoardController.tscn` on a 17° plane and on the flat. It checks the speed at which the rider crouches, that the chest or the back faces down the hill, the look along the travel, the hips uphill of the feet and the feet on the deck, nose first and rolling backward, the way out into the crouch, the tuck or an ollie, slides of 1 to 12 steps in a row, a slide off a ledge, one to a stop and one at a standstill; exits with code 1 if a check fails (35 checks). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/slide_check.gd`. In a slide the look is along the travel by a cosine of 0.99 with the chest downhill and 0.76 with the back downhill, and the hips are 0.23 m and 0.15 m uphill of the balls of the feet. No bone moves more than 0.117 m in a step.
- `tools/ollie_check.gd`: jumps in `BoardController.tscn` on the flat, down a 17° street, out of a push, a tuck and a landing, rolling backward, with half a turn, from a ledge 4 m down onto the street, onto a box 0.6 m high, and onto and off a rail, a crash in the pop and a reset in it. It measures every step, the soles by the vertices of the rider's mesh; exits with code 1 if a check fails (116 checks). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/ollie_check.gd`; `-- --trace` prints the steps. Measured in 11 jumps:

| Check | Result |
|---|---|
| Soles on the deck, from the pop until the rider stands again | −2.3 to 5.5 mm above it, against the riding stance; the foot that pushes is back within 0.13 s |
| Pop | the trailing end of the board within 2 mm of the ground on the flat, 19 to 62 mm above the street, which falls away under it; the leading end up by 41.9° after 0.05 to 0.07 s |
| Lowest point of the board | at most 2.8 mm below the ground |
| Legs folded | after 0.32 to 0.38 s: board level, knees bent by 117° to 120°, hips 0.40 to 0.41 m closer to the deck than riding |
| Touchdown | after 0.55 to 1.03 s, with at most 0.015 s of the clip left and the board within 1.0° of the ground |
| Landing | the hips go down by up to 0.38 m; in the step of the touchdown they fall 0.57 to 1.26 times as fast as in the step before |
| Motion of the bones | at most 0.129 m per step; 0.183 m out of a push, whose foot and arms come back within 0.1 s |

- `tools/crest_check.gd`: the ride over a crest (see [Crests](#crests) and [Flight down the street](#flight-down-the-street)). Boards roll over a crest at 15, 25 and 38 m/s, flush and with edges of 2, 5 and 14 cm, at 8 places within a step each, and must stay on the ground. Ollies before the crest and down the street must take no more than 1.25 times the time and the length of one on the flat, stay below 3.5 m and leave time for half a turn, and on the flat and off a ramp the pull must change nothing. A ramp beside the board, which only the rider's capsule touches, must not throw it up, and neither must the lip of a driveway, a face of 53° and 15 cm height, at 4 to 25 m/s. Then the board rides `level.tscn` in a tuck for 40 s, without cars, pedestrians and obstacles: it must stay on the ground over all crests (10, at up to 34.7 m/s), and the road must not rise from chunk to chunk at the start, after the ride and after a reset. Exits with code 1 if a check fails (42 checks; 28 of the first 37 fail without the pull and the changes to the level and the ground search, and the 5 of the lip fail with the capsule of 0.5 m). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/crest_check.gd`.
- `dotnet test tests/CrashReplay.Tests`: 105 tests of the engine-free parts of the crash replay and the ragdoll. The ring buffer keeps the newest frames up to its limit, clamps reads to the recorded ticks and restarts at tick 0 when cleared; the playhead moves with real time, holds the last frame, loops and pauses; the rest detector waits for the still time and the minimum time, accepts sleep and stops at the maximum time; poses interpolate along the shorter arc and jump across a teleport. The pan-zoom view starts from the view it is given and never moves; it pans over to the subject in its time, easing in and out (0.15625 and 0.84375 of the turn at a quarter and three quarters of it), the shorter way round and without turning back when the subject crosses behind; after the pan its aim and zoom ease at their rates independently of the step size; the zoom fills the framing at the subject's distance, within its limits, and eases in zoom; a new pan starts from the view it has; a subject straight above keeps the yaw. The fade reaches black and clears in its time at a constant rate, from part way in the time left at that rate, cuts at zero seconds, stops at its ends and ignores negative time. For the ragdoll: the segments list each parent first, share the whole mass, mirror left and right and make hinges of the elbows and knees; joint frames are square and right-handed; the joint angles split swing and twist as Jolt does; the hinge roll puts a bend on Z in the flexion direction; limits are negated and swapped for Jolt and widened only where needed; the launch velocity keeps more momentum higher up; the hull points are corners of the point set. For the flail: its targets stay within the joint limits and are far opener than the tuck, left and right do the same in turn, the rates turn a joint to its target from any pose and are limited, and its strength sets in after the impact by the crash speed and fades once the body has slowed down or its time is over.
- `tools/crash_replay_check.gd`: `BoardController.tscn` rolls down a 14° slope into a wall at 9.9 m/s, with a car driven past, a pedestrian beside the run and a recycling bin thrown at the crash, three times; the second time it jumps 3 m before the wall and crashes in the air. It checks the recording, the ragdoll, the fade, the replay, the tracking camera and the controls, and the reset, the third time during the fade; exits with code 1 if a check fails (162 checks; 167 with a display). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/crash_replay_check.gd`; with a display, the frame at the switch to the replay is checked for black, `-- --shots=<directory>` saves screenshots and `-- --trace` prints the ragdoll's joints in every step of the fall. Measured in the first two runs; the third ends during the fade:

| Check | Result |
|---|---|
| Recording | 241 frames of riding before the crash (4 s at 60 Hz); 451 and 418 frames in all: 241 + 209 and 176 of the fall + 1 |
| Ragdoll at the crash | 14 bodies with convex hulls; joints closed to 2·10⁻⁶ m and within their limits |
| Joints through the impact, on the ground | largest gap 0.059 m (right ankle); largest excess 19.9° past a limit (right knee, sideways) |
| Joints through the impact, in mid-ollie | largest gap 0.056 m (left elbow); largest excess 23.0° (right hip, sideways) |
| Joints at rest | largest gap below 0.1 mm; largest excess 0.02° (right elbow) |
| Rest | detected 3.48 and 2.93 s after the crash (minimum 1.5 s), not by the 10 s time limit |
| Skin | the Head bone at most 0.005 m farther from its body's origin than the largest joint gap in the same step, as the bones keep their lengths; in the crash in mid-ollie 0.008 m from 0.2 s after it on |
| Replay against the recording | board, deck, rider, car, pedestrian and bin positions equal (difference below 10⁻⁶ m), with the board pitched by up to 41.9° in the second run; Head bone within 2·10⁻⁶ m; pedestrian bone rotation equal |
| Fade | the tree pauses and the view fades to black in 30 frames (0.5 s), darker in every frame; black when the replay starts (opacity 1; rendered, 99.0 % of the view dark, against 0.6 % before the fade); back in over 36 frames (0.6 s); in the third run R at opacity 0.33 ends the fade and resets |
| Tracking camera | stands 2.5000 m aside of the view position at the crash, level and across the board's travel (cosine 0.0000), and does not move in any of the 301 frames it tracks; the rider's hips or head come within 2.41 m of it, and within 0.55 m of the view position at the crash; the first view looks at the rider at rest (0.07° off) with the chase camera's field of view; the pan over takes 72 frames (1.2 s) and turns 120° to 128°; after it the hips stay within 0.138 view heights of the centre; the zoom is 17.0° at 16.8 m and 68.9° at 2.8 m, and the rider fills 0.31 to 0.42 of the view height (set 0.35) where the zoom is within its limits; at rest it settles on the hips (0.0000 view heights; 56.1° at 4.83 m, as the framing gives); when the replay starts over it pans over again from where it looks (0.06° from the last view) and ends on the rider (0.009 view heights); it keeps tracking through a pause; the first move hands it to the player, the view zooms back out from 17.0° to 69.3° in 1.5 s (chase camera 69.6°), and the camera stays put when the replay starts over |
| Controls | P pauses and resumes; W and E move the camera by speed × time; the right mouse button turns it by 0.003 rad per pixel; the replay loops |
| Reset (R) | tree unpaused; board at the respawn point; ragdoll removed; rider on the board with its animation and leg IK; board camera current; view clear; car and pedestrian settings restored; recording restarted |

The check fails when the joints give more than 0.10 m or 45° through the impact, or more than 0.01 m or 5° at rest; in the crash in mid-ollie, whose arm in front hits the wall first, they may be more than 45° past a limit for 0.2 s. Raising Jolt's position and velocity iterations did not reduce the impact figures consistently, so the project keeps Jolt's defaults. In 38 crashes in mid-ollie with the capsule of 0.5 m, 10 position iterations instead of 2 lowered the mean of the largest gap from 0.09 to 0.04 m and that of the largest excess from 43° to 28°, for 0.02 ms more per physics step, but the worst case only from 114° to 109°.

In `level.tscn`, with a wall placed in the board's path at 11.8 m/s, the camera moved the full 2.5 m aside; the rider came within 2.56 m of it (0.20 m of the view position at the crash), the zoom ranged from 12.2° to 69.6°, and the hips stayed within 0.194 view heights of the centre after the pan.
- `tools/loose_board_check.gd`: cars run into the board without its rider (see [Ragdoll](#ragdoll)), on a street that is as thin as in `level.tscn` and level before and behind a slope of 17°. Each vehicle of the traffic drives up and down it at 5, 10 and 18 m/s, into boards that lie along, askew and across its way, on the slope and at both of its ends. Then a rider crashes head-on into each vehicle, is reset and crashes again, and a windshield hits a board in the air. Exits with code 1 if a check fails (41 checks). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/loose_board_check.gd` after building the C# project. Results:

| Check | Result |
|---|---|
| 270 boards that lie on the road | their origins stay 0.10 m or more above the road, the height at which a board lies, and all of them end up on the road behind the car; 267 are knocked 1.8 to 8.9 m away, and up to 21.1 m over the crest, where they take off; the other 3 lie across the way of `NpcCar` at 18 m/s, which drives over them without moving them |
| 5 head-on crashes at 10 m/s | the same; after the reset all 5 riders crash into the same car again |
| 5 boards in the air, 2 m above the road, hit by a windshield at 12 m/s | they lie on the car a second later |

Without `GiveWayToCars` 35 of the 41 checks fail, with boards up to 74 m below the road.

- `tools/camera_check.gd`: the chase camera in `BoardController.tscn` at speed, on a 17° plane. It checks that the view holds still in the tuck at 30 m/s, where the wobble is at its strongest, and turns smoothly when the wheels skid in it, that it shakes in a skid outside the tuck and leans into turns, the strength of the blur by speed, the points between which the view stays sharp, and that the blur ends after a crash and is off in the replay and after a reset; exits with code 1 if a check fails (16 checks). Run with `godot --headless --path . --fixed-fps 60 -s res://tools/camera_check.gd`. Measured values: [speed-feel.md](speed-feel.md#shake-and-blur).
- `tools/pause_check.gd`: the pause, the free camera and the debug HUD, with key, mouse and joypad events as the devices send them. In `level.tscn` it checks that no node but the free camera moves in a pause, and no bone. On a 17° plane it rides into a turn with and without a pause and compares the two step by step: in 300 steps over 50 m the board, the rider's bones and the view are 0.0000 mm apart. It also checks every action of the free camera, a joypad that is only added to the input map, the blur, pauses in the ride, the fall, the fade and the replay, and leaving the scene in a pause; exits with code 1 if a check fails (62 checks). Each of 20 faults put into the scripts one at a time, such as a replay that goes on recording or a view that does not return, makes it fail. Run with `godot --headless --path . --fixed-fps 60 -s res://tools/pause_check.gd`.
- `tools/obstacle_check.gd`: obstacles in `level.tscn` and hits on the bins, a traffic cone, a construction drum, a streetlight and a tree. See [obstacles.md](obstacles.md#verification).
- `tools/speed_feel/board_sim.gd`: the full controller on a synthetic 17° slope with scripted input (straight, step, step_slow, tap, slalom, slide, tuck); writes a CSV per physics step, which `step_metrics.py` summarises. `render_frames.gd` and `optical_flow.py` measure the visible motion of camera setups. See [speed-feel.md](speed-feel.md).
