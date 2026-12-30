# Future Features

## Powerslide / Speed Scrub

**Status: Implemented.** Remaining: wheel dust particles, slide sound, and the design question below.

Holding `SpeedRotate` (Shift) with a steer direction swings the board across the direction of travel to `SlideYawAngleDeg` (90° in `level.tscn`) and the wheels slide. The braking is the sliding friction of the wheels, `μ_k · g · cos(slope) · sin(slide angle)`, so soft wheels brake harder: on the 17° street at 90° the net deceleration before air drag is 1.68 m/s² with the street setup's 99A wheels and 4.78 m/s² with 80A wheels. Releasing the input lets the rider straighten the board until the wheels grip again. See [board-controller-design.md](board-controller-design.md#powerslide).

Open design questions:
- Binary (hold) or analog (steer amount sets the slide angle and so the braking)? Currently binary; the slide angle is fixed per scene.
- [game-design.md](game-design.md) proposes a maximum speed above which a powerslide is not possible. Not implemented; the physics allows it at any speed.

## Grind System

**Status: Implemented.** Every chunk has a rail and a red kerb, each time in other places ([street-layout.md](street-layout.md#grindables)). Remaining: more kinds of grindables, grind sound, and score integration.

The player can grind on rails, ledges, and certain edges by riding onto them along their length. Grinding locks the player to the grind path and accelerates slightly downhill while a balance mini-game runs.

Implemented in `BoardController` (`TryEnterGrind` / `EnterGrind` / `UpdateGrind` / `ExitGrind` / `BailGrind`):
- Grindable geometry is tagged with the `Grindable` group. The rail line is a `Path3D`, resolved from the grindable node via a `grind_path` NodePath metadata, by the grindable being a `Path3D` itself, or as a descendant `Path3D`.
- Entry: after `MoveAndSlide`, the slide collisions and what both trucks stand on are scanned for a grindable. The board latches on if it has at least `GrindMinEntrySpeed` and is travelling within `GrindMaxAlignmentAngleDeg` of the rail tangent (so you must approach along the rail, not across it). Grind entry takes priority over crash detection.
- Grind state: the board is pinned to the curve (`Curve3D.GetClosestOffset` / `SampleBaked`) at `GrindHeightOffset` above the rail, the motion model's speed is driven along the tangent (gravity downhill minus `GrindFriction`, floored at `GrindMinSpeed`), and its direction of travel is set from the tangent (`SetRolling`) so exit momentum is correct.
- Balance: `_grindBalance` tilts with an instability term (`GrindBalanceInstabilityDeg`) plus random noise (`GrindBalanceNoiseDeg`); the player counters with lean (`GrindBalanceControl`). Exceeding `GrindBalanceLimitDeg` bails into a crash.
- Exit: jump off (`ExitGrind(true)` adds `JumpSpeed`), reach either end of the rail, or lose balance (`BailGrind` → `EnterCrash`). A `GrindReentryCooldown` prevents instantly re-latching.

To author a grindable surface:
1. Add a body with collision (e.g. `StaticBody3D`) for the rail geometry and put it in the `Grindable` group.
2. Add a `Path3D` describing the rail line (as a child of the grindable, or referenced via a `grind_path` metadata NodePath).
3. To have a grindable of a chunk change its place, add it to `Grindables` of the `StreetLayout` ([street-layout.md](street-layout.md#changing-the-layouts)).

Surfaces to grind:
- Stair rails (straight, downhill)
- Curb edges (low, short)
- Planter ledges (medium height, longer)
- Parked car bumpers (short, angled)

## Wallride

**Priority: Medium** — Natural extension of the board's terrain-following.

The player can transition onto steep wall surfaces by approaching at an angle with sufficient speed. The board rides along the wall briefly before gravity pulls it back down.

Implementation approach:
- The existing surface normal system already handles arbitrary slope angles
- Wallride entry: detect when the surface normal is nearly horizontal (wall) and the player has lateral velocity toward it
- During wallride: speed decays faster (fighting gravity laterally), surface normal drives orientation
- Exit: speed drops below threshold, player jumps off, or wall ends
- The `ComputeSlopeAngle()` function already handles vertical-ish surfaces correctly (returns ~90 degrees), so gravity will naturally slow the rider

The main challenge is entry detection — the transition from ground to wall needs to feel smooth, not like hitting a wall. May need a brief slerp of the movement direction onto the wall plane.

## Crash / Collision Response

**Status: Implemented (crash bail, rider ragdoll, crash replay).** Remaining: tuning, bump response at fixed obstacles, score display.

Differentiate between minor bumps and crashes based on impact force.

The crash bail is implemented in `BoardController` (`CheckForCrash` / `EnterCrash` / `UpdateCrash`): hard horizontal impacts above `CrashImpactThreshold` disable board and camera control. The rider falls as a ragdoll that flails in a fast fall (`RiderRagdoll`), and `CrashReplay` replays the last seconds of riding and the fall in a loop, with a camera at the crash site that pans and zooms to keep the rider framed until the player takes it, until the player resets (see [board-controller-design.md](board-controller-design.md#crash-ragdoll-and-replay)). A hit on a movable obstacle below the threshold costs speed and turns the direction of travel ([obstacles.md](obstacles.md#contact-with-the-board)). Still open: such a "bump" response at walls and other fixed obstacles, where the motion model keeps its speed, and a score display.

Possible extensions of the replay:
- Keep the recording across a `ChunkCycler` world origin shift (offset the frames before it)
- Record actors added to `MovableObstacles` after the start
- A key that hands the replay camera back to tracking the rider; a choice of camera places (a side view, the chase view)

Implementation approach:
- Override `_PhysicsProcess` to check collision info from `MoveAndSlide()` via `GetSlideCollisionCount()` / `GetSlideCollision()`
- Compute impact force: `collision.GetTravel().Length() * Speed` or use the normal component of relative velocity
- Below threshold: nudge the player (brief speed reduction, slight yaw perturbation)
- Above threshold: trigger crash state
- Crash state: disable input, ragdoll and replay (implemented), display score, respawn on reset
- The `IRespawnablePlayer` interface and `PlayerRespawned` event already support the respawn flow

Tuning: the crash threshold needs to feel fair. Players should be able to brush past obstacles at glancing angles without crashing, but head-on hits at speed should always crash.

## Tuck / Draft

**Status: Tuck implemented.** Remaining: drafting, a lower camera angle in the tuck, and the stability that [game-design.md](game-design.md#controls) proposes for it.

Holding `Forward` (W) downhill, or from 6 m/s on, crouches the rider: 1.5 m/s² of extra acceleration, 30 % less air drag and half the steering range. On the 17° street the terminal speed rises from 26.5 to 39.1 m/s. This is the counterpoint to the powerslide: the powerslide slows the player down, the tuck speeds them up. On flat ground below 6 m/s the same input pushes. Details and measured values: [board-controller-design.md](board-controller-design.md#push-and-tuck).

Effects on the level, measured in rides of 60 s down `level.tscn` without steering, traffic and pedestrians, with `Forward` held and without it:
- Highest speed 36.5 m/s, against 24.4 m/s. The field of view of `CameraController` has its full width at 28 m/s (`SpeedCueFull`), the blur of its edges its full strength at 35 m/s (`BlurFullSpeed`)
- The board stays on the ground over the crests in both (see [Crests](board-controller-design.md#crests))

## Obstacle Spawning / Traffic System

**Priority: High** — Required for the game to have meaningful gameplay.

Spawn cars, pedestrians, and props within hill chunks as the player progresses.

**Status: Partially implemented.** Cars ([TrafficSystem.md](TrafficSystem.md)), pedestrians ([pedestrians.md](pedestrians.md)), movable and static props (recycling and trash bins, traffic cones, construction drums, streetlights, trees), which are placed at spawn points when a chunk is recycled, within budgets per scene ([obstacles.md](obstacles.md)), and parked cars, whose side and kind of parking change with every chunk ([street-layout.md](street-layout.md)). Remaining: more static props, such as street signs, and the difficulty curve.

Implementation approach:
- Each `HillChunk` defines spawn points / lanes for different obstacle types
- `ChunkCycler` populates obstacles when recycling a chunk to the front
- Obstacle density increases with distance (difficulty curve)
- Cars follow lane paths at set speeds using `PathFollow3D`
- Static props are placed at authored positions within chunks: a new one needs a scene and a budget, the class, the spawn points and the pool exist ([obstacles.md](obstacles.md#static))

## Score / UI

**Priority: High** — Core feedback loop.

- Distance-based score displayed in HUD (existing `DebugHud` can be extended)
- High score persistence (save to file)
- Speed display (speedometer or just a number)
- Score multiplier for sustained high speed (ties into risk/reward of wobble)

## Audio

**Priority: High** — The project has no audio at all (no `AudioStreamPlayer` nodes, no audio files), and wind and wheel noise are the usual audio cues of speed. See [speed-feel.md](speed-feel.md).

- Wind/rush sound rising with speed
- Wheel roll sound (pitch and volume scale with speed; harder wheels louder)
- Grind sound (metal scrape)
- Powerslide sound (wheel screech)
- Impact sounds (bump vs crash)
- Wobble sound (rhythmic rattle at wobble frequency)

## Road Surface Detail

**Priority: High** — The largest measured factor in the speed feel. The street meshes have no texture, so the road nearest the camera shows hardly any motion: before the lane markings, 7.6 % of the bottom third of the frame had visible edges. A test noise texture raised the image motion there 3.2-fold. See [speed-feel.md](speed-feel.md).

- Asphalt texture with world-space or tiled UVs that keep their scale across chunks
- Lane markings: implemented are a double line between the lanes, the stalls of the parked cars ([street-layout.md](street-layout.md#markings)) and the stripes of two crosswalks per junction ([pedestrians.md](pedestrians.md#crosswalks)). Remaining: stop lines, arrows
- Cracks, patches, manhole covers, drain grates
- Once textured, set `CameraController.SlopeLookFollow` to 1 (measured +19 % visible motion over the old camera)

## Camera Improvements

**Status: Implemented** in `CameraController` (chase camera). Remaining: tuning after the road has surface detail.

- FOV increase with speed (68° → 84° between 5 and 28 m/s), camera moved closer to keep the rider's size, and lowered from 1.7 m to 1.3 m
- Roll into turns by side acceleration
- Blurred and darkened edges of the view from 15 m/s on, in place of a shake from speed ([speed-feel.md](speed-feel.md#shake-and-blur))
- Shake from skids outside the tuck, landings (by impact speed) and crashes
- In the air the camera holds the last slope pitch
- The view pitches with the slope by `SlopeLookFollow` (default 0.5)

Measured effect on visible motion: [speed-feel.md](speed-feel.md).
