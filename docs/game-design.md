# HillbombGD Game Design

## Concept

An arcade-style skateboarding game where the player bombs down an endless San Francisco hill, dodging obstacles and racking up distance-based score. Inspired by Top Skater's accessible feel but set in a city street environment with downhill momentum as the core tension.

## Main Menu

The game starts on a street of its own, another one every time, on which the traffic and the pedestrians go about their way. The skateboarder sits on the stoop of a house with the skateboard beside them. The entries are Start, Options and Exit, and a click on the skateboard wheel in the corner makes it spin. Details: [main-menu.md](main-menu.md).

## Core Loop

1. Player accelerates downhill automatically via gravity; pushing on flat ground and tucking downhill add speed
2. Steer left/right to dodge obstacles, jump to clear low obstacles or gaps
3. Score increases with distance traveled
4. Significant collisions crash the player and reset the score
5. Speed wobble at high velocity creates risk/reward — faster = more points per second but harder to control

## Controls

| Input | Action |
|-------|--------|
| W | On flat ground push, up to 6 m/s (22 km/h); downhill, or from that speed on, tuck while held: faster, but turns less |
| A / D | Lean left / right (steering) |
| Shift + A / D | Powerslide on the ground; spin in the air. After half a turn the board rolls backward, and the rider turns toward the direction of travel |
| Space | Ollie: pops the tail and jumps, with the feet on the board; also off a rail |
| R | Reset / respawn; after a crash, ends the fall or the replay |
| Esc | Pause the game. The camera can then be moved freely; the next Esc resumes the game, and the view returns to where it was |
| ~ (the key left of 1) | Show / hide the debug HUD, which is hidden at the start |

Free camera, in the pause and during the crash replay (where it tracks the rider from the crash site until the first look or move):

| Input | Action |
|-------|--------|
| Right mouse button (hold) + mouse, or the arrow keys | Look around |
| W / A / S / D | Move forward / left / back / right |
| Q / E | Move down / up |
| Shift (hold) | Move 4× faster |
| Mouse wheel | Change the move speed |
| P or Esc, in the replay | Pause / resume the replay |
| R, in the replay | End the replay and respawn |

Input design note: all game input goes through the actions of the input map in `project.godot`, so that controllers can be supported later with entries there instead of code. The exception is looking around with the mouse, since the input map has no mouse motion; the actions behind the arrow keys (`FreeCamLookLeft`, `FreeCamLookRight`, `FreeCamLookUp`, `FreeCamLookDown`) do the same.

Powerslide design note: it was meant to be possible only up to a maximum speed, so that above it the player has to find another way to slow down. The implemented powerslide works at any speed; its braking comes from the wheels' sliding grip.

Tuck design note: it was meant to push the center of gravity forward, reduce drag and increase stability at the expense of turning speed. The implemented tuck reduces drag, adds acceleration and turns less; it does not change the speed wobble.

## Scoring

Score increases proportional to distance traveled down the hill. Resets to zero on crash. No combo system or trick scoring in the base design — the game is about survival and speed management, not trick chains.

## Crash System

A crash occurs when a collision's impact force exceeds a threshold. Light bumps (glancing off a trash can, clipping a curb) should jostle the player but not end the run. Head-on collisions with cars, walls, or pedestrians at speed should crash.

The crash bail is implemented in `BoardController`: after `MoveAndSlide()`, each slide collision's closing speed (relative velocity into the surface) is scaled by mass to an impact force. Near-vertical contacts (floors, landings) are ignored so only roughly head-on impacts crash. Obstacles that can be knocked away, such as the recycling bin, take part of the board's momentum instead of stopping it, and the impact counts only the mass that gives way: a hit on a 30 kg bin is a crash from 21 m/s, one on a wall from 6 m/s (see [obstacles.md](obstacles.md#contact-with-the-board)). Above `CrashImpactThreshold` the rider enters a bail: input is ignored, the rider leaves the board with the momentum of the ride as a ragdoll, which opens out of the pose of the crash and flails until it has slowed down, and the board slides on alone. Without a `CrashReplay` node the rider respawns after `CrashBailDuration`.

### Crash Replay

`CrashReplay` keeps the last 4 s of riding. After a crash it goes on recording until the ragdoll comes to rest (at most 10 s), then pauses the game, fades the view to black and back, and plays the recording in a loop: the ride into the obstacle, the impact and the fall, with the cars and pedestrians around. A camera at the crash site pans over to the rider and then pans and zooms to keep the rider framed, until the player looks around or moves it; from then on it is a free camera. The player presses R to respawn; R also ends a fall early. Details: [board-controller-design.md](board-controller-design.md#crash-ragdoll-and-replay).

Design considerations:
- Impact force = relative velocity dot collision normal, scaled by mass
- Need a tunable threshold that feels fair — the player should always understand why they crashed; the replay shows the seconds before the crash
- Score display on crash (high score tracking) (not yet added)

## Speed Management

The player has limited tools to control speed:
- **Pushing** (W on flat ground): each push takes 1 s and adds 1.5 m/s, up to 6 m/s; from there on the rider tucks
- **Tuck** (W downhill, or from 6 m/s on): 1.5 m/s² of extra acceleration and 30 % less air drag, for half the steering range: 1.5 s of full input at 22.7 m/s turns the board 29 % less with the street setup and 53 % less with the other two presets
- **Steering**: carving scrubs speed through tyre slip (cornering drag), and turning across the fall line reduces the slope's pull. At speed, turns are limited by the rider's lean (0.70 g at full input) and the wheels' grip: 1.5 s of full input at 22 m/s turns the board by 17–26° depending on the setup
- **Powerslide**: deliberate speed scrub by turning the board across the direction of travel; the wheels' sliding grip brakes. On the 17° street the net deceleration before air drag is 1.68 m/s² with hard 99A wheels and 4.78 m/s² with soft 80A wheels
- **Air drag**: natural terminal velocity cap (26.5 m/s, 95 km/h, on the 17° street; 39.1 m/s, 141 km/h, in the tuck), but still fast enough to be dangerous
- **Speed wobble**: passive difficulty increase that pressures the player to manage speed; it starts between 51 and 78 km/h on the three preset boards

The game should never feel like the player needs to slow down to have fun. Speed wobble and obstacle density are the governors — the player chooses how much risk to accept.

## Board Setup

The board's equipment changes how it handles, as on a real skateboard (`SkateboardSetupResource`, presets in `assets/models/Character/BoardSetups/`):

| Parameter | Effect |
|-----------|--------|
| Truck tightness | Maximum turning angle: the tightest turn at low speed, and with the bushings the speed at which wobble starts |
| Bushing hardness | Turning rate: soft bushings tilt into a turn quickly and return lazily, hard ones the reverse |
| Wheel hardness | Grip: soft wheels hold harder turns and brake harder in a powerslide; hard wheels break loose sooner |

| Preset | Character |
|--------|-----------|
| Street | Medium trucks, 90A bushings, 99A wheels: skids on a hard turn at speed |
| Downhill | Tight trucks, 96A bushings, 80A wheels: grips, wobbles last (78 km/h) |
| Cruiser | Loose trucks, 81A bushings, 83A wheels: quickest turn-in, wobbles first (51 km/h) |

Details and measured values: [board-controller-design.md](board-controller-design.md).

## Speed Feel

The game should convey the out-of-control speed of a steep hill. Measurements of what the player sees and how the board responds are in [speed-feel.md](speed-feel.md). The largest measured factor is the road surface: without texture, the road nearest the camera shows hardly any motion.

## Obstacle Types

### Mobile / NPC (Partially Implemented)
- **Cars** (implemented): moving along the street and the cross streets. Largest collision threat. See [TrafficSystem.md](TrafficSystem.md)
- **Pedestrians** (implemented): walk on the sidewalk, cross at the crosswalks while the lights hold back the cars, and dash out of the way of the skateboarder. Smaller hitbox but still crash-worthy at speed. See [pedestrians.md](pedestrians.md)
- **Other skaters / cyclists**: moving in the same direction, slower. Minor collisions = bump, head-on = crash

### Movable Props (Implemented)
- **Recycling bins** and **trash bins** (implemented): 30 kg, knocked over and pushed down the hill. A hit costs speed and is a crash only from 21 m/s. Placed at spawn points from a pool, see [obstacles.md](obstacles.md)
- **Traffic cones** (implemented): 5 kg, mostly visual. Knocked aside on contact, which costs 1–7 % of the speed and is never a crash
- **Construction drums** (implemented): 15 kg, an orange-and-white barrel on a rubber ring that rolls when it has fallen over. A hit costs 6–18 % of the speed and is a crash only from 36 m/s, in a long tuck

### Static Props (Partially Implemented)
- **Streetlights** (implemented): fixed. Crash on a direct hit from 6 m/s; the board slides past after a glancing one. Placed at spawn points on the kerb from a pool, see [obstacles.md](obstacles.md#static-obstacles)
- **Trees** (implemented): fixed, with the trunk as the obstacle. Hits as with the streetlights, at whose spawn points they stand too, but not at the corners before an intersection, where they would hide the cross traffic
- **Traffic signals** (implemented): fixed, one on each corner of an intersection. Hits as with the streetlights, see [TrafficSystem.md](TrafficSystem.md#signals)
- **Street signs**: fixed. Crash on direct hit
- **Fire hydrants / bollards**: fixed, solid. Crash on direct hit
- **Parked cars** (implemented): fixed, large, along the kerb or at a right angle to it, on either side of the street. Crash on a direct hit from 6 m/s. Which side they are parked on, and where the lanes run past them, changes with every chunk, see [street-layout.md](street-layout.md). Open: a grind (if hitting edge at angle)

### Terrain Features (Partially Implemented)
- **Crests** (implemented): behind every intersection the street drops off again. The board stays on it at any speed it can reach, and an ollie there goes about as far as one on the flat. Details: [board-controller-design.md](board-controller-design.md#crests)
- **Ramps / funboxes**: launch the player into the air. Currently in scene assets
- **Curbs**: small step that can be ollied or ridden off
- **Half pipes**: transition surfaces for wallrides (planned)
- **Rails / red kerbs** (implemented): grindable surfaces along the kerbs, in other places with every chunk, see [street-layout.md](street-layout.md#grindables). Planned: ledges, stair rails

## World Structure

The hill uses a chunk-cycling system (`ChunkCycler.cs`) that recycles terrain segments behind the player and repositions them ahead. This creates an endless descent without loading screens or level boundaries. Chunks are authored as individual scenes (`HillChunk.tscn`) with entry/exit triggers that drive the cycling.

Future considerations:
- Multiple chunk variants for visual variety
- Increasing obstacle density / speed with distance (difficulty curve)
- Distinct neighborhoods / visual themes as the player descends
- Periodic flat sections or uphill bumps as natural breathers
