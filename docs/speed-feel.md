# Speed Feel

## Question

A design goal of HillbombGD is the out-of-control feeling of riding a street skateboard down a steep hill. Play felt slow. This document records whether the cause is a lack of camera effects ("juice"), what else contributes, and the measurements behind each answer. The tools are in `tools/speed_feel/`; commands to reproduce every number are at the end.

## Findings

1. **The simulated speed is not low.** On the 17° (31 %) street the board reaches 20.9 m/s (75 km/h) 10 s after starting from rest; terminal speed is 26.5 m/s (95 km/h). Below the speed wobble onset the controller follows the analytic acceleration within 0.007 m/s².
2. **The road shows almost no motion.** The road surface had no texture or markings when this was measured; since then it has a line between the lanes and marked stalls ([street-layout.md](street-layout.md#markings)), whose effect has not been measured. In the bottom third of the frame, where the road is closest to the camera, 7.6 % of the area has visible edges and the image moves 1.75 px per frame at 19.5–19.7 m/s. A test noise texture on the road raises this to 5.55 px per frame (×3.2) with the old camera.
3. **Camera effects alone do not fix it on the current road.** The new chase camera (speed-dependent field of view, lower camera at speed, slope-following view, turn roll, shake) changes total visible motion by −5 % as shipped compared with the old camera (−8 % with shake disabled), because looking down the slope puts more of the blank road in view. With the test road texture the shipped camera raises total visible motion by 9 %, and the view fully following the slope by 19 % (shake disabled). Since then a blur has replaced the shake from speed ([Shake and blur](#shake-and-blur)).
4. **The old steering responded slowly, then far too strongly.** With the overrides in `level.tscn` the old controller took 1.08 s to reach 63 % of its turn rate, then turned at up to 218°/s with 8.4 g of side acceleration, enough to throw the board off the ground for 55 physics steps. The new model responds in 0.07–0.20 s and turns at 0.5–0.9 g, as limited by rider lean and wheel grip.
5. **The project has no audio.** There are no `AudioStreamPlayer` nodes and no audio files. Wind and wheel noise, the usual audio cues of speed, are absent. Not measured.

The slow feel is therefore not mainly a lack of camera effects. The largest measured factor is the untextured road.

## Method

### Handling

`board_sim.gd` builds a flat 17° plane without props, spawns `BoardController.tscn` with the overrides of `level.tscn` (`RollingResistance = 0`, `SlideYawAngleDeg = 90`) and plays a scripted input at 60 physics steps per second, writing one CSV row per step. `step_metrics.py` computes, for one input: the peak yaw rate of the direction of travel, the time until the yaw rate first reaches 63 % of that peak, the heading change and the peak side acceleration within 3 s of the input start, and the number of airborne and skidding steps.

The old-controller values were measured on commit `f569010` (the controller before the new model, with the old `level.tscn` overrides `FrontPivotAngleDeg = 5`, `RearPivotAngleDeg = 20`, `MaxLeanAngleDeg = 15`, `LeanSpringRate = 1`, `MaxSteerSpeed = 10`) with an earlier version of `board_sim.gd` that read that controller's fields, and evaluated with the same metric definitions.

### Visible motion

Perceived speed was not measured with players. As a proxy, `render_frames.gd` renders `level.tscn` at 1280×720 with a fixed chunk seed and no input, and `optical_flow.py` measures the dense optical flow (Farneback, OpenCV) between eight consecutive frames from t = 12.0 s, when the board moves at 19.5–19.7 m/s. Flow is the image motion in pixels per frame; on a flat colour it is zero because nothing visible moves. The debug HUD and a centre column (rider and board) are masked out. Values are reported for the whole frame, the bottom third and the outer quarters, with the share of the bottom third that has visible edges (Sobel gradient above 20).

All runs disable traffic and pedestrians (`NO_NPCS`, they spawn differently every run) and the HUD (`HIDE_HUD`), and all but the rows marked "with shake" disable camera shake (`NO_SHAKE`). The board's position at the last measured frame is identical in all runs, so only the camera and the road texture differ. The old camera is emulated (`OLD_CAMERA`: fixed world offset, 30 % lerp per step, 75° field of view). Before the board was rescaled, the emulation was checked against the real old code, measured with HUD and traffic: 3.08 / 1.75 / 4.91 px per frame and 7.8 % edges, against 3.02 / 1.75 / 4.80 and 7.6 % for the emulation. `ROAD_TEXTURE` is a test-only world-space noise texture on the street meshes; it stands in for asphalt detail and is not part of the game.

## Results

### Straight run (street setup)

| Time from rest | 5 s | 10 s | 19.9 s | Terminal |
|---|---|---|---|---|
| Speed | 12.9 m/s (46 km/h) | 20.9 m/s (75 km/h) | 25.6 m/s (92 km/h) | 26.5 m/s (95 km/h) |

### Steering response

Full right input for 1.5 s, starting at 12 s (about 22 m/s). Negative heading change is a right turn.

| | Old controller | New, street | New, downhill | New, cruiser |
|---|---|---|---|---|
| Speed at input | 21.75 m/s | 22.72 m/s | 22.75 m/s | 22.58 m/s |
| Peak yaw rate | 217.9°/s | 12.7°/s | 18.1°/s | 20.4°/s |
| Time to 63 % of peak yaw rate | 1.083 s | 0.067 s | 0.200 s | 0.117 s |
| Heading change within 3 s | −136.6° | −16.9° | −23.8° | −26.0° |
| Peak side acceleration | 82.5 m/s² (8.42 g) | 5.30 m/s² (0.54 g) | 7.44 m/s² (0.76 g) | 8.44 m/s² (0.86 g) |
| Airborne steps | 55 | 0 | 0 | 0 |
| Skidding steps | not modelled | 90 | 0 | 57 |
| Speed 3 s after input start | 18.03 m/s | 24.09 m/s | 23.12 m/s | 23.40 m/s |

Other inputs, old controller against new street setup:

| Input | Old | New, street |
|---|---|---|
| Full right for 0.15 s at 12 s: heading change within 3 s | −29.7° | −2.4° |
| Full right for 1.5 s at 3 s (7.7 / 8.1 m/s): heading change, peak yaw rate | −133.6°, 215.6°/s | −35.8°, 35.4°/s |

The street setup's 99A wheels skid when full input is held for longer than about 0.2 s above 2.6 m/s on the 17° street: above that speed full input asks for the rider's full lean, 0.70 g, while the wheels' static grip is 0.589 · cos 17° = 0.56 g, and the 0.125 s bushing time constant reaches 0.56 g after 0.20 s. The downhill setup's 80A wheels hold the same turn. Keyboard steering is always full input (the input map has no analog bindings), so with the street setup every held turn at speed becomes a skid.

### Visible motion

Mean optical flow in px per frame, whole frame / bottom third / outer quarters, then the share of the bottom third with visible edges.

| Camera | Current road (untextured) | Test road texture |
|---|---|---|
| Old camera (emulated) | 3.00 / 1.75 / 4.76, 7.6 % | 4.47 / 5.55 / 6.27, 62.7 % |
| New, `SlopeLookFollow` 0 | 3.00 / 1.18 / 4.74, 3.6 % | 4.11 / 4.04 / 5.89, 70.2 % |
| New, `SlopeLookFollow` 0.5 (default) | 2.75 / 0.14 / 4.26, 0.6 % | 4.71 / 5.33 / 6.46, 86.0 % |
| New, `SlopeLookFollow` 0.5 (default), with shake: as first shipped | 2.85 / 0.17 / 4.31, 0.6 % | 4.85 / 5.50 / 6.52, 86.0 % |
| New, `SlopeLookFollow` 1 | 2.16 / 0.00 / 3.21, 0.0 % | 5.31 / 7.83 / 6.64, 90.0 % |

Change of whole-frame flow against the old camera on the same road:

| Camera | Current road | Test road texture |
|---|---|---|
| New, `SlopeLookFollow` 0 | 0 % | −8 % |
| New, `SlopeLookFollow` 0.5 (default) | −8 % | +5 % |
| New, `SlopeLookFollow` 0.5 (default), with shake: as first shipped | −5 % | +9 % |
| New, `SlopeLookFollow` 1 | −28 % | +19 % |

The road rumble shake at 19.6 m/s added 3–4 % to the measured motion. It has since been removed; see the next section.

These values were measured after the board was rescaled to street proportions, which moved the truck rays (see Surface Detection in [board-controller-design.md](board-controller-design.md)). Before the rescale the board was 0.11 m/s faster at the measured frames; compared with the values measured then, the whole-frame values changed by −0.08 to +0.16 px per frame, and the conclusions are the same.

On the current road the visible motion comes from the buildings, trees and curbs at the sides of the frame. Pitching the view down the slope replaces them with untextured road, which shows no motion. Once the road has visible detail, the same view shows the most motion, because the road nearest the camera moves fastest across the image.

### Shake and blur

The chase camera first showed speed by shaking: a road rumble from 10 m/s on, which grew with the speed wobble, and a roll that swung with the side acceleration of the wobble, 8 times a second. In the tuck, where the wobble is at its strongest, this was jarring for players. Now the camera holds still, and a blur of the edges of the view shows the speed.

Turn of the view from one physics step to the next on the 17° slope, root mean square / largest:

| Ride | With the shake from speed | Now |
|---|---|---|
| Upright, 24.4 to 25.3 m/s | 0.734° / 1.438° | 0.006° / 0.009° |
| In the tuck, 36.0 to 37.2 m/s | 0.960° / 1.864° | 0.007° / 0.009° |
| Full right input at 22.7 m/s, upright, with skidding wheels | 0.932° / 1.813° | 0.391° / 0.780° |
| Powerslide from 22.7 m/s | 0.627° / 1.399° | 0.386° / 0.808° |

The new camera leaves the board's ride as it was. Skids outside the tuck still shake the view, by up to 0.5°, and so do landings and crashes, by their force.

![The tuck at 30 m/s without and with the blur](images/speed-feel/blur.jpg)

The same moment in the tuck at 30 m/s, without and with the blur. It draws the picture out along the lines on which the street flies past, away from the point toward which the board moves, and darkens the edges. It begins at 15 m/s, has half its strength at 25 m/s and all of it from 35 m/s on. The view stays sharp up to 0.2 screen heights from the line between the board and the point ahead: there every pixel is the same with and without the blur. The HUD is drawn above it. How it is built and what can be set: [board-controller-design.md](board-controller-design.md#chase-camera).

## Changes Made

- **Steering**: a model of truck geometry, bushings, rider lean and wheel grip, with truck tightness, bushing hardness and wheel hardness as setup parameters. See [board-controller-design.md](board-controller-design.md).
- **Chase camera** (`CameraController`): follows the direction of travel at a fixed height above the slope; widens the vertical field of view from 68° to 84° and lowers the camera from 1.7 m to 1.3 m between 5 and 28 m/s, moving it closer so the rider keeps their size on screen; rolls into turns by 10° per g, up to 8°; blurs the edges of the view from 15 m/s on; shakes in skids outside the tuck, on landings and in crashes; frame-rate-independent smoothing; the pose is applied after `ChunkCycler`'s floating-origin shift in the same frame, so the shift moves the camera together with the board. `SlopeLookFollow` sets how far the view pitches with the slope (default 0.5).
- **Tuck**: holding `Forward` downhill raises the terminal speed on the 17° street from 26.5 to 39.1 m/s (141 km/h). See [board-controller-design.md](board-controller-design.md#push-and-tuck). The chase camera's field of view and height change up to 28 m/s, the blur up to 35 m/s; the visible motion in the tuck was not measured.
- **Debug HUD**: rows for speed, the rider's stance, steering (deck tilt, front axle steer angle, turn radius), grip (side acceleration against the grip limit, slip angle, cornering drag, skid), wobble (intensity, onset speed) and the active setup.

## Recommendations

In order of measured effect:

1. **Give the road visible detail**: asphalt texture, lane markings, cracks, patches, manhole covers. A test noise texture raised the motion in the bottom third of the frame 3.2-fold with the old camera; with the new camera fully following the slope, the bottom third moved 4.5× as much as with the old camera on the current road. Measured.
2. **Then set `SlopeLookFollow` to 1.** With a textured road this gave the most motion of all tested settings (+19 % over the old camera on the whole frame, +41 % in the bottom third). On the current road it gives the least, which is why the default is 0.5. Measured.
3. **Add audio**: wind noise and wheel roll rising with speed, a rattle at the wobble frequency, a slide screech. Not measured; the project has none.
4. **Place roadside objects at short, regular spacing** (lamp posts, trees, parked cars, driveway edges): on the current road, the outer quarters carry most of the visible motion. Not measured. Since then lamp posts, trees ([obstacles.md](obstacles.md)) and parked cars ([street-layout.md](street-layout.md)) have been added, at drawn places.
5. **Decide the steering input feel**: with keyboard input the street setup skids on every held turn at speed. Options are a grippier default setup, a lower `RiderMaxLeanDeg`, or analog input (gamepad stick, or a keyboard ramp). Not changed here.

## Reproducing

Commands run from the project root with Godot 4.6 .NET; the C# project must be built first. Rendering needs a display: on a Linux machine without one, prefix the command with `xvfb-run -a` and add `--rendering-driver opengl3`. The environment variable syntax is for a POSIX shell; in PowerShell set them first, e.g. `$env:NO_NPCS = "1"`. The Python tools need `numpy`, and `optical_flow.py` also needs `opencv-python`.

Handling:

```
godot --headless --fixed-fps 60 --path . -s res://tools/speed_feel/board_sim.gd -- straight straight.csv
godot --headless --fixed-fps 60 --path . -s res://tools/speed_feel/board_sim.gd -- step step.csv
godot --headless --fixed-fps 60 --path . -s res://tools/speed_feel/board_sim.gd -- step step_downhill.csv res://assets/models/Character/BoardSetups/downhill.tres
godot --headless --fixed-fps 60 --path . -s res://tools/speed_feel/board_sim.gd -- slide slide.csv
python tools/speed_feel/step_metrics.py step.csv 12 13.5
```

Scenarios: `straight`, `step` (full right 12–13.5 s), `step_slow` (3–4.5 s), `tap` (12–12.15 s), `slalom`, `slide` (powerslide 12–15 s), `tuck`. The optional last argument selects a setup resource; the default is the scene's `street.tres`.

Visible motion:

```
export NO_NPCS=1 NO_SHAKE=1 NO_BLUR=1 HIDE_HUD=1
OLD_CAMERA=1 godot --path . --resolution 1280x720 --fixed-fps 60 -s res://tools/speed_feel/render_frames.gd -- frames_old
godot --path . --resolution 1280x720 --fixed-fps 60 -s res://tools/speed_feel/render_frames.gd -- frames_default
ROAD_TEXTURE=1 CAM_SLOPE_FOLLOW=1 godot --path . --resolution 1280x720 --fixed-fps 60 -s res://tools/speed_feel/render_frames.gd -- frames_textured_follow1
python tools/speed_feel/optical_flow.py frames_old frames_default frames_textured_follow1
```

Unset `NO_SHAKE` and `NO_BLUR` to measure the camera as shipped.

`render_frames.gd` also writes still frames at 2, 6, 9 and 11 s for visual comparison, and takes `carve` as a second argument for a right turn from 9 to 10 s, or `tuck` for `Forward` held from the start.

Shake and blur, with the files of the handling measurements; the values with the shake are from the same tools at commit `5505370`:

```
godot --headless --fixed-fps 60 --path . -s res://tools/speed_feel/board_sim.gd -- tuck tuck.csv
python tools/speed_feel/step_metrics.py straight.csv 15 18
python tools/speed_feel/step_metrics.py tuck.csv 15 18
python tools/speed_feel/step_metrics.py step.csv 12 13.5 1.5
python tools/speed_feel/step_metrics.py slide.csv 12 15
export NO_NPCS=1 HIDE_HUD=1
NO_BLUR=1 godot --path . --resolution 1280x720 --fixed-fps 60 -s res://tools/speed_feel/render_frames.gd -- frames_sharp tuck
godot --path . --resolution 1280x720 --fixed-fps 60 -s res://tools/speed_feel/render_frames.gd -- frames_blurred tuck
```
