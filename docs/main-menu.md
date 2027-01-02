# Main menu

The game starts in `MainMenu.tscn`: a street of the game with its traffic and pedestrians, the skateboarder on the stoop of one of its houses with the skateboard beside them, and the canvas with the menu in front. It is another street every time.

![The main menu](images/main-menu/menu.jpg)
*Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

| Entry | Effect |
|---|---|
| Start | Loads the level, `level.tscn` |
| Options | Opens the [options](#options) |
| Exit | Ends the program |

The mouse and the arrow keys move the same highlight. A click, Enter or Space chooses, and Escape leaves the options.

## Overview

```
MainMenu.tscn (MainMenu), the main scene of the project
├── HillChunks (ChunkCycler, without a player)
│   ├── HillChunk            the street with the stoop
│   └── HillChunk2           the next block down the hill
├── WorldEnvironment, Sun, Water, TrafficPool, ObstaclePool     as in level.tscn
├── Stoop (MenuStoop)        moves to a stoop of HillChunk
│   ├── Rider, AnimationPlayer (clip "Sit")
│   ├── Skateboard
│   └── Camera3D
└── Canvas (CanvasLayer)
    └── Menu                 layout and theme
        ├── Title
        ├── Entries          Start, Options, Exit
        ├── OptionsMenu (OptionsMenu)     Fullscreen, VSync, AntiAliasing, Back
        └── Wheel (SpinningWheel.tscn)
```

| File | Purpose |
|---|---|
| `assets/Scripts/Menu/MainMenu.cs` | the entries and the scale of the canvas |
| `assets/Scripts/Menu/MenuStoop.cs` | draws the stoop |
| `assets/Scripts/Menu/OptionsMenu.cs`, `DisplaySettings.cs` | the options, and the file that keeps them |
| `assets/Scripts/Menu/SpinningWheel.cs` | the wheel on the canvas |
| `assets/Scripts/Menu/WheelSpin.cs` | its spin; engine-free |
| `assets/Scenes/SpinningWheel.tscn` | the wheel with a camera and a light of its own |
| `assets/materials/skateboard_wheel.gdshader`, `skateboard_wheel.tres` | its surface |
| `assets/models/textures/wheel_diffuse.png`, `wheel_normal_baked.png` | the textures of its surface |

## The street

![Four streets](images/main-menu/streets.jpg)
*The menu with four run seeds.*

- `ChunkCycler` draws a run seed and places its chunks once, since there is no player who leaves them behind. Houses, parked cars, lanes, grindables and obstacles follow from the seed as in the level. The output names it, as `Run seed 106`; with this number in `RunSeed` of `HillChunks` the same street comes back.
- The cars, the traffic lights and the pedestrians run as in the level. `HillChunk2` is there for the cars, which would otherwise vanish at the lower junction, in view of the camera.
- The sky, the fog, the sun, the water and the two pools are copies of those in `level.tscn`. A new vehicle or obstacle belongs in the pools of both scenes; `tools/menu_check.gd` compares them.
- `HumanNpc.tscn` has `debug_enabled` on its `NavigationAgent3D`, so in debug builds the pedestrians draw the path they follow as a red line. `MainMenu` switches it off for those in the menu.

## The stoop

`MenuStoop` draws the door of a house from the run seed and moves there with its children. Its origin is the middle of the threshold, +X points up the hill and +Z to the street. All stoops have the same steps, so one pose and one camera fit them all.

- `Lots` lists the houses that are used: 1 and 3 to 7 on the left side of the street, counted from the top. Houses 0 and 2 have a place for a tree in front of the camera, and the others are too close to the end of the block.
- The clip `Sit` ([board-controller-design.md](board-controller-design.md#rider-animations)) is made for the stoop: the seat on the edge of the landing, both feet on the third step.
- The camera keeps its horizontal angle of view, so the skateboarder and the skateboard are in the picture in every window from 4:3 to 21:9.

## Options

![The options, and the wheel in motion](images/main-menu/options.jpg)
*The options. Six clicks have set the wheel in motion.*

| Option | Values | Before the first change |
|---|---|---|
| Fullscreen | Off, On | Off |
| VSync | Off, On | On |
| Anti-aliasing of the 3D view | Off, 2x, 4x, 8x | Off |

A press changes an option to its next value. It applies at once, stays in force in the level and is saved in `user://settings.cfg`, which the menu applies when it loads. A level that is started from the editor without the menu has the settings of the project. There is no volume, as the game has no sound yet.

**Another option:** add a property to `DisplaySettings`, with a line in `Load` and in `Save`, a button to `OptionsMenu` in `MainMenu.tscn` with an export in `OptionsMenu.cs`, and a line for it in `_Ready` and in `ShowSettings`.

## Canvas

The canvas is laid out for a window of 1152 × 648 and scaled to the actual one. `MainMenu` sets this scale on the window and takes it back when it leaves the tree, because the HUD of the level is laid out in pixels.

Two project settings belong to the menu: `application/run/main_scene`, and `gui/common/show_focus_state_on_pointer_event`, which is set to `Always`. By default, Godot 4.6 does not draw the highlight of a button that got the focus by a click.

## Wheel

Every click on the wheel adds speed to its spin. Without clicks it runs down at a constant rate until it stands still.

| Export of `SpinningWheel` | Value | Effect |
|---|---|---|
| `ClickSpeed` | 4 rad/s | Speed that a click adds; about eight clicks in quick succession reach the maximum |
| `MaxSpeed` | 30 rad/s | 4.8 turns per second, at which further clicks add nothing |
| `Friction` | 1.5 rad/s² | Speed that it loses in a second; it stops 2.7 s after a single click and 20 s after the maximum |

- A `SubViewport` with a 3D world of its own draws the model `skateboard_wheel.fbx`, in as many pixels as it covers on the screen, and the `TextureRect` at the root shows the picture. Clicks count in the ellipse that fills the picture, which is close to the outline of the wheel.
- The script turns the node `Wheel` about its x axis. The node `Model` below it puts the middle of the outline on this axis, since the origin of the model is 1.5 % of its radius away, and turns the print upright.
- While the wheel turns, the shader smears the print over the angle of the frame (`sweep`), as a camera would show it. For this it needs the place of the print in the textures, an ellipse that `skateboard_wheel.tres` gives as `print_centre` and `print_radii`. A texture with another layout needs other values; another print on the same layout only needs a new `wheel_diffuse.png`.
- `wheel_normal_baked.png` holds a fine grain, whose normals lean by 1.2° in the median, and no relief of the print. Its effect is a slight roughness of the edges between the tones: 0.1 % of the pixels of the wheel at 1152 × 648 and 1 % at 3840 × 2160.
- The model itself names the image `Gemini_Generated_Image.jpeg`, which is not in the repository, so its import reports a missing file. This has no effect, because the import replaces the material of the model by `skateboard_wheel.tres`.

## Verification

`dotnet test tests/Menu.Tests` tests `WheelSpin` without the engine (9 cases).

`tools/menu_check.gd` loads the menu with several seeds and on each of its lots, measures the skateboarder against the drawn steps, lets the street run for 25 s and then uses the wheel, the options, Start and Exit with simulated input. It exits with code 1 if one of its 66 checks fails and takes about 10 s:

```
godot --headless --path . --fixed-fps 60 -s res://tools/menu_check.gd
```

| Case | Result |
|---|---|
| Seeds | two loads have different seeds, houses and parked cars; the same seed gives the same street and stoop |
| Soles, in the whole clip | 0.6 and 1.0 mm below the surface of the step |
| Seat | 13 mm below that of the landing, within the trousers |
| Hands, while the chest moves | stay in their places within 0.2 mm |
| Wheels of the skateboard | 0.1 mm below the surface of the landing |
| Steps of the stoops | the same on all six lots, within 1 mm |
| Places for obstacles beside the line of sight | the next one 3.3 m away (lot 5) |
| Print on the wheel, before the first click | faces the camera, 0.3° from upright |
| Axis about which the wheel turns | in its middle, within 0.01 % of its radius |
| Outline of the wheel | between 0.91 and 0.98 of the ellipse that takes the clicks |
| Broken copies of the scene: another pose, a fixed seed, no traffic, entries without effect, a wheel that shows its back and others, 14 in all | each fails |
| Menu left open for 9 minutes, two seeds | 15 to 20 of 18 to 20 cars and 8 to 10 of 10 pedestrians move at the end of every minute; the number of nodes does not change, and the memory stays at 109 MB |
| Time from Start to the first frame of the level | 0.25 s, headless |
| Time for a frame at 1152 × 648, on llvmpipe | 186 to 206 ms, against 192 to 242 ms in the level |

## Not covered

- There is no way back from the level to the menu.
- The skateboarder does not react to the player or to the pedestrians.
