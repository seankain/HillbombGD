# Pedestrians

Each chunk has a `HumanNpcSpawner` that keeps up to `MaxActive` pedestrians walking between random places. They wait at the crosswalks for the traffic lights and dash out of the way of the skateboarder. There are two bodies, a man and a woman; the colours of skin, hair, eyes and clothes differ from one pedestrian to the next.

![Pedestrians in different colours](images/pedestrians/group.jpg)
*Four of each body with colours of `pedestrian_palette.tres`. Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

## Bodies

| Scene in `assets/models/Npcs/` | Model | Height | Triangles | Clothes |
|---|---|---|---|---|
| `HumanNpc.tscn` | `pedestrian_male.glb` | 1.80 m | 3154 | hooded sweatshirt over a T-shirt, trousers, sneakers |
| `HumanNpcFemale.tscn` | `pedestrian_female.glb` | 1.68 m | 2948 | short open jacket over a top, trousers, sneakers |

`HumanNpcSpawner.HumanNpcScenes` lists the scenes. The pool holds as many of one as of another.

Meshy generated the shapes, `tools/bake_pedestrian.py` weighted them to the bones, and `tools/fit_pedestrian.gd` put them into the scenes. Both have the same bones, clips, ragdoll joints and script: `HumanNpcFemale.tscn` inherits `HumanNpc.tscn` and overrides only the mesh, the lengths of the bones, the capsules of the ragdoll and the `motion_scale` of the skeleton. The clips turn the bones, and the motion scale adapts the height of the hips, so they fit both.

## Colours

The models have no colours. `pedestrian_paint.gdshader` gives each part the colour of an instance parameter, so all pedestrians share the material `toon_pedestrian.tres`:

| Parameter | Part | List in `pedestrian_palette.tres` |
|---|---|---|
| `skin` | face, ears, neck, hands | `Skins`, 7 |
| `hair` | hair; the eyebrows, 0.7 times as bright | `Hairs`, 12 |
| `eyes` | irises | `Eyes`, 7 |
| `top` | sweatshirt or jacket | `Tops`, 12 |
| `shirt` | what the top leaves open at the neck and in front | `Shirts`, 7 |
| `trousers` | trousers | `Trousers`, 9 |
| `shoes` | sneakers; their soles are always white | `Shoes`, 7 |

`HumanNpcSpawner` draws the colours from its `Palette` when it creates a pedestrian, each independently of the others, and `MobileNpc.Paint` sets them. Each colour of a list is equally likely; one that is listed twice is twice as likely. To change the range, edit the lists. A pedestrian keeps its colours as long as the spawner exists, because a crash replay records where the pedestrians were but not their colours.

`UV2.x` of the models holds the part, in the order of `PARTS` in `bake_pedestrian.py`, and `UV` the place on the face. `pedestrian_faces.png` holds the eyes, eyebrows and mouth as masks, one per channel; `tools/draw_pedestrian_faces.py` draws them.

## States

`MobileNpc.State`:

| `PedestrianState` | What the pedestrian does | Ends when | Clip |
|---|---|---|---|
| `Walking` | walks to the destination at a speed of 1 to 2.5 m/s | | `WalkPhone` |
| `WaitingToCross` | stands 0.3 to 1.2 m before the kerb and faces the street | the crosswalk is free, see below | `StandPhone` |
| `Crossing` | walks over the road, faster than usual if time is short | the far kerb is reached | `WalkPhone`, above 3 m/s `PanicRun` |
| `Panicking` | dashes to the side, then cowers | the skateboarder has been away for `CalmDownTime` | `PanicRun`, `PanicStand` |
| `KnockedDown` | is thrown by the hit and lies on the ground as a ragdoll | the spawner uses the pedestrian again | |

Panic takes precedence over walking, waiting and crossing. Afterwards the pedestrian plans the path anew; on the road the crossing goes on. A hit knocks a pedestrian down in every state, see [Hits](#hits).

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

Stop lines have to lie so far back that the car, 1.6 m of which are in front of the waypoint, does not stand on the stripes. For that reason there is no crosswalk on the main street behind the junction: oncoming cars wait there.

## Panic

`Approach` takes the skateboarder's velocity as constant and computes when and how far to the side the pedestrian will be passed. A pedestrian panics if that is less than 2 m, sooner than the pedestrian's own alarm time, and the speed is at least 2 m/s. The alarm time is drawn from `AlarmTimeRange`.

`Dodge` chooses the side: the one that gets the pedestrian farther from the course before the skateboarder is there, up to 2.5 m. So a pedestrian next to a wall runs across the course if there is time. The room to either side is measured on the navigation mesh, which leaves out obstacles; the road counts as blocked for those who are not on it. The choice is made again every 0.25 s while the skateboarder comes closer, because that one steers.

## Hits

`MobileNpc.KnockDown(Strike)` turns the pedestrian into a ragdoll in the pose shown and gives it the force of the hit. A `Strike` holds the place and direction of the contact and the velocity and mass of the striker.

| Striker | Found by | Mass | Knocks down |
|---|---|---|---|
| Skateboarder | the board's `MoveAndSlide` (`BoardController.KnockDownPedestrians`), before the hit counts as a crash; or the pedestrian's | `BoardController.Mass`, 75 kg | always |
| Car | the pedestrian's `MoveAndSlide` | infinite: a car is not slowed down | from `MinKnockdownSpeed` |
| Movable obstacle, ragdoll of the rider and other bodies that the physics engine moves | the contacts that the engine reports for the pedestrian | their own | from `MinKnockdownSpeed` |

`MinKnockdownSpeed` is compared with the speed that the hit gives to a standing pedestrian, v / (1 + m/M), where v is the speed of the striker along the contact normal, M its mass and m that of the pedestrian. With 0.6 m/s that is 2.0 m/s for a bin of 30 kg, 3.4 m/s for the construction drum of 15 kg and 9.0 m/s for the traffic cone of 5 kg. The pedestrian's own speed does not count, so one who walks into a standing car stays up.

`Strike.Launch` takes the pedestrian for one rigid body in the moment of the hit. The impulse is the one of [`PushObstacles`](obstacles.md#contact-with-the-board), with a bounce of 0.1. A hit off the centre of mass turns the pedestrian and throws less far.

Cars drive over the ragdoll. They move kinematically and would push it along to the end of their route.

## Where they walk

The hidden planes below `HumanNpcSpawner/NavigationRegion3D` outline the area: the right sidewalk, the two right corners, both crosswalks, the upper left corner and 20 m of the side street's sidewalk behind it. The left sidewalk of the slope is left out. It had a collision surface up to 0.5 m above the visible one when the planes were drawn; this is no longer so ([obstacles.md](obstacles.md#movable-points)). Nobody is spawned on the road or sent to a place on it.

## Clips

`WalkPhone.res`, the bones and their names come from the model that the pedestrians had before: [Male Phone Walking (40 frames loop)](https://sketchfab.com/3d-models/male-phone-walking-40-frames-loop-b293815188874ddb9963b6c41981c84f) by Denys Almaral, under the [Sketchfab Standard licence](https://sketchfab.com/licenses). The model itself is no longer in the repository. `tools/bake_pedestrian_animations.gd` poses the others and writes them to `assets/models/Npcs`. `HumanNpc.tscn` lowers the model by 0.07 m, and `fit_pedestrian.gd` chooses the motion scale so that the soles are on the ground in `StandPhone`. Lowest vertex over the ground:

| Clip | Man | Woman |
|---|---|---|
| `WalkPhone` | 0.2 to 1.4 cm | 0.8 to 2.0 cm |
| `StandPhone` | 0.0 cm | 0.0 cm |
| `PanicRun`, off the ground between the steps | -0.4 to 7.3 cm | -0.4 to 8.0 cm |
| `PanicStand` | 0.1 cm | -0.1 cm |

## Another body

1. Generate an image with Meshy (`nano-banana-2-1`, pose `a-pose`, 4 credits) from this prompt, with the person in place of `<person>` and the clothes in place of `<clothes>`:

   > Low-poly 3D video game character base model in the style of a cel-shaded anime game, like The Legend of Zelda: Breath of the Wild. Clean simple shapes with large smooth planes, few polygons, flat unlit solid colours, no outlines. `<person>` Every part has ONE solid flat colour with sharp borders between the parts: all skin (face, ears, neck, hands) is light peach (#F2C9A8); hair is solid violet (#8A3FD1); `<clothes>` The face is a smooth blank anime face with a small nose, NO eyes, NO eyebrows, NO mouth. No textures, no gradients, no shading, no folds drawn on, no logos, no text, no props, no bag, no jewellery. Full body from head to shoes, strict front view, symmetrical A-pose with straight arms 45 degrees away from the body, hands open and relaxed, legs straight and slightly apart, centred on a plain white background, no ground shadow.

   | | `<person>` | `<clothes>` |
   |---|---|---|
   | Man | An adult man, about 30 years old, 7 heads tall, natural athletic build with broad shoulders. | short tousled hair in a few large chunky strands; long-sleeved hooded sweatshirt is solid red (#E02020), the collar of the T-shirt below it is solid orange (#FF9A1F); straight long trousers are solid green (#22A63A); low sneakers are solid blue (#1F55E0) with white soles. |
   | Woman | An adult woman, about 30 years old, 7 heads tall, natural slim build. | chin-length bob with a fringe in a few large chunky strands; short open jacket with long sleeves, ending at the waist, is solid red (#E02020), the plain top below it, closed up to the collarbones, is solid orange (#FF9A1F); long high-waisted trousers with a straight leg are solid green (#22A63A); low sneakers are solid blue (#1F55E0) with white soles. |

2. Turn the image into a model (15 credits): model type `smart-topology`, geometry `meshy-t2.5`, texture `meshy-n1`, 3000 triangles, pose `a-pose`.
3. Name the body and enter it in the scripts: its height, the places of its joints in the A-pose and the middle of its face in `HEIGHTS`, `JOINTS` and `FACES` of `bake_pedestrian.py`, its model and new ids in `MODELS` of `fit_pedestrian.gd`. `FACES` also chooses one of the two faces in the texture.
4. For a new scene, inherit one from `HumanNpc.tscn`. Then bake the model and fit the rig:

   ```bash
   pip install bpy
   python tools/bake_pedestrian.py meshy.glb assets/models/Npcs/pedestrian_male.glb male
   godot --headless --path . --import
   godot --headless --path . -s res://tools/fit_pedestrian.gd
   ```

5. Add the scene to `HumanNpcScenes` in `HillChunk.tscn`.

The script tells the parts apart by the colours of the prompt. Change them only together with `classify` in `bake_pedestrian.py`.

## Tuning

| Parameter | Default | Location | Effect |
|---|---|---|---|
| `AlarmTimeRange` | 0.8 to 1.8 s | MobileNpc | Warning at which pedestrians notice the skateboarder; shorter means more hits |
| `CalmDownTime` | 1.5 s | MobileNpc | Time until they walk on |
| `DangerDistance`, `MinSpeed` | 2.0 m, 2.0 m/s | Approach | What frightens them |
| `Mass` | 70 kg | MobileNpc | A heavier pedestrian is thrown less far by the skateboarder and by obstacles; cars throw all alike |
| `MinKnockdownSpeed` | 0.6 m/s | MobileNpc | Weakest hit of a car or an obstacle that knocks down |
| `Speed`, `Acceleration`, `SafeDistance` | 4.5 m/s, 10 m/s², 2.5 m | Dodge | The dash |
| `BriskWalk`, `Reserve` | 2.4 m/s, 1.0 s | CrossingPace | How late they still set out, and how early they arrive |
| `MaxActive`, `PoolSize` | 5, 8 | HumanNpcSpawner | Pedestrians per chunk |
| `HumanNpcScenes`, `Palette` | both bodies, `pedestrian_palette.tres` | HumanNpcSpawner | What they look like, see [Colours](#colours) |
| `RunClipSpeed` | 3.7 m/s | MobileNpc | Running speed at which the feet do not slide |

## Verification

`dotnet test tests/Pedestrians.Tests` tests `CrossingPace`, `Approach`, `Dodge` and `Strike` without the engine.

`tools/pedestrian_check.gd` runs `level.tscn`. `lights` sends pedestrians over the crosswalks in the traffic; `panic` moves the board toward them, and with `calm` they do not see it:

```bash
godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- lights
godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- panic speed=14
godot --headless --path . --fixed-fps 60 -s res://tools/pedestrian_check.gd -- panic calm
```

Runs with the same seed differ, and three of its checks fail now and then by chance: "did not walk on", if the chunk of a panicking pedestrian is recycled during the run; "hit while waiting: 0", if the board met nobody who waited; and "stood up when reused, 1 did not", if the pedestrian is upright but slower than 1 m/s in the first second.

`tools/knockdown_check.gd` lets the skateboarder, a car, a recycling bin and a ball run into a pedestrian on an empty street, and the pedestrian walk into a standing car and bin:

```bash
godot --headless --path . --fixed-fps 60 -s res://tools/knockdown_check.gd
```

It uses `HumanNpc.tscn`; for the woman, enter `HumanNpcFemale.tscn` in the script.

| Hit | Speed of the man after it | Of the woman |
|---|---|---|
| Skateboarder at 4.5 m/s, no crash | 1.6 m/s | 1.4 m/s |
| Skateboarder at 10.9 m/s, crash; 0.4 m beside the middle | 4.0 m/s; 3.2 m/s | 3.4 m/s; 2.8 m/s |
| `NpcCar` at 7.6 m/s; woman at 7.4 m/s | 4.5 m/s; lies 2.5 m farther on | 3.7 m/s; 2.1 m |
| `NpcCar` 1 m beside the middle at 13.7 m/s; woman at 17.0 m/s | 8.1 m/s; lies 5.8 m farther on | 8.5 m/s; 7.0 m |
| Recycling bin at 7.3 m/s | 2.3 m/s | 2.2 m/s |
| Ball of 10 kg at 11.8 m/s | 1.6 m/s | 1.6 m/s |
| Walking into a standing car or bin; bin of less than 1 m/s | stays up | stays up |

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
- Each body has one hairstyle and one set of clothes; only the colours change.
