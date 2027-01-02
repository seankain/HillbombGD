# Cel shading

The level is drawn with flat, hard-edged tones of light and no outlines, in the manner of *The Legend of Zelda: Breath of the Wild*. Shapes separate by tone, by a rim of light on characters and by the depth fog of the level.

![Before and after](images/cel-shading/before-after.jpg)
*Left: before. Right: cel-shaded. Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

## Parts

| File in `assets/materials/` | Role |
|---|---|
| `toon_lighting.gdshaderinc` | the `light()` function and its uniforms |
| `toon.gdshader` | surface with a colour and an optional texture |
| `house_paint.gdshader` | paint of the generated houses, with the same lighting (see [procedural-houses-design.md](procedural-houses-design.md#shader)) |
| `toon_scenery.tres` | tree, traffic cone, construction drum, traffic signal, hand-placed houses |
| `toon_signal_lens.tres`, `signal_lens_lit.tres` | lenses of the traffic signals: dark ones, and the lit one without tones (see [TrafficSystem.md](TrafficSystem.md#signals)) |
| `toon_street.tres` | streets, sidewalks, intersections; keeps a dull reflection of the sky, without which the asphalt is nearly black |
| `toon_vehicle.tres`, `toon_glass.tres` | cars and windows, with a highlight |
| `vehicle_paint.gdshader`, `toon_parked_car.tres`, `toon_traffic_car.tres` | bodies of the cars, each with a paint of its own (see [vehicles.md](vehicles.md#paint)) |
| `centre_line.tres`, `crosswalk_stripes.tres` | yellow and white lines on the road |
| `toon_board.tres` | skateboard, with a rim and a highlight |
| `toon_recycling_bin.tres` | recycling bin, with the texture of its model |
| `toon_trash_bin.tres` | trash bin: the same model with a blue texture (see [obstacles.md](obstacles.md#trash-bin)) |
| `toon_streetlight.tres` | streetlight, with the texture of its model |
| `toon_rider.tres` | skateboarder: two tones and a rim |
| `skateboard_wheel.gdshader`, `skateboard_wheel.tres` | the wheel in the main menu, with the textures of its model and a motion blur (see [main-menu.md](main-menu.md#wheel)) |
| `pedestrian_paint.gdshader`, `toon_pedestrian.tres` | pedestrians, lit like the skateboarder, each with colours of their own (see [pedestrians.md](pedestrians.md#colours)) |
| `house_fire_escape.tres` | fire escapes |

The rail and the red kerb have materials of their own in `Railing.tscn` and `grind_path.tscn`.

## Lighting

- Tones: a surface is in shade up to N·L = `terminator`, gets `half_tone` of the light up to `full_tone`, and all of it above. `half_tone` 1 leaves two tones, as on the characters. The edges are `edge_softness` wide, and at least about a pixel.
- Cast shadows end in the same shade tone, with a narrowed penumbra.
- Shade: only ambient light, whose blue sets the colour of the shade. `underside` darkens surfaces that face down. `house_paint.gdshader` does not use it; its shade rows do this.
- Rim: `rim_strength`, `rim_width` and `rim_tint`, only on the sunlit part of the silhouette. It suits curved shapes; a flat surface at a grazing angle turns into rim as a whole.
- Highlight: `highlight_strength` and `highlight_size`, with a hard edge. The `light_specular` of a light has no effect on it.
- `metallic`, `roughness` and `specular` control only the reflection of the sky.

The Compatibility renderer adds a light with shadows after sRGB encoding, so shade and sunlight add up in display values. The ambient light (energy 0.6) and `Sun` (energy 0.2) in `level.tscn` are set so that white gets about 1.0 in the half tone and 1.1 in the full tone. More of either clips bright colours to white, and the tones on them disappear.

## Materials of a new model

1. Double-click the model in the FileSystem dock to open the import settings, select the material, turn on *Use External*, choose one of the materials above and reimport.
2. If the model has a texture of its own, duplicate a `toon_*.tres` and replace `albedo_texture`. The existing ones use `house_palette.png`, which is identical to the palette images extracted from the models.
3. Meshes saved as `.res` keep the material they were saved with. Set the material on the node instead (*Surface Material Override*), as for the intersection and the pedestrian.

## Not covered

- The lit lens of a traffic signal is unshaded; the water and the sky have shaders of their own.
- Models that `level.tscn` does not use keep their materials: the ball, watermelons and gibs, `sf_house*`, and `building_default.tres` on parts of `House1` and `House4`.
