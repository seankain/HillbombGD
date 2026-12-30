# Vehicles

Four vehicles in the style of the game, modelled on those parked on a hill in San Francisco. Meshy generated the shapes; `tools/bake_vehicle.py` turned them into models that use the palette and the materials of the existing car.

![Parked vehicles on the hill](images/vehicles/row.jpg)
*A street of `level.tscn` as `StreetLayout` draws it. Godot 4.6 .NET, Compatibility renderer, Mesa llvmpipe.*

| Model in `assets/models/Environment/Vehicles/` | Parked | In the traffic | Length | Width of the body | Triangles |
|---|---|---|---|---|---|
| `sedan.glb` | `ParkedSedan.tscn` | `NpcSedan.tscn` | 4.9 m | 1.96 m | 1330 |
| `crossover.glb` | `ParkedCrossover.tscn` | `NpcCrossover.tscn` | 4.3 m | 1.93 m | 1396 |
| `cargo_van.glb` | `ParkedCargoVan.tscn` | `NpcCargoVan.tscn` | 4.5 m | 2.01 m | 1122 |
| `pickup.glb`, with a ladder rack | `ParkedPickup.tscn` | `NpcPickup.tscn` | 5.25 m | 2.00 m | 1589 |
| `shitbox.glb`, for comparison | `ParkedCar.tscn` | `NpcCar.tscn` | 5.29 m | 2.08 m | 4128 |

The models have their real size, the front to +Z and the origin on the ground below the middle. The body is the node `Car`; the wheels `Tire`, `Tire1`, `Tire2` and `Tire3` share a mesh. The import settings give them `toon_vehicle.tres`. The scenes of the parked ones have a box for the body and one for the cabin.

## Use

The `StreetLayout` in `HillChunk.tscn` parks them: its `ParkedCars` lists the four scenes and `ParkedCar.tscn`, each equally likely. See [street-layout.md](street-layout.md#parked-cars). The pickup is 5.25 m long, short for a full-size one, because two vehicles longer than 5.35 m do not fit in a bay of 12.5 m along the kerb.

The `TrafficPool` in `level.tscn` drives them: its `NpcCarScenes` lists their traffic scenes and `NpcCar.tscn`, each equally frequent. In the traffic they are 1/0.7 as large as in the table. See [TrafficSystem.md](TrafficSystem.md#vehicles).

## Paint

`assets/materials/vehicle_paints.tres` lists 8 colours, for the parked vehicles and the traffic alike. Each vehicle gets one of them, each equally likely:

- A parked one draws it from the seed of its chunk. The paint is the colour of its `MultiMesh` instance.
- One of the traffic draws it when `TrafficPool` creates it, anew in every game. The paint is the instance parameter `paint` of the shader, which `NpcCar.Paint` sets. A car that returns to the pool and drives again keeps it, because a crash replay records where the cars were but not their paint.

The scenes give the body a material with `vehicle_paint.gdshader`: `toon_parked_car.tres` or `toon_traffic_car.tres`. The shader puts the paint in place of the palette cell (2, 2), the orange of the models, which only the body uses. The same paint gives the same colour on both.

## Another vehicle

1. Generate an image with Meshy (`nano-banana-2-1`, 4 credits) from this prompt, with the vehicle in place of `<vehicle>`:

   > Low-poly 3D video game model of `<vehicle>`. Simple blocky shape built from large flat planar facets with crisp hard edges, flat shading, very few polygons. Every part has ONE solid flat colour: the entire body, doors, bumpers and pillars are solid orange (#FC7239); all windows are solid sky blue (#0F95E7) and opaque; tyres are black; wheel discs are plain light grey; headlights are white; tail lights are red; grille and lower trim are dark grey. No textures, no gradients, no reflections, no logos, no badges, no text, no licence plate, no driver, no interior, no door handles detail, no panel texture. Three-quarter front view from slightly above, whole vehicle visible, four round wheels, centred on a plain white background, no ground shadow.

2. Turn the image into a model (15 credits): model type `smart-topology`, geometry `meshy-t2.5`, texture `meshy-n1`, 1500 triangles, 2200 for the pickup with its rack.
3. Bake it:

   ```
   pip install bpy
   python tools/bake_vehicle.py meshy.glb assets/models/Environment/Vehicles/sedan.glb 4.9
   ```

   The pickup also needs `--raise-bed 0.06`, which lifts the floor of its bed over the wheel arches.
4. In the import settings, give the material `Vehicle` the external material `toon_vehicle.tres`, then create a scene like `ParkedSedan.tscn`, whose `Car` has `toon_parked_car.tres`, and add it to `ParkedCars`. For the traffic see [TrafficSystem.md](TrafficSystem.md#vehicles).

The script tells the parts apart by the colours of the prompt. Change them only together with `classify` in the script, which `tools/bake_prop.py` uses too (see [obstacles.md](obstacles.md#models)).

## Not covered

- The boxes of the pickup close its bed and leave out the ladder rack.
