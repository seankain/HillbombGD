// Cel-shaded vehicle with a paint of its own: the colour of its MultiMesh instance if it is parked,
// the instance parameter "paint" if it drives. The other one of the two is white. Everything but the
// paint keeps its authored texels. See docs/vehicles.md.
shader_type spatial;
// The imported materials that this shader replaces are double-sided.
render_mode cull_disabled;

// The palette is a grid of 8 x 8 cells.
uniform sampler2D palette : source_color, filter_linear_mipmap, repeat_enable;
// Column and row of the cell that the model uses for the paint.
uniform vec2 paint_cell = vec2(2.0, 2.0);
instance uniform vec4 paint : source_color = vec4(1.0);
// These control only the reflection of the sky; specular 0 turns it off.
uniform float roughness : hint_range(0.0, 1.0) = 1.0;
uniform float specular : hint_range(0.0, 1.0) = 0.3;

#include "res://assets/materials/toon_lighting.gdshaderinc"

void fragment() {
	vec3 texel = texture(palette, UV).rgb;
	vec2 cell = mod(floor(UV * 8.0), 8.0);
	ALBEDO = distance(cell, paint_cell) < 0.5 ? paint.rgb * COLOR.rgb : texel;
	ROUGHNESS = roughness;
	SPECULAR = specular;
	AO = sky_exposure(normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz));
}
