// Paint shader for procedurally generated houses.
// See docs/procedural-houses-design.md, section "Paint".
//
// The palette is an 8 x 8 grid of 32 px cells. Each cell is a vertical gradient that does not
// get lighter from top to bottom. Fragments whose UV lies in a body or trim source cell take the
// house's body or trim cell instead, sampled at a shade row chosen from the world normal. All
// other cells keep their authored texels. The light is cel-shaded; see docs/cel-shading.md.
shader_type spatial;
// The imported materials of the pieces are double-sided.
render_mode cull_disabled;

uniform sampler2D palette : source_color, filter_linear_mipmap, repeat_enable;

// Source cells replaced by the body and the trim cell, as bit masks over the cell index
// row * 8 + column: x holds cells 0 to 31, y cells 32 to 63.
// Defaults: body (3,4) = index 35 = bit 3 of y; trim (0,0) = index 0 = bit 0 of x.
uniform uvec2 body_cells = uvec2(0u, 8u);
uniform uvec2 trim_cells = uvec2(1u, 0u);

// Direction toward a virtual sun, in world space. This only selects the shade row of replaced
// cells; the level's Sun light has the same azimuth and adds to it. Default: azimuth 65 degrees
// from +X toward +Z (down the hill), elevation 10 degrees; see the design document, "Shading".
uniform vec3 light_direction = vec3(0.416, 0.174, 0.893);
// Shade rows within a cell, 0 at its top edge, for faces toward and away from light_direction.
uniform float shade_lit : hint_range(0.0, 1.0) = 0.3;
uniform float shade_dark : hint_range(0.0, 1.0) = 0.8;

// These control only the reflection of the sky; specular 0 turns it off.
uniform float roughness : hint_range(0.0, 1.0) = 0.4;
uniform float specular : hint_range(0.0, 1.0) = 0.0;

#include "res://assets/materials/toon_lighting.gdshaderinc"

// Body (x) and trim (y) cell index of the instance.
varying flat vec2 paint_cells;

void vertex() {
	// INSTANCE_CUSTOM holds (index + 0.5) / 64 per cell (HousePaint.cs).
	paint_cells = floor(INSTANCE_CUSTOM.xy * 64.0);
}

bool in_mask(uvec2 mask, uint cell_index) {
	uint bits = cell_index < 32u ? mask.x : mask.y;
	return ((bits >> (cell_index & 31u)) & 1u) == 1u;
}

void fragment() {
	// Sampled outside any branch, so its implicit derivatives stay defined.
	vec3 color = texture(palette, UV).rgb;

	vec2 source_cell = mod(floor(UV * 8.0), 8.0);
	uint source_index = uint(source_cell.y) * 8u + uint(source_cell.x);
	float target = -1.0;
	if (in_mask(body_cells, source_index)) {
		target = paint_cells.x;
	} else if (in_mask(trim_cells, source_index)) {
		target = paint_cells.y;
	}

	if (target >= 0.0) {
		vec3 world_normal = normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz);
		float facing = dot(world_normal, normalize(light_direction));
		float row = mix(shade_lit, shade_dark, 0.5 - 0.5 * facing);
		vec2 target_cell = vec2(mod(target, 8.0), floor(target / 8.0));
		// Mip level 0 only: smaller levels mix in texels of neighbouring cells.
		color = textureLod(palette, (target_cell + vec2(0.5, row)) / 8.0, 0.0).rgb;
	}

	ALBEDO = color;
	ROUGHNESS = roughness;
	SPECULAR = specular;
}
