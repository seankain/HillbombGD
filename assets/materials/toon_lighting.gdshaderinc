// Cel lighting without outlines, shared by toon.gdshader and house_paint.gdshader.
// See docs/cel-shading.md.
//
// Defines light(), so a shader that includes this file must not define its own. The defaults suit
// scenery; toon_*.tres override them for characters, vehicles and glass.

group_uniforms cel_shading;
// N·L at which a surface turns from shade to light. Shadow acne appears where the light grazes a
// surface; a value above that angle puts those surfaces in the shade, which hides it.
uniform float terminator : hint_range(-0.5, 0.5) = 0.12;
// N·L from which a sunlit surface gets the full tone; below it, it gets half_tone of the light.
uniform float full_tone : hint_range(0.0, 1.0) = 0.5;
uniform float half_tone : hint_range(0.0, 1.0) = 0.6;
// Half width of the edges between the tones, in N·L.
uniform float edge_softness : hint_range(0.001, 0.5) = 0.02;
// Ambient light that reaches a surface facing straight down; one facing up gets all of it.
uniform float underside : hint_range(0.0, 1.0) = 0.55;

group_uniforms cel_rim;
// Rim light along the sunlit part of the silhouette. Leave it off for large flat surfaces: a
// street is seen at a grazing angle in the distance and would turn into rim entirely.
uniform float rim_strength : hint_range(0.0, 4.0) = 0.0;
uniform float rim_width : hint_range(0.0, 1.0) = 0.35;
// 0 gives the rim the colour of the light, 1 that of the light on the surface.
uniform float rim_tint : hint_range(0.0, 1.0) = 0.5;

group_uniforms cel_highlight;
// Highlight with a hard edge.
uniform float highlight_strength : hint_range(0.0, 4.0) = 0.0;
uniform float highlight_size : hint_range(0.0, 0.5) = 0.04;
group_uniforms;

// 0 below edge, 1 above it. The transition covers at least about one pixel, so that it does not
// alias in the distance.
float cel_step(float edge, float softness, float x) {
	float half_width = max(softness, 0.7 * fwidth(x));
	return smoothstep(edge - half_width, edge + half_width, x);
}

// Share of the ambient light that reaches a surface; for AO.
float sky_exposure(vec3 world_normal) {
	return mix(underside, 1.0, 0.5 + 0.5 * world_normal.y);
}

void light() {
	float n_dot_l = dot(NORMAL, LIGHT);
	// Narrows the penumbra of cast shadows. From half lit up it counts as lit, which hides weak
	// shadow acne. For other lights, ATTENUATION also holds the falloff with distance, which stays
	// smooth.
	float visibility = LIGHT_IS_DIRECTIONAL ? smoothstep(0.1, 0.5, ATTENUATION) : ATTENUATION;
	float sunlit = visibility * cel_step(terminator, edge_softness, n_dot_l);
	float tone = mix(half_tone, 1.0, cel_step(full_tone, edge_softness, n_dot_l));
	// LIGHT_COLOR contains a factor of PI for shaders that divide by it.
	vec3 radiance = LIGHT_COLOR / PI;
	DIFFUSE_LIGHT += radiance * sunlit * tone;

	float facing = clamp(dot(NORMAL, VIEW), 0.0, 1.0);
	float rim = rim_strength * cel_step(1.0 - rim_width, 2.0 * edge_softness, 1.0 - facing);
	float n_dot_h = dot(NORMAL, normalize(LIGHT + VIEW));
	float highlight = highlight_strength * cel_step(1.0 - highlight_size, 0.05 * highlight_size, n_dot_h);
	SPECULAR_LIGHT += radiance * sunlit * (rim * mix(vec3(1.0), ALBEDO, rim_tint) + highlight);
}
