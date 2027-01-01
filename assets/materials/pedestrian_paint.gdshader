// Cel-shaded pedestrian with colours of their own. UV2.x holds the part of the body, UV the place on
// the face. See docs/pedestrians.md.
shader_type spatial;
// The jacket is open and shows its inside.
render_mode cull_disabled;

// Shares of a texel that the lashes, pupils and mouth (red), the white of the eyes (green), the irises
// (blue) and the eyebrows (alpha) cover.
uniform sampler2D faces : filter_linear_mipmap_anisotropic, repeat_disable;
uniform vec3 lashes : source_color = vec3(0.13, 0.09, 0.09);
uniform vec3 eye_white : source_color = vec3(0.96, 0.96, 0.96);
uniform vec3 soles : source_color = vec3(0.92, 0.92, 0.9);
// Eyebrows have the colour of the hair, times this.
uniform float eyebrow_shade : hint_range(0.0, 1.0) = 0.7;
// These control only the reflection of the sky; specular 0 turns it off.
uniform float roughness : hint_range(0.0, 1.0) = 0.9;
uniform float specular : hint_range(0.0, 1.0) = 0.0;

instance uniform vec4 skin : source_color = vec4(0.91, 0.72, 0.58, 1.0);
instance uniform vec4 hair : source_color = vec4(0.25, 0.16, 0.11, 1.0);
instance uniform vec4 top : source_color = vec4(0.35, 0.45, 0.6, 1.0);
instance uniform vec4 shirt : source_color = vec4(0.9, 0.9, 0.87, 1.0);
instance uniform vec4 trousers : source_color = vec4(0.2, 0.23, 0.32, 1.0);
instance uniform vec4 shoes : source_color = vec4(0.25, 0.25, 0.27, 1.0);
instance uniform vec4 eyes : source_color = vec4(0.3, 0.2, 0.12, 1.0);

#include "res://assets/materials/toon_lighting.gdshaderinc"

// Number in PARTS of tools/bake_pedestrian.py.
varying flat int part;

void vertex() {
	part = int(UV2.x * 8.0);
}

vec3 paint_face(vec2 uv) {
	vec4 share = texture(faces, uv);
	vec3 colour = skin.rgb * max(1.0 - dot(share, vec4(1.0)), 0.0);
	return colour + lashes * share.r + eye_white * share.g + eyes.rgb * share.b + eyebrow_shade * hair.rgb * share.a;
}

void fragment() {
	vec3 colours[7] = { paint_face(UV), hair.rgb, top.rgb, shirt.rgb, trousers.rgb, shoes.rgb, soles };
	ALBEDO = colours[part];
	ROUGHNESS = roughness;
	SPECULAR = specular;
	AO = sky_exposure(normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz));
}
