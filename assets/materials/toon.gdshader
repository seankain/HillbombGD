// Cel-shaded surface: colour, optional texture and the lighting of toon_lighting.gdshaderinc.
// See docs/cel-shading.md.
shader_type spatial;
// The imported materials that this shader replaces are double-sided.
render_mode cull_disabled;

group_uniforms surface;
uniform vec4 albedo : source_color = vec4(1.0);
uniform sampler2D albedo_texture : source_color, hint_default_white, filter_linear_mipmap, repeat_enable;
// These three control only the reflection of the sky; specular 0 with metallic 0 turns it off.
uniform float metallic : hint_range(0.0, 1.0) = 0.0;
uniform float roughness : hint_range(0.0, 1.0) = 0.5;
uniform float specular : hint_range(0.0, 1.0) = 0.0;
group_uniforms;

#include "res://assets/materials/toon_lighting.gdshaderinc"

void fragment() {
	ALBEDO = albedo.rgb * texture(albedo_texture, UV).rgb;
	METALLIC = metallic;
	ROUGHNESS = roughness;
	SPECULAR = specular;
	AO = sky_exposure(normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz));
}
