// Cel-shaded skateboard wheel with the textures of its model. While the wheel turns, its print is smeared
// over the angle of the frame, as a camera would show it. See docs/main-menu.md.
shader_type spatial;

group_uniforms surface;
uniform sampler2D albedo_texture : source_color, filter_linear_mipmap, repeat_disable;
uniform sampler2D normal_texture : hint_normal, filter_linear_mipmap, repeat_disable;
// The side with the print is an ellipse in the textures, with the axle in its centre.
uniform vec2 print_centre = vec2(0.5);
uniform vec2 print_radii = vec2(0.5);
// Angle through which the wheel turned during the frame, radians.
uniform float sweep = 0.0;
group_uniforms;

#include "res://assets/materials/toon_lighting.gdshaderinc"

const float SAMPLE_STEP = 0.02; // radians, narrower than the strokes of the print
const int MOST_SAMPLES = 50;

void fragment() {
	// Place on the side with the print, whose edge is at 1. The margin is for the pixels that the edge cuts.
	vec2 place = (UV - print_centre) / print_radii;
	float radius = length(place);
	float turn = 0.0;
	// The tread and the bore lie side by side in the texture. Mipmaps would mix their colours at the seams.
	float mipmaps = 0.0;
	if (radius < 1.05) {
		place *= min(1.0, 0.985 / radius); // the last texels at the edge are black in places
		turn = sweep;
		mipmaps = 1.0;
	}
	vec2 right = dFdx(UV);
	vec2 down = dFdy(UV);
	vec3 color = vec3(0.0);
	vec3 relief = vec3(0.0);
	int samples = clamp(int(ceil(turn / SAMPLE_STEP)), 1, MOST_SAMPLES);
	for (int i = 0; i < samples; i++) {
		float angle = turn * ((float(i) + 0.5) / float(samples) - 0.5);
		vec2 turned = vec2(cos(angle) * place.x - sin(angle) * place.y, sin(angle) * place.x + cos(angle) * place.y);
		vec2 uv = print_centre + print_radii * turned;
		color += textureGrad(albedo_texture, uv, mipmaps * right, mipmaps * down).rgb;
		relief += textureGrad(normal_texture, uv, right, down).rgb;
	}
	ALBEDO = color / float(samples);
	NORMAL_MAP = relief / float(samples);
	SPECULAR = 0.0;
	AO = sky_exposure(normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz));
}
