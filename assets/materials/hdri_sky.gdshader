shader_type sky;

// Shows a linear equirectangular HDRI. PanoramaSkyMaterial renders one too dark in the
// Compatibility renderer, which expects sky shaders to output sRGB-encoded colors.
uniform sampler2D panorama : filter_linear, hint_default_black;

vec3 linear_to_srgb(vec3 color) {
	return mix(1.055 * pow(color, vec3(1.0 / 2.4)) - 0.055, 12.92 * color, lessThan(color, vec3(0.0031308)));
}

void sky() {
	COLOR = texture(panorama, SKY_COORDS).rgb;
#if CURRENT_RENDERER == RENDERER_COMPATIBILITY
	COLOR = linear_to_srgb(COLOR);
#endif
}
