// Blurs the picture below it toward the edges of the screen, along the lines on which the street flies
// past, and darkens them: tunnel vision at high speed. SpeedBlur sets the strength and the two points
// between which the picture stays sharp. See docs/speed-feel.md.
shader_type canvas_item;
render_mode unshaded;

uniform sampler2D screen_texture : hint_screen_texture, filter_linear_mipmap, repeat_disable;

// 0 leaves the picture as it is.
uniform float strength : hint_range(0.0, 1.0) = 0.0;
// The point toward which the board moves, and the board, from 0 to 1 across the screen.
uniform vec2 ahead = vec2(0.5, 0.54);
uniform vec2 board = vec2(0.5, 0.83);
// Distance from the line between these two up to which the picture is sharp, and from which on it is
// blurred most, in screen heights.
uniform float sharp_radius : hint_range(0.0, 2.0) = 0.2;
uniform float blurred_radius : hint_range(0.0, 2.0) = 0.8;
// Length of the streaks as a share of the distance to the point ahead.
uniform float streak : hint_range(0.0, 0.5) = 0.15;
uniform float darkening : hint_range(0.0, 1.0) = 0.3;

const int SAMPLES = 12;

void fragment() {
	vec2 aspect = vec2(SCREEN_PIXEL_SIZE.y / SCREEN_PIXEL_SIZE.x, 1.0);
	vec2 from_board = (SCREEN_UV - board) * aspect;
	vec2 to_ahead = (ahead - board) * aspect;
	float along = clamp(dot(from_board, to_ahead) / max(dot(to_ahead, to_ahead), 0.0001), 0.0, 1.0);
	float amount = strength * smoothstep(sharp_radius, blurred_radius, distance(from_board, along * to_ahead));
	if (amount < 0.002) {
		discard;
	}

	// The samples reach from the pixel toward the point ahead. Each reads the mipmap whose texels are as
	// large as the gap between two samples, so that they merge into a streak instead of single images.
	vec2 reach = (ahead - SCREEN_UV) * streak * amount;
	float gap = length(reach / SCREEN_PIXEL_SIZE) / float(SAMPLES);
	float lod = log2(max(gap, 1.0));
	vec3 sum = vec3(0.0);
	for (int i = 0; i < SAMPLES; i++) {
		sum += textureLod(screen_texture, SCREEN_UV + reach * (float(i) + 0.5) / float(SAMPLES), lod).rgb;
	}

	COLOR = vec4(sum / float(SAMPLES) * (1.0 - darkening * amount), 1.0);
}
