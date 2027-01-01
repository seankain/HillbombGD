// Cel-shaded skateboard wheel with a print on both sides, without which one could not see it spin. The
// print lies in polar coordinates about the axle, the z axis of the mesh. See docs/main-menu.md.
shader_type spatial;

group_uniforms surface;
uniform vec3 urethane : source_color = vec3(1.0, 0.80, 0.10);
uniform vec3 ink : source_color = vec3(0.13, 0.13, 0.15);
// Radius of the tread, in units of the mesh.
uniform float tread_radius = 0.01173;
// Angle through which the wheel turned during the frame, radians. It smears the print, as a camera would.
uniform float sweep = 0.0;
group_uniforms;

#include "res://assets/materials/toon_lighting.gdshaderinc"

const int SAMPLES = 12;
const float INNER = 0.49; // of the tread radius, edges of the print
const float OUTER = 0.90;
const float BLADES = 3.0;

varying vec3 place;

void vertex() {
	place = VERTEX;
}

// 1 on the print, which is a fan of blades that are swept back toward the rim; pixel is the width of one.
float print(float radius, float angle, float pixel) {
	float along = (radius - INNER) / (OUTER - INNER);
	float turn = fract(BLADES * angle / TAU + 0.55 * along * along) - 0.5;
	float half_width = mix(0.33, 0.10, along);
	float gap = (half_width - abs(turn)) * radius * TAU / BLADES;
	float band = min(radius - INNER, OUTER - radius);
	return smoothstep(-0.5, 0.5, min(gap, band) / pixel);
}

void fragment() {
	float radius = length(place.xy) / tread_radius;
	float angle = atan(place.y, place.x);
	float pixel = max(fwidth(radius), 1e-4);
	float cover = 0.0;
	for (int i = 0; i < SAMPLES; i++) {
		cover += print(radius, angle + sweep * ((float(i) + 0.5) / float(SAMPLES) - 0.5), pixel);
	}
	ALBEDO = mix(urethane, ink, cover / float(SAMPLES));
	SPECULAR = 0.0;
	AO = sky_exposure(normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz));
}
