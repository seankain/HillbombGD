"""Bakes the level's HDR sky from the painted panorama sky_23_2k.png.

The painting has no sun, and its clouds span a narrow range of light greys. The
bake keeps the painted shapes and replaces the colours: the tone of each cloud
pixel selects one of four colours from shadow to lit top, the open sky becomes a
gradient, and a sun with a halo, sunlit cloud edges and cloud tops brighter than
display white are added. The result is a linear equirectangular EXR for
hdri_sky.gdshader. The view down the hill (+Z) is at the image centre.

Edit the constants below and run the script again to change the look, then let
Godot import the file.

Requires numpy, opencv-python and OpenEXR.
Usage: python tools/bake_relit_sky.py [<output.exr>]
"""
import os
import sys

import cv2
import numpy as np
import OpenEXR

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SOURCE = os.path.join(ROOT, "assets/thirdparty/sky_23_2k.png")
OUTPUT = os.path.join(ROOT, "assets/thirdparty/sky_23_relit.exr")
WIDTH = 4096

# Direction to the sun. Its azimuth is that of light_direction in house_paint.gdshader and
# of the Sun light in level.tscn. The painting is turned by YAW (in turns) so that the sun is
# in a gap between the clouds and the tall clouds are down the hill.
SUN_DIRECTION = (0.410, 0.242, 0.880)
YAW = 0.1175
# Enlarges the clouds near the horizon, where the play camera looks. 1 keeps the painting.
HORIZON_ZOOM = 1.45

# Colours in sRGB, 0 to 1.
ZENITH = (0.272, 0.537, 0.865)
MIDDLE = (0.437, 0.748, 0.969)
HORIZON = (0.798, 0.941, 0.978)
BELOW = (0.000, 0.349, 0.584)
CLOUD_DARK = (0.680, 0.767, 0.926)
CLOUD_MID = (0.843, 0.886, 0.978)
CLOUD_LIGHT = (0.991, 0.973, 0.955)
CLOUD_TOP = (1.000, 0.987, 0.945)
RIM = (1.000, 0.969, 0.896)
SUN = (1.000, 0.969, 0.886)

# Linear brightness; 1 is display white.
TOP_ENERGY = 1.35
RIM_ENERGY = 0.8
SUN_ENERGY = 6.0
HALO_ENERGY = 0.5


def linear(color):
	"""Decodes an sRGB colour."""
	color = np.asarray(color, np.float32)
	return np.where(color <= 0.04045, color / 12.92, ((color + 0.055) / 1.055) ** 2.4).astype(np.float32)


def smoothstep(low, high, x):
	t = np.clip((x - low) / (high - low), 0.0, 1.0)
	return t * t * (3.0 - 2.0 * t)


def mix(a, b, t):
	return a + (b - a) * t[..., None]


def wrapped_blur(image, sigma):
	pad = int(4 * sigma) + 1
	image = cv2.copyMakeBorder(image, 0, 0, pad, pad, cv2.BORDER_WRAP)
	return cv2.GaussianBlur(image, (0, 0), sigma)[:, pad:-pad]


def read_painting():
	"""Returns warmth (red minus blue, which separates cloud from sky) and cloud tone."""
	bgr = cv2.imread(SOURCE, cv2.IMREAD_COLOR)
	if bgr is None:
		sys.exit("Cannot read " + SOURCE)
	blue, green, red = np.moveaxis(bgr.astype(np.float32) / 255.0, -1, 0)
	warmth = red - blue
	tone = 0.2126 * red + 0.7152 * green + 0.0722 * blue + 0.7 * warmth
	# Pixels on a cloud's edge are mixed with sky and would read as shadow. They get the mean
	# tone of the solid cloud beside them instead.
	solid = smoothstep(-0.08, -0.02, warmth)
	beside = np.zeros_like(tone)
	weight = np.zeros_like(tone)
	for sigma, share in ((1.5, 1.0), (4.0, 1e-2), (12.0, 1e-4)):
		beside += share * wrapped_blur(tone * solid, sigma)
		weight += share * wrapped_blur(solid, sigma)
	beside /= np.maximum(weight, 1e-9)
	return warmth, beside + (tone - beside) * solid


def sample(image, direction):
	"""Reads a painting channel in the given directions."""
	x, y, z = direction
	height, width = image.shape
	elevation = np.arcsin(np.clip(y, 0.0, 1.0)) / (0.5 * np.pi)
	elevation = elevation * (HORIZON_ZOOM - (HORIZON_ZOOM - 1.0) * elevation)
	# The painting's lowest rows are its horizon line.
	elevation = np.maximum(elevation, 0.012)
	u = np.mod(np.arctan2(x, -z) / (2.0 * np.pi) + YAW, 1.0)
	pad = 4
	padded = cv2.copyMakeBorder(image, 0, 0, pad, pad, cv2.BORDER_WRAP)
	map_x = (u * width - 0.5 + pad).astype(np.float32)
	map_y = ((0.5 - 0.5 * elevation) * height - 0.5).astype(np.float32)
	return cv2.remap(padded, map_x, map_y, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)


def cover(warmth):
	return smoothstep(-0.155, -0.095, warmth)


def bake(width):
	height = width // 2
	longitude = (np.arange(width, dtype=np.float32) + 0.5) / width * 2.0 * np.pi
	colatitude = ((np.arange(height, dtype=np.float32) + 0.5) / height * np.pi)[:, None]
	x = np.sin(colatitude) * np.sin(longitude)
	y = np.broadcast_to(np.cos(colatitude), x.shape)
	z = -np.sin(colatitude) * np.cos(longitude)
	sun = np.asarray(SUN_DIRECTION, np.float32)
	sun = sun / np.linalg.norm(sun)
	toward_sun = x * sun[0] + y * sun[1] + z * sun[2]
	facing = np.maximum(toward_sun, 0.0)

	color = mix(linear(HORIZON), linear(MIDDLE), smoothstep(0.0, 0.28, y))
	color = mix(color, linear(ZENITH), smoothstep(0.2, 0.9, y))
	halo = 0.25 * facing ** 10 + 0.7 * facing ** 120 + 1.5 * facing ** 1200
	color = mix(color, linear(SUN) * 1.3, np.clip(HALO_ENERGY * halo, 0.0, 1.0))
	color += linear(SUN) * SUN_ENERGY * smoothstep(0.99955, 0.9997, toward_sun)[..., None]

	warmth, tone = read_painting()
	cloud = cover(sample(warmth, (x, y, z))) * smoothstep(0.004, 0.02, y)
	tone = sample(tone, (x, y, z))
	shade = mix(linear(CLOUD_DARK), linear(CLOUD_MID), smoothstep(0.625, 0.675, tone))
	shade = mix(shade, linear(CLOUD_LIGHT), smoothstep(0.69, 0.735, tone))
	top = linear(CLOUD_TOP) * (TOP_ENERGY * (1.0 + 0.5 * facing ** 24))[..., None]
	shade = shade + (top - shade) * smoothstep(0.745, 0.80, tone)[..., None]
	# Cloud with open sky beside it on the sun's side is lit on its edge.
	moved = [axis + (sun[i] - axis * toward_sun) * 0.012 for i, axis in enumerate((x, y, z))]
	length = np.sqrt(moved[0] ** 2 + moved[1] ** 2 + moved[2] ** 2)
	open_sky = 1.0 - sample(wrapped_blur(cover(warmth), 2.0), [axis / length for axis in moved])
	rim = smoothstep(0.25, 0.9, open_sky) * np.clip(0.5 + 0.5 * toward_sun, 0.0, 1.0) ** 6
	shade += linear(RIM) * (RIM_ENERGY * rim)[..., None]
	shade *= 1.0 + linear(SUN) * (0.15 * facing ** 40)[..., None]
	color = mix(color, shade, cloud)

	color = mix(color, linear(HORIZON) * 1.05, 0.6 * np.exp(-np.maximum(y, 0.0) * 30.0))
	return mix(color, linear(BELOW), smoothstep(-0.02, -0.06, y))


def compact(image):
	"""Converts to half floats and rounds them to 7 of 10 mantissa bits, which halves the file."""
	bits = np.ascontiguousarray(image, np.float16).view(np.uint16)
	return ((bits + 4) & 0xFFF8).view(np.float16)


def main():
	output = sys.argv[1] if len(sys.argv) > 1 else OUTPUT
	image = bake(WIDTH)
	header = {"compression": OpenEXR.ZIP_COMPRESSION, "type": OpenEXR.scanlineimage}
	OpenEXR.File(header, {"RGB": compact(image)}).write(output)
	print("%s: %d x %d, brightest value %.2f" % (output, image.shape[1], image.shape[0], image.max()))


if __name__ == "__main__":
	main()
