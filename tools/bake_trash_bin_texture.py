"""Bakes the texture of the blue trash bin from that of the green recycling bin. See docs/obstacles.md.

TrashBin.tscn has the model of the recycling bin. The bake paints over the recycling symbols on the sides
and the drawings on the label of the lid, and turns the greens to blue. In OKLab only their hue changes, so
that the painted light and shade stay. The wheels, the handle and the number on the front keep their colours.

Edit HUE_TURN and CHROMA and run the script again for a bin of another colour, then let Godot import the file.

Requires numpy and opencv-python.
Usage: python tools/bake_trash_bin_texture.py [<output.png>]
"""
import os
import sys

import cv2
import numpy as np

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../assets/models/Environment/Obstacles")
SOURCE = os.path.join(FOLDER, "recycling_bin_0.png")
OUTPUT = os.path.join(FOLDER, "trash_bin_0.png")

HUE_TURN = 112.0  # degrees, from the green to the blue
CHROMA = 1.15  # of that of the green, as far as the display can show it
# Hues that turn, degrees. Up to the second pair the turn fades out: these are the edges to the dark parts.
GREENS = (110.0, 170.0)
FADE = (95.0, 205.0)

# Corners of the areas with the marks, pixels: the symbols on the two sides, and the label within its frame.
SYMBOLS = [
	[(1632, 1262), (1782, 1262), (1782, 1400), (1632, 1400)],
	[(806, 1712), (950, 1712), (950, 1856), (806, 1856)],
]
LABEL = [(1841, 1660), (1919, 1660), (1928, 1950), (1850, 1950)]
MARK_CONTRAST = 14  # Difference to the middle colour of the area, 0 to 255, from which a pixel is a mark.
MARK_MARGIN = 4  # pixels round a mark that are painted over too

TO_LMS = np.array([[0.4122214708, 0.5363325363, 0.0514459929], [0.2119034982, 0.6806995451, 0.1073969566],
	[0.0883024619, 0.2817188376, 0.6299787005]])
TO_LAB = np.array([[0.2104542553, 0.7936177850, -0.0040720468], [1.9779984951, -2.4285922050, 0.4505937099],
	[0.0259040371, 0.7827717662, -0.8086757660]])


def to_oklab(rgb):
	linear = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
	return np.cbrt(linear @ TO_LMS.T) @ TO_LAB.T


def to_linear(lab):
	return (lab @ np.linalg.inv(TO_LAB).T) ** 3 @ np.linalg.inv(TO_LMS).T


def to_srgb(linear):
	linear = np.clip(linear, 0.0, 1.0)
	return np.where(linear <= 0.0031308, linear * 12.92, 1.055 * linear ** (1.0 / 2.4) - 0.055)


def paint_over(image, corners):
	"""Fills the marks in an area from the colours round them."""
	area = np.zeros(image.shape[:2], np.uint8)
	cv2.fillPoly(area, [np.array(corners, np.int32)], 255)
	middle = np.median(image[area > 0], axis=0)
	marks = (np.abs(image.astype(float) - middle).max(axis=2) > MARK_CONTRAST).astype(np.uint8) * area
	marks = cv2.dilate(marks, np.ones((2 * MARK_MARGIN + 1, 2 * MARK_MARGIN + 1), np.uint8)) & area
	return cv2.inpaint(image, marks, 5, cv2.INPAINT_TELEA)


def turn_greens(rgb):
	lab = to_oklab(rgb)
	hue = np.degrees(np.arctan2(lab[..., 2], lab[..., 1])) % 360.0
	share = np.interp(hue, (FADE[0], GREENS[0], GREENS[1], FADE[1]), (0.0, 1.0, 1.0, 0.0))
	angle = np.radians(hue + share * HUE_TURN)
	chroma = np.hypot(lab[..., 1], lab[..., 2]) * (1.0 + share * (CHROMA - 1.0))
	direction = np.stack((np.zeros_like(angle), np.cos(angle), np.sin(angle)), axis=-1)
	grey = lab * (1.0, 0.0, 0.0)

	# The largest chroma up to the wanted one that the display can show, by bisection.
	low, high = np.zeros_like(chroma), chroma
	for _ in range(12):
		tried = 0.5 * (low + high)
		linear = to_linear(grey + tried[..., None] * direction)
		shown = ((linear >= 0.0) & (linear <= 1.0)).all(axis=-1)
		low, high = np.where(shown, tried, low), np.where(shown, high, tried)
	turned = to_srgb(to_linear(grey + low[..., None] * direction))
	return np.where(share[..., None] > 0.0, turned, rgb)


def main():
	image = cv2.imread(SOURCE)
	for corners in [*SYMBOLS, LABEL]:
		image = paint_over(image, corners)
	rgb = image[..., ::-1] / 255.0
	result = np.concatenate([turn_greens(rows) for rows in np.array_split(rgb, 16)])
	output = sys.argv[1] if len(sys.argv) > 1 else OUTPUT
	cv2.imwrite(output, np.round(result[..., ::-1] * 255.0).astype(np.uint8), [cv2.IMWRITE_PNG_COMPRESSION, 9])


if __name__ == "__main__":
	main()
