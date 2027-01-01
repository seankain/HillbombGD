"""Draws the faces of the pedestrians as masks for pedestrian_paint.gdshader. See docs/pedestrians.md.

Each channel holds the share of a texel that one colour covers, so that the shader can give every
pedestrian eyes and eyebrows of their own colour:
  red    lashes, pupil and mouth
  green  white of the eye and the highlight in it
  blue   iris
  alpha  eyebrows
The male face is in the left half, the female one in the right half. Each covers the square of the face
that FACES in bake_pedestrian.py gives; the places below are in metres from the middle of it.

Needs: pip install numpy pillow
Usage: python draw_pedestrian_faces.py OUT.png
"""

import sys

import numpy as np
from PIL import Image

SIZE = 256  # texels, of a face
SIDE = 0.18  # m, as in FACES
SAMPLES = 8  # per texel and axis

# Eye: middle, half the width, heights of the upper and the lower lid, thickness of the lashes and how
# far they reach over the outer corner. Iris: half the width and the height. Eyebrow: height over the
# eye, thickness, and by how much its outer end is lower than the inner one. Mouth: height, half the
# width, thickness, how far the corners rise.
STYLES = (
    {"eye": (0.033, 0.014), "width": 0.0175, "lids": (0.0105, 0.0080), "lashes": (0.0045, 0.002), "iris": (0.0090, 0.0115),
     "brow": (0.0215, 0.0060, -0.0015), "mouth": (-0.051, 0.0145, 0.0026, 0.0015)},
    {"eye": (0.033, 0.013), "width": 0.0175, "lids": (0.0145, 0.0115), "lashes": (0.0050, 0.006), "iris": (0.0105, 0.0150),
     "brow": (0.0260, 0.0032, 0.0010), "mouth": (-0.044, 0.0095, 0.0024, 0.0025)},
)


def draw(style):
    """Masks of a face, as SIZE x SIZE x 4 shares."""
    count = SIZE * SAMPLES
    line = (np.arange(count) + 0.5) / count - 0.5
    x, y = np.meshgrid(line * SIDE, -line * SIDE)
    side = np.abs(x)  # Both halves of the face are alike.

    half = style["width"]
    upper, lower = style["lids"]
    thickness, flick = style["lashes"]
    u, v = side - style["eye"][0], y - style["eye"][1]  # from the middle of the eye, u to the outside
    along = np.clip(np.abs(u) / half, 0.0, 1.0)
    lid = upper * (1.0 - along**2.2)
    opening = (np.abs(u) < half) & (v < lid) & (v > -lower * (1.0 - along**2.6))

    # The lashes get thicker to the outside and end in a tip beyond the corner.
    out = np.clip((u + half) / (2.0 * half), 0.0, 1.0)
    lashes = (np.abs(u) < half) & (v >= lid) & (v < lid + thickness * (0.45 + 0.75 * out))
    beyond = (u - half) / flick
    tip = (beyond >= 0.0) & (beyond < 1.0)
    lashes |= tip & (v > 0.35 * flick * beyond) & (v < 1.2 * thickness * (1.0 - beyond) + 0.35 * flick * beyond + 0.0004)

    wide, high = style["iris"]
    iris = ((u / wide) ** 2 + (v / high) ** 2 < 1.0) & opening
    pupil = ((u / (0.45 * wide)) ** 2 + (v / (0.5 * high)) ** 2 < 1.0) & opening
    # The light comes from one side, so the highlight does not mirror.
    highlight = ((u * np.sign(x) + 0.35 * wide) / (0.30 * wide)) ** 2 + ((v - 0.40 * high) / (0.25 * high)) ** 2 < 1.0
    highlight &= opening

    height, weight, drop = style["brow"]
    w = u / (1.1 * half)
    middle = height + 0.0025 * (1.0 - w**2) - drop * w
    brow = (np.abs(w) < 1.0) & (np.abs(v - middle) < 0.5 * weight * (1.0 - 0.55 * np.clip(w, 0.0, 1.0)))

    level, reach, weight, rise = style["mouth"]
    m = side / reach
    mouth = (m < 1.0) & (np.abs(y - level - rise * m**2) < 0.5 * weight * (1.0 - 0.5 * m**2))

    dark = (lashes | (pupil & ~highlight)) | mouth
    colour = iris & ~pupil & ~highlight
    white = opening & ~dark & ~colour
    masks = np.stack((dark, white, colour, brow & ~lashes), axis=2).astype(float)
    return masks.reshape(SIZE, SAMPLES, SIZE, SAMPLES, 4).mean(axis=(1, 3))


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    faces = np.concatenate([draw(style) for style in STYLES], axis=1)
    Image.fromarray(np.round(faces * 255.0).astype(np.uint8), "RGBA").save(sys.argv[1], optimize=True)


if __name__ == "__main__":
    main()
