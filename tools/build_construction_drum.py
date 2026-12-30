"""Builds the construction drum: a barrel in orange and white bands on a black rubber ring. See docs/obstacles.md.

The model has no texture. Each face takes its colour from one cell of assets/materials/house_palette.png
and has one normal. It has its real size in metres and the origin on the ground below its middle.

Edit the constants and run the script again for a drum of another shape, then let Godot import the file.

Needs Blender's Python module: pip install bpy
Usage: python tools/build_construction_drum.py [OUT.glb]
"""

import math
import os
import sys

import bpy  # First: it provides bmesh and mathutils.
import bmesh

from bake_prop import export
from bake_vehicle import build_body, find_facets

OUTPUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      "../assets/models/Environment/Obstacles/construction_drum.glb")

ORANGE, WHITE, BLACK = "paint", "headlight", "trim"  # in PALETTE, as in bake_prop.py

SIDES = 12
RING_RADIUS = 0.39  # m, to the corners, as are all radii
RING_HEIGHT = 0.07  # m
# The bands of the barrel, from the ring up: colour and height in m.
BANDS = [(ORANGE, 0.27), (WHITE, 0.20), (ORANGE, 0.20), (WHITE, 0.20), (ORANGE, 0.16)]
BOTTOM_RADIUS = 0.32  # m, of the barrel
TOP_RADIUS = 0.25  # m
STEP = 0.012  # m, by which each band is set back from the one below it
BEVEL = 0.025  # m, round the lid
HANDLE_HEIGHT = 0.10  # m above the lid
HANDLE_DEPTH = 0.05  # m
HANDLE_OUTER = (0.12, 0.09)  # m, from the middle to the outside, at the lid and at the top
HANDLE_INNER = (0.08, 0.055)  # m, the same for the opening
HANDLE_BAR = 0.035  # m, height of the bar over the opening


def build_profile():
    """The outline from the ground up: radius, height, and the colour of the surface below the point."""
    points = [(RING_RADIUS, 0.0, None), (RING_RADIUS, RING_HEIGHT, BLACK)]
    height = RING_HEIGHT
    slope = (BOTTOM_RADIUS - TOP_RADIUS - STEP * (len(BANDS) - 1)) / sum(h for _, h in BANDS)
    radius = BOTTOM_RADIUS
    below = BLACK
    for colour, band_height in BANDS:
        points.append((radius, height, below))  # The ledge belongs to what is below it.
        height += band_height
        radius -= slope * band_height
        points.append((radius, height, colour))
        radius -= STEP
        below = colour
    radius, height, colour = points.pop()
    points += [(radius, height - BEVEL, colour), (radius - BEVEL, height, colour)]
    return points


def add_barrel(mesh, parts, profile):
    rings = [[mesh.verts.new((r * math.cos(math.tau * (i + 0.5) / SIDES), r * math.sin(math.tau * (i + 0.5) / SIDES), z))
              for i in range(SIDES)] for r, z, _ in profile]
    for lower, upper, (_, _, colour) in zip(rings, rings[1:], profile[1:]):
        for i in range(SIDES):
            j = (i + 1) % SIDES
            parts[mesh.faces.new((lower[i], lower[j], upper[j], upper[i]))] = colour
    parts[mesh.faces.new(rings[-1])] = profile[-1][2]
    parts[mesh.faces.new(reversed(rings[0]))] = profile[1][2]


def add_handle(mesh, parts, lid):
    """An arch over the lid, open below, where it stands on the lid."""
    top = lid + HANDLE_HEIGHT
    outer = [(-HANDLE_OUTER[0], lid), (-HANDLE_OUTER[1], top), (HANDLE_OUTER[1], top), (HANDLE_OUTER[0], lid)]
    inner = [(-HANDLE_INNER[0], lid), (-HANDLE_INNER[1], top - HANDLE_BAR), (HANDLE_INNER[1], top - HANDLE_BAR), (HANDLE_INNER[0], lid)]
    front, back = ([[mesh.verts.new((x, y, z)) for x, z in outline] for outline in (outer, inner)]
                   for y in (-0.5 * HANDLE_DEPTH, 0.5 * HANDLE_DEPTH))
    for i in range(3):
        # Counter-clockwise from outside: front, back, outer and inner side.
        for corners in ((front[0][i], front[1][i], front[1][i + 1], front[0][i + 1]),
                        (back[0][i], back[0][i + 1], back[1][i + 1], back[1][i]),
                        (front[0][i], front[0][i + 1], back[0][i + 1], back[0][i]),
                        (front[1][i + 1], front[1][i], back[1][i], back[1][i + 1])):
            parts[mesh.faces.new(corners)] = ORANGE


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bmesh.new()
    mesh.loops.layers.uv.new("UVMap")
    parts = {}
    profile = build_profile()
    add_barrel(mesh, parts, profile)
    add_handle(mesh, parts, profile[-1][1])
    mesh.normal_update()

    # Half the angle between two sides, so that each of them is a facet of its own.
    body = build_body(mesh, find_facets(mesh, parts, math.pi / SIDES))
    output = sys.argv[1] if len(sys.argv) > 1 else OUTPUT
    export(body, "ConstructionDrum", output)
    body.calc_loop_triangles()
    size = [max(v.co[i] for v in body.vertices) - min(v.co[i] for v in body.vertices) for i in range(3)]
    print(f"{output}: {len(body.loop_triangles)} triangles, {size[0]:.3f} x {size[1]:.3f} x {size[2]:.3f} m")


if __name__ == "__main__":
    main()
