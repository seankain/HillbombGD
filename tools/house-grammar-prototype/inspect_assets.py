"""Measurements behind docs/procedural-houses-design.md.

Usage (from the repository root):
  python3 tools/house-grammar-prototype/inspect_assets.py bounds <file.glb>...
      Per mesh node: triangles, materials and bounds in GLB scene space.
  python3 tools/house-grammar-prototype/inspect_assets.py uv <file.glb>...
      Per primitive: 8x8 palette cells referenced by TEXCOORD_0 and the UV
      range inside the cell.
  python3 tools/house-grammar-prototype/inspect_assets.py palette <palette.png>
      Checks that every palette cell is a vertical gradient and prints the
      colour at each cell centre and at the UV point of the cube and bay.
      Needs Pillow.
  python3 tools/house-grammar-prototype/inspect_assets.py surfaces
      Mesh surfaces of the houses placed in assets/Scenes/HillChunk.tscn.
"""
import json
import math
import re
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

COMPONENT = {5126: ('f', 4), 5123: ('H', 2), 5125: ('I', 4), 5121: ('B', 1)}
WIDTH = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


def load_glb(path):
    data = Path(path).read_bytes()
    magic, _, length = struct.unpack_from('<4sII', data, 0)
    if magic != b'glTF':
        raise ValueError(f'{path} is not a binary glTF file')
    off, js, binary = 12, None, None
    while off < length:
        clen, ctype = struct.unpack_from('<I4s', data, off)
        off += 8
        chunk = data[off:off + clen]
        off += clen
        if ctype == b'JSON':
            js = json.loads(chunk)
        elif ctype == b'BIN\x00':
            binary = chunk
    return js, binary


def read_accessor(js, binary, index):
    acc = js['accessors'][index]
    view = js['bufferViews'][acc['bufferView']]
    fmt, size = COMPONENT[acc['componentType']]
    n = WIDTH[acc['type']]
    stride = view.get('byteStride', size * n)
    base = view.get('byteOffset', 0) + acc.get('byteOffset', 0)
    return [struct.unpack_from('<' + fmt * n, binary, base + k * stride) for k in range(acc['count'])]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def node_matrix(node):
    if 'matrix' in node:
        m = node['matrix']
        return [[m[c * 4 + r] for c in range(4)] for r in range(4)]
    tx, ty, tz = node.get('translation', [0, 0, 0])
    x, y, z, w = node.get('rotation', [0, 0, 0, 1])
    sx, sy, sz = node.get('scale', [1, 1, 1])
    r = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    s = (sx, sy, sz)
    return [[r[0][0] * s[0], r[0][1] * s[1], r[0][2] * s[2], tx],
            [r[1][0] * s[0], r[1][1] * s[1], r[1][2] * s[2], ty],
            [r[2][0] * s[0], r[2][1] * s[1], r[2][2] * s[2], tz],
            [0, 0, 0, 1]]


def cmd_bounds(paths):
    for path in paths:
        js, _ = load_glb(path)
        print('=====', path)
        meshes, nodes, accessors = js.get('meshes', []), js.get('nodes', []), js.get('accessors', [])
        materials = js.get('materials', [])
        total_min, total_max = [math.inf] * 3, [-math.inf] * 3

        def walk(index, parent, depth):
            node = nodes[index]
            m = mat_mul(parent, node_matrix(node))
            if 'mesh' in node:
                mesh = meshes[node['mesh']]
                lo, hi, tris, mats = [math.inf] * 3, [-math.inf] * 3, 0, []
                for prim in mesh['primitives']:
                    acc = accessors[prim['attributes']['POSITION']]
                    lo = [min(a, b) for a, b in zip(lo, acc['min'])]
                    hi = [max(a, b) for a, b in zip(hi, acc['max'])]
                    count = accessors[prim['indices']]['count'] if 'indices' in prim else acc['count']
                    tris += count // 3
                    mats.append(materials[prim['material']].get('name') if 'material' in prim else None)
                corners = [[(hi if i & 1 else lo)[0], (hi if i & 2 else lo)[1], (hi if i & 4 else lo)[2], 1] for i in range(8)]
                world = [[sum(m[r][k] * c[k] for k in range(4)) for r in range(3)] for c in corners]
                wmin = [min(p[a] for p in world) for a in range(3)]
                wmax = [max(p[a] for p in world) for a in range(3)]
                for a in range(3):
                    total_min[a] = min(total_min[a], wmin[a])
                    total_max[a] = max(total_max[a], wmax[a])
                fmt = lambda v: '[' + ', '.join(f'{x:.3f}' for x in v) + ']'
                print(f"{'  ' * depth}node '{node.get('name')}' mesh '{mesh.get('name')}' surfaces {len(mesh['primitives'])} tris {tris} materials {mats}")
                print(f"{'  ' * depth}   scene min {fmt(wmin)} max {fmt(wmax)}")
            for child in node.get('children', []):
                walk(child, m, depth + 1)

        identity = [[1 if r == c else 0 for c in range(4)] for r in range(4)]
        for root in js['scenes'][js.get('scene', 0)]['nodes']:
            walk(root, identity, 0)
        print('overall min', [round(v, 3) for v in total_min], 'max', [round(v, 3) for v in total_max])


def cmd_uv(paths):
    for path in paths:
        js, binary = load_glb(path)
        print('=====', path)
        for mesh in js['meshes']:
            for i, prim in enumerate(mesh['primitives']):
                material = js['materials'][prim['material']] if 'material' in prim else {}
                textured = 'baseColorTexture' in material.get('pbrMetallicRoughness', {})
                if 'TEXCOORD_0' not in prim['attributes']:
                    print(f"mesh '{mesh['name']}' primitive {i}: no UVs")
                    continue
                uv = read_accessor(js, binary, prim['attributes']['TEXCOORD_0'])
                cells = {}
                for u, v in uv:
                    cells[(math.floor(u * 8), math.floor(v * 8))] = cells.get((math.floor(u * 8), math.floor(v * 8)), 0) + 1
                fu = [u * 8 - math.floor(u * 8) for u, _ in uv]
                fv = [v * 8 - math.floor(v * 8) for _, v in uv]
                print(f"mesh '{mesh['name']}' primitive {i} material '{material.get('name')}' textured {textured}")
                print(f"   cells (col,row) -> vertices: {dict(sorted(cells.items()))}")
                print(f"   in-cell u [{min(fu):.3f}, {max(fu):.3f}] v [{min(fv):.3f}, {max(fv):.3f}]")


def cmd_palette(path):
    from PIL import Image
    im = Image.open(path).convert('RGB')
    if im.size != (256, 256):
        raise ValueError(f'expected 256x256, got {im.size}')
    lum = lambda p: 0.2126 * p[0] + 0.7152 * p[1] + 0.0722 * p[2]
    uniform_rows = monotone = 0
    for r in range(8):
        for c in range(8):
            x0, y0 = c * 32, r * 32
            uniform_rows += all(len({im.getpixel((x0 + x, y0 + y)) for x in range(32)}) == 1 for y in range(32))
            column = [lum(im.getpixel((x0 + 16, y0 + y))) for y in range(32)]
            monotone += all(column[i] >= column[i + 1] for i in range(31))
    print(f'cells whose rows are uniform: {uniform_rows}/64')
    print(f'cells whose luminance does not increase from top to bottom: {monotone}/64')
    print('cell centre colours, rows 0..7 (columns 0..7):')
    for r in range(8):
        print(f'  row {r}: ' + ' '.join('#%02x%02x%02x' % im.getpixel((c * 32 + 16, r * 32 + 16)) for c in range(8)))
    # default_cube.glb and single_bay.glb map every vertex to in-cell (0.021, 0.018)
    # and (0.026, 0.031) of cell (3,4); both fall on the cell's top-left texel.
    for name, (u, v) in (('default_cube', (0.021, 0.018)), ('single_bay', (0.026, 0.031))):
        px = (3 * 32 + int(u * 32), 4 * 32 + int(v * 32))
        print(f'cell (3,4) at the {name} UV point, pixel {px}: {im.getpixel(px)}')
    print(f'cell (3,4) at the cell centre: {im.getpixel((3 * 32 + 16, 4 * 32 + 16))}')


def scene_surfaces(path):
    """(surfaces, triangles) of the GLB and scene instances inside a .tscn."""
    text = path.read_text()
    resources = {m.group(2): REPO / m.group(1) for m in re.finditer(
        r'\[ext_resource type="PackedScene"[^\]]*path="res://([^"]+)" id="([^"]+)"\]', text)}
    surfaces = triangles = 0
    for m in re.finditer(r'\[node name="[^"]+"[^\]]*instance=ExtResource\("([^"]+)"\)\]', text):
        target = resources.get(m.group(1))
        if target is not None:
            s, t = surfaces_of(target)
            surfaces += s
            triangles += t
    return surfaces, triangles


def surfaces_of(path):
    """(surfaces, triangles) of a .glb or .tscn; CSG nodes are not counted."""
    if path.suffix == '.glb':
        js, _ = load_glb(path)
        accessors = js.get('accessors', [])
        surfaces = triangles = 0
        for node in js.get('nodes', []):
            if 'mesh' not in node:
                continue
            for prim in js['meshes'][node['mesh']]['primitives']:
                surfaces += 1
                count = accessors[prim['indices']]['count'] if 'indices' in prim else accessors[prim['attributes']['POSITION']]['count']
                triangles += count // 3
        return surfaces, triangles
    if path.suffix == '.tscn':
        return scene_surfaces(path)
    return 0, 0


def cmd_surfaces():
    chunk = REPO / 'assets/Scenes/HillChunk.tscn'
    text = chunk.read_text()
    resources = {m.group(2): REPO / m.group(1) for m in re.finditer(
        r'\[ext_resource type="PackedScene"[^\]]*path="res://([^"]+)" id="([^"]+)"\]', text)}
    total_surfaces = total_triangles = count = 0
    for m in re.finditer(r'\[node name="((?:sf_house|house|House)\w*)"[^\]]*instance=ExtResource\("([^"]+)"\)\]', text):
        target = resources[m.group(2)]
        s, t = surfaces_of(target)
        total_surfaces += s
        total_triangles += t
        count += 1
        print(f'{m.group(1):10s} {target.relative_to(REPO)}: {s} surfaces, {t} triangles')
    print(f'house instances: {count}, mesh surfaces: {total_surfaces}, triangles: {total_triangles} (CSG nodes not counted)')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    command, args = sys.argv[1], sys.argv[2:]
    if command == 'bounds':
        cmd_bounds(args)
    elif command == 'uv':
        cmd_uv(args)
    elif command == 'palette':
        cmd_palette(args[0])
    elif command == 'surfaces':
        cmd_surfaces()
    else:
        print(__doc__)
        sys.exit(1)
