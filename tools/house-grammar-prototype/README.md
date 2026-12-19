# House grammar prototype

This is the reference implementation of the facade grammar described in `docs/procedural-houses-design.md`. It is not part of the game build: the `.gdignore` file keeps Godot from importing this folder, and it contains no C# files.

The planned C# `HouseGenerator` is a port of `grammar.js`. The prototype provides the reference values, invariants and figures that the port is checked against.

## Requirements

- Node.js 18 or later.
- Python 3 for `inspect_assets.py`, plus Pillow for its `palette` command.
- Playwright with Chromium, for `shoot.mjs` only. Playwright is not a dependency of this folder: set `PLAYWRIGHT_MODULE` to the path of an installed `playwright` package, or install one where Node can find it.

```bash
npm install
```

## Commands

| Command | Output |
|---|---|
| `npm run check` | Invariant violations, distributions, determinism and RNG reference values for 8 lot types. The `N` environment variable sets the seeds per lot (default 5000). Exits with code 1 if any invariant is violated. |
| `npm run stats` | Instances per piece, triangles and collision boxes per chunk for the planned HillChunk layout. The `RUNS` environment variable sets the run count (default 500). |
| `npm run serve` | Serves `render.html` at `http://127.0.0.1:8765/proto/render.html?view=street`; the `PORT` environment variable changes the port. |
| `node shoot.mjs out.png "<query>" [width] [height]` | Renders a view to PNG; requires the server. |
| `python3 inspect_assets.py bounds\|uv\|palette\|surfaces` | The asset measurements cited in the design document. Run it from the repository root; the docstring describes the arguments. |

## Views

All views accept `seed` (run seed), `w` and `h`.

| `view=` | Content | Parameters |
|---|---|---|
| `street` | HillChunk layout: 12 lots of 8 m per side on the 17° section | `camz`, `camx` |
| `elevation` | Row of lots on a grade, orthographic | `widths` (comma-separated), `grade` |
| `row` | The same row in perspective | `widths`, `grade` |
| `grid` | Flat lots of 8 to 18 m | — |
| `diagram` | One lot with the grammar's reference lines | `width`, `grade`, `lotseed` |
| `catalog` | Each piece with its adapter, against a wall at z = 0, with measured bounds | — |

The renders use a directional light so they are easy to read. The game level has no light nodes.

## Figures in the design document

Each figure was rendered at the size shown, then converted to JPEG: quality 92 for the diagram, 88 for the others.

| File in `docs/images/procedural-houses/` | Query | Size |
|---|---|---|
| `street-preview.jpg` | `view=street&seed=7` | 1600 × 900 |
| `facade-diagram.jpg` | `view=diagram&width=11&grade=17&lotseed=4238501877` | 1600 × 900 |
| `slope-elevation.jpg` | `view=elevation&seed=7` | 1600 × 700 |
| `slope-row.jpg` | `view=row&seed=7` | 1600 × 900 |
| `flat-variants.jpg` | `view=grid&seed=7`, cropped to rows 240 to 640 | 1600 × 900 |

## Files

| File | Purpose |
|---|---|
| `grammar.js` | PRNG, archetypes, paint schemes, `generateHouse`, `tileMassing`, `checkBlueprint` |
| `check.mjs` | Runs the grammar over many seeds and lot types |
| `chunkstats.mjs` | Per-chunk statistics for the planned lot layout |
| `render.html` | three.js renderer for the real GLB pieces |
| `serve.mjs` | Static server for `render.html` and the repository's GLB files |
| `shoot.mjs` | Headless PNG capture |
| `inspect_assets.py` | GLB bounds, UV cells, palette structure, current house surface count |
