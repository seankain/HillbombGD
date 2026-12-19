// Parametric SF row-house grammar (prototype of the C# HouseGenerator).
// Pure data: no three.js, no Godot. Lot-local frame: +Z toward the street,
// +X along the street, +Y up, origin on the building line at lot center,
// at sidewalk grade. Units: metres.

// ---------------------------------------------------------------- RNG ----
// splitmix32 for seed expansion, xoshiro128** for the stream. 32-bit ops only,
// so the C# port produces identical sequences.
export function hash32(...values) {
	let h = 0x9e3779b9 >>> 0;
	for (const v of values) {
		h = (h ^ (v >>> 0)) >>> 0;
		h = Math.imul(h ^ (h >>> 16), 0x21f0aaad) >>> 0;
		h = Math.imul(h ^ (h >>> 15), 0x735a2d97) >>> 0;
		h = (h ^ (h >>> 15)) >>> 0;
	}
	return h >>> 0;
}

function splitmix32(state) {
	state = (state + 0x9e3779b9) >>> 0;
	let z = state;
	z = Math.imul(z ^ (z >>> 16), 0x85ebca6b) >>> 0;
	z = Math.imul(z ^ (z >>> 13), 0xc2b2ae35) >>> 0;
	z = (z ^ (z >>> 16)) >>> 0;
	return [state, z];
}

export class HouseRandom {
	constructor(seed) {
		let st = seed >>> 0;
		this.s = new Uint32Array(4);
		for (let i = 0; i < 4; i++) {
			let z;
			[st, z] = splitmix32(st);
			this.s[i] = z;
		}
	}
	nextU32() {
		const s = this.s;
		const rotl = (x, k) => ((x << k) | (x >>> (32 - k))) >>> 0;
		const result = Math.imul(rotl(Math.imul(s[1], 5) >>> 0, 7), 9) >>> 0;
		const t = (s[1] << 9) >>> 0;
		s[2] ^= s[0]; s[3] ^= s[1]; s[1] ^= s[2]; s[0] ^= s[3];
		s[2] ^= t;
		s[3] = rotl(s[3], 11);
		return result;
	}
	float() { return this.nextU32() / 4294967296; }
	range(a, b) { return a + (b - a) * this.float(); }
	int(a, bInclusive) { return a + Math.floor(this.float() * (bInclusive - a + 1)); }
	chance(p) { return this.float() < p; }
	pick(arr) { return arr[Math.floor(this.float() * arr.length)]; }
	weighted(entries) {
		const total = entries.reduce((s, e) => s + e.weight, 0);
		let r = this.float() * total;
		for (const e of entries) {
			r -= e.weight;
			if (r < 0) return e;
		}
		return entries[entries.length - 1];
	}
}

// ---------------------------------------------------- measured modules ----
// Values from the GLB accessors (inspect_assets.py bounds; see the design doc).
export const M = {
	storey: 3.5,          // single_bay height, garage box height, door1 top above threshold
	bayWidth: 4.0,        // single_bay width at the wall line
	bayFront: 2.0,        // single_bay front face width
	bayDepth: 1.0,        // single_bay projection
	windowWidth: 1.1,     // window_1 frame width
	windowSill: 0.8,      // sill above storey floor (as in House1/House4 prefabs)
	doorWidth: 2.0,       // door1 width
	doorBelow: 0.626,     // door1 plinth depth below the landing
	doorHeight: 3.5,      // door1 top above the landing
	doorProjection: 1.546,
	garageWidth: 4.0,     // Garage-col box width
	garageHeight: 3.5,
	dentilLength: 2.0,    // dentil_molding_* segment length
	fireEscapeWidth: 2.9,
	fireEscapePlatform: 3.8, // platform height above fireescape origin
};

// Paint schemes: [body palette cell, trim palette cell] as (col,row) of the
// 8x8 palette. Body cell (3,4) and trim cell (0,0) are what the pieces use.
export const PAINTS = [
	{ name: 'cream', body: [4, 3], trim: [0, 0], weight: 3 },
	{ name: 'sand', body: [2, 4], trim: [0, 0], weight: 2 },
	{ name: 'peach', body: [1, 4], trim: [0, 0], weight: 2 },
	{ name: 'butter', body: [4, 2], trim: [0, 0], weight: 2 },
	{ name: 'sky', body: [0, 1], trim: [0, 0], weight: 2 },
	{ name: 'sage', body: [4, 1], trim: [0, 0], weight: 2 },
	{ name: 'mist', body: [0, 7], trim: [0, 0], weight: 2 },
	{ name: 'grey', body: [2, 0], trim: [0, 0], weight: 2 },
	{ name: 'lilac', body: [4, 5], trim: [0, 0], weight: 1 },
	{ name: 'rose', body: [0, 2], trim: [0, 0], weight: 1 },
	{ name: 'slate', body: [2, 7], trim: [0, 0], weight: 1 },
	{ name: 'navy', body: [3, 1], trim: [0, 0], weight: 1 },
	{ name: 'brick', body: [2, 2], trim: [1, 0], weight: 1 },
	{ name: 'white', body: [0, 0], trim: [3, 0], weight: 1 },
];

// ------------------------------------------------------------ styles ------
// Archetype = facade column template + parameter ranges.
// Each archetype lists facade variants as column sequences, written from the
// downhill end (left end on flat lots). A variant is eligible when the lot is
// at least the sum of its column minimum widths and at most maxWidth.
export const ARCHETYPES = {
	rowHouse: {
		maxWidth: 9.5,
		upperStoreys: [2, 3],
		variants: [['bay', 'entry']],
		garageChance: 0.75,
		parapet: [0.0, 1.2],
		weight: 6,
	},
	twoBayFlats: {
		maxWidth: 13.0,
		upperStoreys: [2, 3],
		variants: [['bay', 'entry', 'bay'], ['bay', 'bay', 'entry']],
		garageChance: 0.6,
		parapet: [0.3, 1.2],
		weight: 3,
	},
	apartment: {
		maxWidth: 20.0,
		upperStoreys: [3, 4],
		variants: [['bay', 'fire', 'entry', 'bay'], ['bay', 'fire', 'entry', 'fire', 'bay']],
		garageChance: 0.0,
		parapet: [0.6, 1.5],
		weight: 2,
	},
};

export const COLUMN_MIN = { bay: M.bayWidth, entry: M.doorWidth + 0.4, fire: M.fireEscapeWidth + 0.3 };

export function variantMinWidth(columns) {
	return columns.reduce((s, k) => s + COLUMN_MIN[k], 0);
}

// -------------------------------------------------------------- lot -------
// lot: { width, depth, gradeDeg (ground rises toward +X when positive), archetypes?, allowGarage? }
export function groundAt(lot, x) {
	return Math.tan(lot.gradeDeg * Math.PI / 180) * x;
}

// Ground range over [x0, x1] (linear grade: extremes at the ends).
function groundRange(lot, x0, x1) {
	const a = groundAt(lot, x0), b = groundAt(lot, x1);
	return [Math.min(a, b), Math.max(a, b)];
}

// --------------------------------------------------------- generator ------
// Piece placement: { id, role, pos:[x,y,z], yaw (radians, about +Y), scale:[sx,sy,sz] }
// applied as T(pos) * R_y(yaw) * S(scale) * Adapter(id). role is 'massing'
// (facade tile), 'parapet' or 'detail'.
// Collider: { kind: 'massing'|'stoop'|'bay', center:[x,y,z], size:[x,y,z] }.
export function generateHouse(lot, seed) {
	if (!(lot.width > 0) || !(lot.depth > 0)) {
		throw new Error(`lot width and depth must be positive: ${lot.width} x ${lot.depth}`);
	}
	const rng = new HouseRandom(seed);
	const W = lot.width;
	const pieces = [];
	const colliders = [];
	const notes = [];

	// 1. Archetype and facade variant: weighted among archetypes with at least
	// one variant that fits the lot width, then uniform among fitting variants.
	const allowed = [];
	for (const [name, a] of Object.entries(ARCHETYPES)) {
		if (lot.archetypes && !lot.archetypes.includes(name)) continue;
		if (W > a.maxWidth) continue;
		const fitting = a.variants.filter(v => variantMinWidth(v) <= W + 1e-6);
		if (fitting.length > 0) allowed.push({ name, a, fitting, weight: a.weight });
	}
	if (allowed.length === 0) {
		throw new Error(`no archetype fits lot width ${W}`);
	}
	const chosen = rng.weighted(allowed);
	const archetype = chosen.name;
	const style = chosen.a;

	// 2. Columns from the downhill end. On flat lots the start side is random.
	const g = Math.tan(lot.gradeDeg * Math.PI / 180);
	const downhillSign = g > 1e-6 ? -1 : (g < -1e-6 ? 1 : (rng.chance(0.5) ? -1 : 1)); // side of the lot that is lowest
	const picked = rng.pick(chosen.fitting);
	const variantIndex = style.variants.indexOf(picked);
	const kinds = picked.slice();
	const minSum = variantMinWidth(kinds);
	const slack = W - minSum;
	// Slack becomes piers: end piers and gaps between columns, random shares.
	const gapCount = kinds.length + 1;
	const shares = Array.from({ length: gapCount }, () => rng.range(0.6, 1.4));
	const shareSum = shares.reduce((s, v) => s + v, 0);
	const gaps = shares.map(s => slack * s / shareSum);
	// Lay out columns from the downhill end toward the uphill end.
	const columns = [];
	let cursor = gaps[0];
	for (let i = 0; i < kinds.length; i++) {
		const width = COLUMN_MIN[kinds[i]];
		const along = cursor + width / 2; // distance from the downhill end
		const x = downhillSign < 0 ? -W / 2 + along : W / 2 - along;
		columns.push({ kind: kinds[i], x, width, index: i });
		cursor += width + gaps[i + 1];
	}

	// 3. Parameters.
	const upper = rng.int(style.upperStoreys[0], style.upperStoreys[1]);
	const parapet = rng.chance(0.25) ? 0 : rng.range(style.parapet[0], style.parapet[1]);
	const depth = lot.depth;
	const paint = rng.weighted(PAINTS);
	const corniceScaleY = rng.pick([1.0, 1.5, 2.0]);
	const corniceKind = rng.chance(0.3) ? 'dentil_small' : 'dentil';
	const beltCourse = rng.chance(0.5);
	const flatWindowPairs = rng.chance(0.5);

	// 4. Ground storey modules: base elevation per module, required height.
	// Only the downhill-most bay column may hold a garage on a grade; on flat
	// lots every bay column may.
	const ground = [];
	let firstBayDone = false;
	for (const c of columns) {
		const [gLow, gHigh] = groundRange(lot, c.x - c.width / 2, c.x + c.width / 2);
		const gCenter = groundAt(lot, c.x);
		if (c.kind === 'bay') {
			const garageAllowed = lot.allowGarage !== false && (Math.abs(g) < 1e-6 || !firstBayDone);
			firstBayDone = true;
			if (garageAllowed && rng.chance(style.garageChance)) {
				ground.push({ col: c, kind: 'garage', base: gCenter, top: gCenter + M.garageHeight, gLow, gHigh });
				continue;
			}
			ground.push({ col: c, kind: 'basement', base: gHigh, top: gHigh, gLow, gHigh });
		} else if (c.kind === 'entry') {
			// Plinth bottom at the column's lowest ground so the stair never floats.
			const base = gLow - 0.05;
			ground.push({ col: c, kind: 'entry', base, top: base + M.doorBelow + M.doorHeight, gLow, gHigh });
		} else {
			ground.push({ col: c, kind: 'basement', base: gHigh, top: gHigh, gLow, gHigh });
		}
	}
	// Main floor: highest module top, plus an optional raise on flat ground.
	let F1 = Math.max(...ground.map(m => m.top));
	const [facadeLow, facadeHigh] = groundRange(lot, -W / 2, W / 2);
	F1 = Math.max(F1, facadeHigh + 0.6);
	const roofLine = F1 + upper * M.storey;
	const top = roofLine + parapet;
	const bottom = facadeLow - 0.6; // foundation below the lowest sidewalk point

	// 5. Massing. Door and garage faces are recessed behind the facade plane
	// (door1 panel at z = -0.42, garage panels at z = -0.31), so the massing
	// is tiled as boxes around their openings instead of one cube. Collision
	// keeps a single box.
	const openings = [];
	for (const m of ground) {
		if (m.kind === 'garage') {
			openings.push({ x0: m.col.x - M.garageWidth / 2, x1: m.col.x + M.garageWidth / 2, y0: m.base, y1: m.base + M.garageHeight });
		} else if (m.kind === 'entry') {
			const threshold = m.base + M.doorBelow;
			openings.push({ x0: m.col.x - M.doorWidth / 2, x1: m.col.x + M.doorWidth / 2, y0: threshold, y1: threshold + M.doorHeight });
		}
	}
	for (const b of tileMassing(-W / 2, W / 2, x => groundAt(lot, x), roofLine, openings)) {
		pieces.push({ id: 'cube', role: 'massing', pos: [(b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2, -depth / 2], yaw: 0, scale: [(b.x1 - b.x0) / 2, (b.y1 - b.y0) / 2, depth / 2] });
	}
	colliders.push({ kind: 'massing', center: [0, (bottom + roofLine) / 2, -depth / 2], size: [W, roofLine - bottom, depth] });
	if (parapet > 0) {
		pieces.push({ id: 'cube', role: 'parapet', pos: [0, roofLine + parapet / 2, -0.15], yaw: 0, scale: [W / 2, parapet / 2, 0.15] });
	}

	// 6. Ground storey pieces.
	for (const m of ground) {
		const c = m.col;
		if (m.kind === 'garage') {
			pieces.push({ id: 'garage', role: 'detail', pos: [c.x, m.base, 0], yaw: 0, scale: [1, 1, 1] });
		} else if (m.kind === 'entry') {
			pieces.push({ id: 'door', role: 'detail', pos: [c.x, m.base + M.doorBelow, 0], yaw: 0, scale: [1, 1, 1] });
			colliders.push({ kind: 'stoop', center: [c.x, m.base + (M.doorBelow + 0.03) / 2, M.doorProjection / 2], size: [M.doorWidth, M.doorBelow + 0.03, M.doorProjection] });
		} else if (m.kind === 'basement') {
			// Windows in the storey below F1 where the frame clears the ground.
			const sill = F1 - M.storey + M.windowSill;
			const xs = c.width >= 3.6 ? [c.x - 0.9, c.x + 0.9] : [c.x];
			for (const x of xs) {
				const gHere = Math.max(groundAt(lot, x - 0.55), groundAt(lot, x + 0.55));
				if (sill - 0.055 >= gHere + 0.15) {
					pieces.push({ id: 'window', role: 'detail', pos: [x, sill, 0], yaw: 0, scale: [1, 1, 1] });
				}
			}
		}
	}

	// 7. Upper storeys. Each bay column gets one collision box over its stack
	// (the 4.0 m back width by the 1.0 m projection; the 45 degree corners are
	// over-covered).
	for (const c of columns) {
		if (c.kind === 'bay') {
			colliders.push({ kind: 'bay', center: [c.x, (F1 + roofLine) / 2, M.bayDepth / 2], size: [M.bayWidth, roofLine - F1, M.bayDepth] });
		}
	}
	const fireCols = columns.filter(c => c.kind === 'fire');
	for (let s = 0; s < upper; s++) {
		const floor = F1 + s * M.storey;
		for (const c of columns) {
			if (c.kind === 'bay') {
				pieces.push({ id: 'bay', role: 'detail', pos: [c.x, floor, 0], yaw: 0, scale: [1, 1, 1] });
				// Front window, then the two 45 degree side windows.
				pieces.push({ id: 'window', role: 'detail', pos: [c.x, floor + M.windowSill, M.bayDepth], yaw: 0, scale: [1, 1, 1] });
				pieces.push({ id: 'window', role: 'detail', pos: [c.x - 1.5, floor + M.windowSill, 0.5], yaw: -Math.PI / 4, scale: [1, 1, 1] });
				pieces.push({ id: 'window', role: 'detail', pos: [c.x + 1.5, floor + M.windowSill, 0.5], yaw: Math.PI / 4, scale: [1, 1, 1] });
			} else {
				const pair = (c.kind === 'fire' || flatWindowPairs) && c.width >= 2.6;
				const xs = pair ? [c.x - 0.7, c.x + 0.7] : [c.x];
				for (const x of xs) {
					pieces.push({ id: 'window', role: 'detail', pos: [x, floor + M.windowSill, 0], yaw: 0, scale: [1, 1, 1] });
				}
			}
		}
		for (const c of fireCols) {
			pieces.push({ id: s === 0 ? 'fireescape_top' : 'fireescape', role: 'detail', pos: [c.x, floor - M.fireEscapePlatform + 0.05, 0.53], yaw: 0, scale: [1, 1, 1] });
		}
	}

	// 8. Cornice: dentil runs across flat segments, three segments per bay.
	const corniceY = roofLine - 0.35 * corniceScaleY;
	const flatRuns = [];
	let runStart = -W / 2;
	const sortedBays = columns.filter(c => c.kind === 'bay').sort((a, b) => a.x - b.x);
	for (const b of sortedBays) {
		flatRuns.push([runStart, b.x - M.bayWidth / 2]);
		runStart = b.x + M.bayWidth / 2;
	}
	flatRuns.push([runStart, W / 2]);
	for (const [x0, x1] of flatRuns) {
		addDentilRun(pieces, corniceKind, x0, x1, corniceY, 0.0, 0, corniceScaleY);
	}
	for (const b of sortedBays) {
		addDentilRun(pieces, corniceKind, b.x - M.bayFront / 2, b.x + M.bayFront / 2, corniceY, M.bayDepth, 0, corniceScaleY);
		// Diagonals: centred on the side faces, length sqrt(2).
		addDentilSegment(pieces, corniceKind, b.x - 1.5, corniceY, 0.5, -Math.PI / 4, Math.SQRT2, corniceScaleY);
		addDentilSegment(pieces, corniceKind, b.x + 1.5, corniceY, 0.5, Math.PI / 4, Math.SQRT2, corniceScaleY);
	}
	if (beltCourse) {
		const beltY = F1 - 0.2;
		for (const [x0, x1] of flatRuns) {
			addDentilRun(pieces, 'dentil', x0, x1, beltY, 0.0, 0, 0.8);
		}
	}

	return {
		archetype, seed, variantIndex, downhillSign, columns, upper, parapet, depth, paint,
		corniceScaleY, corniceKind, beltCourse, flatWindowPairs, F1, roofLine, top, bottom,
		ground: ground.map(m => ({ kind: m.kind, x: m.col.x, base: m.base, top: m.top, gLow: m.gLow, gHigh: m.gHigh })),
		openings, pieces, colliders, notes,
	};
}

// Tiles the facade between the ground and y1 over [x0,x1], minus
// non-overlapping opening rectangles, with boxes. Strips are cut at the
// opening edges and are at most maxStrip wide; each strip starts
// FOUNDATION_DEPTH below the lowest ground under it, so the foundation
// steps with the grade instead of burying a full-width box. A strip under an
// opening gets a box below and a box above it.
const FOUNDATION_DEPTH = 0.3;
export function tileMassing(x0, x1, groundFn, y1, openings, maxStrip = 2.0) {
	const cuts = [x0, x1, ...openings.flatMap(o => [o.x0, o.x1])]
		.filter(x => x >= x0 - 1e-6 && x <= x1 + 1e-6)
		.sort((a, b) => a - b);
	const xs = [];
	for (let i = 0; i < cuts.length; i++) {
		if (i > 0) {
			const a = cuts[i - 1], b = cuts[i];
			const n = Math.ceil((b - a) / maxStrip - 1e-9);
			for (let k = 1; k < n; k++) xs.push(a + (b - a) * k / n);
		}
		xs.push(cuts[i]);
	}
	const boxes = [];
	for (let i = 0; i + 1 < xs.length; i++) {
		const a = xs[i], b = xs[i + 1];
		if (b - a < 1e-4) continue;
		const y0 = Math.min(groundFn(a), groundFn(b)) - FOUNDATION_DEPTH;
		const mid = (a + b) / 2;
		const o = openings.find(op => mid > op.x0 && mid < op.x1);
		if (!o) {
			boxes.push({ x0: a, x1: b, y0, y1 });
			continue;
		}
		if (o.y0 - y0 > 1e-4) boxes.push({ x0: a, x1: b, y0, y1: o.y0 });
		if (y1 - o.y1 > 1e-4) boxes.push({ x0: a, x1: b, y0: o.y1, y1 });
	}
	return boxes;
}

function addDentilRun(pieces, id, x0, x1, y, z, yaw, scaleY) {
	const run = x1 - x0;
	if (run < 0.3) {
		return;
	}
	const n = Math.max(1, Math.round(run / M.dentilLength));
	const len = run / n;
	for (let i = 0; i < n; i++) {
		const cx = x0 + len * (i + 0.5);
		addDentilSegment(pieces, id, cx, y, z, yaw, len, scaleY);
	}
}

function addDentilSegment(pieces, id, cx, y, z, yaw, length, scaleY) {
	pieces.push({ id, role: 'detail', pos: [cx, y, z], yaw, scale: [length / M.dentilLength, scaleY, 1] });
}

// ------------------------------------------------------------ checks -------
// Invariants the C# unit tests would assert.
export function checkBlueprint(lot, bp) {
	const errors = [];
	const W = lot.width;
	for (const p of bp.pieces) {
		if (p.id === 'cube') continue;
		const halfExtent = p.id === 'bay' ? M.bayWidth / 2 : (p.id === 'garage' ? M.garageWidth / 2 : (p.id === 'door' ? M.doorWidth / 2 : 0));
		if (Math.abs(p.pos[0]) + halfExtent > W / 2 + 1e-3) {
			errors.push(`${p.id} at x=${p.pos[0].toFixed(2)} exceeds lot half-width ${W / 2}`);
		}
	}
	for (const m of bp.ground) {
		if (m.kind === 'entry') {
			// Plinth must reach below the lowest ground under the stair; lowest tread may be buried at most 0.35 m.
			if (m.base > m.gLow + 1e-6) errors.push(`entry plinth floats: base ${m.base.toFixed(2)} > ground ${m.gLow.toFixed(2)}`);
			const lowestTread = m.base + M.doorBelow - 0.349;
			if (m.gHigh - lowestTread > 0.6) errors.push(`entry stair buried ${(m.gHigh - lowestTread).toFixed(2)} m`);
		}
		if (m.kind === 'garage') {
			if (Math.max(m.gHigh - m.base, m.base - m.gLow) > 0.62) errors.push(`garage off grade ${(m.gHigh - m.base).toFixed(2)}`);
			if (m.top > bp.F1 + 1e-6) errors.push('garage intrudes into storey 1');
		}
	}
	if (bp.F1 < Math.max(groundAt(lot, -W / 2), groundAt(lot, W / 2)) + 0.6 - 1e-6) errors.push('main floor too low');
	// Every facade point between the ground and the roof line must be covered
	// by exactly one massing tile or one opening (sampled on a 0.1 m grid).
	const tiles = bp.pieces.filter(p => p.role === 'massing')
		.map(p => ({ x0: p.pos[0] - p.scale[0], x1: p.pos[0] + p.scale[0], y0: p.pos[1] - p.scale[1], y1: p.pos[1] + p.scale[1] }));
	const inside = (r, x, y) => x > r.x0 && x < r.x1 && y > r.y0 && y < r.y1;
	let bad = 0;
	for (let x = -W / 2 + 0.05; x < W / 2; x += 0.1) {
		for (let y = groundAt(lot, x) + 0.05; y < bp.roofLine; y += 0.1) {
			const n = tiles.filter(r => inside(r, x, y)).length + bp.openings.filter(r => inside(r, x, y)).length;
			if (n !== 1) bad++;
		}
	}
	if (bad) errors.push(`facade coverage errors at ${bad} sample points`);
	return errors;
}
