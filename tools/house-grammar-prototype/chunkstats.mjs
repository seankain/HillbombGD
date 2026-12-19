// Per-chunk instance, triangle and collider statistics for the planned
// HillChunk lot layout: 12 lots of 8 m per side on the 17 degree section.
import { generateHouse, hash32 } from './grammar.js';

// Triangles per piece id, from the GLB accessors (glb_inspect.py).
const TRIS = { cube: 12, bay: 10, window: 184 + 4, door: 216, garage: 212, dentil: 130, dentil_small: 130, fireescape: 874, fireescape_top: 386 };
const lots = [];
for (const side of [-1, 1]) {
	for (let i = 0; i < 12; i++) {
		lots.push({ width: 8, depth: 10, gradeDeg: side < 0 ? 17 : -17, side, index: i });
	}
}
const RUNS = Number(process.env.RUNS || 500);
const maxPer = {}, sumPer = {};
let sumTris = 0, maxTris = 0, sumPieces = 0, maxPieces = 0, sumCol = 0, maxCol = 0;
for (let run = 0; run < RUNS; run++) {
	const per = {};
	let tris = 0, pieces = 0, col = 0;
	for (const lot of lots) {
		const bp = generateHouse(lot, hash32(run, lot.side < 0 ? 1 : 2, lot.index));
		for (const p of bp.pieces) {
			per[p.id] = (per[p.id] || 0) + 1;
			tris += TRIS[p.id];
			pieces++;
		}
		col += bp.colliders.length;
	}
	for (const [k, v] of Object.entries(per)) {
		maxPer[k] = Math.max(maxPer[k] || 0, v);
		sumPer[k] = (sumPer[k] || 0) + v;
	}
	sumTris += tris; maxTris = Math.max(maxTris, tris);
	sumPieces += pieces; maxPieces = Math.max(maxPieces, pieces);
	sumCol += col; maxCol = Math.max(maxCol, col);
}
console.log(`lots per chunk: ${lots.length}, runs: ${RUNS}`);
for (const k of Object.keys(maxPer).sort()) {
	console.log(`${k.padEnd(15)} mean ${(sumPer[k] / RUNS).toFixed(1).padStart(6)}  max ${String(maxPer[k]).padStart(4)}`);
}
console.log(`pieces/chunk mean ${(sumPieces / RUNS).toFixed(0)} max ${maxPieces}`);
console.log(`triangles/chunk mean ${(sumTris / RUNS).toFixed(0)} max ${maxTris}`);
console.log(`collision boxes/chunk mean ${(sumCol / RUNS).toFixed(1)} max ${maxCol}`);
