// Writes the parity fixture for the C# generator tests (tests/HouseGenerator.Tests):
// RNG and hash reference values, blueprints for fixed lots and seeds, and
// aggregates over many seeds per lot. Usage: node export_fixtures.mjs [outPath]
import { mkdirSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { generateHouse, checkBlueprint, hash32, HouseRandom, PAINTS } from './grammar.js';
import { CHECK_LOTS, EXTRA_LOTS } from './lots.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const outPath = process.argv[2]
	?? path.resolve(here, '..', '..', 'tests', 'HouseGenerator.Tests', 'Fixtures', 'prototype-blueprints.json');

const DECIMALS = 6;
const CASE_SEED_BASE = 777;
const CASE_SEEDS = 5;
const AGGREGATE_SEED_BASE = 1234;
const AGGREGATE_SEEDS = 2000;
const PIECE_IDS = ['cube', 'bay', 'window', 'door', 'garage', 'dentil', 'dentil_small', 'fireescape', 'fireescape_top'];

const scale = 10 ** DECIMALS;
const round = v => {
	const r = Math.round(v * scale) / scale;
	return Object.is(r, -0) ? 0 : r;
};

// ------------------------------------------------------------ RNG -------
const randomSeeds = [0, 1, 42, 123456789, 4294967295, hash32(7)];
const random = randomSeeds.map(seed => {
	const r = new HouseRandom(seed);
	return { seed, next: Array.from({ length: 8 }, () => r.nextU32()) };
});

// Mixed helper calls replayed by the C# tests, with the prototype's results.
const paintWeights = PAINTS.map(p => p.weight);
const helperOps = [
	['range', 0.6, 1.4], ['int', 2, 3], ['chance', 0.25], ['pick', 3],
	['weighted', paintWeights], ['range', -2.5, 7.25], ['int', 3, 4], ['chance', 0.75],
	['pick', 2], ['weighted', [6, 3, 2]], ['weighted', [0, 1]], ['weighted', [1, 0, 0]],
];
const helpers = [3, 99, 2024].map(seed => {
	const r = new HouseRandom(seed);
	const results = [];
	for (let pass = 0; pass < 4; pass++) {
		for (const op of helperOps) {
			switch (op[0]) {
				case 'range': results.push(r.range(op[1], op[2])); break;
				case 'int': results.push(r.int(op[1], op[2])); break;
				case 'chance': results.push(r.chance(op[1]) ? 1 : 0); break;
				case 'pick': results.push(Math.floor(r.float() * op[1])); break;
				case 'weighted': {
					const entries = op[1].map((weight, index) => ({ weight, index }));
					results.push(r.weighted(entries).index);
					break;
				}
				default: throw new Error(op[0]);
			}
		}
	}
	return { seed, results };
});

const hashInputs = [[], [0], [1], [1, 2], [1, 2, 3], [1, 2, 3, 4], [4294967295], [7, 0, 0], [12345, 678, 9, 4000000000]];
const hashes = hashInputs.map(values => ({ values, hash: hash32(...values) }));

// ---------------------------------------------------------- lots --------
const lots = [
	...CHECK_LOTS.map(l => ({ ...l, set: 'check' })),
	...EXTRA_LOTS.map(l => ({ ...l, set: 'extra' })),
];
const lotJson = lots.map(l => ({
	name: l.name,
	set: l.set,
	width: l.width,
	depth: l.depth,
	gradeDeg: l.gradeDeg,
	archetypes: l.archetypes ?? null,
	allowGarage: l.allowGarage !== false,
}));

function requireValid(lot, bp) {
	const errors = checkBlueprint(lot, bp);
	if (errors.length) {
		throw new Error(`${lot.name} seed ${bp.seed}: ${errors.join('; ')}`);
	}
}

// --------------------------------------------------------- cases --------
const cases = [];
lots.forEach((lot, lotIndex) => {
	for (let i = 0; i < CASE_SEEDS; i++) {
		const seed = hash32(CASE_SEED_BASE, lotIndex, i);
		const bp = generateHouse(lot, seed);
		requireValid(lot, bp);
		cases.push({
			lot: lot.name,
			seed,
			archetype: bp.archetype,
			variant: bp.variantIndex,
			downhillSign: bp.downhillSign,
			upper: bp.upper,
			parapet: round(bp.parapet),
			depth: round(bp.depth),
			paint: bp.paint.name,
			corniceScale: bp.corniceScaleY,
			cornice: bp.corniceKind,
			beltCourse: bp.beltCourse,
			pairedWindows: bp.flatWindowPairs,
			mainFloor: round(bp.F1),
			roofLine: round(bp.roofLine),
			top: round(bp.top),
			bottom: round(bp.bottom),
			columns: bp.columns.map(c => [c.kind, round(c.x), round(c.width)]),
			ground: bp.ground.map(m => [m.kind, round(m.x), round(m.base), round(m.top), round(m.gLow), round(m.gHigh)]),
			openings: bp.openings.map(o => [round(o.x0), round(o.x1), round(o.y0), round(o.y1)]),
			pieces: bp.pieces.map(p => [p.id, p.role, ...p.pos.map(round), round(p.yaw), ...p.scale.map(round)]),
			colliders: bp.colliders.map(c => [c.kind, ...c.center.map(round), ...c.size.map(round)]),
		});
	}
});

// ---------------------------------------------------- aggregates --------
// Sums are taken in seed order, then in list order, at full precision.
const aggregates = lots.map(lot => {
	const archetypes = {};
	const paints = Object.fromEntries(PAINTS.map(p => [p.name, 0]));
	const pieces = Object.fromEntries(PIECE_IDS.map(id => [id, 0]));
	const roles = { massing: 0, parapet: 0, detail: 0 };
	const colliders = { massing: 0, stoop: 0, bay: 0 };
	const sums = {
		mainFloor: 0, roofLine: 0, top: 0, bottom: 0, parapet: 0, upper: 0, variant: 0, downhillSign: 0,
		corniceScale: 0, columnX: 0, groundBase: 0, groundTop: 0,
		pieceX: 0, pieceY: 0, pieceZ: 0, pieceYaw: 0, pieceScaleX: 0, pieceScaleY: 0, pieceScaleZ: 0,
		colliderCenterX: 0, colliderCenterY: 0, colliderCenterZ: 0, colliderSizeX: 0, colliderSizeY: 0, colliderSizeZ: 0,
	};
	let garageHouses = 0, beltCourses = 0, pairedWindows = 0, smallCornices = 0;
	for (let i = 0; i < AGGREGATE_SEEDS; i++) {
		const bp = generateHouse(lot, hash32(AGGREGATE_SEED_BASE, i));
		requireValid(lot, bp);
		archetypes[bp.archetype] = (archetypes[bp.archetype] || 0) + 1;
		paints[bp.paint.name]++;
		if (bp.ground.some(m => m.kind === 'garage')) garageHouses++;
		if (bp.beltCourse) beltCourses++;
		if (bp.flatWindowPairs) pairedWindows++;
		if (bp.corniceKind === 'dentil_small') smallCornices++;
		sums.mainFloor += bp.F1;
		sums.roofLine += bp.roofLine;
		sums.top += bp.top;
		sums.bottom += bp.bottom;
		sums.parapet += bp.parapet;
		sums.upper += bp.upper;
		sums.variant += bp.variantIndex;
		sums.downhillSign += bp.downhillSign;
		sums.corniceScale += bp.corniceScaleY;
		for (const c of bp.columns) sums.columnX += c.x;
		for (const m of bp.ground) {
			sums.groundBase += m.base;
			sums.groundTop += m.top;
		}
		for (const p of bp.pieces) {
			pieces[p.id]++;
			roles[p.role]++;
			sums.pieceX += p.pos[0];
			sums.pieceY += p.pos[1];
			sums.pieceZ += p.pos[2];
			sums.pieceYaw += p.yaw;
			sums.pieceScaleX += p.scale[0];
			sums.pieceScaleY += p.scale[1];
			sums.pieceScaleZ += p.scale[2];
		}
		for (const c of bp.colliders) {
			colliders[c.kind]++;
			sums.colliderCenterX += c.center[0];
			sums.colliderCenterY += c.center[1];
			sums.colliderCenterZ += c.center[2];
			sums.colliderSizeX += c.size[0];
			sums.colliderSizeY += c.size[1];
			sums.colliderSizeZ += c.size[2];
		}
	}
	return {
		lot: lot.name,
		archetypes, paints, garageHouses, beltCourses, pairedWindows, smallCornices,
		pieces, roles, colliders, sums,
	};
});

// ------------------------------------------------------- output ---------
const fixture = {
	description: 'Reference values of the house grammar prototype for the C# generator tests. Generated by tools/house-grammar-prototype/export_fixtures.mjs; do not edit.',
	decimals: DECIMALS,
	caseSeeds: { base: CASE_SEED_BASE, perLot: CASE_SEEDS, formula: 'hash32(base, lotIndex, i)' },
	aggregateSeeds: { base: AGGREGATE_SEED_BASE, count: AGGREGATE_SEEDS, formula: 'hash32(base, i)' },
	random,
	helperOps,
	helpers,
	hashes,
	lots: lotJson,
	cases,
	aggregates,
};

// Indented JSON with arrays of scalars on one line.
function format(value, indent) {
	if (Array.isArray(value)) {
		if (value.every(v => v === null || typeof v !== 'object')) {
			return JSON.stringify(value);
		}
		const inner = indent + '  ';
		return '[\n' + value.map(v => inner + format(v, inner)).join(',\n') + '\n' + indent + ']';
	}
	if (value !== null && typeof value === 'object') {
		const entries = Object.entries(value);
		if (entries.length === 0) {
			return '{}';
		}
		const inner = indent + '  ';
		return '{\n' + entries.map(([k, v]) => inner + JSON.stringify(k) + ': ' + format(v, inner)).join(',\n') + '\n' + indent + '}';
	}
	return JSON.stringify(value);
}

mkdirSync(path.dirname(outPath), { recursive: true });
writeFileSync(outPath, format(fixture, '') + '\n');
console.log(`wrote ${outPath}: ${cases.length} cases, ${aggregates.length} aggregates of ${AGGREGATE_SEEDS} seeds`);
