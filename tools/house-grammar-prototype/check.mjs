// Runs the grammar over many seeds and lot configurations and reports
// invariant violations and distributions.
import { generateHouse, checkBlueprint, hash32, HouseRandom } from './grammar.js';

const lots = [
	{ name: 'slope-left-8m', width: 8, depth: 10, gradeDeg: 17 },
	{ name: 'slope-right-8m', width: 8, depth: 10, gradeDeg: -17 },
	{ name: 'slope-7m', width: 7, depth: 10, gradeDeg: 17 },
	{ name: 'slope-11m', width: 11, depth: 11, gradeDeg: 17 },
	{ name: 'flat-8m', width: 8, depth: 10, gradeDeg: 0 },
	{ name: 'flat-11m', width: 11, depth: 11, gradeDeg: 0 },
	{ name: 'flat-16m', width: 16, depth: 14, gradeDeg: 0 },
	{ name: 'flat-18m', width: 18, depth: 14, gradeDeg: 0 },
];

const N = Number(process.env.N || 5000);
let totalErrors = 0;
for (const lot of lots) {
	const archetypes = {};
	let errors = 0;
	const firstErrors = [];
	let minBase = Infinity, maxBase = -Infinity, sumBase = 0;
	let minPieces = Infinity, maxPieces = 0, sumPieces = 0;
	let garages = 0;
	for (let i = 0; i < N; i++) {
		const seed = hash32(1234, i);
		const bp = generateHouse(lot, seed);
		const errs = checkBlueprint(lot, bp);
		if (errs.length) {
			errors++;
			if (firstErrors.length < 3) firstErrors.push(`seed ${seed}: ${errs.join('; ')}`);
		}
		archetypes[bp.archetype] = (archetypes[bp.archetype] || 0) + 1;
		const facadeLow = Math.min(...[-lot.width / 2, lot.width / 2].map(x => Math.tan(lot.gradeDeg * Math.PI / 180) * x));
		const base = bp.F1 - facadeLow;
		minBase = Math.min(minBase, base); maxBase = Math.max(maxBase, base); sumBase += base;
		const n = bp.pieces.length;
		minPieces = Math.min(minPieces, n); maxPieces = Math.max(maxPieces, n); sumPieces += n;
		if (bp.ground.some(m => m.kind === 'garage')) garages++;
	}
	totalErrors += errors;
	console.log(`${lot.name}: violations ${errors}/${N}; archetypes ${JSON.stringify(archetypes)}; garage ${(100 * garages / N).toFixed(0)}%`);
	console.log(`   main floor above lowest facade ground: min ${minBase.toFixed(2)} mean ${(sumBase / N).toFixed(2)} max ${maxBase.toFixed(2)} m; pieces per house: min ${minPieces} mean ${(sumPieces / N).toFixed(1)} max ${maxPieces}`);
	for (const e of firstErrors) console.log('   ' + e);
}

// Determinism: same seed, same blueprint.
const lot = lots[0];
let mismatches = 0;
for (let i = 0; i < 1000; i++) {
	const seed = hash32(99, i);
	const a = JSON.stringify(generateHouse(lot, seed));
	const b = JSON.stringify(generateHouse(lot, seed));
	if (a !== b) mismatches++;
}
console.log(`determinism: ${mismatches} mismatches in 1000 regenerations`);

// RNG reference values for the C# port.
const r = new HouseRandom(42);
console.log('HouseRandom(42) first 4 u32:', [r.nextU32(), r.nextU32(), r.nextU32(), r.nextU32()].join(', '));
console.log('hash32(1, 2, 3):', hash32(1, 2, 3));
process.exitCode = totalErrors ? 1 : 0;
