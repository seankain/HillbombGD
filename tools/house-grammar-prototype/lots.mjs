// Lot types for check.mjs and export_fixtures.mjs. The C# tests read them
// from the exported fixture.

// The eight lot types of the design document's results table.
export const CHECK_LOTS = [
	{ name: 'slope-left-8m', width: 8, depth: 10, gradeDeg: 17 },
	{ name: 'slope-right-8m', width: 8, depth: 10, gradeDeg: -17 },
	{ name: 'slope-7m', width: 7, depth: 10, gradeDeg: 17 },
	{ name: 'slope-11m', width: 11, depth: 11, gradeDeg: 17 },
	{ name: 'flat-8m', width: 8, depth: 10, gradeDeg: 0 },
	{ name: 'flat-11m', width: 11, depth: 11, gradeDeg: 0 },
	{ name: 'flat-16m', width: 16, depth: 14, gradeDeg: 0 },
	{ name: 'flat-18m', width: 18, depth: 14, gradeDeg: 0 },
];

// Further lots for the parity fixture: a shallow grade, an apartment on a
// grade, and a lot without garages.
export const EXTRA_LOTS = [
	{ name: 'grade-5-12m', width: 12, depth: 11, gradeDeg: 5 },
	{ name: 'grade-minus-10-14m', width: 14, depth: 12, gradeDeg: -10 },
	{ name: 'flat-11m-no-garage', width: 11, depth: 11, gradeDeg: 0, allowGarage: false },
];
