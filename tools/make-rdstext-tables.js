// node make-rdstext-tables.js
// Writes src/rdstext_tables.h of the radio (TEF6686_ESP32): the tables that rdstext.js of the plugin makes at its start
'use strict';
const fs = require('fs'), path = require('path');
const { makeBlock, syndrome } = require('../../plugin/plugins/TEFModule/rdsraw.js');

const LEVELS = 27, MOST_ERRORS = 13, MOST_FLIPS = 4, WORD_MASK = 0x3FFFFFF;
const source = fs.readFileSync(path.join(__dirname, '../../plugin/plugins/TEFModule/rdstext.js'), 'utf8');
const RATES = JSON.parse(source.match(/const RATES = (\[[^\]]*\]);/)[1]);

const toLevels = (word) => { let result = 0, level = 0; for (let i = 25; i >= 0; i--) { level ^= word >> i & 1; result = result << 1 | level; } return result; };
const flip = Array.from({ length: LEVELS }, (_, i) => syndrome((1 << i ^ 1 << i >> 1) & WORD_MASK));

const pairs = Array.from({ length: 1024 }, () => []);
for (let i = 0; i < LEVELS; i++) for (let j = i + 1; j < LEVELS; j++) pairs[flip[i] ^ flip[j]].push(i << 8 | j);
const starts = [0];
for (const list of pairs) starts.push(starts[starts.length - 1] + list.length);

const fewest = new Array(1024).fill(MOST_FLIPS + 1);
(function add(first, syn, count) {
    fewest[syn] = Math.min(fewest[syn], count);
    if (count < MOST_FLIPS) for (let i = first; i < LEVELS; i++) add(i + 1, syn ^ flip[i], count + 1);
})(0, 0, 0);

const errorChances = Array.from({ length: MOST_ERRORS + 1 }, (_, e) => RATES.map((p) => p ** e * (1 - p) ** (LEVELS - e) + p ** (LEVELS - e) * (1 - p) ** e));
const flipChances = Array.from({ length: MOST_FLIPS + 2 }, () => new Array(RATES.length).fill(0));
RATES.forEach((p, rate) => {
    let chances = new Float64Array(1024);
    chances[0] = 1;
    for (const step of flip) chances = chances.map((value, s) => value * (1 - p) + chances[s ^ step] * p);
    chances.forEach((value, s) => { flipChances[fewest[s]][rate] += value; });
});
if (Math.max(...fewest) > MOST_FLIPS) throw new Error('A block needs more flips, rdstext.cpp counts on that');
flipChances.pop();

const base = makeBlock(1, 0);
const float = (v) => `${Number(v.toPrecision(9)).toExponential()}f`;
const wrap = (list, size) => { const lines = []; for (let i = 0; i < list.length; i += size) lines.push(`  ${list.slice(i, i + size).join(', ')}`); return lines.join(',\n'); };
const rows = (list) => list.map((row) => `  {${row.map(float).join(', ')}}`).join(',\n');
const hex = (v) => `0x${v.toString(16).toUpperCase()}`;

const text = `#ifndef RDSTEXT_TABLES_H
#define RDSTEXT_TABLES_H

// AAD: made by ssb/tools/make-rdstext-tables.js, do not edit

#include <stdint.h>

// The reception is a chance for each of these shares of wrong levels
static const uint8_t RATE_COUNT = ${RATES.length};
static const float RATES[RATE_COUNT] = {${RATES.map(float).join(', ')}};
// For every number of wrong levels in a known block
static const float ERROR_CHANCES[${MOST_ERRORS + 1}][RATE_COUNT] = {
${rows(errorChances)}
};
// For the fewest wrong levels that explain an unknown block, never more than ${MOST_FLIPS}
static const float FLIP_CHANCES[${MOST_FLIPS + 1}][RATE_COUNT] = {
${rows(flipChances)}
};
// The syndrome of one wrong level, and all pairs of wrong levels sorted by their syndrome
static const uint16_t FLIP[${LEVELS}] = {${flip.join(', ')}};
static const uint16_t PAIR_START[1025] = {
${wrap(starts, 24)}
};
static const uint16_t PAIRS[${starts[1024]}] = {
${wrap(pairs.flat().map(hex), 20)}
};
// A block B is these three together: TP and PTY, group type and version, the last 5 bits
static const uint32_t SERVICE_LEVELS[64] = {
${wrap(Array.from({ length: 64 }, (_, i) => hex(toLevels(makeBlock(1, i << 5)))), 12)}
};
static const uint32_t TYPE_LEVELS[32] = {
${wrap(Array.from({ length: 32 }, (_, i) => hex(toLevels(makeBlock(1, i << 11) ^ base))), 12)}
};
static const uint32_t LOW_LEVELS[32] = {
${wrap(Array.from({ length: 32 }, (_, i) => hex(toLevels(makeBlock(1, i) ^ base))), 12)}
};

#endif
`;
const file = path.join(__dirname, '../../AAD3/TEF6686_ESP32/src/rdstext_tables.h');
fs.writeFileSync(file, text);
console.log(`${path.basename(file)}: ${text.length} characters, ${RATES.length} rates, ${starts[1024]} pairs`);
