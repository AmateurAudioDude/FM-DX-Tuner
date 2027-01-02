// Reads the patch tables and builds the complete images that the chip has to receive
'use strict';
const fs = require('fs');
const path = require('path');

const root = path.join(__dirname, '../../..');
const src = path.join(root, 'TEF6686_ESP32-main/src');
const strip = (text) => text.replace(/\/\*[\s\S]*?\*\//g, '').replace(/\/\/.*$/gm, '');
const read = (file) => strip(fs.readFileSync(file, 'utf8'));

const WORDS = 1024;
const ENTRIES = 64;

function bytes(file, name) {
    const match = read(file).match(new RegExp(`${name}\\s*\\[[^\\]]*\\][^=]*=\\s*(?:PROGMEM\\s*)?\\{([\\s\\S]*?)\\}`));
    return match[1].split(',').map((v) => v.trim()).filter(Boolean).map((v) => parseInt(v));
}

const tables = read(path.join(src, 'Tuner_Interface.cpp')) + read(path.join(src, 'Tuner_Patch_Base.h'));

function changes(name) {
    const match = tables.match(new RegExp(`PatchWord ${name}\\[\\] = \\{([\\s\\S]*?)\\n\\};`));
    return [...match[1].matchAll(/\{\s*(\d+)\s*,\s*\{([^}]*)\}\s*\}/g)].map((m) => [Number(m[1]), m[2].split(',').map((v) => parseInt(v))]);
}

function image(base, size, count, names) {
    const list = Array.from({ length: count }, (_, i) => Array.from({ length: size }, (_, k) => base[i * size + k] ?? 0));
    for (const name of names) for (const [index, data] of changes(name)) list[index] = data.slice(0, size);
    return list;
}

const stock = path.join(src, 'Tuner_Patch_Lithio_V205_p512.h');
const patch = bytes(stock, 'PatchByteValues205');
const lut = bytes(stock, 'LutByteValues205');
const demod = ['agcPatch205', 'ssbPatch205', 'nfmPatch205', 'scalePatch205'];

// The same order as Tuner_Patch_Changes() of v3.0.0
exports.hf = image(patch, 6, WORDS, ['basePatch205', 'demodPatch205', ...demod, 'halfPatch205']);
exports.vhf = image(patch, 6, WORDS, ['basePatch205', 'airPatch205', 'demodPatch205', ...demod, 'finePatch205']);
exports.hfLut = image(lut, 2, ENTRIES, ['baseLut205', 'demodLut205']);
exports.vhfLut = image(lut, 2, ENTRIES, ['baseLut205', 'airLut205', 'demodLut205']);

const unpacked = path.join(__dirname, 'Lithio_V205_p512_unpacked.hpp');
exports.fm = image(patch, 6, WORDS, ['basePatch205']);
exports.fmLut = image(lut, 2, ENTRIES, ['baseLut205']);

const toBytes = ([i, ...parts]) => [i, parts.flatMap((v) => [v >> 8, v & 0xFF])];

// Our own code for the 600 kHz spectrum, in place of code that FM does not use (only entry 20 leads to it).
// It runs every frame after the one of the MPX samples: while X[1D32] is not 0 it writes 16 pairs of I and Q
exports.wide = [
    [338, 0xF000, 0x0FFC, 0x600A],   // r2 = the registers of the chip with I and Q
    [339, 0x90C3, 0x7000, 0xF000],   // d3 = 0?
    [340, 0xF000, 0x615B, 0xD180],   // Yes, to 347
    [341, 0x9EFB, 0x0010, 0x6007],   // d3 - 1, d7 = 16 pairs
    [342, 0xF000, 0x3103, 0xF000],   // X[1D32] = d3
    [343, 0xF000, 0x2020, 0xF000],   // d0 = I
    [344, 0xF000, 0x20A1, 0xF000],   // d1 = Q
    [345, 0x9FFF, 0x1010, 0xF000],   // d7 - 1, writes I
    [346, 0xF000, 0x1011, 0x97FC],   // Writes Q, to 343 until d7 = 0
    [347, 0xF000, 0x3009, 0xF000],   // X[1D30] = r1, where the next pair goes
    [348, 0xF000, 0x2096, 0xD280],   // The end that was in 933 and 934
    [349, 0xF000, 0x198F, 0xD080],
    [933, 0xF000, 0x2103, 0xF000],   // d3 = X[1D32]
    [934, 0xF000, 0x6152, 0xD080]    // To 338
].map(toBytes);

// The same for AM, SSB and above 108 MHz, in place of steps for tuning on FM. ROM 024B runs every frame there:
// entry 49 for AM and narrow FM, and entry 46 for SSB, where the end of the gain control (435) goes on here.
// Entry 49 and the outline are after live205 of the DXChat team (L15, GPL-3.0), from the port in
// tef6686-esp32-idf by wwek. The registers with I and Q and the loop that reads them are not from there.
// X[1FB3] is the address of a cell with the address of I, 8 cells after that one is the address of Q.
// For 600 kHz these are two cells of our own with the registers, and X[1FB4] = 16 pairs in a frame.
// For 40 kHz they are X[05B1] and X[05B9], where the chip has its place in two rings of 16 samples from before the
// channel filter, and one pair in a frame. The rings and their cells are from live205 too
exports.wideAm = [
    [49, 0xF000, 0x62D9, 0xD280],    // Calls 729
    [435, 0xF000, 0x3812, 0x8126],   // To 730 instead of back to the ROM
    [729, 0xF000, 0x026E, 0xD280],   // What was in the ROM
    [730, 0xF000, 0x1D30, 0x6008],   // r0 = where the next pair goes, and 2 after it what is left to do
    [731, 0xF000, 0x1FB3, 0x600A],
    [732, 0xF000, 0x2103, 0xF000],   // d3 = X[1D32]
    [733, 0xF000, 0x2009, 0xF000],   // r1 = X[1D30]
    [734, 0x90C3, 0x20A7, 0xF000],   // d3 = 0? and d7 = X[1FB4]
    [735, 0xF000, 0x62E9, 0xD180],   // Nothing to do, to 745
    [736, 0xF000, 0x202A, 0xF000],   // r2 = X[1FB3]
    [737, 0x9EFB, 0x7000, 0xF000],   // d3 - 1
    [738, 0xF000, 0x242B, 0xF000],   // r3 = the address of Q
    [739, 0xF000, 0x202A, 0xF000],   // r2 = the address of I
    [740, 0xF000, 0x3103, 0xF000],   // X[1D32] = d3
    [741, 0xF000, 0x2020, 0xF000],
    [742, 0xF000, 0x2031, 0xF000],
    [743, 0x9FFF, 0x1010, 0xF000],   // d7 - 1, writes I
    [744, 0xF000, 0x1011, 0x97FC],   // Writes Q, to 741 until d7 = 0
    [745, 0xF000, 0x3009, 0xD008]
].map(toBytes);
exports.stockFm = [...exports.fm];
for (const [i, word] of exports.wide) exports.fm[i] = word;
exports.stockHf = [...exports.hf];
exports.stockVhf = [...exports.vhf];
for (const [i, word] of exports.wideAm) exports.hf[i] = exports.vhf[i] = word;
exports.fmLut[20] = [0xDF, 0xFF];
exports.startValues = bytes(unpacked, 'LITHIO_START_VALUES_V205');
exports.header = path.join(root, 'TEF_Module/AAD3/FM-DX-Tuner/src/Controllers/Tuner/TEF668X/Lithio_V205_p512.hpp');
exports.bytes = bytes;
