// Writes Lithio_V205_p512.hpp of AAD3 with the patch in packed form: node pack-patch.js
//
// Runs of words, each with a header of 2 bytes: 10 bits for the first word, 6 bits for the number of words less one.
// Then for every two words a byte with 4 bits for each, the first word in the high ones:
//   8 = first part written out, else F000
//   4 = middle part written out, else 7000
//   last part: 0 = F000, 1 = D080, 2 = D280, 3 = written out
// and the parts that are written out. A header of 0000 is the end.
//
// A written out part is 2 bytes. For the middle and last one these bytes are the whole part:
//   B0 to BF = 6000 to 600F
//   F0 to FE = entry 0 to 14 of LITHIO_PATCH_V205_COMMON
// as none of these two starts with them.
'use strict';
const fs = require('fs');
const images = require('./images.js');

const same = (a, b) => a && b && a.every((v, i) => v === b[i]);
const LAST = ['240,0', '208,128', '210,128'];

const RULE = 0xB0, LIST = 0xF0, LIST_SIZE = 15;
const isRule = (part) => part[0] === 0x60 && part[1] < 16;

function parts(w) {
    return {
        first: w[0] !== 0xF0 || w[1] !== 0 ? w.slice(0, 2) : null,
        middle: w[2] !== 0x70 || w[3] !== 0 ? w.slice(2, 4) : null,
        last: LAST.includes(`${w[4]},${w[5]}`) ? null : w.slice(4, 6)
    };
}

// The parts that come back most often after the ones of the rule
function commonParts(lists) {
    const count = new Map();
    for (const [, w] of lists.flat()) {
        const { middle, last } = parts(w);
        for (const part of [middle, last]) if (part && !isRule(part)) count.set(part.join(), (count.get(part.join()) || 0) + 1);
    }
    return [...count].sort((a, b) => b[1] - a[1] || (a[0] < b[0] ? -1 : 1)).slice(0, LIST_SIZE).map(([k]) => k.split(',').map(Number));
}

function short(part, list) {
    if (isRule(part)) return [RULE | part[1]];
    const at = list.findIndex((v) => same(v, part));
    if (at >= 0) return [LIST | at];
    if ((part[0] & 0xF0) === RULE || (part[0] >= LIST && part[0] < LIST + LIST_SIZE)) throw new Error(`Part ${part} looks like a short one`);
    return part;
}

function pack(words, list) {
    const out = [];
    for (let i = 0; i < words.length;) {
        let count = 1;
        while (count < 64 && i + count < words.length && words[i + count][0] === words[i][0] + count) count++;
        const header = words[i][0] << 6 | count - 1;
        out.push(header >> 8, header & 0xFF);
        for (let k = 0; k < count; k += 2) {
            let codes = 0;
            const written = [];
            for (const j of [0, 1]) {
                if (k + j >= count) continue;
                const w = words[i + k + j][1], { first, middle, last } = parts(w);
                const code = (first ? 8 : 0) | (middle ? 4 : 0) | (last ? 3 : LAST.indexOf(`${w[4]},${w[5]}`));
                if (first) written.push(...first);
                if (middle) written.push(...short(middle, list));
                if (last) written.push(...short(last, list));
                codes |= code << (j ? 0 : 4);
            }
            out.push(codes, ...written);
        }
        i += count;
    }
    return [...out, 0, 0];
}

const { fm, hf, vhf, fmLut, hfLut, vhfLut } = images;
const main = fm.map((w, i) => [i, w]);
const common = [], onlyHf = [], onlyVhf = [];
for (let i = 0; i < hf.length; i++) {
    const now = fm[i];
    if (same(hf[i], vhf[i])) {
        if (!same(now, hf[i])) common.push([i, hf[i]]);
    } else {
        if (!same(now, hf[i])) onlyHf.push([i, hf[i]]);
        if (!same(now, vhf[i])) onlyVhf.push([i, vhf[i]]);
    }
}

const lutCommon = [], lutVhf = [];
for (let i = 0; i < fmLut.length; i++) {
    if (same(hfLut[i], vhfLut[i])) {
        if (!same(fmLut[i], hfLut[i])) lutCommon.push(i, ...hfLut[i]);
    } else {
        if (!same(fmLut[i], hfLut[i])) throw new Error(`LUT entry ${i} is different in all three`);
        lutVhf.push(i, ...vhfLut[i]);
    }
}

const hex = (v) => `0x${v.toString(16).toUpperCase().padStart(2, '0')}`;
const lines = (list, size) => Array.from({ length: Math.ceil(list.length / size) }, (_, i) => `    ${list.slice(i * size, i * size + size).map(hex).join(', ')}`).join(',\n');
const often = commonParts([main, common, onlyHf, onlyVhf]);
const streams = [pack(main, often), pack(common, often), pack(onlyHf, often), pack(onlyVhf, often)];
const start = images.startValues.map((v) => `0x${v.toString(16).toUpperCase().padStart(4, '0')}`);

const text = `#ifndef FMDX_TUNER_LITHIO_V205_P512_H
#define FMDX_TUNER_LITHIO_V205_P512_H

/* Made with pack-patch.js, which also explains the packing (see PatchReader).
   Patch p5.12 of NXP with the MPX samples, peak deviation, USB, LSB, narrow
   FM and VHF changes of TEF6686_ESP32 v3.0.0 by PE5PVB (GPL-3.0).
   The 600 and 40 kHz spectrum is an addition. On AM its hook and outline and
   the samples for the 40 kHz are after the live spectrum of the DXChat team
   (L15, GPL-3.0), from the port in tef6686-esp32-idf by wwek */

/* Parts of words that come back often, the packed ones have the number */
const uint8_t LITHIO_PATCH_V205_COMMON[] PROGMEM =
{
${lines(often.flat(), 10)}
};

/* Broadcast FM and AM */
constexpr uint16_t LITHIO_PATCH_V205_WORDS = ${fm.length};
const uint8_t LITHIO_PATCH_V205[] PROGMEM =
{
${lines(streams[0], 24)}
};

/* Changes for AM, USB, LSB and narrow FM */
constexpr uint16_t LITHIO_PATCH_V205_SSB_WORDS = ${hf.length};
const uint8_t LITHIO_PATCH_V205_SSB[] PROGMEM =
{
${lines(streams[1], 24)}
};

/* On top of that up to 32 MHz */
const uint8_t LITHIO_PATCH_V205_HF[] PROGMEM =
{
${lines(streams[2], 24)}
};

/* Or from 108 MHz */
const uint8_t LITHIO_PATCH_V205_VHF[] PROGMEM =
{
${lines(streams[3], 24)}
};

/* For X[178D] and up */
const uint16_t LITHIO_START_VALUES_V205[] PROGMEM =
{
${Array.from({ length: start.length / 8 }, (_, i) => `    ${start.slice(i * 8, i * 8 + 8).join(', ')}`).join(',\n')}
};

const uint8_t LITHIO_LUT_V205[] PROGMEM =
{
${lines(fmLut.flat(), 8)}
};

/* Entry and value, the ones after LITHIO_LUT_V205_HF_LEN are for VHF only */
const uint8_t LITHIO_LUT_V205_SSB[] PROGMEM =
{
${lines([...lutCommon, ...lutVhf], 3)}
};

const size_t LITHIO_LUT_V205_LEN = sizeof(LITHIO_LUT_V205);
const size_t LITHIO_LUT_V205_HF_LEN = ${lutCommon.length};
const size_t LITHIO_LUT_V205_VHF_LEN = sizeof(LITHIO_LUT_V205_SSB);

#endif
`;
fs.writeFileSync(images.header, text);

const [a, b, c, d] = streams.map((s) => s.length), list = often.flat().length;
console.log(`Words: FM ${main.length}, SSB ${common.length}, only HF ${onlyHf.length}, only VHF ${onlyVhf.length}`);
console.log(`Bytes: FM ${a} (was ${fm.length * 6}), SSB ${b}, HF ${c}, VHF ${d}, common parts ${list}, LUT changes ${lutCommon.length + lutVhf.length}`);
console.log(`All tables: ${a + b + c + d + list + lutCommon.length + lutVhf.length + 128}, was ${fm.length * 6 + 128}`);
