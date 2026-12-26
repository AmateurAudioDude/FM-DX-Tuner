/*  SPDX-License-Identifier: GPL-3.0-or-later
 *
 *  FM-DX Tuner
 *
 *  This program is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU General Public License
 *  as published by the Free Software Foundation; either version 3
 *  of the License, or (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 */

#ifndef FMDX_TUNER_PATCH_READER_H
#define FMDX_TUNER_PATCH_READER_H

#include <stdint.h>

/* Unpacks the words of a patch that was packed with pack-patch.js */
class PatchReader
{
public:
    static constexpr uint8_t wordLength = 6;

    PatchReader(const uint8_t *_data) : data(_data) {};

    /* To be called for every index in order, only
       changes the word when the patch contains it */
    void read(uint16_t wanted, uint8_t *word);

private:
    uint8_t readByte();
    void readPart(uint8_t *part);

    const uint8_t *data;
    uint16_t index = 0;
    uint8_t left = 0;
    uint8_t codes = 0;
    bool second = false;
};

#endif
