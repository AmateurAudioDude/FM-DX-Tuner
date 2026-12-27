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

#include <Arduino.h>
#ifdef ARDUINO_ARCH_AVR
#include <avr/pgmspace.h>
#else
#include <pgmspace.h>
#endif

#include "PatchReader.hpp"
#include "Lithio_V205_p512.hpp"

uint8_t
PatchReader::readByte()
{
    return pgm_read_byte(this->data++);
}

/* The middle or last part of a word, the ones that
   come back often are one byte (see pack-patch.js) */
void
PatchReader::readPart(uint8_t *part)
{
    const uint8_t code = this->readByte();
    const uint8_t kind = code & 0xF0;
    const uint8_t number = code & 0x0F;

    if (kind == 0xB0)
    {
        part[0] = 0x60;
        part[1] = number;
    }
    else if (kind == 0xF0 && number != 0x0F)
    {
        const uint8_t *common = &LITHIO_PATCH_V205_COMMON[number * 2];
        part[0] = pgm_read_byte(common);
        part[1] = pgm_read_byte(common + 1);
    }
    else
    {
        part[0] = code;
        part[1] = this->readByte();
    }
}

void
PatchReader::read(uint16_t  wanted,
                  uint8_t  *word)
{
    if (this->left == 0)
    {
        /* The zeros at the end give index 0, which never comes back */
        const uint8_t high = this->readByte();
        const uint8_t low = this->readByte();
        this->index = ((uint16_t)high << 2) | (low >> 6);
        this->left = (low & 0x3F) + 1;
        this->second = false;
    }

    if (wanted != this->index)
    {
        return;
    }

    if (this->second)
    {
        this->codes <<= 4;
    }
    else
    {
        this->codes = this->readByte();
    }

    const uint8_t last = (this->codes >> 4) & 3;
    word[0] = 0xF0;
    word[1] = 0x00;
    word[2] = 0x70;
    word[3] = 0x00;
    word[4] = (last == 0 ? 0xF0 : (last == 1 ? 0xD0 : 0xD2));
    word[5] = (last == 0 ? 0x00 : 0x80);

    if (this->codes & 0x80)
    {
        word[0] = this->readByte();
        word[1] = this->readByte();
    }

    if (this->codes & 0x40)
    {
        this->readPart(&word[2]);
    }

    if (last == 3)
    {
        this->readPart(&word[4]);
    }

    this->second = !this->second;
    this->index++;
    this->left--;
}
