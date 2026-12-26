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

uint8_t
PatchReader::readByte()
{
    return pgm_read_byte(this->data++);
}

void
PatchReader::readPart(uint8_t *part)
{
    part[0] = this->readByte();
    part[1] = this->readByte();
}

void
PatchReader::read(uint16_t  wanted,
                  uint8_t  *word)
{
    if (this->left == 0)
    {
        /* The zeros at the end give index 0, which never comes back */
        uint8_t header[2];
        this->readPart(header);
        this->index = ((uint16_t)header[0] << 2) | (header[1] >> 6);
        this->left = (header[1] & 0x3F) + 1;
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
        this->readPart(&word[0]);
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
