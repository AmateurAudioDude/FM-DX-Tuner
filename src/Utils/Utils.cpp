/*  SPDX-License-Identifier: GPL-3.0-or-later
 *
 *  FM-DX Tuner
 *  Copyright (C) 2023-2024  Konrad Kosmatka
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
#include "../Comm.hpp"
#include "Utils.hpp"

void
Utils::serialEnd()
{
    Comm.print('\n');
}

void
Utils::serialValue(char     name,
                   uint32_t value)
{
    Comm.print(name);
    Comm.print(value, DEC);
    Utils::serialEnd();
}

void
Utils::serialHex8(uint8_t value)
{
    Comm.print(value >> 4, HEX);
    Comm.print(value & 0xF, HEX);
}

void
Utils::serialHex16(uint16_t value)
{
    Utils::serialHex8((uint8_t)(value >> 8));
    Utils::serialHex8((uint8_t)value);
}

void
Utils::serialHexPi(uint16_t value,
                   uint8_t  error)
{
    serialHex16(value);
    
    while (error--)
    {
        Comm.print('?');
    }
}

void
Utils::serialDecimal(int16_t value)
{
    if (value < 0)
    {
        Comm.print('-');
        value = -value;
    }

    Comm.print(value / 100, DEC);

    const uint8_t fraction = value % 100;
    if (fraction)
    {
        Comm.print('.');
        Comm.print(fraction / 10, DEC);

        /* No zero at the end */
        if (fraction % 10)
        {
            Comm.print(fraction % 10, DEC);
        }
    }
}
