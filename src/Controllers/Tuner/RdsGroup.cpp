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
#include "RdsGroup.hpp"

void
RdsGroup::set(const uint16_t *blocks,
              uint8_t         errors)
{
    /* The time of one block in ms, as in RdsGroupBuffer */
    constexpr uint8_t blockDuration = 22;

    if ((millis() - this->lastClear) < blockDuration)
    {
        /* Ignore a group from the previous sync */
        return;
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        this->rdsData[i] = blocks[i];
    }

    this->rdsError = errors;
    this->ready = true;
}

bool
RdsGroup::get(uint16_t **outData,
              uint8_t   *outStatus)
{
    if (!this->ready)
    {
        return false;
    }

    this->ready = false;
    *outData = this->rdsData;
    *outStatus = this->rdsError;
    return true;
}

void
RdsGroup::clear()
{
    this->ready = false;
    this->lastClear = millis();
}
