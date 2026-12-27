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

#ifndef FMDX_TUNER_RDSGROUP_H
#define FMDX_TUNER_RDSGROUP_H

#include <stdint.h>

/* RdsGroupBuffer for a chip that always gives the four blocks together,
   without the timing for single blocks, which takes a lot of space */
class RdsGroup
{
public:
    /* 2 bits of errors for each block, the first block in the high ones */
    void set(const uint16_t *blocks, uint8_t errors);
    bool get(uint16_t **outData, uint8_t *outStatus);
    void clear();

private:
    uint16_t rdsData[4];
    uint8_t rdsError;
    bool ready = false;
    uint32_t lastClear = 0;
};

#endif
