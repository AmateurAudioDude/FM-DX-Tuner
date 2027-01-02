/*  SPDX-License-Identifier: GPL-3.0-or-later
 *
 *  FM-DX Tuner
 *  Copyright (C) 2023-2025  Konrad Kosmatka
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

#ifndef FMDX_TUNER_TUNERDRIVER_H
#define FMDX_TUNER_TUNERDRIVER_H

#include "../../Protocol.h"
#include "RdsPiBuffer.hpp"

class TunerDriver
{
public:
    enum TuneFlags : uint8_t
    {
        TUNE_DEFAULT = 0,
        TUNE_SCAN = 1 << 0,
        TUNE_SEEK = 1 << 1
    };

    friend inline TuneFlags operator|(TuneFlags a, TuneFlags b)
    {
        return static_cast<TuneFlags>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
    }

    enum QualityMode : uint8_t
    {
        QUALITY_DEFAULT = 0,
        QUALITY_FAST = 1
    };

    /* Not virtual, that takes a lot of space on AVR. The other classes use
       the driver of Config.hpp itself (Driver.hpp), and a driver only needs
       its own version of the functions below when it supports them */
    bool setDemod(Demod value) { return value == DEMOD_AM; }
    bool setFine(int16_t value) { return value == 0; }
    void setCrystal(int16_t value) { (void)value; }
    bool setRdsRaw(bool value) { (void)value; return false; }
    bool getRdsRaw(uint32_t &bits, bool &lost) { (void)bits; (void)lost; return false; }
    bool setMpx(uint8_t blocks, uint8_t wide = 0) { (void)blocks; (void)wide; return false; }
    bool setMpxSlow(uint8_t step) { (void)step; return false; }
    bool getMpx(uint16_t *status) { (void)status; return false; }
    void getMpxSamples(uint8_t index, uint16_t *samples) { (void)index; (void)samples; }
    bool getTone(uint16_t *tone) { (void)tone; return false; }
    bool setQuiet(bool value) { return !value; }
    bool setLowDemod(bool value) { return !value; }
    void setLowEnd(int16_t value) { (void)value; }
    uint32_t getLowEnd() { return 0; }
    bool isInOtherMode() { return false; }
    bool getSquelch() { return true; }
    int16_t getQualityNoise(QualityMode mode) { (void)mode; return -1; }
    int16_t getQualityCoChannel(QualityMode mode) { (void)mode; return -1; }

    Mode getMode();
    uint32_t getFrequency();
    uint32_t getStep();
    uint32_t getBandwidth();
    uint32_t getAlignment();
    Demod getDemod() { return this->demod; }
    int16_t getFine() { return this->fine; }

    /* For the next frequency, before it is set */
    void presetFine(int16_t value) { this->fine = value; }

    /* Each driver also has its own rdsBuffer */
    RdsPiBuffer piBuffer;

protected:
    Mode mode = MODE_NONE;
    uint32_t frequency = 0;
    uint32_t step = 0;
    uint32_t bandwidth = 0;
    uint32_t alignment = 0;

    /* Used in AM mode only, fine is in Hz */
    Demod demod = DEMOD_AM;
    int16_t fine = 0;
};

#endif
