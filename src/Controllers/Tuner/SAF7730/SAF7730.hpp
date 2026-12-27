/*  SPDX-License-Identifier: GPL-3.0-or-later
 *
 *  FM-DX Tuner
 *  Copyright (C) 2023  Konrad Kosmatka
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

#ifndef FMDX_TUNER_SAF7730_H
#define FMDX_TUNER_SAF7730_H

#include "../TunerDriver.hpp"
#include "../RdsGroupBuffer.hpp"
#include "../../../Utils/Timer.hpp"
#include "I2cDirana.hpp"
#include "TEF6730.hpp"
#include "Filter.hpp"
#include "Dirana.hpp"

class SAF7730 : public TunerDriver
{
public:
    void setup();
    bool start();
    void shutdown();
    void hello();
    void loop();

    void resetQuality();
    void resetRds();

    bool setMode(Mode value);
    bool setFrequency(uint32_t value, TuneFlags flags);
    bool setBandwidth(uint32_t value);
    bool setDeemphasis(uint32_t value);
    bool setAgc(uint32_t value);
    bool setAlignment(uint32_t value);
    bool setVolume(uint8_t value);
    bool setOutputMode(OutputMode value);
    bool setCustom(const char *name, const char *value);

    bool getQuality();
    int16_t getQualityRssi(QualityMode mode);
    int16_t getQualityCci(QualityMode mode);
    int16_t getQualityAci(QualityMode mode);
    int16_t getQualityModulation(QualityMode mode);
    int16_t getQualityOffset(QualityMode mode);
    int16_t getQualityBandwidth(QualityMode mode);
    bool getQualityStereo(QualityMode mode);
    
    const char* getName();

    RdsGroupBuffer rdsBuffer;

private:
    void readVersion();
    void readRds();

    I2cDirana i2c{DIRANA_DSP_I2C, DIRANA_IF_I2C};
    char tuner[16];
    TEF6730 tef6730{i2c};
    Filter filter{i2c};
    bool qualityReady = false;
    bool forceFastDetector = false;
    int16_t lastRssi = 0;
    int16_t lastAciRaw = -1;

    Timer timerQualityAvailable;
    Timer timerQualityReset;
};

#endif
