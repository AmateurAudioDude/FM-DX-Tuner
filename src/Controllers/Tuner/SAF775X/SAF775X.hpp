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

#ifndef FMDX_TUNER_SAF775X_H
#define FMDX_TUNER_SAF775X_H

#include "Dirana3.hpp"
#include "../TunerDriver.hpp"
#include "../RdsGroupBuffer.hpp"
#include "../../../Utils/RingBuffer.hpp"
#include "../../../Utils/Timer.hpp"
#include "I2cDirana3.hpp"

class SAF775X : public TunerDriver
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
    void readQuality();
    void readRds();

    I2cDirana3 i2c{Dirana3::I2C_Addr};
    char tuner[16];

    static constexpr Timer::Interval rdsInterval = 87 / 2;
    static constexpr Timer::Interval qualityInterval = 4;
    RingBuffer<int16_t, int32_t, 100 / qualityInterval> rssi;
    RingBuffer<uint8_t, uint32_t, 300 / qualityInterval> cci;
    bool pilot = false;

    Timer timerQuality;
    Timer timerRds;
};

#endif
