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

#ifndef FMDX_TUNER_TEF668X_H
#define FMDX_TUNER_TEF668X_H

#include "../TunerDriver.hpp"
#include "../RdsGroup.hpp"
#include "../../../Utils/RingBuffer.hpp"
#include "../../../Utils/Timer.hpp"
#include "../../../../Config.hpp"
#include "Lithio.hpp"
#include "I2cTef668x.hpp"

class TEF668X : public TunerDriver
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
    bool setDemod(Demod value);
    bool setFine(int16_t value);
    void setCrystal(int16_t value);
    bool setRdsRaw(bool value);
    bool getRdsRaw(uint32_t &bits, bool &lost);
    uint16_t setMpx(uint8_t kind, uint8_t step = 0);
    bool getMpx(uint16_t *status);
    const uint16_t *getMpxSamples(bool second);
    bool getTone(uint16_t *tone);
    bool setQuiet(bool value);
    bool setLowDemod(bool value);
    void setLowEnd(int16_t value);
    uint32_t getLowEnd() { return (this->lowDemod ? this->endLowFreq : 0); }
    bool isInOtherMode();

    void setBlanker(uint8_t which, const char *values)
    {
        i2c.writeText(MODULE_FM + (which >> 1), FM_Set_NoiseBlanker + (which & 1), values);
    }

    bool getQuality();
    int16_t getQualityRssi(QualityMode mode);
    int16_t getQualityCci(QualityMode mode);
    int16_t getQualityAci(QualityMode mode);
    int16_t getQualityModulation(QualityMode mode);
    int16_t getQualityOffset(QualityMode mode);
    int16_t getQualityBandwidth(QualityMode mode);
    bool getQualityStereo(QualityMode mode);
    bool getSquelch();
    int16_t getQualityNoise(QualityMode mode);
    int16_t getQualityCoChannel(QualityMode mode);

    RdsGroup rdsBuffer;

private:
    /* The chip holds one of these patches at a time,
       another one needs a restart of the chip */
    enum Variant : uint8_t
    {
        VARIANT_FM = 0, /* Broadcast FM, and AM while the chip is locked */
        VARIANT_HF = 1, /* AM, SAM, SSB, CW and narrow FM up to 32 MHz */
        VARIANT_VHF = 2 /* The same from 108 MHz, and from 46 MHz to endLowFreq */
    };

    /* What has its own bandwidth in AM mode */
    enum Kind : uint8_t
    {
        KIND_AM = 0, /* And SAM */
        KIND_SSB = 1,
        KIND_NFM = 2,
        KIND_CW = 3
    };

    void setFrequencyFM(uint32_t value, TuneFlags flags);
    void setFrequencyAM(uint32_t value, TuneFlags flags);
    bool isFrequencyAM(uint32_t value);
    void tuneAM(TuneFlags flags, bool fineOnly = false);
    void followCarrier();
    void resetQuiet();
    void updateQuiet();
    void setCut(uint8_t value);
    void writeFloor();

    bool boot();
    bool setVariant(Variant value);
    void writeDemod();
    void writeSettings();
    void writeSettingsAM();
    void writeBandwidthAM(uint8_t width);
    void writeBandwidthFM();
    void writeAgc(Mode value);
    void writeEqualizer();
    uint8_t getKind();

    State readState();
    void readVersion();
    void readQuality();
    void readRds();
    bool readStereo();
    void patch();
    void patchV205();
    void unlock(uint16_t codeHigh, uint16_t codeLow);
    void unlockMemory();
    void resetMpxPeak();
    bool readPeaks(uint8_t user, uint16_t *data);

    I2cTef668x i2c{LITHIO_I2C};
    uint16_t version = 0;
    bool unlocked = false; /* The memory of the chip */
    bool fmsi = false;
    bool rdsRaw = false;
    bool rdsRawLost = false;
    unsigned long rdsRawStart = 0;
    bool mpx = false;
    uint8_t mpxBlock = 0;
    uint16_t mpxAddress = 0;
    uint16_t mpxTime = 0;
    uint16_t mpxWords[8];
    uint8_t qualityDelay;

    /* FM peaks for getQualityModulation() and getMpx() */
    int16_t highest[2] = {0, 0};
    int16_t lowest[2] = {0, 0};

    Variant variant = VARIANT_FM;
    int32_t tunedAM = 0; /* Hz */
    int16_t crystal = 0; /* 0.1 ppm */

    /* The turn of the sound for SSB, CW and SAM, and
       what SAM adds to stay on the carrier */
    int16_t shift = 0;
    int16_t trim = 0;
    uint8_t toneCount = 0;

    /* Less noise without a station, see updateQuiet() */
    bool quiet = false;
    uint8_t cut = 0;         /* What AM is softer now, 0.1 dB */
    uint8_t quietTicks = 0;
    uint8_t quietCount = 0;
    uint8_t quietHold = 0;
    int16_t turns[2] = {0, 0};
    uint32_t levelAverage = 0; /* SSB, for all of these 4096 is 1 */
    uint32_t noiseNow = 0;
    uint32_t noiseBefore = 0;
    uint32_t floorLevel = 0;   /* What the gain control has */

    /* The width in both AM filters that can be changed
       [0.1 kHz], and the one that was used last */
    uint8_t filters[2] = {30, 40};
    uint8_t filter = 1;

    /* The chip misses settings right after the first tuning, in ms */
    static constexpr uint8_t settleTime = 32;

    /* Settings that the chip loses with a restart */
    static constexpr uint8_t NOT_SET = 0xFF;
    uint16_t widthFM = 0;                            /* kHz, 0 = automatic */
    uint16_t widthsAM[4] = {4000, 2700, 8000, 1500}; /* Hz, for each kind */
    uint8_t agc[2] = {NOT_SET, NOT_SET};
    uint8_t deemphasis = NOT_SET;
    uint8_t outputMode = NOT_SET;
    uint8_t equalizer = NOT_SET;
    uint8_t volume = 100;

    static constexpr uint32_t minHfFreq = 144;
    static constexpr uint32_t maxHfFreq = 27000;
    uint32_t minVhfFreq = 65000;
    static constexpr uint32_t maxVhfFreq = 108000;

    /* With the patches for SSB. Above 210 MHz there are gaps */
    static constexpr uint32_t minWideFreq = 10;
    static constexpr uint32_t maxWideFreq = 32760;
    static constexpr uint32_t maxVhfWideFreq = 327100;

    /* From minVhfFreq to here, FM or with lowDemod the mode of setDemod() */
    uint32_t endLowFreq = 76000;
    bool lowDemod = false;

    /* From here the spectrum is upside down, in Hz */
    static constexpr int32_t mixerChange = 2300000;

    static constexpr Timer::Interval rdsInterval = 87 / 2;
    static constexpr Timer::Interval rdsRawInterval = 27 / 2;
    static constexpr Timer::Interval qualityInterval = (TUNER_I2C_CLOCK >= 200000L) ? 2 : 4;
    RingBuffer<int16_t, int32_t, 100 / qualityInterval> rssi;
    RingBuffer<uint16_t, uint32_t, 300 / qualityInterval> cci;
    RingBuffer<uint16_t, uint32_t, 300 / qualityInterval> bw;

    /* Latest raw quality values for the autosquelch decision (getSquelch).
       Initialised so the squelch stays closed until a valid sample arrives. */
    uint16_t squelchUsn = 0xFFFF;
    uint16_t squelchWam = 0xFFFF;
    int16_t  squelchOffset = 32767;

    /* Latest raw modulation reading of AM [*0.1%],
       exposed via getQualityModulation() */
    uint16_t modulation = 0;

    Timer timerQuality;
#if TUNER_TEF668X_RDS_DAVN == false
    Timer timerRds;
#endif
    Timer timerMute;
    Timer timerUnmute;
    Timer timerTone;
    Timer timerQuiet;
};

#endif
