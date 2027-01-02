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

#include <Arduino.h>
#ifdef ARDUINO_ARCH_AVR
#include <avr/pgmspace.h>
#else
#include <pgmspace.h>
#endif

#include "../../../Comm.hpp"
#include "TEF668X.hpp"
#include "Lithio.hpp"
#include "Lithio_V101_p119.hpp"
#include "Lithio_V102_p224.hpp"
#include "Lithio_V205_p512.hpp"
#include "PatchReader.hpp"
#include "../Common/Bandwidth.hpp"
#include "../../../I2s/I2sDriver.hpp"
#include "../../../Utils/Utils.hpp"
#include "../../../../ConfigTEF668X.hpp"
#include "../../../../ConfigSeek.hpp"

#if TUNER_TEF668X_PATCH_V205
/* Memory of the chip, from TEF6686_ESP32 v3.0.0 by PE5PVB */
static constexpr uint16_t MEMORY_READER = 0x1923;

static constexpr uint16_t MPX_HIGHEST = 0x1D2E;
static constexpr uint16_t MPX_LOWEST = 0x1D2F;
static constexpr uint16_t MPX_POINTER = 0x1D30;
static constexpr uint16_t MPX_FRAMES = 0x1D31;
static constexpr uint16_t WIDE_FRAMES = 0x1D32;
static constexpr uint16_t MPX_PLACE = 0x1D33;
static constexpr uint16_t MPX_SLOW = 0x1D37;
static constexpr uint16_t MPX_SAMPLES = 0x1D3F;
static constexpr uint16_t MPX_RATE = 0x0CA6;

/* The cell with the address of I, with the one of Q 8 after it, and the
   pairs per frame. Not used on FM, see wideAm in images.js */
static constexpr uint16_t WIDE_SOURCE = 0x1D34;
static constexpr uint16_t WIDE_PAIRS = 0x1D35;
static constexpr uint16_t WIDE_OWN = 0x1D36;
static constexpr uint16_t WIDE_RINGS = 0x05B1;

/* Hi-Res goes on in other free blocks. This list is for the chip too: the end
   of each block, below 0, and the start of the next one. The one from X[0200]
   on is only free on FM, and the other modes have X[1AB7] in its place */
static constexpr uint16_t MPX_LIST = 0x1A98;
static constexpr uint8_t MPX_OTHER_BLOCK = 13;
static constexpr uint16_t MPX_BLOCKS[] PROGMEM =
{
    0x10000 - 0x1FFF, 0x1A37,
    0x10000 - 0x1A97, 0x0DBA,
    0x10000 - 0x0DFA, 0x17C8,
    0x10000 - 0x17E8, 0x07EA,
    0x10000 - 0x080A, 0x057E,
    0x10000 - 0x059E, 0x07A0,
    0x10000 - 0x07C0, 0x0200,
    0x10000 - 0x02A0, 0x02E0,
    0
};

static constexpr uint16_t HOOK_MPX = 0x0EA0;
static constexpr uint16_t HOOK_TUNE_HF = 0x0EA0 + 27;
static constexpr uint16_t HOOK_GAIN = 0x0EA0 + 46;
static constexpr uint16_t HOOK_SSB = 0x0EA0 + 47;
static constexpr uint16_t HOOK_NFM = 0x0EA0 + 48;
static constexpr uint16_t HOOK_WIDE = 0x0EA0 + 49;
static constexpr uint16_t HOOK_OFF = 0xDFFF;
static constexpr uint16_t HOOK_DETECTOR = 0x824D;

static constexpr uint16_t FILTER_TAPS = 0x1127;
static constexpr uint16_t FILTER_WIDTH = 0x116B;

/* 19 FM filters of 30 words, the chip only uses 0 to 15 itself */
static constexpr uint16_t FM_FILTERS = 0x1209;
static constexpr uint8_t FM_FILTER_FREE = 17;
static constexpr uint16_t FM_FILTER_WANTED = 0x0BAF;
static constexpr uint16_t FM_FILTER_USED = 0x0BC2;

static constexpr uint16_t OSCILLATOR = 0x0D75;
static constexpr uint16_t LEVEL_SPEED = 0x051F;
static constexpr uint16_t FADE_SPEED = 0x189E;
static constexpr uint16_t ADDED_KHZ = 0x1D03;
static constexpr uint16_t TUNE_REST = 0x17BA;

static constexpr uint16_t SSB_SHIFT = 0x17B9;
static constexpr uint16_t SSB_GAIN = 0x17BC;
static constexpr uint16_t SSB_FLOOR = 0x17BF;
static constexpr uint16_t SSB_FLOOR_SHIFT = 0x17C0;
static constexpr uint16_t SSB_TONE_STEP = 0x17C2;
static constexpr uint16_t SSB_TONE = 0x17C3;
static constexpr uint16_t SSB_GAIN_HOLD = 0x17C5;
static constexpr uint16_t SSB_TONE_FILTER = 0x17C6;
static constexpr uint16_t SSB_FOLLOW_CARRIER = 0x17C7;

static constexpr uint16_t AM_PHASE = 0x050F;
static constexpr uint16_t AM_LEVEL = 0x0526;
static constexpr uint16_t AM_LEVEL_SCALE = 0x0538;
#endif

/* What follows after the mode and the width of FM_Set_Bandwidth */
static constexpr uint8_t FM_BANDWIDTH_REST_LEN = 5;
static constexpr uint16_t FM_BANDWIDTH_REST[] PROGMEM =
{
    100 * 8,  /* Control sensitivity */
    100 * 8,  /* Low level sensitivity */
    56 * 10,  /* Minimum bandwidth */
    236 * 10, /* Nominal bandwidth */
    300       /* Control attack */
};

/* The 32 bits of delay() take more space */
static void __attribute__((noinline))
waitMs(uint8_t time)
{
    delay(time);
}

void
TEF668X::setup()
{
#if TUNER_TEF668X_RDS_DAVN
    pinMode(TUNER_TEF668X_PIN_RDS_DAVN, INPUT);
#endif
#if TUNER_TEF668X_DAC_CONF
    pinMode(TUNER_TEF668X_PIN_DAC_CONF, INPUT_PULLUP);
#endif
    i2c.init();
}

bool
TEF668X::start()
{
    this->mode = MODE_NONE;
    this->variant = VARIANT_FM;
    this->demod = DEMOD_AM;
    this->lowDemod = false;
    this->quiet = false;
    this->cut = 0;
    return this->boot();
}

bool
TEF668X::boot()
{
    waitMs(5);

    if (this->readState() == STATE_BOOT)
    {
        i2c.writeConfig(LITHIO_START);
        waitMs(50);
    }

    this->readVersion();

    i2c.writeConfig(LITHIO_RESET);
    waitMs(5);

    this->patch();

    i2c.writeConfig(LITHIO_START);
    waitMs(50);

    if (this->readState() == STATE_IDLE)
    {
        /* Before the reset the type can be the one that unlockMemory() sets */
        this->readVersion();
        this->unlockMemory();

#if TUNER_TEF668X_REF_CLOCK == 0
        const bool clockSelect = digitalRead(TUNER_TEF668X_PIN_REF_CLOCK);
        const uint32_t refClock = clockSelect ? 4000000 : 9216000;
#else
        const uint32_t refClock = TUNER_TEF668X_REF_CLOCK;
#endif
        i2c.write(MODULE_APPL, APPL_Set_ReferenceClock, 3,
                  (uint16_t)((refClock) >> 16),
                  (uint16_t)((refClock)),
                  (uint16_t)0x0000);

        i2c.write(MODULE_APPL, APPL_Activate, 1, 0x0001);
        waitMs(100);
    }

    if (this->readState() >= STATE_ACTIVE)
    {
        i2c.writeConfig(LITHIO_CONFIG);
        i2c.writeConfig(this->fmsi ? LITHIO_CONFIG_FMSI : LITHIO_CONFIG_STEREO);

        i2c.write(MODULE_APPL, APPL_Set_OperationMode, 1, 0);
        waitMs(32);

        /* The delay of 16 ms seems to be sufifcent for 6687/V205, but
           longer delay can improve compability with untested versions. */

#if TUNER_TEF668X_DAC_CONF
        if (!digitalRead(TUNER_TEF668X_PIN_DAC_CONF))
        {
            /* Output MPX by default when the pin is low */
            i2c.write(MODULE_FM, FM_Set_Specials, 1, 1);
        }
#endif

#if TUNER_TEF668X_PATCH_V205
        this->unlocked = false;
        if (this->version == 205)
        {
            /* The command that reads 4 words, also shows
               whether the memory can be changed */
            constexpr uint16_t reader = 0x63A7;
            uint16_t check = 0;
            i2c.writeMemory(MEMORY_READER, reader);
            i2c.readMemory(MEMORY_Read, MEMORY_READER, 1, &check);
            this->unlocked = (check == reader);
        }

        if (this->unlocked)
        {
            /* The patch adds this to the frequency */
            i2c.writeMemory(ADDED_KHZ, 0);

            /* Before its hooks are on */
            i2c.writeMemory(WIDE_FRAMES, 0);
            i2c.writeMemory(WIDE_OWN, 0x0FFC);
            i2c.writeMemory(WIDE_OWN + 8, 0x0FFD);
            i2c.writeMemory(MPX_PLACE, MPX_LIST);
            for (uint8_t i = 0; i < sizeof(MPX_BLOCKS) / sizeof(uint16_t); i++)
            {
                i2c.writeMemory(MPX_LIST + i, pgm_read_word(&MPX_BLOCKS[i]));
            }

            if (this->variant == VARIANT_FM)
            {
                /* Always on, for the peak deviation */
                i2c.writeMemory(MPX_FRAMES, 0);
                this->resetMpxPeak();
                i2c.writeMemory(HOOK_MPX, 0x998E);
            }
            else
            {
                i2c.writeMemory(MPX_LIST + MPX_OTHER_BLOCK, 0x1AB7);
            }
        }

        /* The chip starts with the one of 4 kHz */
        this->filters[0] = 30;
        this->filters[1] = 40;
        this->filter = 1;
#endif

        this->rdsRaw = false;
        this->mpx = false;
        timerQuality.set(this->qualityInterval);
#if TUNER_TEF668X_RDS_DAVN == false
        timerRds.set(this->rdsInterval);
#endif
        timerUnmute.set(0);

        return true;
    }

    return false;
}

void
TEF668X::shutdown()
{
    i2c.write(MODULE_APPL, APPL_Set_OperationMode, 1, 1);
    this->timerQuality.unset();
#if TUNER_TEF668X_RDS_DAVN == false
     this->timerRds.unset();
#endif
    this->timerMute.unset();
    this->timerUnmute.unset();
}

void
TEF668X::hello()
{
}

void
TEF668X::loop()
{
    if (this->timerQuality.process(Timer::Continous))
    {
        this->readQuality();
    }

    if (mode == MODE_FM && !this->rdsRaw)
    {
#if TUNER_TEF668X_RDS_DAVN
        if (!digitalRead(TUNER_TEF668X_PIN_RDS_DAVN))
#else
        if (this->timerRds.process(Timer::Continous))
#endif
        {
            this->readRds();
        }
    }

    if (this->variant != VARIANT_FM &&
        this->demod == DEMOD_SAM &&
        this->timerTone.process(Timer::Continous))
    {
        this->followCarrier();
    }

    if (this->quiet &&
        this->mode == MODE_AM &&
        this->demod != DEMOD_NFM &&
        this->timerQuiet.process(Timer::Continous))
    {
        this->updateQuiet();
    }

    if (this->timerMute.process(Timer::Oneshot))
    {
        i2c.write(MODULE_AUDIO, AUDIO_Set_Mute, 1, 1);
    }

    if (this->timerUnmute.process(Timer::Oneshot))
    {
        i2c.write(MODULE_AUDIO, AUDIO_Set_Mute, 1, 0);
    }
}

void
TEF668X::resetQuality()
{
    this->rssi.reset();
    this->cci.reset();
    this->bw.reset();
}

void
TEF668X::resetRds()
{
    const uint16_t mode = (this->rdsRaw ? 2 : (this->fmsi ? 3 : 1));
    constexpr uint16_t restart = 1;
    constexpr uint16_t interface = (TUNER_TEF668X_RDS_DAVN ? 2 : 0);
    i2c.write(MODULE_FM, FM_Set_RDS, 3, mode, restart, interface);

    this->rdsRawLost = true;
    this->rdsRawStart = millis();
}

bool
TEF668X::setRdsRaw(bool value)
{
    this->rdsRaw = value;
#if TUNER_TEF668X_RDS_DAVN == false
    if (value)
    {
        this->timerRds.set(this->rdsRawInterval);
    }
    else
    {
        this->timerRds.set(this->rdsInterval);
    }
#endif
    this->resetRds();
    return true;
}

bool
TEF668X::getRdsRaw(uint32_t &bits,
                   bool     &lost)
{
    if (!this->rdsRaw ||
        this->mode != MODE_FM)
    {
        return false;
    }

    /* 32 bits take 27 ms, so anything that is ready
       sooner after a restart is from before it */
    constexpr unsigned long restartTime = 25;
    const bool old = (millis() - this->rdsRawStart) < restartTime;

#if TUNER_TEF668X_RDS_DAVN
    if (!old && digitalRead(TUNER_TEF668X_PIN_RDS_DAVN))
#else
    if (!old && !this->timerRds.process(Timer::Continous))
#endif
    {
        return false;
    }

    uint16_t data[3];
    i2c.read(MODULE_FM, FM_Get_RDS_Data, 3, data);

    constexpr uint16_t invalidState = 0xFFFA;
    if (old ||
        data[0] == invalidState ||
        (data[0] & 0x8000) == 0)
    {
        return false;
    }

    bits = ((uint32_t)data[1] << 16) | data[2];
    lost = this->rdsRawLost || (data[0] & 0x4000);
    this->rdsRawLost = false;
    return true;
}

/* The numbers of Nm, gives the blocks of 8 bytes to
   read, or 0 when that is not possible here */
uint16_t
TEF668X::setMpx(uint8_t kind,
                uint8_t step)
{
#if TUNER_TEF668X_PATCH_V205
    /* FM does not have the 40 kHz, and the other modes have no MPX */
    const bool fm = (this->mode == MODE_FM);
    const bool wide = (kind & 4);
    const bool odd = (kind & 1);
    if (!kind ||
        !this->unlocked ||
        (fm ? (wide && odd) : !wide))
    {
        if (this->mpx)
        {
            i2c.writeMemory(MPX_FRAMES, 0);
            this->mpx = false;
        }
        return 0;
    }

    if (!this->mpx)
    {
        /* Forget the peaks from before */
        uint16_t data[4];
        this->readPeaks(1, data);
        this->mpx = true;
    }

    uint16_t blocks = (fm ? 2560 / 8 : 2304 / 8);
    if (kind < 6)
    {
        blocks = (kind < 3 ? 512 / 8 : 1280 / 8);
    }

    i2c.writeMemory(MPX_FRAMES, 0);
    i2c.writeMemory(MPX_POINTER, MPX_SAMPLES);
    i2c.writeMemory(MPX_PLACE, MPX_LIST);
    this->mpxAddress = MPX_SAMPLES;
    this->mpxBlock = 0;
    this->mpxTime = 0;

    /* A frame has 4 samples of 8 bits, or one pair of 16 bits */
    uint16_t frames = blocks * 2;
    if (wide)
    {
        /* Or 16 pairs, which I2C messages disturb. A frame takes 24.6 us */
        if (!odd)
        {
            frames = blocks / 8;
        }

        i2c.writeMemory(WIDE_SOURCE, odd ? WIDE_RINGS : WIDE_OWN);
        i2c.writeMemory(WIDE_PAIRS, odd ? 1 : 16);
        i2c.writeMemory(WIDE_FRAMES, frames);
        delayMicroseconds(frames * 28 + 40);
        return blocks;
    }

    /* Or only the first sample */
    const bool slow = (kind == 9);
    i2c.writeMemory(MPX_SLOW, slow);

    if (kind == 2)
    {
        /* One frame at a time, with uneven steps so that
           a high tone does not look like a low one */
        const unsigned long start = micros();
        for (uint8_t i = 0; i < 512 / 4; i++)
        {
            i2c.writeMemory(MPX_FRAMES, 1);
            delayMicroseconds(((i * 29) & 63) * step);
        }
        this->mpxTime = (micros() - start) / 4;
        return blocks;
    }

    i2c.writeMemory(MPX_FRAMES, slow ? frames * 4 : frames);
    return blocks;
#else
    (void)kind;
    (void)step;
    return 0;
#endif
}

bool
TEF668X::getMpx(uint16_t *status)
{
#if TUNER_TEF668X_PATCH_V205
    if (!this->mpx)
    {
        return false;
    }

    uint16_t data[4];
    if (!this->readPeaks(1, data))
    {
        return false;
    }

    status[0] = data[0];
    status[1] = data[1];
    i2c.readMemory(MEMORY_Read, MPX_RATE, 1, &status[2]);
    status[3] = this->mpxTime;
    status[4] = data[2] - MPX_SAMPLES;
    return true;
#else
    (void)status;
    return false;
#endif
}

/* The next 4 words, two times from every 8 words of the chip */
const uint16_t*
TEF668X::getMpxSamples(bool second)
{
#if TUNER_TEF668X_PATCH_V205
    if (second)
    {
        return &this->mpxWords[4];
    }

    i2c.readMemory(MEMORY_Read_Words, this->mpxAddress, 8, this->mpxWords);
    this->mpxAddress += 8;

    if ((uint16_t)(this->mpxAddress + pgm_read_word(&MPX_BLOCKS[this->mpxBlock])) == 0)
    {
        i2c.readMemory(MEMORY_Read, MPX_LIST + 1 + this->mpxBlock, 1, &this->mpxAddress);
        this->mpxBlock += 2;
    }
#else
    (void)second;
#endif
    return this->mpxWords;
}

void
TEF668X::resetMpxPeak()
{
#if TUNER_TEF668X_PATCH_V205
    /* Any sample replaces these */
    i2c.writeMemory(MPX_HIGHEST, 0x8000);
    i2c.writeMemory(MPX_LOWEST, 0x7FFF);
#endif
}

/* The chip keeps the peaks until they are read, but there are two users of
   them: 0 = the level line, 1 = the MPX samples. False when the samples are
   not ready yet. The data is the highest and lowest value, the end of the
   samples and what is left to do */
bool
TEF668X::readPeaks(uint8_t   user,
                   uint16_t *data)
{
#if TUNER_TEF668X_PATCH_V205
    i2c.readMemory(MEMORY_Read_Words, MPX_HIGHEST, 4, data);
    this->resetMpxPeak();

    for (uint8_t i = 0; i < 2; i++)
    {
        this->highest[i] = max(this->highest[i], (int16_t)data[0]);
        this->lowest[i] = min(this->lowest[i], (int16_t)data[1]);
    }

    if (user == 1 && data[3])
    {
        return false;
    }

    data[0] = this->highest[user];
    data[1] = this->lowest[user];
    this->highest[user] = 0x8000;
    this->lowest[user] = 0x7FFF;
    return true;
#else
    (void)user;
    (void)data;
    return false;
#endif
}

bool
TEF668X::setVariant(Variant value)
{
    if (this->variant == value)
    {
        return false;
    }

    const bool raw = this->rdsRaw;
    i2c.write(MODULE_AUDIO, AUDIO_Set_Mute, 1, 1);
    waitMs(5);

#if defined(ARDUINO_ARCH_STM32) && AUDIO_I2S_ENABLED
    /* The restart stops the I2S clocks, the receiver only finds
       the start of a sample when it is started again after it */
    I2sDriver_Stop();
#endif

    this->variant = value;
    this->floorLevel = 0;
    if (this->boot() ||
        this->boot())
    {
#if defined(ARDUINO_ARCH_STM32) && AUDIO_I2S_ENABLED
        I2sDriver_Start();
#endif
    }

    this->setRdsRaw(raw);
    if (value != VARIANT_FM)
    {
        this->writeDemod();
    }

    return true;
}

void
TEF668X::writeDemod()
{
#if TUNER_TEF668X_PATCH_V205
    const bool nfm = (this->demod == DEMOD_NFM);
    const bool ssb = (this->demod != DEMOD_AM && !nfm);

    /* The gain control of SSB starts from zero, the filter of
       the tone (from SSB_TONE_STEP) too. After a restart of
       the chip these can hold anything */
    for (uint16_t i = SSB_GAIN; i <= SSB_FOLLOW_CARRIER; i++)
    {
        i2c.writeMemory(i, 0);
    }
    i2c.writeMemory(SSB_GAIN_HOLD, 24000); /* 0.6 s */
    if (this->floorLevel)
    {
        this->writeFloor();
    }
    i2c.writeMemory(SSB_FOLLOW_CARRIER, (this->demod == DEMOD_SAM));

    /* CW sends the tone, SAM corrects the frequency */
    this->toneCount = 0;
    this->timerTone.set(this->demod == DEMOD_CW ? 4 : 100);

    i2c.writeMemory(HOOK_SSB, HOOK_OFF);
    i2c.writeMemory(HOOK_NFM, (nfm ? HOOK_DETECTOR : HOOK_OFF));

    /* The one of SSB leads to the same code for the 600 kHz */
    i2c.writeMemory(HOOK_WIDE, (ssb ? HOOK_OFF : 0x824B));
    i2c.writeMemory(HOOK_GAIN, (ssb ? 0x824B : HOOK_OFF));
    i2c.writeMemory(HOOK_SSB, (ssb ? HOOK_DETECTOR : HOOK_OFF));
    if (this->variant == VARIANT_HF)
    {
        i2c.writeMemory(HOOK_TUNE_HF, 0xB083);
    }
#endif
}

void
TEF668X::writeSettings()
{
    waitMs(this->settleTime);

    if (this->variant == VARIANT_FM)
    {
        this->setDeemphasis(this->deemphasis);
        this->setOutputMode((OutputMode)this->outputMode);
        this->writeEqualizer();
        this->writeBandwidthFM();
        this->writeAgc(MODE_FM);
    }

    this->writeSettingsAM();
    this->writeAgc(MODE_AM);
    this->setVolume(this->volume);
    this->alignment = 0;

    constexpr Timer::Interval unmuteDelay = 40;
    this->timerUnmute.set(unmuteDelay);
}

uint8_t
TEF668X::getKind()
{
    if (this->variant != VARIANT_FM)
    {
        switch (this->demod)
        {
            case DEMOD_USB:
            case DEMOD_LSB:
                return KIND_SSB;

            case DEMOD_NFM:
                return KIND_NFM;

            case DEMOD_CW:
                return KIND_CW;

            default:
                break;
        }
    }

    return KIND_AM;
}

void
TEF668X::writeSettingsAM()
{
    const uint8_t kind = this->getKind();
    const uint16_t width = this->widthsAM[kind];
    const bool ssb = (kind == KIND_SSB || kind == KIND_CW);
    const bool am = (kind == KIND_AM &&
                     (this->variant == VARIANT_FM || this->demod == DEMOD_AM));

    /* SSB has a filter of 1.8 or 3 kHz, which also removes the
       other sideband. The rest is a filter in the sound */
    uint8_t filter = width / 100;
    uint16_t highcut = 6000;
    uint16_t highcutLimit = 8000;
    if (ssb)
    {
        filter = 30;
        highcut = (width <= 1500 ? 1350 : (width <= 2100 ? 1650 : 2200));
        highcutLimit = 2700;
        if (kind == KIND_SSB && width <= 2700)
        {
            filter = 18;
            highcutLimit = 2100;
        }
    }

    this->writeBandwidthAM(filter);
    i2c.write(MODULE_AM, AM_Set_HighCut_Min, 2, ((am || ssb) && width <= highcutLimit), highcut);
    i2c.write(MODULE_AM, AM_Set_SoftMute_Max, 2, am, 250);

#if TUNER_TEF668X_PATCH_V205
    if (kind == KIND_CW)
    {
        i2c.writeMemory(SSB_TONE_FILTER, (width == 200));
    }
#endif
}

void
TEF668X::writeBandwidthAM(uint8_t width)
{
#if TUNER_TEF668X_PATCH_V205
    /* The chip has sets of 16 taps for 3, 4, 6 and 8 kHz. The first two
       are in its memory and can hold any filter. A new one goes to the
       set that is not in use, which is selected after that */
    uint8_t id = 0;
    Bandwidth::lookup(LITHIO_BANDWIDTH_AM_V205, width, &id);

    if (this->unlocked &&
        id < LITHIO_FILTER_AM_COUNT)
    {
        if (this->filters[this->filter] != width)
        {
            this->filter ^= 1;
        }

        if (this->filters[this->filter] != width)
        {
            for (uint8_t i = 0; i < 16; i++)
            {
                const uint8_t tap = id * 8 + (i < 8 ? i : 15 - i);
                i2c.writeMemory(FILTER_TAPS + this->filter * 16 + i,
                                pgm_read_word(&LITHIO_FILTER_AM[tap]));
            }

            i2c.writeMemory(FILTER_WIDTH + this->filter, width);
            this->filters[this->filter] = width;
        }

        width = (this->filter ? 40 : 30);
    }
#endif

    i2c.write(MODULE_AM, AM_Set_Bandwidth, 2, 0, width);
}

bool
TEF668X::setDemod(Demod value)
{
    if (value == this->demod)
    {
        return true;
    }

    if (!this->unlocked)
    {
        return false;
    }

    this->demod = value;
    this->fine = 0;
    this->setCut(0);

    if (this->mode == MODE_AM)
    {
        this->writeDemod();
        this->writeSettingsAM();
        this->tuneAM(TUNE_DEFAULT);
        this->qualityDelay = 32;
    }

    return true;
}

bool
TEF668X::setFine(int16_t value)
{
    if (this->variant == VARIANT_FM)
    {
        return false;
    }

    constexpr int16_t limit = 999;
    this->fine = constrain(value, -limit, limit);
    this->tuneAM(TUNE_DEFAULT, true);
    return true;
}

void
TEF668X::setCrystal(int16_t value)
{
    this->crystal = value;
    this->setFine(this->fine);
}

bool
TEF668X::isFrequencyAM(uint32_t value)
{
    if (this->unlocked)
    {
        return (value >= this->minWideFreq && value <= this->maxWideFreq) ||
               (value > this->maxVhfFreq && value <= this->maxVhfWideFreq) ||
               (this->lowDemod && value >= this->minVhfFreq && value < this->endLowFreq);
    }

    return (value >= this->minHfFreq && value <= this->maxHfFreq);
}

bool
TEF668X::setLowDemod(bool value)
{
    if (value && !this->unlocked)
    {
        return false;
    }

    this->lowDemod = value;
    return true;
}

void
TEF668X::setLowEnd(int16_t value)
{
    this->endLowFreq = (uint32_t)value * 100;
}

/* After setLowDemod() or setLowEnd(), when the frequency has to be set again */
bool
TEF668X::isInOtherMode()
{
    return (this->mode == MODE_AM) != this->isFrequencyAM(this->frequency);
}

void
TEF668X::tuneAM(TuneFlags flags,
                bool      fineOnly)
{
    const bool vhf = (this->frequency > this->maxWideFreq);
    const bool restarted = this->setVariant(vhf ? VARIANT_VHF : (this->unlocked ? VARIANT_HF : VARIANT_FM));

    const int16_t unit = (vhf ? 10000 : 1000);
    int32_t hz = (int32_t)this->frequency * 1000 +
                 (int32_t)this->frequency * this->crystal / 10000;

#if TUNER_TEF668X_PATCH_V205
    if (this->variant != VARIANT_FM)
    {
        int32_t station = hz + this->fine;
        const bool turned = ((flags & TUNE_SCAN) == 0 &&
                             this->demod != DEMOD_AM &&
                             this->demod != DEMOD_NFM);
        if (turned)
        {
            /* The chip is tuned 2.5 kHz beside the station, or 1.5 kHz with the
               filter of 1.8 kHz, and the patch turns the sound back by the
               difference. SAM is on the carrier itself. Fine tuning only moves
               the chip in steps of 500 Hz, as each one mutes the sound */
            int16_t beside = (this->widthsAM[KIND_SSB] <= 2700 ? 1500 : 2500);
            if (this->demod == DEMOD_LSB)
            {
                beside = -beside;
            }
            else if (this->demod == DEMOD_SAM)
            {
                beside = 0;
            }
            else if (this->demod == DEMOD_CW)
            {
                /* The carrier gives a tone of 700 Hz */
                beside = 1500;
                station -= 700;
            }

            hz += beside + (this->fine + 1250) / 500 * 500 - 1000;
        }
        else
        {
            hz = station;
        }

        /* The steps of the patch */
        hz += 50;
        hz -= hz % 100;

        if (turned)
        {
            int32_t shift = hz - station;
            if (hz >= this->mixerChange)
            {
                shift = -shift;
            }

            /* 65536 is one turn per sample, at 40612 samples per second */
            this->shift = (shift * 413) >> 8;
            this->trim = 0;
            i2c.writeMemory(SSB_SHIFT, this->shift);
        }

        if (fineOnly && hz == this->tunedAM)
        {
            return;
        }

        /* The chip has steps of 1 or 10 kHz, the patch adds the rest in 100 Hz */
        i2c.writeMemory(TUNE_REST, (uint16_t)(hz % unit / 100));
    }
    else
    {
        hz += 500;
    }

    if (this->unlocked)
    {
        /* The patch mutes for a shorter time, which needs these */
        i2c.writeMemory(LEVEL_SPEED, 3000);
        i2c.writeMemory(FADE_SPEED, 807);
    }
#else
    (void)flags;
    (void)fineOnly;
    hz += 500;
#endif

    this->tunedAM = hz;
    constexpr uint16_t modePreset = 1;
    i2c.write(MODULE_AM, AM_Tune_To, 2, modePreset, (uint16_t)(hz / unit));

    if (restarted)
    {
        this->writeSettings();
    }

    this->bandwidth = this->widthsAM[this->getKind()];
    this->resetQuiet();
}

/* Less noise without a station, after updateLevel() of TEF6686_ESP32 v3.0.0 by
   PE5PVB, without floating point. AM is always equally loud, so the volume goes
   down up to 12 dB when there is no carrier. For SSB the gain control gets a
   lowest level of 5 times the noise */
bool
TEF668X::setQuiet(bool value)
{
#if TUNER_TEF668X_PATCH_V205
    if (!this->unlocked)
    {
        return !value;
    }

    this->quiet = value;
    this->resetQuiet();

    if (!value)
    {
        this->setCut(0);
        if (this->floorLevel)
        {
            this->floorLevel = 0;
            this->writeFloor();
        }
    }
    return true;
#else
    return !value;
#endif
}

void
TEF668X::resetQuiet()
{
    this->turns[0] = 0;
    this->turns[1] = 0;
    this->quietTicks = 0;
    this->quietCount = 0;
    this->quietHold = 0;
    this->levelAverage = 0;
    this->noiseNow = 0;
    this->noiseBefore = 0;
    this->timerQuiet.set(10);
}

/* In 0.1 dB */
void
TEF668X::setCut(uint8_t value)
{
    if (this->cut != value)
    {
        this->cut = value;
        this->setVolume(this->volume);
    }
}

void
TEF668X::writeFloor()
{
#if TUNER_TEF668X_PATCH_V205
    uint32_t value = this->floorLevel;
    uint8_t shift = 12;
    while (shift > 0 && value > 16383)
    {
        value >>= 1;
        shift--;
    }

    i2c.writeMemory(SSB_FLOOR_SHIFT, shift);
    i2c.writeMemory(SSB_FLOOR, (uint16_t)min(value, (uint32_t)16383));
#endif
}

void
TEF668X::updateQuiet()
{
#if TUNER_TEF668X_PATCH_V205
    /* Between two reads the phase always turns by the same angle with
       a carrier, and by a random one with noise */
    uint16_t before = 0;
    uint16_t now = 0;
    i2c.readMemory(MEMORY_Read, AM_PHASE, 1, &before);
    delayMicroseconds(250);
    i2c.readMemory(MEMORY_Read, AM_PHASE, 1, &now);

    /* The average sine and cosine of that angle, a parabola is
       close enough. 4096 when all of them are the same */
    uint8_t angle = (uint16_t)(now - before) >> 8;
    for (uint8_t i = 0; i < 2; i++)
    {
        const int16_t part = (int8_t)angle;
        this->turns[i] += part * (128 - abs(part)) / 32 - this->turns[i] / 32;
        angle += 64;
    }

    /* The rest 10 times a second */
    if (++this->quietTicks < 10)
    {
        return;
    }
    this->quietTicks = 0;

    constexpr int16_t half = 2048;
    const int16_t x = abs(this->turns[0]);
    const int16_t y = abs(this->turns[1]);
    const int16_t carrier = max(x, y) + min(x, y) * 3 / 8;
    const bool station = (carrier > half);

    if (this->demod == DEMOD_AM)
    {
        if (this->quietCount < 3)
        {
            this->quietCount++;
            return;
        }

        /* A weak station stays open for 2 seconds */
        if (station)
        {
            this->quietHold = 20;
        }
        else if (this->quietHold)
        {
            this->quietHold--;
        }

        const int wanted = (this->quietHold ? 0 : min((half - carrier) * 15 / 128, 120));
        const int last = this->cut;
        this->setCut(wanted > last ? min(wanted, last + 15) : max(wanted, last - 40));
        return;
    }

    uint16_t level = 0;
    uint16_t scale = 0;
    i2c.readMemory(MEMORY_Read, AM_LEVEL, 1, &level);
    i2c.readMemory(MEMORY_Read, AM_LEVEL_SCALE, 1, &scale);
    if (scale > 15)
    {
        return;
    }

    /* 4096 is 1 */
    const uint32_t strength = ((uint32_t)level << 12) >> scale;
    if (this->levelAverage == 0)
    {
        this->levelAverage = strength;
    }
    else
    {
        this->levelAverage += (int32_t)(strength - this->levelAverage) / 16 * 5;
    }

    if (this->quietCount < 5)
    {
        this->quietCount++;
        return;
    }

    if (station)
    {
        return;
    }

    /* The noise is the lowest level of the last 3 to 6 seconds */
    if (this->noiseNow == 0 ||
        this->levelAverage < this->noiseNow)
    {
        this->noiseNow = this->levelAverage;
    }

    if (++this->quietCount >= 35)
    {
        this->quietCount = 5;
        this->noiseBefore = this->noiseNow;
        this->noiseNow = this->levelAverage;
    }

    uint32_t noise = this->noiseNow;
    if (this->noiseBefore != 0 &&
        this->noiseBefore < noise)
    {
        noise = this->noiseBefore;
    }

    const uint32_t wanted = noise * 5;
    if (this->noiseBefore == 0 &&
        wanted >= this->floorLevel)
    {
        /* Too early, it can still be a station */
        return;
    }

    const uint32_t margin = this->floorLevel / 8;
    if (wanted > this->floorLevel + margin ||
        wanted < this->floorLevel - margin)
    {
        this->floorLevel = wanted;
        this->writeFloor();
    }
#endif
}

/* SAM: the patch turns the phase after the carrier, which holds it up to about
   40 Hz away. The filter of the tone shows the angle that is left. Near the
   carrier the angle stands still, and the shift goes on until it is zero. Further
   away the angle turns, and the shift goes on by how far it turned between two
   reads, about 0.5 ms. After followCarrier() of TEF6686_ESP32 v3.0.0 by PE5PVB,
   without floating point */
void
TEF668X::followCarrier()
{
#if TUNER_TEF668X_PATCH_V205
    int16_t before[4];
    int16_t now[4];
    i2c.readMemory(MEMORY_Read_Words, SSB_TONE, 4, (uint16_t*)before);
    i2c.readMemory(MEMORY_Read_Words, SSB_TONE, 4, (uint16_t*)now);

    int16_t size = 0;
    for (uint8_t i = 0; i < 2; i++)
    {
        before[i] /= 2;
        now[i] /= 2;
        const int16_t part = abs(now[i]);
        size = max(size, part);
    }

    constexpr int16_t noCarrier = 250;
    if (size < noCarrier)
    {
        return;
    }

    const int32_t turned = (int32_t)before[0] * now[1] - (int32_t)before[1] * now[0];
    const int16_t part = size / 16;
    int16_t change = turned / ((int32_t)part * part);

    /* About 15 Hz */
    if (abs(change) < 12)
    {
        change = now[1] / (size / 24);
        if (now[0] < 0)
        {
            /* More than 90 degrees */
            change = (now[1] < 0 ? -48 : 48);
        }
    }

    /* 400 is 250 Hz */
    this->trim = constrain(this->trim - change, -400, 400);
    i2c.writeMemory(SSB_SHIFT, this->shift + this->trim);
#endif
}

/* The strength and phase of the tone of CW, every 4 ms */
bool
TEF668X::getTone(uint16_t *tone)
{
#if TUNER_TEF668X_PATCH_V205
    if (this->getKind() != KIND_CW ||
        !this->timerTone.process(Timer::Continous))
    {
        return false;
    }

    if ((this->toneCount++ & 63) == 0)
    {
        /* 700 Hz, the sample rate follows the oscillator
           that the chip picks itself when it tunes */
        uint16_t oscillator = 0;
        i2c.readMemory(MEMORY_Read, OSCILLATOR, 1, &oscillator);
        int16_t step = (oscillator == 1 ? 1087 : 1129);
        if (this->tunedAM >= this->mixerChange)
        {
            step = -step;
        }
        i2c.writeMemory(SSB_TONE_STEP, step);
    }

    i2c.readMemory(MEMORY_Read_Words, SSB_TONE, 4, tone);
    return true;
#else
    (void)tone;
    return false;
#endif
}

bool
TEF668X::setMode(Mode value)
{
    switch (value)
    {
        case MODE_FM:
        {
            this->setCut(0);
            const bool restarted = this->setVariant(VARIANT_FM);
            constexpr uint16_t modePreset = 1;
            this->step = 10;
            if (this->frequency < this->minVhfFreq)
            {
                this->frequency = 65000;
            }
            else if (this->frequency > this->maxVhfFreq)
            {
                this->frequency = this->maxVhfFreq;
            }
            i2c.write(MODULE_FM, FM_Tune_To, 2, modePreset, this->frequency / 10);
            if (restarted)
            {
                this->writeSettings();
            }
            this->bandwidth = (uint32_t)this->widthFM * 1000;
            break;
        }

        case MODE_AM:
            this->setMpx(0);
            this->step = 1;
            if (!this->isFrequencyAM(this->frequency))
            {
                this->frequency = constrain(this->frequency, this->minHfFreq, this->maxHfFreq);
            }
            this->tuneAM(TUNE_DEFAULT);
            break;

        default:
            return false;
    }

    if (this->mode == MODE_NONE)
    {
        waitMs(this->settleTime);
    }

    this->mode = value;
    this->qualityDelay = 32;
    return true;
}

void
TEF668X::setFrequencyFM(uint32_t  value,
                        TuneFlags flags)
{
    this->frequency = value / 10 * 10;

    if (this->mode != MODE_FM)
    {
        /* The frequency will be set together with mode */
        this->setMode(MODE_FM);
        return;
    }

    /* Use Jump instead of Preset mode for shorter mute */
    constexpr uint16_t modeJump = 4;
    i2c.write(MODULE_FM, FM_Tune_To, 2, modeJump, this->frequency / 10);

    if ((flags & TUNE_SCAN) == 0)
    {
        constexpr Timer::Interval muteDelay = 3;
        this->timerMute.set(muteDelay);
        constexpr Timer::Interval unmuteDelay = 7;
        this->timerUnmute.set(unmuteDelay);
    }

    this->qualityDelay = (flags & TUNE_SEEK) ? SEEK_QUALITY_DELAY : 2;
}

void
TEF668X::setFrequencyAM(uint32_t  value,
                        TuneFlags flags)
{
    this->frequency = value;

    if (this->mode != MODE_AM)
    {
        /* The frequency will be set together with mode */
        this->setMode(MODE_AM);
        return;
    }

    this->tuneAM(flags);
    this->qualityDelay = (flags & TUNE_SEEK) ? SEEK_QUALITY_DELAY : 2;
}

bool
TEF668X::setFrequency(uint32_t  value,
                      TuneFlags flags)
{
    /* A scan always uses FM where that is possible */
    const bool am = this->isFrequencyAM(value);
    if (value >= this->minVhfFreq &&
        value <= this->maxVhfFreq &&
        (!am || (flags & TUNE_SCAN)))
    {
        this->setFrequencyFM(value, flags);
    }
    else if (am)
    {
        this->setFrequencyAM(value, flags);
    }
    else
    {
        return false;
    }

    if (this->alignment != 0)
    {
        this->setAlignment(0);
    }

    return true;
}

bool
TEF668X::setBandwidth(uint32_t value)
{
    if (this->mode == MODE_FM)
    {
        const uint16_t wanted = value / 1000;
        this->widthFM = (value == 0 ? 0 : Bandwidth::lookup(LITHIO_BANDWIDTH_FM, wanted, NULL));
#if TUNER_TEF668X_PATCH_V205
        /* Only when asked for exactly, other low values still give 56 kHz */
        if (this->unlocked &&
            Bandwidth::lookup(LITHIO_BANDWIDTH_FM_V205, wanted, NULL) == wanted)
        {
            this->widthFM = wanted;
        }
#endif
        this->writeBandwidthFM();
        this->bandwidth = (uint32_t)this->widthFM * 1000;
        return true;
    }

    if (this->mode == MODE_AM)
    {
        const uint8_t kind = this->getKind();
        uint16_t width;
        if (kind == KIND_SSB || kind == KIND_CW)
        {
            width = (value > 2700 ? 4000 :
                    (value > 2100 || value == 0 ? 2700 :
                    (value > 1500 ? 2100 : 1500)));

            if (kind == KIND_CW && value > 0 && value <= 200)
            {
                width = 200;
            }
        }
        else
        {
            /* The highest ones are meant for FM */
            uint8_t wanted = (value > 20000 ? 80 : value / 100);
            if (value == 0)
            {
                wanted = (kind == KIND_NFM ? 80 : 30);
            }

            width = Bandwidth::lookup((this->unlocked ? LITHIO_BANDWIDTH_AM_V205 : LITHIO_BANDWIDTH_AM), wanted, NULL) * 100;
        }

        this->widthsAM[kind] = width;
        this->writeSettingsAM();
        this->bandwidth = width;
        return true;
    }

    return false;
}

void
TEF668X::writeBandwidthFM()
{
    const uint16_t width = this->widthFM;
    const uint16_t mode = (width == 0 ? 1 : 0);
    constexpr uint16_t minBandwidth = 56;

    i2c.writeRest(MODULE_FM, FM_Set_Bandwidth,
                  mode,
                  (width < minBandwidth ? minBandwidth : width) * 10,
                  FM_BANDWIDTH_REST, FM_BANDWIDTH_REST_LEN);

#if TUNER_TEF668X_PATCH_V205
    uint8_t id = 0;
    if (!this->unlocked ||
        Bandwidth::lookup(LITHIO_BANDWIDTH_FM_V205, width, &id) != width)
    {
        return;
    }

    /* The chip selects 56 kHz a moment after the command,
       then the own filter is not in use and can be changed */
    waitMs(10);
    uint16_t address = FM_FILTERS + 30 * FM_FILTER_FREE;
    i2c.writeMemory(address, 0);
    for (uint8_t i = 0; i < LITHIO_FILTER_FM_TAPS; i++)
    {
        i2c.writeMemory(++address, pgm_read_word(&LITHIO_FILTER_FM[id * LITHIO_FILTER_FM_TAPS + i]));
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        i2c.writeMemory(FM_FILTER_WANTED, FM_FILTER_FREE); /* For the next tuning */
        i2c.writeMemory(FM_FILTER_USED, FM_FILTER_FREE);
        waitMs(3);
    }
#endif
}

bool
TEF668X::setDeemphasis(uint32_t value)
{
    this->deemphasis = value;
    if (value > 2)
    {
        return false;
    }

    /* 0 = 50 us, 1 = 75 us, 2 = off */
    i2c.write(MODULE_FM, FM_Set_Deemphasis, 1, (value == 0 ? 500 : (value == 1 ? 750 : 0)));
    return true;
}

bool
TEF668X::setAgc(uint32_t value)
{
    if (this->mode != MODE_FM &&
        this->mode != MODE_AM)
    {
        return false;
    }

    this->agc[this->mode] = min(value, (uint32_t)3);
    this->writeAgc(this->mode);
    return true;
}

void
TEF668X::writeAgc(Mode mode)
{
    const uint8_t value = this->agc[mode];
    if (value == NOT_SET)
    {
        return;
    }

    /* From 92 to 84 dBuV on FM and from 102 to 94 dBuV on AM.
       No map() here and below, its 32 bits take a lot of space */
    const uint8_t lower = value * 80 / 3;

    if (mode == MODE_FM)
    {
        i2c.write(MODULE_FM, FM_Set_RFAGC, 2, 920 - lower, 0);
    }
    else
    {
        i2c.write(MODULE_AM, AM_Set_RFAGC, 1, 1020 - lower);
    }
}

bool
TEF668X::setAlignment(uint32_t value)
{
    /* 6 dB steps, max attenuation is 36 dB */
    constexpr uint8_t limit = 36;
    value += 3;
    const uint8_t level = (value >= limit ? limit : (uint8_t)value / 6 * 6);
    this->alignment = level;

    if (this->mode == MODE_FM)
    {
        i2c.write(MODULE_FM, FM_Set_Antenna, 2, (uint16_t)level * 10, 420);
        return true;
    }
    else if (this->mode == MODE_AM)
    {
        i2c.write(MODULE_AM, AM_Set_Antenna, 1, (uint16_t)level * 10);
        return true;
    }

    return false;
}

bool
TEF668X::setVolume(uint8_t value)
{
    this->volume = value;
    int16_t volume = (int16_t)value * 6 - 600;

    if (value != 0)
    {
        constexpr int16_t gain =
            static_cast<int16_t>(TUNER_TEF668X_VOLUME_GAIN * 10.0f +
                                (TUNER_TEF668X_VOLUME_GAIN >= 0 ? 0.5f : -0.5f));
        volume = max(volume + gain - this->cut, -600);
    }

    i2c.write(MODULE_AUDIO, AUDIO_Set_Volume, 1, volume);
    return true;
}

bool
TEF668X::setOutputMode(OutputMode value)
{
    this->outputMode = value;
    switch (value)
    {
        case OUTPUT_MODE_STEREO:
        case OUTPUT_MODE_MONO:
#if TUNER_TEF668X_DAC_CONF == false
            i2c.write(MODULE_FM, FM_Set_Specials, 1, 0);
#endif
            i2c.write(MODULE_FM, FM_Set_Stereo_Min, 2, (value == OUTPUT_MODE_MONO ? 2 : 0), 400);
            return true;

        case OUTPUT_MODE_MPX:
            i2c.write(MODULE_FM, FM_Set_Specials, 1, 1);
            return true;

        default:
            return false;
    }
}

bool
TEF668X::setCustom(const char *name,
                   const char *value)
{
    this->equalizer = (value[0] == '1' ? 2 : 0) | (value[1] == '1' ? 1 : 0);
    this->writeEqualizer();
    /* TODO */
    return true;
}

void
TEF668X::writeEqualizer()
{
    if (this->equalizer == NOT_SET)
    {
        return;
    }

    i2c.write(MODULE_FM, FM_Set_ChannelEqualizer, 1, (this->equalizer >> 1));
    i2c.write(MODULE_FM, FM_Set_MphSuppression, 1, (this->equalizer & 1));
}

bool
TEF668X::getQuality()
{
    if (!this->rssi.isAvailable())
    {
        /* Force update */
        this->readQuality();

        if (this->rssi.isAvailable())
        {
            /* Reset timer if force update succedeed */
            this->timerQuality.set(this->qualityInterval);
            return true;
        }

        return false;
    }

    return true;
}

int16_t
TEF668X::getQualityRssi(QualityMode mode)
{
    if (!this->rssi.isAvailable())
    {
        return 0;
    }

    const bool fast = (mode == TunerDriver::QUALITY_FAST);
    const int16_t value = fast ? this->rssi.getLast() : this->rssi.getAvg();

    /* [dBf] = [dBµV] - 10 * log10(75) + 30
       [dBf] = [dBµV] + 11.25
       TODO: Use dBµV as main unit */
    constexpr int16_t dbfOffset = 1125;

    return value + dbfOffset;
}

int16_t
TEF668X::getQualityCci(QualityMode mode)
{
    if (!this->cci.isAvailable())
    {
        return -1;
    }

    constexpr int16_t wamMin = 32;
    constexpr int16_t wamMax = 360;

    const bool fast = (mode == TunerDriver::QUALITY_FAST);
    const int16_t value = fast ? this->cci.getLast() : this->cci.getAvg();
    const uint16_t wam = constrain(value, wamMin, wamMax);
    return (wam - wamMin) * 100U / (wamMax - wamMin);
}

int16_t
TEF668X::getQualityAci(QualityMode mode)
{
    if (this->mode != MODE_FM ||
        !this->bw.isAvailable() ||
        this->bandwidth != 0)
    {
        return -1;
    }

    constexpr int16_t bwMin = 56;
    constexpr int16_t bwMax = 236;

    const int16_t value = this->bw.getAvg();
    const uint16_t bw = constrain(value, bwMin, bwMax);
    return (bwMax - bw) * 100U / (bwMax - bwMin);
}

int16_t
TEF668X::getQualityModulation(QualityMode mode)
{
    (void)mode;

    if (this->mode != MODE_FM)
    {
        return this->modulation;
    }

    /* The highest deviation since the last time [*0.1 kHz], from half the
       distance between the peaks. 14540 is 75 kHz at a rate of 0x4B00 */
#if TUNER_TEF668X_PATCH_V205
    if (this->unlocked)
    {
        uint16_t data[4];
        this->readPeaks(0, data);
        if ((int16_t)data[0] < (int16_t)data[1])
        {
            return 0;
        }

        uint16_t rate = 0;
        i2c.readMemory(MEMORY_Read, MPX_RATE, 1, &rate);
        const uint16_t span = data[0] - data[1];
        const uint16_t scaled = ((uint32_t)span * rate) >> 16;
        return ((uint32_t)scaled * 5770) >> 16;
    }
#endif

    return -1;
}

int16_t
TEF668X::getQualityOffset(QualityMode mode)
{
    (void)mode;

    if (!this->rssi.isAvailable())
    {
        return -1;
    }

    return this->squelchOffset;
}

int16_t
TEF668X::getQualityNoise(QualityMode mode)
{
    (void)mode;

    if (!this->rssi.isAvailable())
    {
        return -1;
    }

    return this->squelchUsn;
}

int16_t
TEF668X::getQualityCoChannel(QualityMode mode)
{
    (void)mode;

    if (!this->rssi.isAvailable())
    {
        return -1;
    }

    return this->squelchWam;
}

int16_t
TEF668X::getQualityBandwidth(QualityMode mode)
{
    if (!this->bw.isAvailable())
    {
        return -1;
    }

    return this->bw.getLast();
}

bool
TEF668X::getQualityStereo(QualityMode mode)
{
    if (this->mode == MODE_FM)
    {
        return this->readStereo();
    }

    return false;
}

bool
TEF668X::getSquelch()
{
    /* Autosquelch open criteria (hardcoded thresholds, tune to taste).
       Mirrors the PE5PVB TEF6686 firmware: USN (noise), WAM (co-channel)
       and frequency offset must all be within limits. The USN limits
       correspond to fmscansens/amscansens * 30 in that firmware. */
    if (this->mode == MODE_FM)
    {
        constexpr uint16_t usnMax = 300;
        constexpr uint16_t wamMax = 230;
        constexpr int16_t offsetMax = 100;
        return (this->squelchUsn < usnMax) &&
               (this->squelchWam < wamMax) &&
               (this->squelchOffset > -offsetMax && this->squelchOffset < offsetMax);
    }

    /* The noise and offset say nothing about SSB and narrow FM */
    if (this->mode == MODE_AM &&
        this->demod == DEMOD_AM)
    {
        constexpr uint16_t usnMax = 300;
        constexpr int16_t offsetMax = 2;
        return (this->squelchUsn < usnMax) &&
               (this->squelchOffset > -offsetMax && this->squelchOffset < offsetMax);
    }

    return true;
}

State
TEF668X::readState()
{
    uint16_t state;
    i2c.read(MODULE_APPL, APPL_Get_Operation_Status, 1, &state);
    return (State)state;
}

void
TEF668X::readVersion()
{
    IdData data;
    i2c.read(MODULE_APPL, APPL_Get_Identification,
             sizeof(IdData) / sizeof(uint16_t),
             (uint16_t*)&data);

    const uint8_t type = (data.device >> 8);
    const uint8_t variant = (uint8_t)data.device;
    const uint8_t versionHwMajor = (uint8_t)(data.versionHw >> 8);
    const uint8_t versionSwMajor = (uint8_t)(data.versionSw >> 8);

    this->version = 0;
    this->fmsi = false;

    if (type == 9)
    {
        /* TEF6687A Lithio FMSI, TEF6689A Lithio FMSI DR */
        this->fmsi = (variant == 1 || variant == 3);
        this->version = 100 * versionHwMajor + versionSwMajor;
    }
}

void
TEF668X::readQuality()
{
    QualityData data;
    i2c.read((this->mode == MODE_FM ? MODULE_FM : MODULE_AM),
             (this->mode == MODE_FM ? FM_Get_Quality_Status : AM_Get_Quality_Status),
             sizeof(QualityData) / sizeof(uint16_t),
             (uint16_t*)&data);

    if (data.status == 0xFFFA)
    {
        /* Invalid state */
        return;
    }

    const uint16_t timestamp = data.status & 0x3FF;
    const uint16_t delay = (uint16_t)this->qualityDelay * 10;
    if (timestamp >= delay &&
        data.level >= -200 &&
        data.level <= 1200)
    {
        this->rssi.add(data.level * 10);
        this->cci.add(data.coChannel);
        this->bw.add(data.bandwidth / 10);

        this->squelchUsn = data.noise;
        this->squelchWam = data.coChannel;
        this->squelchOffset = data.offset;
        this->modulation = data.modulation;
    }
}

void
TEF668X::readRds()
{
    RdsData data; 
    i2c.read(MODULE_FM, FM_Get_RDS_Data,
             sizeof(RdsData) / sizeof(uint16_t),
             (uint16_t*)&data);

    const uint8_t status = (uint8_t)(data.status >> 8);
    if ((status & B10000000) == 0)
    {
        /* Data available flag == 0 */
        return;
    }

    if ((status & B00100000))
    {
        /* Ignore first PI data, will be repeated in continuous operation */
        /* TODO: Update RDS indicator */
        return;
    }

    const uint8_t errors = (uint8_t)(data.errors >> 8);
    this->piBuffer.add(data.blocks[0], errors & B11000000);
    this->rdsBuffer.set(data.blocks, errors);
}

bool
TEF668X::readStereo()
{
    uint16_t data;
    i2c.read(MODULE_FM, FM_Get_Signal_Status, 1, &data);
    return (data >> 8) & B10000000;
}

void
TEF668X::patch()
{
#if TUNER_TEF668X_PATCH_V101
    if (this->version == 101)
    {
        i2c.writeConfig(LITHIO_PATCH);
        i2c.writePatch(LITHIO_PATCH_V101, LITHIO_PATCH_V101_LEN);

        i2c.writeConfig(LITHIO_LUT);
        i2c.writePatch(LITHIO_LUT_V101, LITHIO_LUT_V101_LEN);
        return;
    }
#endif
    
#if TUNER_TEF668X_PATCH_V102
    if (this->version == 102)
    {
        i2c.writeConfig(LITHIO_PATCH);
        i2c.writePatch(LITHIO_PATCH_V102, LITHIO_PATCH_V102_LEN);

        i2c.writeConfig(LITHIO_LUT);
        i2c.writePatch(LITHIO_LUT_V102, LITHIO_LUT_V102_LEN);
        return;
    }
#endif

#if TUNER_TEF668X_PATCH_V205
    if (this->version == 205)
    {
        this->patchV205();
        this->minVhfFreq = 46000;
        return;
    }
#endif
}

#if TUNER_TEF668X_PATCH_V205
void
TEF668X::patchV205()
{
    const bool wide = (this->variant != VARIANT_FM);
    const bool vhf = (this->variant == VARIANT_VHF);

    PatchReader base(LITHIO_PATCH_V205);
    PatchReader changes(LITHIO_PATCH_V205_SSB);
    PatchReader band(vhf ? LITHIO_PATCH_V205_VHF : LITHIO_PATCH_V205_HF);

    constexpr uint8_t blockWords = 4;
    uint8_t block[blockWords * PatchReader::wordLength];

    i2c.writeConfig(LITHIO_PATCH);
    const uint16_t words = (wide ? LITHIO_PATCH_V205_SSB_WORDS : LITHIO_PATCH_V205_WORDS);
    for (uint16_t i = 0; i < words; i++)
    {
        const uint8_t pos = (i % blockWords) * PatchReader::wordLength;
        base.read(i, &block[pos]);
        if (wide)
        {
            changes.read(i, &block[pos]);
            band.read(i, &block[pos]);
        }

        if (i % blockWords == blockWords - 1 || i == words - 1)
        {
            i2c.writePatchBlock(block, pos + PatchReader::wordLength);
        }
    }

    i2c.writeConfig(LITHIO_LUT);
    const uint8_t changed = (!wide ? 0 : (vhf ? LITHIO_LUT_V205_VHF_LEN : LITHIO_LUT_V205_HF_LEN));
    for (uint8_t i = 0; i < LITHIO_LUT_V205_LEN; i += 2)
    {
        const uint8_t pos = i % sizeof(block);
        const uint8_t *entry = &LITHIO_LUT_V205[i];
        for (uint8_t j = 0; j < changed; j += 3)
        {
            if (pgm_read_byte(&LITHIO_LUT_V205_SSB[j]) == i / 2)
            {
                entry = &LITHIO_LUT_V205_SSB[j + 1];
            }
        }

        block[pos] = pgm_read_byte(entry);
        block[pos + 1] = pgm_read_byte(entry + 1);
        if (pos == sizeof(block) - 2 || i == LITHIO_LUT_V205_LEN - 2)
        {
            i2c.writePatchBlock(block, pos + 2);
        }
    }
}
#endif

void
TEF668X::unlock(uint16_t codeHigh,
                uint16_t codeLow)
{
    i2c.write(MODULE_APPL, APPL_Unlock, 2, codeHigh, codeLow);
    waitMs(4);
}

void
TEF668X::unlockMemory()
{
#if TUNER_TEF668X_PATCH_V205
    if (this->version != 205)
    {
        return;
    }

    /* From TEF6686_ESP32 v3.0.0 by PE5PVB. A wrong code locks this
       command, and it only works before the reference clock is set */
    this->unlock(0x36C9, 0xAF64);
    this->unlock(0xA1EC, 0x50F6);
    i2c.write(MODULE_MEMORY, MEMORY_Set_Type, 2, 0, 3);
    waitMs(4);
    this->unlock(0x57B2, 0x2BD9);
    this->unlock(0x36C9, 0xAF64);
    waitMs(5);

    for (uint8_t i = 0; i < sizeof(LITHIO_START_VALUES_V205) / sizeof(uint16_t); i++)
    {
        i2c.writeMemory(0x178D + i, pgm_read_word(&LITHIO_START_VALUES_V205[i]));
    }
#endif
}
