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
#include "../../Comm.hpp"
#include "Tuner.hpp"
#include "../../Utils/Utils.hpp"
#include "../../Protocol.h"
#include "../../../Config.hpp"
#include "../Led/Led.hpp"

static void
printExtended(char type)
{
    Comm.print('N');
    Comm.print(type);
}

void
Tuner::setup()
{
    this->driver.setup();
}

void
Tuner::hello()
{
    this->driver.hello();
}

void
Tuner::loop()
{
    this->driver.loop();

    if (this->scan.isActive())
    {
        this->scan.process();
        return;
    }

    this->handleRds();
    this->handleMpx();
    this->handleTone();

    if (this->driver.getQuality())
    {
        if (timerQuality.process(Timer::Continous))
        {
            this->handleQuality();
        }
    }
    
    if (timerSquelch.process(Timer::Continous))
    {
        this->handleSquelch();
        this->handleAutosquelch();
    }
}

const Command*
Tuner::getCommands(uint8_t *len)
{
    static constexpr Command commands[] =
    {
        { FMDX_TUNER_PROTOCOL_CANCEL, &this->cbCancel },
        { FMDX_TUNER_PROTOCOL_MODE, &this->cbMode },
        { FMDX_TUNER_PROTOCOL_TUNE, &this->cbFrequency },
        { FMDX_TUNER_PROTOCOL_DEEMPHASIS, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_AGC, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_ALIGNMENT, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_BANDWIDTH, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_VOLUME, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_SQUELCH, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_AUTOSQUELCH, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_OUTPUT_MODE, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_QUALITY, &this->cbSetting },
        { FMDX_TUNER_PROTOCOL_SCAN, &this->cbScan },
        { FMDX_TUNER_PROTOCOL_CUSTOM, &this->cbCustom },
        { FMDX_TUNER_PROTOCOL_SEEK, &this->cbSeek },
        { FMDX_TUNER_PROTOCOL_STARTUP, &this->cbStartup },
        { FMDX_TUNER_PROTOCOL_EXTENDED, &this->cbExtended }
    };

    *len = sizeof(commands) / sizeof(Command);
    return commands;
}

bool
Tuner::start()
{
    this->mpxLine = 0;

    if (this->driver.start())
    {
        constexpr Timer::Interval qualityInterval = 66;
        this->timerQuality.set(qualityInterval);

        constexpr Timer::Interval squelchInterval = 50;
        this->timerSquelch.set(squelchInterval);

#if LED_ENABLED && defined(LED_ID_POWER)
        led.on(LED_ID_POWER);
#endif

        return true;
    }

    return false;
}

void
Tuner::shutdown()
{
    this->driver.shutdown();

    this->timerQuality.unset();
    this->timerSquelch.unset();

#ifdef ARDUINO_ARCH_AVR
    /* Release SDA and SCL lines used by hardware I2C */
    TWCR = 0;
#endif

#if LED_ENABLED && defined(LED_ID_POWER)
    led.off(LED_ID_POWER);
#endif
}

void
Tuner::clear()
{
    this->driver.resetQuality();
    this->driver.resetRds();
    this->driver.piBuffer.clear();
    this->driver.rdsBuffer.clear();
}

void
Tuner::handleQuality()
{
    const auto pilot = this->driver.getQualityStereo(this->qualityMode);
    const auto rssi = this->driver.getQualityRssi(this->qualityMode);

    /* The last one is the peak deviation in 0.1 kHz on FM
       and the modulation in 0.1 % on AM */
    const int16_t values[] =
    {
        this->driver.getQualityCci(this->qualityMode),
        this->driver.getQualityAci(this->qualityMode),
        this->driver.getQualityBandwidth(this->qualityMode),
        this->driver.getQualityNoise(this->qualityMode),
        this->driver.getQualityCoChannel(this->qualityMode),
        this->driver.getQualityModulation(this->qualityMode)
    };

    Comm.print('S');

    if (this->stereo)
    {
        Comm.print(pilot ? 's' : 'm');
    }
    else
    {
        Comm.print(pilot ? 'S' : 'M');
    }

    Utils::serialDecimal(rssi);

    for (uint8_t i = 0; i < sizeof(values) / sizeof(int16_t); i++)
    {
        Comm.print(',');
        Comm.print(values[i], DEC);
    }
    Utils::serialEnd();
}

void
Tuner::handleTone()
{
    /* For a CW decoder on the other side: the
       time in ms and both parts of the tone */
    uint16_t tone[4];
    if (this->driver.getTone(tone))
    {
        printExtended('c');
        Utils::serialHex8((uint8_t)millis());
        Utils::serialHex16(tone[0]);
        Utils::serialHex16(tone[1]);
        Utils::serialEnd();
    }
}

void
Tuner::handleMpx()
{
    if (this->mpxLine == 0)
    {
        return;
    }

#ifdef ARDUINO_ARCH_AVR
    /* Only when the whole line fits, so nothing waits for the serial port */
    constexpr int lineLength = 36;
    if (Comm.availableForWrite() < lineLength)
    {
        return;
    }
#endif

    if (this->mpxLine == 1)
    {
        uint16_t status[5];
        if (this->driver.getMpx(status))
        {
            printExtended('m');
            Comm.print('!');

            /* The last two are the time and the stored words of slow samples */
            const uint8_t length = (status[3] ? 5 : 3);
            for (uint8_t i = 0; i < length; i++)
            {
                Utils::serialHex16(status[i]);
            }
            Utils::serialEnd();
            this->mpxLine++;
        }
        return;
    }

    /* 24 samples in a line, 6 bits in a character from '0' to 'o' */
    const uint8_t blocks = this->mpxBlocks;
    uint8_t index = (this->mpxLine - 2) * 3;
    uint16_t bits = 0;
    uint8_t count = 0;

    printExtended('m');

    for (uint8_t block = 0; block < 3 && index < blocks; block++)
    {
        uint16_t samples[4];
        this->driver.getMpxSamples(index++, samples);

        for (uint8_t i = 0; i < 8; i++)
        {
            const uint16_t pair = samples[i / 2];
            bits = (bits << 8) | ((i % 2) ? (uint8_t)pair : (uint8_t)(pair >> 8));
            count += 8;

            while (count >= 6)
            {
                count -= 6;
                Comm.print((char)('0' + ((bits >> count) & 0x3F)));
            }
        }
    }

    if (count)
    {
        Comm.print((char)('0' + ((bits << (6 - count)) & 0x3F)));
    }

    Utils::serialEnd();
    this->mpxLine = (index < blocks ? this->mpxLine + 1 : 0);
}

void
Tuner::handleRds()
{
    uint32_t rawBits = 0;
    bool rawLost = false;
    if (this->driver.getRdsRaw(rawBits, rawLost))
    {
        if (rawLost)
        {
            printExtended('r');
            Comm.print('!');
            Utils::serialEnd();
        }

        printExtended('r');
        Utils::serialHex16((uint16_t)(rawBits >> 16));
        Utils::serialHex16((uint16_t)rawBits);
        Utils::serialEnd();
    }

    uint16_t pi;
    RdsPiBuffer::State piState = this->driver.piBuffer.get(pi);
    if (piState != RdsPiBuffer::STATE_INVALID)
    {
        Comm.print('P');
        Utils::serialHexPi(pi, (uint8_t)piState);
        Utils::serialEnd();
    }

    uint16_t *rdsData;
    uint8_t rdsStatus;
    if (this->driver.rdsBuffer.get(&rdsData, &rdsStatus))
    {
        Comm.print('R');
#if TUNER_LEGACY_RDS_MSG == false
        Utils::serialHex16(rdsData[0]);
#endif
        Utils::serialHex16(rdsData[1]);
        Utils::serialHex16(rdsData[2]);
        Utils::serialHex16(rdsData[3]);
#if TUNER_LEGACY_RDS_MSG == false
        Utils::serialHex8(rdsStatus);
#else
        uint8_t legacyStatus = 0;
        legacyStatus |= (rdsStatus & B00110000) >> 4;
        legacyStatus |= (rdsStatus & B00001100);
        legacyStatus |= (rdsStatus & B00000011) << 4;
        Utils::serialHex8(legacyStatus);
#endif
        Utils::serialEnd();
    }
}

void
Tuner::handleSquelch()
{
    constexpr TunerDriver::QualityMode qualityMode = TunerDriver::QUALITY_DEFAULT;

    int8_t value;
    switch (this->squelch.getMode())
    {
        case SquelchMode::SQUELCH_RSSI:
            value = (int8_t)(this->driver.getQualityRssi(qualityMode) / 100);
            break;

        case SquelchMode::SQUELCH_STEREO:
            value = (int8_t)this->driver.getQualityStereo(qualityMode);
            break;

        case SquelchMode::SQUELCH_CCI:
            value = (int8_t)(this->driver.getQualityCci(qualityMode));
            break;

        default:
            return;
    }

    this->squelch.process(value);
}

void
Tuner::handleAutosquelch()
{
    if (this->autosquelch.getMode() == SQUELCH_NONE)
    {
        return;
    }

    this->autosquelch.setTimeout(this->driver.getMode() == MODE_AM ? 1 : autosquelchTimeout);
    this->autosquelch.process(this->driver.getSquelch() ? 1 : 0);
}

bool
Tuner::prepare()
{
    if (this->scan.isScanning())
    {
        return false;
    }

    /* Ends a seek */
    this->scan.stop();
    return true;
}

void
Tuner::keepFrequency()
{
    const Mode mode = this->driver.getMode();
    if (mode == MODE_FM || mode == MODE_AM)
    {
        this->lastFrequency[mode] = this->driver.getFrequency();
    }
}

void
Tuner::printMode()
{
    Utils::serialValue(FMDX_TUNER_PROTOCOL_MODE, this->driver.getMode());
    Utils::serialValue(FMDX_TUNER_PROTOCOL_BANDWIDTH, this->driver.getBandwidth());
}

bool
Tuner::cbCancel(Controller *instance,
             const char *args)
{
    Tuner *tuner = (Tuner*)instance;
    (void)args;

    /* Cancel any ongoing asynchronous operation */

    /* Currently only scan is asynchronous */
    tuner->scan.stop();

    return true;
}

bool
Tuner::cbMode(Controller *instance,
              const char *args)
{
    Tuner *tuner = (Tuner*)instance;

    if (!tuner->prepare())
    {
        return false;
    }

    const int16_t number = atol(args);
    const Mode value = (number == MODE_FM || number == MODE_AM ? (Mode)number : MODE_NONE);

    const uint32_t prevFrequency = tuner->driver.getFrequency();
    const uint32_t prevStep = tuner->driver.getStep();

    tuner->keepFrequency();
    tuner->driver.presetFine(0);

    bool ok;
    if ((value == MODE_FM || value == MODE_AM) &&
        tuner->lastFrequency[value])
    {
        ok = tuner->driver.setFrequency(tuner->lastFrequency[value],
                                        TunerDriver::TUNE_DEFAULT);
    }
    else
    {
        ok = tuner->driver.setMode(value);
    }

    if (ok)
    {
        tuner->clear();
        tuner->printMode();

        const uint32_t newFrequency = tuner->driver.getFrequency();
        const uint32_t newStep = tuner->driver.getStep();
        if (prevFrequency != newFrequency ||
            prevStep != newStep)
        {
            tuner->feedback2(FMDX_TUNER_PROTOCOL_TUNE, newFrequency, newStep);
        }

        return true;
    }

    return false;
}

bool
Tuner::cbFrequency(Controller *instance,
                   const char *args)
{
    Tuner *tuner = (Tuner*)instance;

    return tuner->prepare() && tuner->tune(atol(args));
}

bool
Tuner::tune(uint32_t value)
{
    const Mode prevMode = this->driver.getMode();
    const uint32_t prevFrequency = this->driver.getFrequency();
    const int16_t prevFine = this->driver.getFine();
    this->keepFrequency();
    this->driver.presetFine(0);
    if (this->driver.setFrequency(value, TunerDriver::TUNE_DEFAULT))
    {
        const uint32_t newFrequency = this->driver.getFrequency();
        const uint32_t step = this->driver.getStep();
        const int32_t diff = prevFrequency - newFrequency;
        const Mode newMode = this->driver.getMode();
        if (abs(diff) > step ||
            prevMode != newMode)
        {
            this->clear();
        }

        if (prevMode != newMode)
        {
            this->printMode();
        }

        this->feedback2(FMDX_TUNER_PROTOCOL_TUNE, newFrequency, step);

        const uint32_t newAlignment = this->driver.getAlignment();
        Utils::serialValue(FMDX_TUNER_PROTOCOL_ALIGNMENT, newAlignment);
        return true;
    }

    this->driver.presetFine(prevFine);
    return false;
}

/* The commands with one number, which is the answer too. Together
   these take much less space than a function for each */
bool
Tuner::cbSetting(Controller *instance,
                 const char *args)
{
    Tuner *tuner = (Tuner*)instance;

    /* The letter is in front of the arguments */
    const char name = args[-1];

    /* No prepare() for the volume: it would cause
       a silent frequency revert mid-seek with
       no feedback to the host */
    if (name != FMDX_TUNER_PROTOCOL_VOLUME &&
        !tuner->prepare())
    {
        return false;
    }

    uint32_t value = atol(args);
    bool ok = true;

    switch (name)
    {
        case FMDX_TUNER_PROTOCOL_DEEMPHASIS:
            ok = tuner->driver.setDeemphasis(value);
            break;

        case FMDX_TUNER_PROTOCOL_AGC:
            ok = tuner->driver.setAgc(value);
            break;

        case FMDX_TUNER_PROTOCOL_ALIGNMENT:
            ok = tuner->driver.setAlignment(value);
            value = tuner->driver.getAlignment();
            break;

        case FMDX_TUNER_PROTOCOL_BANDWIDTH:
            ok = tuner->driver.setBandwidth(value);
            value = tuner->driver.getBandwidth();
            if (tuner->driver.getDemod() <= DEMOD_LSB)
            {
                /* SSB is tuned beside the station by what fits the width */
                tuner->driver.setFine(tuner->driver.getFine());
            }
            break;

        case FMDX_TUNER_PROTOCOL_VOLUME:
            ok = (value <= 100);
            if (ok)
            {
                tuner->volume.setVolume((uint8_t)value);
            }
            break;

        case FMDX_TUNER_PROTOCOL_SQUELCH:
        {
            const bool negative = ((int32_t)value < 0);
            tuner->squelch.set((negative ? SQUELCH_STEREO : (value ? SQUELCH_RSSI : SQUELCH_NONE)),
                               (negative ? 1 : (int8_t)value));
            break;
        }

        case FMDX_TUNER_PROTOCOL_AUTOSQUELCH:
            value = (value != 0);
            tuner->autosquelch.set((value ? SQUELCH_AUTO : SQUELCH_NONE), (int8_t)value);
            break;

        case FMDX_TUNER_PROTOCOL_OUTPUT_MODE:
            ok = tuner->driver.setOutputMode((OutputMode)value);
            if (ok)
            {
                tuner->stereo = (value == OUTPUT_MODE_STEREO);
            }
            break;

        case FMDX_TUNER_PROTOCOL_QUALITY:
            ok = (value <= 1000);
            if (ok)
            {
                tuner->timerQuality.set(value);
            }
            break;
    }

    if (ok)
    {
        Utils::serialValue(name, value);
    }

    return ok;
}

bool
Tuner::cbScan(Controller *instance,
              const char *args)
{
    Tuner *tuner = (Tuner*)instance;
    tuner->cbCancel(instance, NULL);

    if (args[0] == 'm' ||
        args[0] == '\0')
    {
        tuner->scan.setRepeat(args[0] == 'm');
        return tuner->scan.start();
    }

    const uint32_t value = atol(args + 1);

    switch (args[0])
    {
        case 'a':
            tuner->scan.setFrom(value);
            return true;

        case 'b':
            tuner->scan.setTo(value);
            return true;

        case 'c':
            tuner->scan.setStep(value);
            return true;

        case 'w':
            tuner->scan.setBandwidth(value);
            return true;

        case 'z':
            /* TODO: Antenna */
            break;
    }

    return false;
}

bool
Tuner::cbCustom(Controller *instance,
                const char *args)
{
    Tuner *tuner = (Tuner*)instance;

    if (!tuner->prepare())
    {
        return false;
    }


    if (tuner->driver.setCustom("custom", args))
    {
        Comm.print(FMDX_TUNER_PROTOCOL_CUSTOM);
        Comm.print(args);
        Utils::serialEnd();
        return true;
    }

    return false;
}

bool
Tuner::cbSeek(Controller *instance,
              const char *args)
{
    Tuner *tuner = (Tuner*)instance;

    if (tuner->scan.isScanning())
    {
        return false;
    }

    /* If a seek is in progress, redirect it from
       wherever it currently is rather than cancelling */
    if (!tuner->scan.isSeeking())
    {
        tuner->cbCancel(instance, NULL);
    }

    /* 1 = seek down, 2 = seek up (matches Search_PE5PVB_Mode) */
    if (!args || (args[0] != '1' && args[0] != '2'))
    {
        return false;
    }

    /* The quality readings only suit FM and AM stations */
    if (tuner->driver.getMode() == MODE_AM &&
        tuner->driver.getDemod() != DEMOD_AM)
    {
        return false;
    }

    tuner->driver.presetFine(0);

    return tuner->scan.startSeek(args[0] == '2');
}

void
Tuner::updateMode()
{
    if (this->driver.isInOtherMode())
    {
        this->tune(this->driver.getFrequency());
    }
}

bool
Tuner::cbStartup(Controller *instance,
                 const char *args)
{
    Tuner *tuner = (Tuner*)instance;
    (void)args;

    /* A new host has to ask for the raw RDS bits, MPX and SSB itself */
    tuner->mpxLine = 0;
    tuner->driver.setMpx(0);
    tuner->driver.setLowDemod(false);
    tuner->driver.setDemod(DEMOD_AM);
    tuner->driver.setQuiet(false);
    return tuner->driver.setRdsRaw(false);
}

bool
Tuner::cbExtended(Controller *instance,
                  const char *args)
{
    Tuner *tuner = (Tuner*)instance;

    if (tuner->scan.isActive())
    {
        return false;
    }

    const char name = args[0];
    const bool enable = (args[1] == '1');
    int16_t value = atol(args + 1);
    bool update = false;
    bool ok = true;

    /* The answer is what is set now, or - when not possible */
    switch (name)
    {
        /* Nr1 = raw RDS bits, Nr0 = RDS groups */
        case 'r':
            if (!tuner->driver.setRdsRaw(enable))
            {
                return false;
            }

            tuner->driver.piBuffer.clear();
            tuner->driver.rdsBuffer.clear();
            value = enable;
            break;

        /* Nm1 = 512 MPX samples once, Nm3 = 1280, Nm0 = MPX off, Nm2 and a digit
           from 0 to 7 = 128 groups of 4 samples, spread over 33 to 61 ms,
           Nm4 = 320 pairs of I and Q with 16 bits each, for about 600 kHz,
           Nm5 = the same for 40 kHz, not on FM */
        case 'm':
        {
            const bool slow = (args[1] == '2');
            const uint8_t wide = (value == 4 || value == 5 ? value - 3 : 0);
            uint8_t blocks = (enable || slow ? 512 / 8 : 0);
            if (args[1] == '3' || wide)
            {
                blocks = 1280 / 8;
            }
            ok = (slow ? tuner->driver.setMpxSlow(args[2] & 7) :
                         tuner->driver.setMpx(blocks, wide));
            tuner->mpxBlocks = blocks;
            tuner->mpxLine = (blocks && ok);

            if (tuner->mpxLine)
            {
                return true;
            }
            value = 0;
            break;
        }

        /* Nq1 = less noise without a station on AM and SSB, Nq0 = off */
        case 'q':
            ok = tuner->driver.setQuiet(enable);
            value = enable;
            update = true;
            break;

        /* Nb1 = the mode of Nd from 46 MHz to the end
           set with Ne too, Nb0 = only FM there */
        case 'b':
            ok = tuner->driver.setLowDemod(enable);
            value = enable;
            update = true;
            break;

        /* Np and -1000 to 1000 = correction for the crystal in 0.1 ppm,
           above 0 when stations are only right on a higher frequency */
        case 'p':
            value = constrain(value, -1000, 1000);
            tuner->driver.setCrystal(value);
            update = true;
            break;

        /* Ne and 0 to 875 = from here only FM, in 0.1 MHz */
        case 'e':
            value = constrain(value, 0, 875);
            tuner->driver.setLowEnd(value);
            update = true;
            break;

        /* Nd0 = AM, Nd1 = USB, Nd2 = LSB, Nd3 = narrow FM, Nd4 = synchronous
           AM, Nd5 = CW, used up to 32 MHz and above 108 MHz */
        case 'd':
            ok = (value >= DEMOD_AM && value <= DEMOD_CW &&
                  tuner->driver.setDemod((Demod)value));
            break;

        /* Nf and -999 to 999 = Hz beside the frequency, until the next one */
        case 'f':
            ok = tuner->driver.setFine(value);
            value = tuner->driver.getFine();
            break;

        /* Noise blanker, Nk0 = FM, Nk1 = FM blank times, Nk2 = AM,
           Nk3 = AM audio, then all values with a comma before each */
        case 'k':
            value &= 3;
            tuner->driver.setBlanker(value, args + 1);
            break;

        default:
            return false;
    }

    printExtended(name);
    if (ok)
    {
        Comm.print(value, DEC);
    }
    else
    {
        Comm.print('-');
    }
    Utils::serialEnd();

    if (update)
    {
        tuner->updateMode();
    }

    if (name == 'd' && tuner->driver.getMode() == MODE_AM)
    {
        tuner->driver.resetQuality();
        Utils::serialValue(FMDX_TUNER_PROTOCOL_BANDWIDTH, tuner->driver.getBandwidth());
    }
    return ok;
}

void
Tuner::feedback2(char     name,
                 uint32_t value,
                 uint32_t value2)
{
    Comm.print(name);
    Comm.print(value, DEC);
    Utils::serialValue(',', value2);
}

