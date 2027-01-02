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

#ifndef FMDX_TUNER_TUNER_H
#define FMDX_TUNER_TUNER_H

#include "../Controller.hpp"
#include "../../Utils/Timer.hpp"
#include "Driver.hpp"
#include "Volume.hpp"
#include "Squelch.hpp"
#include "Scan.hpp"
#include "RdsGroupBuffer.hpp"
#include "RdsPiBuffer.hpp"

class Tuner : public Controller
{
public:
    Tuner(TUNER_DRIVER &_driver) : driver(_driver) {};
    void setup() override;
    void hello() override;
    void loop() override;
    const Command* getCommands(uint8_t *len) override;

    bool start();
    void shutdown();
    void clear();

private:
    void handleRds();
    void handleMpx();
    void handleTone();
    void handleQuality();
    void handleSquelch();
    void handleAutosquelch();
    void handleScan();

    /* Before a command, false when a scan is running */
    bool prepare();

    /* Before the mode can change, for the next time in this mode */
    void keepFrequency();

    void printMode();

    bool tune(uint32_t value);

    /* After a setting that decides which mode belongs to the frequency */
    void updateMode();

    /* Callbacks for dispatcher */
    static bool cbCancel(Controller *instance, const char *args);
    static bool cbMode(Controller *instance, const char *args);
    static bool cbFrequency(Controller *instance, const char *args);
    static bool cbSetting(Controller *instance, const char *args);
    static bool cbScan(Controller *instance, const char *args);
    static bool cbCustom(Controller *instance, const char *args);
    static bool cbSeek(Controller *instance, const char *args);
    static bool cbStartup(Controller *instance, const char *args);
    static bool cbExtended(Controller *instance, const char *args);

    void feedback2(char name, uint32_t value, uint32_t value2);

    TunerDriver::QualityMode qualityMode = TunerDriver::QUALITY_DEFAULT;
    static constexpr uint8_t squelchTimeout = 5;
    static constexpr uint8_t autosquelchTimeout = 20;

    TUNER_DRIVER &driver;
    Volume volume{driver};
    Squelch squelch{volume, squelchTimeout};
    Squelch autosquelch{volume, autosquelchTimeout};
    Scan scan{driver, volume};
    bool stereo = true;

    /* 0 = nothing to send, 1 = waiting for the samples, 2 = sending them */
    uint8_t mpxLine = 0;
    uint16_t mpxBlocks = 0; /* Of 8 samples, what is left */

    uint32_t lastFrequency[2] = {0, 0};

    Timer timerQuality;
    Timer timerSquelch;
};

#endif
