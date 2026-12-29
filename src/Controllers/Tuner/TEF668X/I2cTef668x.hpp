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

#ifndef FMDX_TUNER_I2C_TEF668X_H
#define FMDX_TUNER_I2C_TEF668X_H

#include "../../../I2c/I2cDriver.hpp"

class I2cTef668x : public I2cDriver
{
public:
    I2cTef668x(uint8_t address) : I2cDriver(address) {};
    
    void read(uint8_t module, uint8_t command, uint8_t length, uint16_t *bufferOut);

    /* One to three values, this takes much less space than variable arguments */
    void write(uint8_t module, uint8_t command, uint8_t length, uint16_t value)
    {
        (void)length;
        this->writeOne(module, command, value);
    }
    void write(uint8_t module, uint8_t command, uint8_t length, uint16_t value, uint16_t value2)
    {
        (void)length;
        this->writeTwo(module, command, value, value2);
    }
    void write(uint8_t module, uint8_t command, uint8_t length, uint16_t value, uint16_t value2, uint16_t value3)
    {
        (void)length;
        this->writeThree(module, command, value, value2, value3);
    }

    /* Two values and the other ones from the flash */
    void writeRest(uint8_t module, uint8_t command, uint16_t value, uint16_t value2, const uint16_t *rest, uint8_t restLength);

    /* Every number after a comma */
    void writeText(uint8_t module, uint8_t command, const char *text);

    void readMemory(uint8_t command, uint16_t address, uint8_t length, uint16_t *bufferOut);
    void writeMemory(uint16_t address, uint16_t value) __attribute__((noinline));
    void writePatch(const uint8_t *data, size_t dataLen);
    void writePatchBlock(const uint8_t *data, uint8_t length);
    void writeConfig(const uint8_t *data);

private:
    void startCommand(uint8_t module, uint8_t command);
    void writeValue(uint16_t value);
    void writeOne(uint8_t module, uint8_t command, uint16_t value);
    void writeTwo(uint8_t module, uint8_t command, uint16_t value, uint16_t value2);
    void writeThree(uint8_t module, uint8_t command, uint16_t value, uint16_t value2, uint16_t value3);
    void receive(uint8_t length, uint16_t *bufferOut);
};

#endif
