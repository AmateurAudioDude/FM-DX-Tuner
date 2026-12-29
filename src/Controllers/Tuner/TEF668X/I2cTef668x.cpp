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

#include <Arduino.h>
#include "I2cTef668x.hpp"
#include "Lithio.hpp"

#ifdef ARDUINO_ARCH_AVR
#include <avr/pgmspace.h>
#else
#include <pgmspace.h>
#endif

void
I2cTef668x::startCommand(uint8_t module,
                         uint8_t command)
{
    this->busStartWrite();
    this->busWrite(module);
    this->busWrite(command);
    constexpr uint8_t index = 1;
    this->busWrite(index);
}

void
I2cTef668x::writeValue(uint16_t value)
{
    this->busWrite((uint8_t)(value >> 8));
    this->busWrite((uint8_t)value);
}

void
I2cTef668x::read(uint8_t   module,
                 uint8_t   command,
                 uint8_t   length,
                 uint16_t *bufferOut)
{
    this->startCommand(module, command);
    this->busStop();

    this->receive(length, bufferOut);
}

void
I2cTef668x::receive(uint8_t   length,
                    uint16_t *bufferOut)
{
    /* Add latency for 400 kHz I2C bus */
    constexpr unsigned int readLatency = 27;
    delayMicroseconds(readLatency);

    length *= 2;
    this->busStartRead(length);

    for (uint8_t i = 0; i < length; i++)
    {
        if ((i % 2) == 0)
        {
            bufferOut[i/2] = this->busRead() << 8;
        }
        else
        {
            bufferOut[i/2] |= this->busRead();
        }
    }

    this->busStop();
}

void
I2cTef668x::writeOne(uint8_t  module,
                     uint8_t  command,
                     uint16_t value)
{
    this->startCommand(module, command);
    this->writeValue(value);
    this->busStop();
}

void
I2cTef668x::writeTwo(uint8_t  module,
                     uint8_t  command,
                     uint16_t value,
                     uint16_t value2)
{
    this->startCommand(module, command);
    this->writeValue(value);
    this->writeValue(value2);
    this->busStop();
}

void
I2cTef668x::writeThree(uint8_t  module,
                       uint8_t  command,
                       uint16_t value,
                       uint16_t value2,
                       uint16_t value3)
{
    this->startCommand(module, command);
    this->writeValue(value);
    this->writeValue(value2);
    this->writeValue(value3);
    this->busStop();
}

void
I2cTef668x::writeRest(uint8_t         module,
                      uint8_t         command,
                      uint16_t        value,
                      uint16_t        value2,
                      const uint16_t *rest,
                      uint8_t         restLength)
{
    this->startCommand(module, command);
    this->writeValue(value);
    this->writeValue(value2);

    while (restLength--)
    {
        this->writeValue(pgm_read_word(rest++));
    }

    this->busStop();
}

void
I2cTef668x::writeText(uint8_t     module,
                      uint8_t     command,
                      const char *text)
{
    this->startCommand(module, command);

    while (*text)
    {
        if (*text++ == ',')
        {
            this->writeValue(atol(text));
        }
    }

    this->busStop();
}

void
I2cTef668x::readMemory(uint8_t   command,
                       uint16_t  address,
                       uint8_t   length,
                       uint16_t *bufferOut)
{
    this->writeTwo(MODULE_MEMORY, command, 0, address);
    this->receive(length, bufferOut);
}

void
I2cTef668x::writeMemory(uint16_t address,
                        uint16_t value)
{
    this->writeThree(MODULE_MEMORY, MEMORY_Write, 0, address, value);
}

void
I2cTef668x::writePatch(const uint8_t *data,
                       size_t         dataLen)
{
    constexpr size_t chunkLen = 24;

    while (dataLen)
    {
        this->busStartWrite();
        this->busWrite(MODULE_PATCH);

        size_t len = min(chunkLen, dataLen);
        for (size_t pos = 0; pos < len; pos++)
        {
            uint8_t buffer = pgm_read_byte_near(data++);
            this->busWrite(buffer);
        }
        
        this->busStop();
        dataLen -= len;
    }
}

void
I2cTef668x::writePatchBlock(const uint8_t *data,
                            uint8_t        length)
{
    this->busStartWrite();
    this->busWrite(MODULE_PATCH);

    while (length--)
    {
        this->busWrite(*data++);
    }

    this->busStop();
}

void
I2cTef668x::writeConfig(const uint8_t *data)
{
    uint8_t len;
    
    while ((len = pgm_read_byte_near(data++)))
    {
        this->busStartWrite();

        while (len--)
        {
            uint8_t buffer = pgm_read_byte_near(data++);
            this->busWrite(buffer);
        }

        this->busStop();
    }
}

