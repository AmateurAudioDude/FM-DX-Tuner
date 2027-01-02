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

#include <Arduino.h>
#include "I2cAvr.hpp"
#include "../Utils/Utils.hpp"

#ifdef ARDUINO_ARCH_AVR

void
I2cAvr::init(void)
{
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
    /* The chip can still hold SDA (PC4) low after a reset of the board during a
       read. SCL (PC5) is only pulled low or released, never driven to 5 V */
    for (uint8_t i = 0; i < 9 && !(PINC & _BV(4)); i++)
    {
        PORTC &= ~_BV(5);
        DDRC |= _BV(5);
        delayMicroseconds(5);
        DDRC &= ~_BV(5);
#if TUNER_AVR_PULLUP
        PORTC |= _BV(5);
#endif
        delayMicroseconds(5);
    }
#endif
}

bool
I2cAvr::busStartWrite(void)
{
    return bus.start(this->address | I2C_WRITE);
}

bool
I2cAvr::busStartRead(uint8_t length)
{
    this->readLength = length;
    return bus.start(this->address | I2C_READ);
}

bool
I2cAvr::busWrite(uint8_t data)
{
    return bus.write(data);
}

uint8_t
I2cAvr::busRead(void)
{
    this->readLength--;
    return bus.read(this->readLength == 0);
}

bool
I2cAvr::busRestartWrite(uint8_t address)
{
    return bus.restart(address | I2C_WRITE);
}

bool
I2cAvr::busRestartRead(uint8_t address,
                       uint8_t length)
{
    this->readLength = length;
    return bus.restart(address | I2C_READ);
}

void
I2cAvr::busStop(void)
{
    bus.stop();
}

#endif