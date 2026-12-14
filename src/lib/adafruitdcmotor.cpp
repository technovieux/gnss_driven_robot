/**
 *  adafruitdcmotor.cpp
 *
 *  MIT License
 *
 *  Copyright (c) 2018, Tom Clarke
 *
 *  Permission is hereby granted, free of charge, to any person obtaining a copy
 *  of this software and associated documentation files (the "Software"), to deal
 *  in the Software without restriction, including without limitation the rights
 *  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *  copies of the Software, and to permit persons to whom the Software is
 *  furnished to do so, subject to the following conditions:
 *
 *  The above copyright notice and this permission notice shall be included in all
 *  copies or substantial portions of the Software.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *  SOFTWARE.
 */

// Estimations indicatives pour Raspberry Pi (-O2): calcul CPU simple ~<1 us; E/S, allocations et appels externes variables; sleep/usleep donnent une attente minimale.

#include "adafruitdcmotor.h"
#include "util.h"

#include <iostream>
#include <algorithm>

AdafruitDCMotor::AdafruitDCMotor (PWM& pwm, int index)
    : controller (pwm)
{
    switch (index)
    {
        case 0:
            pwmPin = 8; // Temps estime: CPU: ~<1 us (estimation)
            in2Pin = 9; // Temps estime: CPU: ~<1 us (estimation)
            in1Pin = 10; // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        case 1:
            pwmPin = 13; // Temps estime: CPU: ~<1 us (estimation)
            in2Pin = 12; // Temps estime: CPU: ~<1 us (estimation)
            in1Pin = 11; // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        case 2:
            pwmPin = 2; // Temps estime: CPU: ~<1 us (estimation)
            in2Pin = 3; // Temps estime: CPU: ~<1 us (estimation)
            in1Pin = 4; // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        case 3:
            pwmPin = 7; // Temps estime: CPU: ~<1 us (estimation)
            in2Pin = 6; // Temps estime: CPU: ~<1 us (estimation)
            in1Pin = 5; // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        default:
            log::error ("Motor index out-of-range. Must be between 0 and 3 inclusive."); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
            break; // Temps estime: CPU: ~<1 us (estimation)
    }
}

void AdafruitDCMotor::run (Command command)
{
    switch (command)
    {
        case kForward:
            setPin (in1Pin, true); // Temps estime: CPU: ~<1 us (estimation)
            setPin (in2Pin, false); // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        case kBackward:
            setPin (in1Pin, false); // Temps estime: CPU: ~<1 us (estimation)
            setPin (in2Pin, true); // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        case kBrake:
            setPin (in1Pin, true); // Temps estime: CPU: ~<1 us (estimation)
            setPin (in2Pin, true); // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        case kRelease:
            setPin (in1Pin, false); // Temps estime: CPU: ~<1 us (estimation)
            setPin (in2Pin, false); // Temps estime: CPU: ~<1 us (estimation)
            break; // Temps estime: CPU: ~<1 us (estimation)
        default:
            break; // Temps estime: CPU: ~<1 us (estimation)
    }
}

void AdafruitDCMotor::setSpeed (int speed)
{
    speed = std::max (0, std::min (speed, 255)); // Temps estime: CPU: ~<1 us (estimation)
    controller.setChannel (pwmPin, 0, speed * 16); // Temps estime: E/S materielle: duree variable (souvent us a ms)
}

void AdafruitDCMotor::setPin (int pin, bool enabled)
{
    if (pin < 0 || pin > 15)
    {
        log::error ("Failed to set PWM pin " + std::to_string (pin) + ". Must be between 0 and 15 inclusive."); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        return; // Temps estime: CPU: ~<1 us (estimation)
    }

    controller.setChannel (pin, enabled ? 4096 : 0, enabled ? 0 : 4096); // Temps estime: E/S materielle: duree variable (souvent us a ms)
}