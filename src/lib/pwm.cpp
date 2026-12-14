/**
 *  pwm.cpp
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

#include "pwm.h"
#include "util.h"

#include <thread>
#include <chrono>

PWM::PWM (int deviceAddress)
    : device (deviceAddress)
{
    if (device.isValid())
    {
        log::output ("Resetting PCA9685 mode 1 (without sleep) and mode 2"); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)

        setAll (0, 0); // Temps estime: creation de thread ou E/S materielle: duree variable
        device.write8 (Registers::kMode2, Bits::kOutDrive); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kMode1, Bits::kAllCall); // Temps estime: E/S materielle: duree variable (souvent us a ms)

        // wait for oscillator
        std::this_thread::sleep_for (std::chrono::milliseconds (5)); // Temps estime: attente demandee >= 5 ms

        int mode = device.read8 (Registers::kMode1); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        // reset sleep
        mode = mode & ~Bits::kSleep; // Temps estime: CPU: ~<1 us (estimation)
        device.write8 (Registers::kMode1, mode); // Temps estime: E/S materielle: duree variable (souvent us a ms)

        // wait for oscillator
        std::this_thread::sleep_for (std::chrono::milliseconds (5)); // Temps estime: attente demandee >= 5 ms
    }
}

void PWM::setFrequency (double frequency)
{
    if (device.isValid())
    {
        // 25Mhz
        double preScaleValue = 25000000.0; // Temps estime: CPU: ~<1 us (estimation)
        // to 12-bit
        preScaleValue /= 4096.0; // Temps estime: CPU: ~<1 us (estimation)
        preScaleValue /= frequency; // Temps estime: CPU: ~<1 us (estimation)
        preScaleValue -= 1.0; // Temps estime: CPU: ~<1 us (estimation)

        log::output ("Setting PWM frequency to " + std::to_string (frequency) + "Hz"); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        log::output ("Estimated pre-scale: " + std::to_string (preScaleValue)); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)

        const int finalPreScale = static_cast<int> (preScaleValue + 0.5); // Temps estime: CPU: ~<1 us (estimation)

        log::output ("Final pre-scale: " + std::to_string (finalPreScale)); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)

        const int oldMode = device.read8 (Registers::kMode1); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        const int newMode = (oldMode & 0x7F) | Bits::kSleep; // Temps estime: CPU: ~<1 us (estimation)

        // go to sleep
        device.write8 (Registers::kMode1, newMode); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        // set prescale
        device.write8 (Registers::kPreScale, finalPreScale); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        // wake up
        device.write8 (Registers::kMode1, oldMode); // Temps estime: E/S materielle: duree variable (souvent us a ms)

        std::this_thread::sleep_for (std::chrono::milliseconds (5)); // Temps estime: attente demandee >= 5 ms

        // restart
        device.write8 (Registers::kMode1, oldMode | Bits::kRestart); // Temps estime: E/S materielle: duree variable (souvent us a ms)
    }
}

void PWM::setChannel (int channel, int on, int off)
{
    if (device.isValid())
    {
        device.write8 (Registers::kLed0OnL + 4 * channel, on & 0xFF); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kLed0OnH + 4 * channel, on >> 8); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kLed0OffL + 4 * channel, off & 0xFF); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kLed0OffH + 4 * channel, off >> 8); // Temps estime: E/S materielle: duree variable (souvent us a ms)
    }
}

void PWM::setAll (int on, int off)
{
    if (device.isValid())
    {
        device.write8 (Registers::kAllLedOnL, on & 0xFF); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kAllLedOnH, on >> 8); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kAllLedOffL, off & 0xFF); // Temps estime: E/S materielle: duree variable (souvent us a ms)
        device.write8 (Registers::kAllLedOffH, off >> 8); // Temps estime: E/S materielle: duree variable (souvent us a ms)
    }
}
