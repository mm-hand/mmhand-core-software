#pragma once

#include <stdint.h>

struct TactileZeroReadback {
    uint16_t attempted = 0;
    uint16_t sent = 0;
    uint16_t verified = 0;
    uint16_t previousNearZero = 0;
    uint8_t frameCount = 0;

    bool observe(uint16_t nearZero, uint16_t valid) {
        // Only the two latest samples can verify that the sensor has settled.
        const uint16_t current = nearZero & valid & sent;
        verified = current & previousNearZero;
        previousNearZero = current;
        ++frameCount;
        return verified == attempted || frameCount >= 4;
    }

    static bool isNearZero(const uint8_t* force) {
        const int x = int8_t(force[0]);
        const int y = int8_t(force[1]);
        const int z = force[2];
        return x * x + y * y + z * z <= 3 * 3;
    }
};
