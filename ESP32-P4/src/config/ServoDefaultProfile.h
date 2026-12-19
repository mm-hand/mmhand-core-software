/**
 * @file ServoDefaultProfile.h
 * @brief MMHand STS3215 defaults applied once per confirmed online session.
 */
#pragma once

#include <stdint.h>

namespace mmhand::config::servo {

// MMHand STS3215 v1. Values are raw register units, words are little-endian.
struct ServoSetting {
    uint8_t address;
    uint16_t value;
    uint8_t size = 1;
    uint8_t mask = 0xff;
    bool ram = false;
};

// Only these fields may be written. Never clone ID, baud, offset or a motion target.
inline constexpr ServoSetting kDefaultProfile[] = {
    {8, 1}, {9, 0, 2}, {11, 0, 2},                 // replies, full travel
    {13, 70}, {14, 140}, {15, 40}, {16, 1000, 2},  // temperature, voltage, max torque
    {18, 0x10, 1, 0x10}, {19, 44}, {20, 47},       // multi-turn bit, unload, LED
    {21, 32}, {22, 32}, {23, 0}, {24, 16}, {25, 0}, // position P/D/I, punch, I limit
    {26, 1}, {27, 1}, {28, 310, 2}, {30, 1},       // dead bands, current, resolution
    {33, 0}, {34, 20}, {35, 200}, {36, 95},        // position mode, overload
    {37, 10}, {38, 200}, {39, 200},                // velocity P, overcurrent time, I
    {84, 254}, {85, 254}, {86, 0},                 // speed and acceleration limits
    {41, 254, 1, 0xff, true}, {48, 1000, 2, 0xff, true}, // initial acceleration, torque
};
} // namespace mmhand::config::servo
