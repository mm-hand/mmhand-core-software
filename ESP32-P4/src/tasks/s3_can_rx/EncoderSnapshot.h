/**
 * @file EncoderSnapshot.h
 * @brief CAN 原始字节通过 CRC 后，将磁编和错误码一次性对齐到电机侧 Jxx。
 */
#pragma once
#include "../../data/JointTypes.h"
#include "../../generated/ProductFingerprint.generated.h"

inline uint32_t decodeEncoderSnapshot(const uint8_t* bytes, const uint8_t* errors,
                                      uint32_t topology, RemoteSensorData_t& out)
{
    static_assert(sizeof(kRightS3EncoderChannels) == ENCODER_TOTAL_NUM);
    uint32_t valid = 0;
    out.errorBitmap = 0;
    for (uint8_t j = 0; j < ENCODER_TOTAL_NUM; ++j) {
        const uint8_t src = topology == kProductRightHardwareMapCrc ? kRightS3EncoderChannels[j] : j;
        const uint16_t raw = (uint16_t(bytes[2 * src]) << 8) | bytes[2 * src + 1];
        out.errorFlags[j] = errors[src];
        if (errors[src]) out.errorBitmap |= 1UL << j;
        // 保留接线自检哨兵供上行诊断，不计入健康位图。
        if (raw == 0x7FFEU || raw == 0x7FFDU) {
            out.encoderValues[j] = raw;
        } else if (raw != 0xFFFFU && !errors[src]) {
            out.encoderValues[j] = raw;
            valid |= 1UL << j;
        } else {
            out.encoderValues[j] = 0xFFFFU;
        }
    }
    return valid;
}
