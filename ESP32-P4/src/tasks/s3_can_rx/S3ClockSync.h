/**
 * @file S3ClockSync.h
 * @brief 校验磁编和触觉时间扩展，按低延迟 CAN 探测估算 S3 到 P4 的时钟偏移。
 */
#pragma once

#include "../../config/protocol/Crc16Ccitt.h"
#include "../../config/protocol/S3SensorCanProtocol.h"
#include <string.h>

static_assert(CAN_ENC_FRAME_COUNT * 8 == CAN_ENC_PAYLOAD_BYTES + CAN_ENC_TIME_BYTES);
static_assert(CAN_ID_ENC_CRC < CAN_ID_CLOCK_REQUEST);

// 只由 S3CanRxTask 使用。对时仅补充快照时间，不参与在线状态和安全超时。
struct S3ClockSync {
    // 251 ms 与 S3 的 4 ms 轮询错相，四次覆盖一个轮询周期。
    static constexpr uint32_t probePeriodMs = 251;
    static constexpr uint32_t maxRttUs = 6000;
    static constexpr uint32_t maxAgeUs = 50000;
    static constexpr uint32_t expiryUs = 1500000;

    struct Estimate {
        uint64_t receivedUs;
        int64_t offsetUs;
        uint32_t rttUs;
    };
    Estimate window[4];
    uint8_t next;
    uint16_t token;
    uint64_t sentUs;
    uint64_t lastSampleUs;

    void reset() {
        const uint16_t previous = token;
        *this = {};
        token = previous;  // 热插拔时不重复使用在途令牌。
    }

    static uint64_t readTime(const uint8_t* bytes) {
        uint64_t value = 0;
        for (int i = 0; i < CAN_ENC_TIME_BYTES; ++i) value = (value << 8) | bytes[i];
        return value;
    }

    // 前 48 字节来自 0x100..105，末尾预留一个字节用于加入 0x106 的序号。
    static uint64_t sampleTime(uint8_t* packet, const uint8_t* metadata) {
        if (metadata[5] != CAN_ENC_TIME_VERSION) return 0;
        constexpr int bytes = CAN_ENC_PAYLOAD_BYTES + CAN_ENC_TIME_BYTES;
        packet[bytes] = metadata[0];
        const uint16_t crc = (uint16_t(metadata[6]) << 8) | metadata[7];
        if (p4::integrity::crc16CcittFalse(packet, bytes + 1) != crc) return 0;
        return readTime(packet + CAN_ENC_PAYLOAD_BYTES);
    }

    static uint64_t tactileTime(const uint8_t* packet, uint8_t seq, const uint8_t* stamp) {
        if (seq != stamp[0]) return 0;
        uint8_t input[CAN_TAC_SUMMARY_CRC_INPUT_BYTES + 7];
        memcpy(input, packet, CAN_TAC_SUMMARY_CRC_INPUT_BYTES);
        memcpy(input + CAN_TAC_SUMMARY_CRC_INPUT_BYTES, stamp, 7);
        if (uint8_t(p4::integrity::crc16CcittFalse(input, sizeof(input))) != stamp[7]) return 0;
        return readTime(stamp + 1);
    }

    void startProbe(uint8_t* request, uint64_t nowUs) {
        ++token;
        request[0] = uint8_t(token >> 8);
        request[1] = uint8_t(token);
        sentUs = nowUs;
        for (int i = 7; i >= 2; --i) {
            request[i] = uint8_t(nowUs);
            nowUs >>= 8;
        }
    }

    const Estimate* bestEstimate(uint64_t nowUs) const {
        const Estimate* best = nullptr;
        for (const Estimate& e : window) {
            if (!e.rttUs || nowUs - e.receivedUs > expiryUs) continue;
            if (!best || e.rttUs < best->rttUs ||
                (e.rttUs == best->rttUs && e.receivedUs > best->receivedUs)) best = &e;
        }
        return best;
    }

    bool receiveReply(const uint8_t* reply, uint64_t nowUs, uint8_t* update) {
        if (!sentUs || ((uint16_t(reply[0]) << 8) | reply[1]) != token) return false;
        const uint64_t startUs = sentUs;
        const uint64_t rtt = nowUs - startUs;
        sentUs = 0;
        if (!rtt || rtt > maxRttUs) return false;
        const uint64_t remoteUs = readTime(reply + 2);
        if (!lastSampleUs || remoteUs < lastSampleUs || remoteUs - lastSampleUs > maxAgeUs) return false;
        const int64_t midpoint = int64_t(nowUs - rtt / 2);
        window[next] = {nowUs, midpoint - int64_t(remoteUs), uint32_t(rtt)};
        next = (next + 1) % 4;

        // 告知 S3 此次响应落在 P4 时间轴的哪个位置，保留最优估计的原始有效期。
        const Estimate* best = bestEstimate(nowUs);
        const int64_t delta = int64_t(remoteUs) + best->offsetUs - int64_t(startUs);
        if (delta < -12000 || delta > 12000) return false;
        const uint16_t ageMs = uint16_t((nowUs - best->receivedUs) / 1000);
        update[0] = reply[0];
        update[1] = reply[1];
        update[2] = uint8_t(uint16_t(delta) >> 8);
        update[3] = uint8_t(delta);
        update[4] = uint8_t(best->rttUs >> 8);
        update[5] = uint8_t(best->rttUs);
        update[6] = uint8_t(ageMs >> 8);
        update[7] = uint8_t(ageMs);
        return true;
    }

    S3SampleTime_t align(uint64_t sampleUs, uint64_t nowUs) {
        if (!sampleUs) return {};
        if (sampleUs < lastSampleUs) reset();
        lastSampleUs = sampleUs;
        return convert(sampleUs, nowUs);
    }

    // 触觉扫描起点早于最近收到的磁编时刻，不应触发重启判定。
    S3SampleTime_t convert(uint64_t sampleUs, uint64_t nowUs) const {
        if (!sampleUs) return {};
        S3SampleTime_t result{sampleUs, 0, 0};
        const Estimate* best = bestEstimate(nowUs);
        if (!best) return result;
        const int64_t aligned = int64_t(sampleUs) + best->offsetUs;
        if (aligned > 0 && uint64_t(aligned) <= nowUs && nowUs - uint64_t(aligned) <= maxAgeUs) {
            result.p4Us = uint64_t(aligned);
            result.rttUs = best->rttUs;
        }
        return result;
    }
};
