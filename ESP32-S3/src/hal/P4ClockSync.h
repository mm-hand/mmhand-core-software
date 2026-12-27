#pragma once

#include <stdint.h>

// 0x107 请求和 0x109 更新共用令牌。以本机回包时刻为锚点，避免截断绝对偏移。
struct P4ClockSync {
    uint16_t token;
    uint64_t requestP4Us;
    uint64_t replyS3Us;
    int64_t offsetUs;
    uint64_t expiresUs;
    uint16_t rttUs;

    static uint16_t read16(const uint8_t* p) {
        return (uint16_t(p[0]) << 8) | p[1];
    }

    void request(const uint8_t* data, uint64_t nowUs) {
        token = read16(data);
        uint64_t p4Us = 0;
        for (int i = 2; i < 8; ++i) p4Us = (p4Us << 8) | data[i];
        // P4 重启后首个请求即撤销旧换算，不能等下一帧更新。
        const int64_t gap = int64_t(nowUs) + offsetUs - int64_t(p4Us);
        if (p4Us <= requestP4Us || gap < -20000 || gap > 20000) expiresUs = 0;
        requestP4Us = p4Us;
        replyS3Us = nowUs;
    }

    void update(const uint8_t* data, uint64_t nowUs) {
        if (!replyS3Us || read16(data) != token || nowUs - replyS3Us > 20000) return;
        const int16_t delta = int16_t(read16(data + 2));
        const uint16_t rtt = read16(data + 4);
        const uint16_t age = read16(data + 6);
        if (delta < -12000 || delta > 12000 || !rtt || rtt > 6000 || age >= 1500) return;
        offsetUs = int64_t(requestP4Us) + delta - int64_t(replyS3Us);
        expiresUs = replyS3Us + (1500 - age) * 1000;
        rttUs = rtt;
        replyS3Us = 0;
    }

    uint64_t alignedUs(uint64_t sampleUs, uint64_t nowUs) const {
        if (!sampleUs || nowUs >= expiresUs || nowUs - sampleUs > 50000) return 0;
        const int64_t result = int64_t(sampleUs) + offsetUs;
        return result > 0 ? uint64_t(result) : 0;
    }
};
