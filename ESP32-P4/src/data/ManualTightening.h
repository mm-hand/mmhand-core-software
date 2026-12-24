/** @file ManualTightening.h
 * @brief 手动收绳会话。共享实例只在 SharedSafetyGuard 内读写，串口 I/O 在锁外。
 */
#pragma once

#include <stdint.h>

struct ManualTightening {
    enum : uint8_t { Running = 0, Requested = 1, Load = 2, Aborted = 3, Failed = 4 };
    uint32_t session = 0;
    uint32_t token = 0;
    uint32_t startedMs = 0;
    uint32_t lastCommandMs = 0;
    uint8_t motor = 0;
    uint8_t reason = Running;  // 首次触发即封闭所有后续目标，包括已排队的重复批次。
    uint8_t result = Running;  // 只有 ServoBus 写入并回读后才产生终态。
    bool armed = false;        // 每次重新按下必须先设置独立的单电机 scope。
    bool active = false;       // 直到状态机撤销 pending 和 owner 才清零。
    bool reportPending = false;

    bool expired(uint32_t now) const {
        return now - lastCommandMs >= 200U || now - startedMs >= 12000U;
    }

    bool accept(uint32_t id, uint32_t next, uint8_t channel, uint32_t now) {
        if (!id || !next) return false;
        if (!active) {
            if (!armed || reportPending || id == session || next != id) return false;
            armed = false;
            active = true;
            session = id;
            motor = channel;
            startedMs = now;
            reason = result = Running;
        } else {
            if (id != session || channel != motor || reason || expired(now) ||
                next != (token == UINT32_MAX ? 1U : token + 1U)) return false;
        }
        token = next;
        lastCommandMs = now;
        return true;
    }

    bool requestOff(uint32_t id, uint8_t channel) {
        if (!id || id != session || channel != motor) return false;
        if (result) reportPending = true;  // 重传结果，不再写舵机。
        else if (active && !reason) reason = Requested;
        return true;
    }

    void check(uint32_t now, bool healthy, int16_t magnitude) {
        if (!active || reason) return;
        if (!healthy || expired(now)) reason = Aborted;
        else if (magnitude >= 200) reason = Load;
    }

    bool permits(uint32_t directToken, uint32_t mask) const {
        return !active || (!reason && token == directToken && mask == (1UL << motor));
    }
};
