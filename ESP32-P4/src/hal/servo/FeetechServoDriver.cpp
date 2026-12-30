/**
 * @file FeetechServoDriver.cpp
 * @brief 飞特驱动翻译单元；SDK 实现随本目录 FTServo_Arduino 一起编译。
 */
#include "FeetechServoDriver.h"
#include "../../config/ServoDefaultProfile.h"
#include <algorithm>

/* FeetechServoDriver::FeetechServoDriver */
FeetechServoDriver::FeetechServoDriver()
    : _serial(NULL),
      _busIndex(0xFF),
      _rxPin(-1),
      _txPin(-1),
      _baud(0),
      _writeCount(0),
      _currentReadDivider(0),
      _syncReadActive(false),
      _syncReadIncludeCurrent(false),
      _syncReadCount(0),
      _syncReadFeedbackLen(0),
      _syncReadSequence(0),
      _syncReadStartedUs(0),
      _syncReadDeadlineUs(0)
{
    memset(_feedback, 0, sizeof(_feedback));
    memset(_torqueDisabled, 0, sizeof(_torqueDisabled));
    memset(_multiTurnConfigured, 0, sizeof(_multiTurnConfigured));
    memset(_syncReadIds, 0, sizeof(_syncReadIds));
}

/* void FeetechServoDriver::begin */
void FeetechServoDriver::begin(uint8_t busIndex, int rxPin, int txPin, uint32_t baud)
{
    HardwareSerial* serial = NULL;
    switch (busIndex) {
        case 0: serial = &Serial1; break;
        case 1: serial = &Serial2; break;
        case 2: serial = &Serial3; break;
        case 3: serial = &Serial4; break;
        default: return;
    }

    _serial = serial;
    _busIndex = busIndex;
    _rxPin = rxPin;
    _txPin = txPin;
    _baud = baud;
    // 必须在 begin() 前扩大 Arduino UART RX ring；不设置 TX ring，命令立即下发。
    _serial->setRxBufferSize(kServoBusUartRxBufferBytes);
    _serial->begin(baud, SERIAL_8N1, rxPin, txPin);
    _sms.pSerial = _serial;
}

namespace {
using mmhand::config::servo::kDefaultProfile;
using mmhand::config::servo::ServoSetting;

struct ServoSettings {
    uint8_t reg[87] = {};

    uint16_t get(const ServoSetting& field) const {
        const auto* p = reg + field.address;
        return field.size == 2 ? p[0] | (p[1] << 8) : p[0];
    }

    uint16_t target(const ServoSetting& field) const {
        return (reg[field.address] & ~field.mask) | field.value;
    }
};
}

bool FeetechServoDriver::checkOnlineConfiguration(uint8_t id, bool configure,
                                                   bool (*safe)(void*), void* context)
{
    if (!_serial || id > MAX_SERVO_ID || !isOnline(id) || isFaulted(id)) return false;
    if (_multiTurnConfigured[id]) return true;
    auto& feedback = _feedback[id];
    auto& error = feedback.configError;
    error = {};
    auto read = [&](uint8_t addr, uint8_t* bytes, uint8_t count) {
        if (_sms.Read(id, addr, bytes, count) == count && !_sms.getState()) return true;
        error = {addr, -1, -1};
        return false;
    };
    auto verify = [&](uint8_t addr, int actual, int expected) {
        if (actual == expected) return true;
        error = {addr, actual, expected};
        return false;
    };
    uint8_t version[2], model[2];
    if (!read(0, version, 2)) {
        feedback.onlineCheck = ServoOnlineCheck::VersionReadFailed;
        return false;
    }
    feedback.firmwareMajor = version[0];
    feedback.firmwareMinor = version[1];
    // STS3215 register map in FD 1.9.8.5, with hardware ABS support from 3.10.
    if (version[0] != 3 || version[1] < 10 || version[1] > 39) {
        feedback.onlineCheck = ServoOnlineCheck::UnsupportedFirmware;
        return false;
    }
    feedback.onlineCheck = ServoOnlineCheck::ConfigurationFailed;
    if (!read(SMS_STS_MODEL_L, model, 2) ||
        !verify(SMS_STS_MODEL_L, model[0] | (model[1] << 8), 0x0309)) return false;

    auto readSettings = [&](ServoSettings& s) {
        return read(8, s.reg + 8, 23) && read(33, s.reg + 33, 7) &&
               read(40, s.reg + 40, 2) && read(48, s.reg + 48, 2) &&
               read(55, s.reg + 55, 1) && read(84, s.reg + 84, 3);
    };
    ServoSettings before;
    if (!readSettings(before)) return false;
    bool dirty = false, eeprom = false;
    for (const auto& field : kDefaultProfile) {
        if (before.get(field) == before.target(field)) continue;
        dirty = true;
        eeprom |= !field.ram;
    }

    ServoSettings after = before;
    if (configure && (dirty || before.reg[55] != 1 || before.reg[40] != 0)) {
        auto allowed = [&]() {
            if (!safe || safe(context)) return true;
            feedback.onlineCheck = ServoOnlineCheck::Pending;
            return false;
        };
        if (!allowed()) return false;
        if (before.reg[40]) setTorqueEnabled(id, false);
        uint8_t torque, lock;
        bool complete = read(40, &torque, 1) && verify(40, torque, 0) && allowed();
        if (complete) _torqueDisabled[id] = true;
        const bool unlock = complete && eeprom;
        if (unlock) {
            if (before.reg[55]) _sms.unLockEprom(id);
            complete = read(55, &lock, 1) && verify(55, lock, 0);
        }
        for (const auto& field : kDefaultProfile) {
            if (!complete) break;
            const auto value = before.target(field);
            if (before.get(field) == value) continue;
            if (!allowed()) { complete = false; break; }
            const auto addr = field.address;
            if (addr == SMS_STS_MODE) _sms.ServoMode(id);
            else if (field.size == 2) _sms.writeWord(id, addr, value);
            else _sms.writeByte(id, addr, value);
            // An ACK can be lost after a successful write. Confirm before continuing.
            if (_sms.getLastError()) {
                if (!field.ram) delay(kMultiTurnConfigDelayMs);
                complete = read(addr, after.reg + addr, field.size) && verify(addr, after.get(field), value);
            } else if (_sms.getState()) {
                error = {addr, -1, value};
                complete = false;
            }
        }
        // Relock even on STOP, a failed write or an ambiguous unlock response.
        if (unlock || before.reg[55] != 1) {
            delay(kMultiTurnConfigDelayMs);
            _sms.LockEprom(id);
            delay(kMultiTurnConfigDelayMs);
            if (!read(55, &lock, 1) || !verify(55, lock, 1)) return false;
        }
        if (!complete || !allowed() || !readSettings(after)) return false;
    }

    for (const auto& field : kDefaultProfile)
        if (!verify(field.address, after.get(field), before.target(field))) return false;
    if (!verify(55, after.reg[55], 1) || !verify(40, after.reg[40], 0)) return false;
    _torqueDisabled[id] = true;
    feedback.onlineCheck = ServoOnlineCheck::Ready;
    _multiTurnConfigured[id] = true;
    const int channel = findMotorChannelByServoId(id);
    for (const auto& field : kDefaultProfile) {
        if (before.get(field) == after.get(field)) continue;
        FW_LOG_INFO_PRINTF("[SERVO CONFIG] M%02d bus=%u gen=%lu reg=%u %u->%u\r\n",
            channel, (unsigned)_busIndex, (unsigned long)feedback.onlineSessionGeneration,
            (unsigned)field.address, (unsigned)before.get(field), (unsigned)after.get(field));
    }
    FW_LOG_INFO_PRINTF("[SERVO CONFIG] M%02d bus=%u id=%u torque=0 lock=1 readback=PASS READY\r\n",
                       channel, (unsigned)_busIndex, (unsigned)id);
    return true;
}

FeetechServoDriver::BuzzResult FeetechServoDriver::buzzMaintenance(
    uint8_t id, uint16_t counts, int32_t& origin, bool measure, bool (*safe)(void*), void* context)
{
    if (!_serial || id >= 254 || !counts || isFaulted(id)) return {7};
    if (!safe(context)) return {2};
    // 扫描出的原始 ID 可能尚未绑定 Mxx，不能用它下标访问产品反馈数组。
    if (_sms.readWord(id, SMS_STS_MODEL_L) != 0x0309 || _sms.getState()) return {7};
    if (_sms.readByte(id, SMS_STS_MODE) != 0 || _sms.getState()) return {7};
    const int phase = _sms.readByte(id, 18);
    if (phase < 0 || _sms.getState()) return {7};
    const int torque = _sms.readByte(id, SMS_STS_TORQUE_ENABLE);
    if ((torque != 0 && torque != 1) || _sms.getState()) return {7};
    if (_sms.FeedBack(id) <= 0 || _sms.getState() || abs(_sms.ReadSpeed(-1)) > 50) return {7};
    const int32_t position = _sms.ReadPos(-1);
    if (origin == INT32_MAX) origin = position;
    if (abs(position - origin) > 12 || origin < kServoHardwareCommandMin ||
        origin > kServoHardwareCommandMax) return {7};

    // 同一会话保持原点。已映射电机只能向松绳侧移动，测量不能截短或跨单圈边界。
    constexpr int32_t halfTurn = mmhand::servo::kSingleTurnCounts / 2;
    if (measure && counts != 192 && counts != halfTurn) return {8};
    const int channel = findMotorChannelByServoId(id);
    const int direction = channel >= 0 ? -getMotorTendonShortenAbsSign(channel)
                                       : (origin >= halfTurn ? -1 : 1);
    const int32_t step = measure ? counts : std::min<int>(counts, 128);
    int32_t target = origin + direction * step;
    if (!(phase & 0x10)) {
        if (origin < 0 || origin >= mmhand::servo::kSingleTurnCounts) return {8};
        target = std::clamp<int32_t>(target, 0, mmhand::servo::kSingleTurnCounts - 1);
    }
    if (target < kServoHardwareCommandMin || target > kServoHardwareCommandMax ||
        (measure && abs(target - origin) != step)) return {8};

    auto write = [&](int32_t goal) {
        return _sms.WritePosEx(id, goal, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT) > 0
               && !_sms.getState();
    };
    // 只有在原点已经写入后才使能。STOP、失联、超载或未到位时直接卸力，不再发回程。
    auto leg = [&](int32_t start, int32_t goal, uint16_t& median) -> uint8_t {
        if (!safe(context)) return 2;
        if (!write(goal)) return 7;
        const int sign = goal > start ? 1 : -1;
        const uint32_t begin = millis();
        const uint32_t timeoutMs = step == halfTurn ? 6500 : 800;
        uint32_t lastAdvanceMs = begin;
        int32_t lastAdvance = 0, nextSample = 32;
        uint16_t samples[80];
        unsigned n = 0;
        while (uint32_t(millis() - begin) < timeoutMs) {
            delay(10);
            if (!safe(context)) return 2;
            if (!measure) {
                if (uint32_t(millis() - begin) >= kMaintenanceBuzzHoldMs) return 0;
                continue;
            }
            if (_sms.FeedBack(id) <= 0 || _sms.getState()) return 7;
            const int32_t progress = sign * (_sms.ReadPos(-1) - start);
            const int speed = sign * _sms.ReadSpeed(-1);
            const int load = mmhand::servo::loadMagnitude(_sms.ReadLoad(-1));
            if (load >= 500) return 9;
            if (progress < lastAdvance - 12 || progress > step + 12) return 7;
            if (progress >= lastAdvance + 12) {
                lastAdvance = progress;
                lastAdvanceMs = millis();
            } else if (uint32_t(millis() - lastAdvanceMs) >= 160) {
                return 7;
            }
            // 保护检查逐帧执行；半圈每 32 counts 取一个样本，覆盖全程而不增大栈。
            if (progress >= nextSample && progress <= step - 32 && speed >= 300 && speed <= 500 && n < 80) {
                samples[n++] = load;
                if (step == halfTurn) nextSample = (progress / 32 + 1) * 32;
            }
            if (abs(step - progress) <= 12 && abs(speed) <= 50) {
                if (n < 8) return 8;
                std::sort(samples, samples + n);
                median = (samples[(n - 1) / 2] + samples[n / 2]) / 2;
                return 0;
            }
        }
        return 7;
    };

    const bool mapped = id <= MAX_SERVO_ID;
    auto enable = [&]() {
        return mapped ? setTorqueEnabled(id, true) : _sms.EnableTorque(id, 1) > 0;
    };
    auto release = [&]() {
        if (mapped) return cutTorqueVerified(id);
        for (int i = 0; i < 3; ++i) {
            _sms.EnableTorque(id, 0);
            if (_sms.readByte(id, SMS_STS_TORQUE_ENABLE) == 0) return true;
        }
        return false;
    };
    BuzzResult result{7};
    if (measure && mmhand::servo::loadMagnitude(_sms.ReadLoad(-1)) >= 500) result.status = 9;
    else if (safe(context) && write(origin) && safe(context) && enable() && !_sms.getState()) {
        result.status = leg(origin, target, result.outward);
        // 样本少但已到位：仍需安全回原点，不能把半程数据当成有效结果。
        if (!result.status || result.status == 8) {
            const auto back = leg(target, origin, result.returning);
            if (back) result.status = back;
        }
    }
    if (!safe(context)) result.status = 2;
    if ((!torque || result.status) && !release()) result.status = 7;
    if (measure) {
        FW_LOG_INFO_PRINTF("[BUZZ] bus=%u id=%u start=%ld target=%ld end=%d load=%u/%u torque=%d status=%u\r\n",
            _busIndex, id, (long)origin, (long)target, _sms.ReadPos(-1), result.outward, result.returning,
            torque, result.status);
    }
    return result;
}

/* bool FeetechServoDriver::setTarget */
bool FeetechServoDriver::setTarget(uint8_t id, int32_t logicalPosition, uint16_t speed, uint8_t acc)
{
    int16_t hardwarePosition = 0;
    if (!validateAbsoluteTarget(id, logicalPosition, &hardwarePosition)) {
        return false;
    }
    return queueTarget(id, hardwarePosition, speed, acc);
}

/* void FeetechServoDriver::syncWriteAll */
void FeetechServoDriver::syncWriteAll()
{
    if (_writeCount == 0 || !_serial) {
        return;
    }
    _sms.SyncWritePosEx(_writeIDs, _writeCount, _writePos, _writeSpd, _writeAcc);
    _writeCount = 0;
}

/* ServoSyncReadResult FeetechServoDriver::collectSyncRead */
ServoSyncReadResult FeetechServoDriver::collectSyncRead(uint64_t nowUs)
{
    ServoSyncReadResult result = {
        _syncReadActive ? ServoSyncReadState::Pending
                        : ServoSyncReadState::Idle,
        _syncReadCount,
        0,
        _sms.syncReadBufferedBytes(),
        _sms.syncReadExpectedBytes(),
        _syncReadSequence,
        _syncReadStartedUs,
        0,
    };
    if (!_syncReadActive) {
        return result;
    }

    _sms.syncReadCollectAvailable();
    result.bufferedBytes = _sms.syncReadBufferedBytes();
    result.expectedBytes = _sms.syncReadExpectedBytes();
    const bool allBytesReceived =
        result.expectedBytes != 0 &&
        result.bufferedBytes >= result.expectedBytes;
    const bool deadlineReached = nowUs >= _syncReadDeadlineUs;
    if (!allBytesReceived && !deadlineReached) {
        return result;
    }

    uint8_t successCount = 0;
    for (uint8_t i = 0; i < _syncReadCount; i++) {
        const uint8_t id = _syncReadIds[i];
        uint8_t rxBuf[15] = {0};
        const int rxLen = _sms.syncReadPacketRx(id, rxBuf);
        if (id > MAX_SERVO_ID) {
            continue;
        }
        captureReadDiagnostic(id, true, _syncReadFeedbackLen,
                              (uint32_t)((nowUs - _syncReadStartedUs) / 1000U),
                              rxLen != _syncReadFeedbackLen);
        if (rxLen == _syncReadFeedbackLen) {
            const int16_t current = _syncReadIncludeCurrent
                ? decodeSigned(rxBuf[13], rxBuf[14])
                : _feedback[id].current;
            // 状态字节非 0 表示舵机故障，但位置/负载仍然有效：保留遥测，只标记故障。
            recordFeedbackSuccess(id,
                                  decodeSigned(rxBuf[0], rxBuf[1]),
                                  decodeSigned(rxBuf[2], rxBuf[3]),
                                  decodeServoLoad(rxBuf[4], rxBuf[5]),
                                  current,
                                  rxBuf[6],
                                  rxBuf[7],
                                  _sms.getState());
            successCount++;
        } else {
            markReadFailure(id);
        }
    }

    _sms.syncReadEnd();
    _syncReadActive = false;
    result.successCount = successCount;
    result.completedUs = nowUs;
    result.state = successCount == _syncReadCount
        ? ServoSyncReadState::Complete
        : (deadlineReached ? ServoSyncReadState::TimedOut
                           : ServoSyncReadState::ProtocolError);
    _syncReadCount = 0;
    return result;
}

/* void FeetechServoDriver::abortSyncRead */
void FeetechServoDriver::abortSyncRead(bool markFailure)
{
    if (!_syncReadActive) {
        return;
    }
    if (markFailure) {
        for (uint8_t i = 0; i < _syncReadCount; ++i) {
            if (_syncReadIds[i] <= MAX_SERVO_ID) {
                markReadFailure(_syncReadIds[i]);
            }
        }
    }
    _sms.syncReadCollectAvailable();
    _sms.syncReadEnd();
    _syncReadActive = false;
    _syncReadCount = 0;
}
