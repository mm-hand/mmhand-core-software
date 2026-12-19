/**
 * @file FeetechServoDriver.cpp
 * @brief 飞特驱动翻译单元；SDK 实现随本目录 FTServo_Arduino 一起编译。
 */
#include "FeetechServoDriver.h"
#include "../../config/ServoDefaultProfile.h"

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

/* bool FeetechServoDriver::buzzMaintenance */
bool FeetechServoDriver::buzzMaintenance(uint8_t id, uint8_t counts, int32_t& origin)
{
    if (!_serial || id > MAX_SERVO_ID || !_feedback[id].online ||
        _feedback[id].motorStatus != 0 || counts == 0) {
        return false;
    }
    const unsigned long savedTimeout = _sms.IOTimeOut;
    _sms.IOTimeOut = 10;
    const int raw = _sms.readWord(id, SMS_STS_PRESENT_POSITION_L);
    const bool positionOk = raw >= 0 && _sms.getState() == 0;
    // 寄存器 18 的 0x10 位就是上线检查写的多圈配置位：未开多圈时位置只有 0..4095。
    const int phase = _sms.readByte(id, 18);
    const bool phaseOk = phase >= 0 && _sms.getState() == 0;
    _sms.IOTimeOut = savedTimeout;
    if (!positionOk || !phaseOk) {
        return false;
    }
    if (origin == INT32_MAX) {
        origin = (raw & 0x8000) ? -(int32_t)(raw & 0x7fff) : (int32_t)raw;
    }
    if (origin < kServoHardwareCommandMin || origin > kServoHardwareCommandMax) {
        return false;
    }
    const int32_t step = counts > 128 ? 128 : counts;
    int32_t target;
    const int channel = findMotorChannelByServoId(id);
    if (channel >= 0) {
        // 振动只往松绳方向走：断电对账的危险侧是收绳方向。
        target = origin - getMotorTendonShortenAbsSign((uint8_t)channel) * step;
        if ((phase & 0x10) == 0) {
            target = target < 0 ? 0 : (target > 4095 ? 4095 : target);
        }
    } else {
        // 没有产品绑定的 ID（27-30、253）没有收绳方向，只避开单圈边界。
        target = origin > 2048 ? origin - step : origin + step;
    }
    if (target < kServoHardwareCommandMin || target > kServoHardwareCommandMax) return false;
    const bool wasDisabled = _torqueDisabled[id];
    const bool ok = _sms.WritePosEx(id, origin, SERVO_TARGET_SPEED_DEFAULT, 254) > 0
                 && setTorqueEnabled(id, true)
                 && _sms.WritePosEx(id, target, SERVO_TARGET_SPEED_DEFAULT, 254) > 0;
    delay(kMaintenanceBuzzHoldMs);
    const bool returned = _sms.WritePosEx(id, origin, SERVO_TARGET_SPEED_DEFAULT, 254) > 0;
    delay(kMaintenanceBuzzHoldMs);
    const bool restored = !wasDisabled || setTorqueEnabled(id, false);
    return ok && returned && restored;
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
