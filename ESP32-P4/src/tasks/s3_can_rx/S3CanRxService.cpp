/**
 * @file S3CanRxService.cpp
 * @brief 接收 S3 CAN 触觉与磁编数据并发布一致性快照。
 */
#include "S3CanRxService.h"
#include "EncoderHealthMonitor.h"
#include "S3ClockSync.h"
#include "../../config/protocol/S3SensorCanProtocol.h"
#include "../../config/protocol/Crc16Ccitt.h"
#include "../../hal/can/TwaiCanDriver.h"
#include "../../system/rtos/SharedSafetyState.h"
#include "../../system/log/FirmwareLog.h"
#include "../../system/TaskRuntimeMetrics.h"
#include "../../system/time/Clock.h"
#include "../../system/rtos/AtomicValue.h"
#include "../../safety/SafetyEventReporter.h"
#include "../../safety/policies/CommunicationSafetyPolicy.h"

#include <string.h>

static_assert(
    CAN_ERROR_DETAIL_FRAME_COUNT == (CAN_ID_ERROR_DETAIL_LAST - CAN_ID_ERROR_DETAIL_BASE + 1),
    "Error-detail ID range must match frame count.");
static_assert(
    CAN_ERROR_DETAIL_FRAME_COUNT * CAN_ERROR_DETAIL_CODES_PER_FRAME == ENCODER_TOTAL_NUM,
    "Error-detail payload must cover all encoder channels.");
static_assert(
    CAN_ERROR_DETAIL_DLC == (1 + CAN_ERROR_DETAIL_CODES_PER_FRAME),
    "Error-detail DLC must be seq(1) + channel codes.");
static_assert(ENCODER_TOTAL_NUM <= 32, "errorBitmap only supports up to 32 channels.");
static_assert(
    CAN_ENC_FRAME_COUNT == (CAN_ID_ENC_LAST - CAN_ID_ENC_BASE + 1),
    "Encoder frame ID range must match frame count.");
static_assert(CAN_ID_ENC_CRC <= 0x7FF, "Encoder CRC CAN ID must fit standard CAN.");

static_assert(
    CAN_TAC_SUMMARY_FRAME_COUNT == (CAN_ID_TAC_SUMMARY_LAST - CAN_ID_TAC_SUMMARY_BASE + 1),
    "Tactile frame ID range must match frame count.");
static_assert(
    CAN_TAC_SUMMARY_DLC == (1 + CAN_TAC_SUMMARY_PAYLOAD_PER_FRAME),
    "Tactile DLC must be seq(1) + payload bytes.");
static_assert(
    CAN_TAC_SUMMARY_PACKET_BYTES == (CAN_TAC_SUMMARY_FRAME_COUNT * CAN_TAC_SUMMARY_PAYLOAD_PER_FRAME),
    "Tactile summary payload, valid mask and CRC must fill seven frames exactly.");
static_assert(
    CAN_TAC_FULL_DLC == (1 + CAN_TAC_FULL_PAYLOAD_PER_FRAME),
    "Tactile full DLC must be seq(1) + payload bytes.");
static_assert(
    TACTILE_FULL_BYTES <= (CAN_TAC_FULL_FRAME_COUNT * CAN_TAC_FULL_PAYLOAD_PER_FRAME),
    "Tactile full payload budget too small.");
static_assert(CAN_ID_TAC_FULL_DUMP_LAST <= 0x7FF, "Tactile full CAN IDs must fit standard CAN.");

constexpr uint32_t kTactileZeroTimeoutMs = 500;
constexpr uint32_t CAN_RAW_TIMEOUT_MS = 500;
constexpr uint32_t CAN_RESTART_INTERVAL_MS = 2000;
constexpr uint32_t CAN_SNAPSHOT_TIMEOUT_MS = 500;
constexpr uint32_t CAN_FAULT_REPORT_MS = 10000;

typedef struct {
    uint8_t active;                       ///< 1 表示正在等待同一批编码器分帧。
    uint8_t frameMask;                    ///< 已收到的 0x100 起始数据帧位图。
    uint8_t bytes[CAN_ENC_PAYLOAD_BYTES + CAN_ENC_TIME_BYTES + 1]; ///< raw、时间及序号。
    uint32_t firstFrameTimeMs;            ///< 首帧 P4 单调毫秒时间，用于超时丢包。
} EncoderReassemblyState;

typedef struct {
    uint8_t active;                    ///< 是否正在重组 error detail。
    uint8_t seq;                       ///< S3 批次序号，跨批帧不得混合。
    uint8_t frameMask;                 ///< 三个错误详情帧位图。
    uint8_t codes[ENCODER_TOTAL_NUM];  ///< 每路 S3 原始错误码。
    uint32_t firstFrameTimeMs;         ///< 首帧时间。
} ErrorDetailReassemblyState;

typedef struct {
    uint8_t active;                              ///< 是否正在重组触觉摘要。
    uint8_t seq;                                 ///< S3 摘要批次序号。
    uint8_t frameMask;                           ///< 七个摘要帧位图。
    uint8_t packet[CAN_TAC_SUMMARY_PACKET_BYTES];///< 45字节摘要+2字节有效位图+CRC16。
    uint32_t firstFrameTimeMs;                   ///< 首帧时间。
} TactileReassemblyState;

typedef struct {
    uint8_t active;                                  ///< 是否正在重组全量触觉。
    uint8_t seq;                                     ///< S3 全量批次序号。
    uint16_t receivedFrames;                         ///< 已收到的不重复帧数。
    uint8_t frameMask[CAN_TAC_FULL_FRAME_MASK_BYTES];///< 每帧一位的去重表。
    uint8_t bytes[TACTILE_FULL_BYTES];               ///< 完整全量触觉字节。
    uint32_t firstFrameTimeMs;                       ///< 首帧时间。
} TactileFullReassemblyState;

/** 清空错误详情分帧状态，防止超时批次污染下一批。 */
static inline void resetErrorDetailReassembly(ErrorDetailReassemblyState* state) {
    if (!state) {
        return;
    }
    state->active = 0;
    state->seq = 0;
    state->frameMask = 0;
    state->firstFrameTimeMs = 0;
    memset(state->codes, 0, sizeof(state->codes));
}

/** 清空编码器数据分帧状态。 */
static inline void resetEncoderReassembly(EncoderReassemblyState* state) {
    if (!state) {
        return;
    }
    state->active = 0;
    state->frameMask = 0;
    state->firstFrameTimeMs = 0;
    memset(state->bytes, 0, sizeof(state->bytes));
}

/** 清空触觉摘要分帧状态。 */
static inline void resetTactileReassembly(TactileReassemblyState* state) {
    if (!state) {
        return;
    }
    state->active = 0;
    state->seq = 0;
    state->frameMask = 0;
    state->firstFrameTimeMs = 0;
    memset(state->packet, 0, sizeof(state->packet));
}

/** 清空触觉全量分帧状态和逐帧去重位图。 */
static inline void resetTactileFullReassembly(TactileFullReassemblyState* state) {
    if (!state) {
        return;
    }
    state->active = 0;
    state->seq = 0;
    state->receivedFrames = 0;
    state->firstFrameTimeMs = 0;
    memset(state->frameMask, 0, sizeof(state->frameMask));
    memset(state->bytes, 0, sizeof(state->bytes));
}

/** 检查全量触觉 frameIdx 是否已经写入，避免重复帧重复计数。 */
static inline bool tactileFullFrameSeen(const TactileFullReassemblyState* state, uint16_t frameIdx) {
    return (state->frameMask[frameIdx >> 3] & (uint8_t)(1U << (frameIdx & 0x07))) != 0;
}

/** 标记全量触觉 frameIdx 已写入。 */
static inline void markTactileFullFrameSeen(TactileFullReassemblyState* state, uint16_t frameIdx) {
    state->frameMask[frameIdx >> 3] |= (uint8_t)(1U << (frameIdx & 0x07));
}

/** 触觉队列满时丢弃最旧帧，始终保留最新完整快照。 */
static void queueLatestTactile(
    MessageChannel<RemoteTactileData_t>& queue,
    const RemoteTactileData_t* data) {
    if (!data) {
        return;
    }
    if (!queue.send(*data)) {
        RemoteTactileData_t dropped;
        queue.receive(&dropped);
        queue.send(*data);
    }
}

/** 将 21 路非零错误码压成 Jxx 位图。 */
static uint32_t buildErrorBitmap(const uint8_t* codes) {
    if (!codes) {
        return 0;
    }
    uint32_t bitmap = 0;
    for (int i = 0; i < ENCODER_TOTAL_NUM; i++) {
        if (codes[i] != 0) {
            bitmap |= (1UL << i);
        }
    }
    return bitmap;
}

/** CAN 接入服务跨周期状态；由 S3CanRxTask 独占，避免分帧状态散落在任务栈。 */
struct SensorIngressRuntimeContext {
    bool initialized;
    TwaiCanDriver canDriver;
    S3ClockSync clockSync;
    uint32_t lastClockProbeMs;
    RemoteSensorData_t rxBuffer;
    EncoderHealthState encoderHealth[ENCODER_TOTAL_NUM];
    EncoderReassemblyState encoderState;
    ErrorDetailReassemblyState errorState;
    TactileReassemblyState tactileState;
    uint8_t tactileStamp[8];
    uint32_t tactileStampMs;
    TactileFullReassemblyState tactileFullState;
    RemoteTactileData_t latestTactileData;
    uint8_t pendingFullBytes[TACTILE_FULL_BYTES];
    bool pendingFullValid;
    uint8_t pendingFullSeq;
    uint32_t pendingFullTimestamp;
    uint32_t zeroToken;
    uint32_t zeroStartedMs;
    uint32_t lastCompleteErrorBatchTime;
    uint32_t lastCanDiagPrintMs;
    uint32_t encFrameCount;
    uint32_t encSnapshotCount;
    uint32_t encoderCrcErrorCount;
    uint32_t tactileFrameCount;
    uint32_t tactileSnapshotCount;
    uint32_t tactileCrcErrorCount;
    uint32_t otherFrameCount;
    uint32_t lastCanId;
    uint32_t lastTwaiHealthCheckMs;
    uint32_t lastRawFrameMs;
    uint32_t lastValidSnapshotMs;
    uint32_t faultSinceMs;
    uint32_t lastFaultReportMs;
    uint32_t previousBusErrors;
    uint32_t previousOverruns;
    uint32_t faultBusErrors;
    uint32_t faultOverruns;
    const char* lastRejectReason;
    uint8_t lastRejectMask;
    bool canFaultActive;
    uint32_t lastTwaiAttemptMs;
    bool twaiAttempted;
    uint32_t lastCanFrameRuleMs;       ///< COM-6002 最近上报时间。
    uint32_t lastEncoderRuleMs;        ///< COM-6003 最近上报时间。
    uint32_t lastTactileRuleMs;        ///< COM-6004 最近上报时间。
};

static SensorIngressRuntimeContext g_sensorIngressRuntime;

static void logCanReceiveFault(SensorIngressRuntimeContext& runtime,
                               const CanControllerStatus& status,
                               uint32_t fifo, uint32_t nowMs)
{
    const uint32_t snapshotAgeMs = nowMs - runtime.lastValidSnapshotMs;
    if (snapshotAgeMs < CAN_SNAPSHOT_TIMEOUT_MS) {
        if (runtime.canFaultActive) {
            FW_LOG_INFO_PRINTF("[P4 CAN RECOVERED] up=%lu outageMs=%lu id=0x%03lX\r\n",
                (unsigned long)nowMs,
                (unsigned long)(runtime.lastValidSnapshotMs - runtime.faultSinceMs),
                (unsigned long)runtime.lastCanId);
            runtime.canFaultActive = false;
        }
    } else {
        const bool starting = !runtime.canFaultActive;
        if (starting) {
            runtime.canFaultActive = true;
            runtime.faultSinceMs = runtime.lastValidSnapshotMs;
            runtime.faultBusErrors = runtime.previousBusErrors;
            runtime.faultOverruns = runtime.previousOverruns;
        }
        if (starting || nowMs - runtime.lastFaultReportMs >= CAN_FAULT_REPORT_MS) {
            runtime.lastFaultReportMs = nowMs;
            FW_LOG_WARN_PRINTF(
                "[P4 CAN FAULT] up=%lu rawAge=%lu snapAge=%lu id=0x%03lX state=%d rxQ=%lu fifo=%lu tec=%lu rec=%lu busErrDelta=%lu overrunDelta=%lu reject=%s mask=0x%02X\r\n",
                (unsigned long)nowMs, (unsigned long)(nowMs - runtime.lastRawFrameMs),
                (unsigned long)snapshotAgeMs, (unsigned long)runtime.lastCanId,
                status.valid ? (int)status.state : -1,
                (unsigned long)status.pendingRxCount, (unsigned long)fifo,
                (unsigned long)status.txErrorCounter, (unsigned long)status.rxErrorCounter,
                status.valid ? (unsigned long)(status.busErrorCount - runtime.faultBusErrors) : 0UL,
                status.valid ? (unsigned long)(status.rxOverrunCount - runtime.faultOverruns) : 0UL,
                runtime.lastRejectReason ? runtime.lastRejectReason : "none",
                (unsigned)runtime.lastRejectMask);
        }
    }
    // Keep the counters from before the stale interval, including its first errors.
    if (status.valid && snapshotAgeMs < 100) {
        runtime.previousBusErrors = status.busErrorCount;
        runtime.previousOverruns = status.rxOverrunCount;
    }
}

/** CAN 噪声可能连续产生坏帧；同类规则每秒最多记录一次，保留证据但避免事件风暴。 */
static void reportCommunicationRule(SystemRuntimeContext* sharedData,
                                    SafetyRuleId ruleId,
                                    uint32_t nowMs,
                                    uint32_t* lastReportMs,
                                    int32_t requestedValue,
                                    int32_t observedValue)
{
    if (!sharedData || !lastReportMs) return;
    if (*lastReportMs != 0 && (uint32_t)(nowMs - *lastReportMs) < 1000U) {
        return;
    }
    *lastReportMs = nowMs;
    p4::safety::reportSafetyRuleEvent(sharedData,
                                      ruleId,
                                      requestedValue,
                                      observedValue);
}

bool initS3CanRxService(SystemRuntimeContext* sharedData, uint32_t nowMs)
{
    if (!sharedData) {
        return false;
    }
    memset(&g_sensorIngressRuntime, 0, sizeof(g_sensorIngressRuntime));
    const bool canInitialized = g_sensorIngressRuntime.canDriver.begin();
    const SafetyRuleId canInitializationRule =
        p4::safety::communicationCanInitializationRule(canInitialized);
    if (canInitializationRule != SafetyRuleId::None) {
        FW_LOG_INFO_PRINTLN("[CAN] TWAI HAL initialization failed");
        p4::safety::reportSafetyRuleEvent(
            sharedData,
            canInitializationRule);
    }
    clearEncoderHealth(sharedData, g_sensorIngressRuntime.encoderHealth);
    resetEncoderReassembly(&g_sensorIngressRuntime.encoderState);
    resetErrorDetailReassembly(&g_sensorIngressRuntime.errorState);
    resetTactileReassembly(&g_sensorIngressRuntime.tactileState);
    resetTactileFullReassembly(&g_sensorIngressRuntime.tactileFullState);
    g_sensorIngressRuntime.lastCompleteErrorBatchTime = nowMs;
    g_sensorIngressRuntime.lastCanDiagPrintMs = nowMs;
    g_sensorIngressRuntime.lastRawFrameMs = nowMs;
    g_sensorIngressRuntime.lastValidSnapshotMs = nowMs;
    g_sensorIngressRuntime.initialized = true;
    return true;
}

bool stepS3CanRxService(SystemRuntimeContext* sharedData, uint32_t nowMs)
{
    if (!sharedData || !g_sensorIngressRuntime.initialized) {
        return false;
    }
    SensorIngressRuntimeContext& runtime = g_sensorIngressRuntime;
    auto& canDriver = runtime.canDriver;
    auto& rxBuffer = runtime.rxBuffer;
    auto& encoderHealth = runtime.encoderHealth;
    auto& encoderState = runtime.encoderState;
    auto& errorState = runtime.errorState;
    auto& tactileState = runtime.tactileState;
    auto& tactileFullState = runtime.tactileFullState;
    auto& latestTactileData = runtime.latestTactileData;
    auto& pendingFullBytes = runtime.pendingFullBytes;
    auto& pendingFullValid = runtime.pendingFullValid;
    auto& pendingFullSeq = runtime.pendingFullSeq;
    auto& pendingFullTimestamp = runtime.pendingFullTimestamp;
    auto& lastCompleteErrorBatchTime = runtime.lastCompleteErrorBatchTime;
    auto& lastCanDiagPrintMs = runtime.lastCanDiagPrintMs;
    auto& encFrameCount = runtime.encFrameCount;
    auto& encSnapshotCount = runtime.encSnapshotCount;
    auto& encoderCrcErrorCount = runtime.encoderCrcErrorCount;
    auto& tactileFrameCount = runtime.tactileFrameCount;
    auto& tactileSnapshotCount = runtime.tactileSnapshotCount;
    auto& tactileCrcErrorCount = runtime.tactileCrcErrorCount;
    auto& otherFrameCount = runtime.otherFrameCount;
    auto& lastCanId = runtime.lastCanId;
    auto& lastTwaiHealthCheckMs = runtime.lastTwaiHealthCheckMs;
    CanFrame rxMsg;

    const uint8_t kAllEncoderFramesMask = (uint8_t)((1U << CAN_ENC_FRAME_COUNT) - 1U);
    const uint8_t kAllErrorFramesMask = (uint8_t)((1U << CAN_ERROR_DETAIL_FRAME_COUNT) - 1U);
    const uint8_t kAllTactileFramesMask = (uint8_t)((1U << CAN_TAC_SUMMARY_FRAME_COUNT) - 1U);

    uint32_t requestedToken = 0;
    if (!runtime.zeroToken && sharedData->tactileZeroRequests.peek(&requestedToken)) {
        const CanFrame request{CAN_ID_TAC_ZERO_REQUEST, 4, {
            uint8_t(requestedToken >> 24), uint8_t(requestedToken >> 16),
            uint8_t(requestedToken >> 8), uint8_t(requestedToken)}};
        if (!canDriver.trySend(request)) {
            sharedData->tactileZeroRequests.receive(&requestedToken);
        } else {
            runtime.zeroToken = requestedToken;
            runtime.zeroStartedMs = nowMs;
        }
    }
    if (runtime.zeroToken && nowMs - runtime.zeroStartedMs >= kTactileZeroTimeoutMs) {
        sharedData->tactileZeroRequests.receive(&requestedToken);
        runtime.zeroToken = 0;
    }

    // 避免长时间掉线后复用上一批次甚至上一轮序号的触觉数据。
    if (pendingFullValid && nowMs - pendingFullTimestamp > CAN_TAC_FULL_REASSEMBLY_TIMEOUT_MS) {
        pendingFullValid = false;
    }
    if (latestTactileData.isValid &&
        nowMs - latestTactileData.timestamp > CAN_TAC_FULL_REASSEMBLY_TIMEOUT_MS) {
        latestTactileData.isValid = false;
    }

    // 只向最近有时间扩展的 S3 探测，避免旧固件或离线时占用 TX 队列。
    if (rxBuffer.isValid && rxBuffer.sampleTime.s3Us &&
        nowMs - rxBuffer.timestamp < S3ClockSync::maxAgeUs / 1000 &&
        (!runtime.lastClockProbeMs || nowMs - runtime.lastClockProbeMs >= S3ClockSync::probePeriodMs)) {
        runtime.lastClockProbeMs = nowMs;
        CanFrame probe{CAN_ID_CLOCK_REQUEST, 8, {}};
        runtime.clockSync.startProbe(probe.data, p4::platform::time::monotonicMicros());
        if (!canDriver.trySend(probe)) runtime.clockSync.sentUs = 0;
    }

        while (canDriver.tryReceive(&rxMsg)) {
            lastCanId = rxMsg.identifier;
            runtime.lastRawFrameMs = nowMs;

            if (rxMsg.identifier == CAN_ID_CLOCK_REPLY && rxMsg.dataLength == 8) {
                CanFrame update{CAN_ID_CLOCK_UPDATE, 8, {}};
                if (runtime.clockSync.receiveReply(rxMsg.data, p4::platform::time::monotonicMicros(),
                                                   update.data)) {
                    canDriver.trySend(update);
                }
            } else if (rxMsg.identifier >= CAN_ID_ENC_BASE && rxMsg.identifier <= CAN_ID_ENC_LAST) {
                encFrameCount++;
                if (!p4::safety::communicationLengthValid(
                        rxMsg.dataLength, 8)) {
                    runtime.lastRejectReason = "dlc";
                    runtime.lastRejectMask = encoderState.frameMask;
                    reportCommunicationRule(
                        sharedData,
                        SafetyRuleId::CommunicationCanFrameInvalid,
                        nowMs,
                        &runtime.lastCanFrameRuleMs,
                        8,
                        rxMsg.dataLength);
                    encoderCrcErrorCount++;
                    markEncoderSnapshotBad(sharedData, encoderHealth, nowMs);
                    continue;
                }

                const uint8_t frameIdx = (uint8_t)(rxMsg.identifier - CAN_ID_ENC_BASE);
                if (!encoderState.active) {
                    encoderState.active = 1;
                    encoderState.frameMask = 0;
                    encoderState.firstFrameTimeMs = nowMs;
                    memset(encoderState.bytes, 0, sizeof(encoderState.bytes));
                }

                memcpy(encoderState.bytes + 8 * frameIdx, rxMsg.data, 8);
                encoderState.frameMask |= (uint8_t)(1U << frameIdx);
            } else if (rxMsg.identifier == CAN_ID_ENC_CRC) {
                if (!p4::safety::communicationLengthValid(
                        rxMsg.dataLength, CAN_ENC_CRC_DLC)) {
                    runtime.lastRejectReason = "dlc";
                    runtime.lastRejectMask = encoderState.frameMask;
                    reportCommunicationRule(
                        sharedData,
                        SafetyRuleId::CommunicationCanFrameInvalid,
                        nowMs,
                        &runtime.lastCanFrameRuleMs,
                        CAN_ENC_CRC_DLC,
                        rxMsg.dataLength);
                    encoderCrcErrorCount++;
                    markEncoderSnapshotBad(sharedData, encoderHealth, nowMs);
                    resetEncoderReassembly(&encoderState);
                    continue;
                }
                if (!p4::safety::communicationReassemblyComplete(
                        encoderState.active != 0,
                        encoderState.frameMask,
                        kAllEncoderFramesMask)) {
                    runtime.lastRejectReason = "missing";
                    runtime.lastRejectMask = encoderState.frameMask;
                    reportCommunicationRule(
                        sharedData,
                        SafetyRuleId::CommunicationEncoderSnapshotInvalid,
                        nowMs,
                        &runtime.lastEncoderRuleMs,
                        kAllEncoderFramesMask,
                        encoderState.frameMask);
                    encoderCrcErrorCount++;
                    markEncoderSnapshotBad(sharedData, encoderHealth, nowMs);
                    resetEncoderReassembly(&encoderState);
                    continue;
                }

                const uint16_t expectedCrc =
                    ((uint16_t)rxMsg.data[1] << 8) | rxMsg.data[2];
                const uint16_t actualCrc =
                    p4::integrity::crc16CcittFalse(
                        encoderState.bytes,
                        CAN_ENC_PAYLOAD_BYTES);
                const bool metadataOk =
                    rxMsg.data[3] == CAN_ENC_FRAME_COUNT &&
                    rxMsg.data[4] == CAN_ENC_PAYLOAD_BYTES;
                if (p4::safety::communicationCrcValid(
                        metadataOk, actualCrc, expectedCrc)) {
                    uint32_t encoderValidMask = 0;
                    for (int i = 0; i < ENCODER_TOTAL_NUM; i++) {
                        const uint16_t rawValue =
                            ((uint16_t)encoderState.bytes[i * 2] << 8) |
                            encoderState.bytes[i * 2 + 1];
                        if (rawValue == 0x7FFEU || rawValue == 0x7FFDU) {
                            // S3 接线自检分类哨兵：保留原值，供上行转发。
                            rxBuffer.encoderValues[i] = rawValue;
                        } else if (rawValue != 0xFFFFU && rxBuffer.errorFlags[i] == 0) {
                            rxBuffer.encoderValues[i] = rawValue;
                            encoderValidMask |= (1UL << i);
                        } else {
                            rxBuffer.encoderValues[i] = 0xFFFFU;
                        }
                    }
                    rxBuffer.timestamp = nowMs;
                    const uint64_t sampleUs = S3ClockSync::sampleTime(encoderState.bytes, rxMsg.data);
                    rxBuffer.sampleTime = runtime.clockSync.align(sampleUs, p4::platform::time::monotonicMicros());
                    runtime.lastValidSnapshotMs = nowMs;
                    rxBuffer.isValid = true;
                    updateEncoderHealthFromSnapshot(sharedData,
                                                    encoderHealth,
                                                    encoderValidMask,
                                                    nowMs);
                    sharedData->canRxQueue.overwrite(rxBuffer);
                    encSnapshotCount++;
                } else {
                    runtime.lastRejectReason = metadataOk ? "crc" : "metadata";
                    runtime.lastRejectMask = encoderState.frameMask;
                    reportCommunicationRule(
                        sharedData,
                        SafetyRuleId::CommunicationEncoderSnapshotInvalid,
                        nowMs,
                        &runtime.lastEncoderRuleMs,
                        expectedCrc,
                        actualCrc);
                    encoderCrcErrorCount++;
                    markEncoderSnapshotBad(sharedData, encoderHealth, nowMs);
                }
                resetEncoderReassembly(&encoderState);
            } else if (rxMsg.identifier >= CAN_ID_ERROR_DETAIL_BASE &&
                       rxMsg.identifier <= CAN_ID_ERROR_DETAIL_LAST) {
                if (!p4::safety::communicationLengthValid(
                        rxMsg.dataLength, CAN_ERROR_DETAIL_DLC)) {
                    continue;
                }

                const uint8_t seq = rxMsg.data[0];
                const uint8_t frameIdx = (uint8_t)(rxMsg.identifier - CAN_ID_ERROR_DETAIL_BASE);

                if (errorState.active) {
                    const bool seqChanged = (seq != errorState.seq);
                    const bool timedOut =
                        p4::safety::communicationAssemblyExpired(
                            nowMs,
                            errorState.firstFrameTimeMs,
                            CAN_ERROR_REASSEMBLY_TIMEOUT_MS);
                    if (seqChanged || timedOut) {
                        resetErrorDetailReassembly(&errorState);
                    }
                }

                if (!errorState.active) {
                    errorState.active = 1;
                    errorState.seq = seq;
                    errorState.frameMask = 0;
                    errorState.firstFrameTimeMs = nowMs;
                    memset(errorState.codes, 0, sizeof(errorState.codes));
                }

                const int baseIdx = (int)frameIdx * CAN_ERROR_DETAIL_CODES_PER_FRAME;
                for (int i = 0; i < CAN_ERROR_DETAIL_CODES_PER_FRAME; i++) {
                    const int channelIdx = baseIdx + i;
                    if (channelIdx < ENCODER_TOTAL_NUM) {
                        errorState.codes[channelIdx] = rxMsg.data[1 + i];
                    }
                }

                errorState.frameMask |= (uint8_t)(1U << frameIdx);
                if (p4::safety::communicationReassemblyComplete(
                        errorState.active != 0,
                        errorState.frameMask,
                        kAllErrorFramesMask)) {
                    memcpy(rxBuffer.errorFlags, errorState.codes, sizeof(rxBuffer.errorFlags));
                    rxBuffer.errorBitmap = buildErrorBitmap(rxBuffer.errorFlags);
                    lastCompleteErrorBatchTime = nowMs;
                    resetErrorDetailReassembly(&errorState);
                }
            } else if (rxMsg.identifier == CAN_ID_TAC_TIME && rxMsg.dataLength == 8) {
                memcpy(runtime.tactileStamp, rxMsg.data, sizeof(runtime.tactileStamp));
                runtime.tactileStampMs = nowMs;
            } else if (rxMsg.identifier >= CAN_ID_TAC_SUMMARY_BASE &&
                       rxMsg.identifier <= CAN_ID_TAC_SUMMARY_LAST) {
                tactileFrameCount++;
                if (!p4::safety::communicationLengthValid(
                        rxMsg.dataLength, CAN_TAC_SUMMARY_DLC)) {
                    reportCommunicationRule(
                        sharedData,
                        SafetyRuleId::CommunicationCanFrameInvalid,
                        nowMs,
                        &runtime.lastCanFrameRuleMs,
                        CAN_TAC_SUMMARY_DLC,
                        rxMsg.dataLength);
                    continue;
                }

                const uint8_t seq = rxMsg.data[0];
                const uint8_t frameIdx = (uint8_t)(rxMsg.identifier - CAN_ID_TAC_SUMMARY_BASE);

                if (tactileState.active) {
                    const bool seqChanged = (seq != tactileState.seq);
                    const bool timedOut =
                        p4::safety::communicationAssemblyExpired(
                            nowMs,
                            tactileState.firstFrameTimeMs,
                            CAN_TAC_REASSEMBLY_TIMEOUT_MS);
                    if (seqChanged || timedOut) {
                        resetTactileReassembly(&tactileState);
                    }
                }

                if (!tactileState.active) {
                    tactileState.active = 1;
                    tactileState.seq = seq;
                    tactileState.frameMask = 0;
                    tactileState.firstFrameTimeMs = nowMs;
                    memset(tactileState.packet, 0, sizeof(tactileState.packet));
                }

                const int baseIdx = (int)frameIdx * CAN_TAC_SUMMARY_PAYLOAD_PER_FRAME;
                for (int i = 0; i < CAN_TAC_SUMMARY_PAYLOAD_PER_FRAME; i++) {
                    const int tactileIdx = baseIdx + i;
                    if (tactileIdx < CAN_TAC_SUMMARY_PACKET_BYTES) {
                        tactileState.packet[tactileIdx] = rxMsg.data[1 + i];
                    }
                }

                tactileState.frameMask |= (uint8_t)(1U << frameIdx);
                if (p4::safety::communicationReassemblyComplete(
                        tactileState.active != 0,
                        tactileState.frameMask,
                        kAllTactileFramesMask)) {
                    const uint16_t expectedCrc =
                        ((uint16_t)tactileState.packet[CAN_TAC_SUMMARY_CRC_INPUT_BYTES] << 8) |
                        tactileState.packet[CAN_TAC_SUMMARY_CRC_INPUT_BYTES + 1];
                    const uint16_t actualCrc =
                        p4::integrity::crc16CcittFalse(
                            tactileState.packet,
                            CAN_TAC_SUMMARY_CRC_INPUT_BYTES);
                    if (!p4::safety::communicationCrcValid(
                            true, actualCrc, expectedCrc)) {
                        reportCommunicationRule(
                            sharedData,
                            SafetyRuleId::CommunicationTactileSnapshotInvalid,
                            nowMs,
                            &runtime.lastTactileRuleMs,
                            expectedCrc,
                            actualCrc);
                        tactileCrcErrorCount++;
                        resetTactileReassembly(&tactileState);
                        continue;
                    }

                    static RemoteTactileData_t tactileData;
                    memcpy(latestTactileData.values, tactileState.packet, sizeof(latestTactileData.values));
                    // 摘要值为零不能代表模块掉线，在线判断只使用S3 SPI读取有效位图。
                    latestTactileData.moduleValidMask =
                        ((uint16_t)tactileState.packet[TACTILE_SUMMARY_BYTES] << 8) |
                        tactileState.packet[TACTILE_SUMMARY_BYTES + 1];
                    latestTactileData.seq = tactileState.seq;
                    latestTactileData.timestamp = nowMs;
                    // 扩展帧可缺失。序号、时限或校验不匹配时只清时间，不改变原摘要有效性。
                    const uint64_t sampleUs = nowMs - runtime.tactileStampMs <= CAN_TAC_REASSEMBLY_TIMEOUT_MS
                        ? S3ClockSync::tactileTime(tactileState.packet, tactileState.seq, runtime.tactileStamp)
                        : 0;
                    memset(runtime.tactileStamp, 0, sizeof(runtime.tactileStamp));
                    latestTactileData.sampleTime = runtime.clockSync.convert(
                        sampleUs, p4::platform::time::monotonicMicros());
                    latestTactileData.isValid = true;
                    latestTactileData.fullValid = false;

                    tactileData = latestTactileData;
                    tactileData.fullValid = false;
                    queueLatestTactile(sharedData->tactileQueue, &tactileData);
                    tactileSnapshotCount++;

                    if (pendingFullValid && pendingFullSeq == latestTactileData.seq) {
                        memcpy(latestTactileData.fullValues,
                               pendingFullBytes,
                               sizeof(latestTactileData.fullValues));
                        latestTactileData.fullSeq = pendingFullSeq;
                        latestTactileData.fullTimestamp = pendingFullTimestamp;
                        latestTactileData.fullValid = true;
                        // 全量帧作为独立事件入队；isValid=false 明确禁止上行层
                        // 再次发送同一 seq 的摘要。
                        tactileData = latestTactileData;
                        tactileData.isValid = false;
                        queueLatestTactile(sharedData->tactileQueue, &tactileData);
                        pendingFullValid = false;
                    }
                    resetTactileReassembly(&tactileState);
                }
            } else if (rxMsg.identifier == CAN_ID_TAC_ZERO_RESULT && rxMsg.dataLength == 8) {
                const uint32_t token = (uint32_t(rxMsg.data[0]) << 24) |
                    (uint32_t(rxMsg.data[1]) << 16) | (uint32_t(rxMsg.data[2]) << 8) | rxMsg.data[3];
                const uint16_t attempted = (uint16_t(rxMsg.data[4]) << 8) | rxMsg.data[5];
                const uint16_t verified = (uint16_t(rxMsg.data[6]) << 8) | rxMsg.data[7];
                if (runtime.zeroToken != 0 && token == runtime.zeroToken &&
                    !(attempted & 0x8000U) && !(verified & ~attempted)) {
                    sharedData->tactileZeroResults.overwrite(TactileZeroResult{token, attempted, verified});
                    sharedData->tactileZeroRequests.receive(&requestedToken);
                    runtime.zeroToken = 0;
                }
            } else if (rxMsg.identifier == CAN_ID_TAC_RAW_DIAG) {
                if (!p4::safety::communicationLengthValid(
                        rxMsg.dataLength, 8)) {
                    continue;
                }
                const uint8_t seq = rxMsg.data[0];
                const uint8_t group = rxMsg.data[1];
                const uint8_t sensor = rxMsg.data[2];
                const int8_t minZ = (int8_t)rxMsg.data[3];
                const int8_t maxZ = (int8_t)rxMsg.data[4];
                const uint16_t absSum = (uint16_t)rxMsg.data[5] |
                                        ((uint16_t)rxMsg.data[6] << 8);
                const uint8_t nonZero = rxMsg.data[7];
                FW_LOG_TRACE_PRINTF("[S3TactileRawZ] seq=%u G%uS%u min=%d max=%d sum=%u nz=%u\r\n",
                                    seq,
                                    group,
                                    sensor,
                                    minZ,
                                    maxZ,
                                    absSum,
                                    nonZero);
            } else if (rxMsg.identifier >= CAN_ID_TAC_FULL_DUMP_BASE &&
                       rxMsg.identifier <= CAN_ID_TAC_FULL_DUMP_LAST) {
                if (!p4::safety::communicationLengthValid(
                        rxMsg.dataLength, CAN_TAC_FULL_DLC)) {
                    continue;
                }

                const uint8_t seq = rxMsg.data[0];
                const uint16_t frameIdx = (uint16_t)(rxMsg.identifier - CAN_ID_TAC_FULL_DUMP_BASE);
                if (!p4::safety::communicationIndexValid(
                        frameIdx, CAN_TAC_FULL_FRAME_COUNT)) {
                    continue;
                }

                if (tactileFullState.active) {
                    const bool seqChanged = (seq != tactileFullState.seq);
                    const bool timedOut =
                        p4::safety::communicationAssemblyExpired(
                            nowMs,
                            tactileFullState.firstFrameTimeMs,
                            CAN_TAC_FULL_REASSEMBLY_TIMEOUT_MS);
                    if (seqChanged || timedOut) {
                        resetTactileFullReassembly(&tactileFullState);
                    }
                }

                if (!tactileFullState.active) {
                    tactileFullState.active = 1;
                    tactileFullState.seq = seq;
                    tactileFullState.receivedFrames = 0;
                    tactileFullState.firstFrameTimeMs = nowMs;
                    memset(tactileFullState.frameMask, 0, sizeof(tactileFullState.frameMask));
                    memset(tactileFullState.bytes, 0, sizeof(tactileFullState.bytes));
                }

                const int baseIdx = (int)frameIdx * CAN_TAC_FULL_PAYLOAD_PER_FRAME;
                for (int i = 0; i < CAN_TAC_FULL_PAYLOAD_PER_FRAME; i++) {
                    const int tactileIdx = baseIdx + i;
                    if (tactileIdx < TACTILE_FULL_BYTES) {
                        tactileFullState.bytes[tactileIdx] = rxMsg.data[1 + i];
                    }
                }

                if (!tactileFullFrameSeen(&tactileFullState, frameIdx)) {
                    markTactileFullFrameSeen(&tactileFullState, frameIdx);
                    tactileFullState.receivedFrames++;
                }

                if (p4::safety::communicationFrameCountComplete(
                        tactileFullState.receivedFrames,
                        CAN_TAC_FULL_FRAME_COUNT)) {
                    if (latestTactileData.isValid &&
                        latestTactileData.seq == tactileFullState.seq) {
                        static RemoteTactileData_t fullEvent;
                        memcpy(latestTactileData.fullValues,
                               tactileFullState.bytes,
                               sizeof(latestTactileData.fullValues));
                        latestTactileData.fullSeq = tactileFullState.seq;
                        latestTactileData.fullTimestamp = nowMs;
                        latestTactileData.fullValid = true;
                        fullEvent = latestTactileData;
                        fullEvent.isValid = false;
                        queueLatestTactile(sharedData->tactileQueue, &fullEvent);
                    } else {
                        memcpy(pendingFullBytes,
                               tactileFullState.bytes,
                               sizeof(pendingFullBytes));
                        pendingFullSeq = tactileFullState.seq;
                        pendingFullTimestamp = nowMs;
                        pendingFullValid = true;
                    }
                    resetTactileFullReassembly(&tactileFullState);
                }
            } else {
                otherFrameCount++;
            }
        }

        if ((uint32_t)(nowMs - lastCanDiagPrintMs) >= 10000) {
            const CanControllerStatus statusInfo = canDriver.status();
            const bool hasStatus = statusInfo.valid != 0;
            const TaskCpuScan scan = taskRuntimeLastCpuScan();
            FW_LOG_INFO_PRINTF("[CAN RX] encFrames=%lu encSnap=%lu encCrcErr=%lu tacFrames=%lu tacSnap=%lu tacCrcErr=%lu other=%lu lastId=0x%03lX valid=%u tsAge=%lu firstRaw=%u err0=%u\r\n",
                                (unsigned long)encFrameCount,
                                (unsigned long)encSnapshotCount,
                                (unsigned long)encoderCrcErrorCount,
                                (unsigned long)tactileFrameCount,
                                (unsigned long)tactileSnapshotCount,
                                (unsigned long)tactileCrcErrorCount,
                                (unsigned long)otherFrameCount,
                                (unsigned long)lastCanId,
                                rxBuffer.isValid ? 1U : 0U,
                                rxBuffer.isValid ? (unsigned long)(nowMs - rxBuffer.timestamp) : 0UL,
                                (unsigned)rxBuffer.encoderValues[0],
                                (unsigned)rxBuffer.errorFlags[0]);
            FW_LOG_INFO_PRINTF("[CAN STATUS] state=%d rxQ=%lu rxMiss=%lu rxOverrun=%lu busErr=%lu rxErr=%lu txErr=%lu up=%lu scanStartUs32=%lu scanUs=%lu scanCore=%d\r\n",
                                hasStatus ? (int)statusInfo.state : -1,
                                hasStatus ? (unsigned long)statusInfo.pendingRxCount : 0UL,
                                hasStatus ? (unsigned long)statusInfo.rxMissedCount : 0UL,
                                hasStatus ? (unsigned long)statusInfo.rxOverrunCount : 0UL,
                                hasStatus ? (unsigned long)statusInfo.busErrorCount : 0UL,
                                hasStatus ? (unsigned long)statusInfo.rxErrorCounter : 0UL,
                                hasStatus ? (unsigned long)statusInfo.txErrorCounter : 0UL,
                                (unsigned long)nowMs, (unsigned long)scan.startedUs,
                                (unsigned long)scan.elapsedUs, (int)scan.core);
            encFrameCount = 0;
            encSnapshotCount = 0;
            tactileFrameCount = 0;
            tactileSnapshotCount = 0;
            otherFrameCount = 0;
            lastCanDiagPrintMs = nowMs;
        }

        if (errorState.active &&
            p4::safety::communicationAssemblyExpired(
                nowMs, errorState.firstFrameTimeMs,
                CAN_ERROR_REASSEMBLY_TIMEOUT_MS)) {
            resetErrorDetailReassembly(&errorState);
        }

        if (encoderState.active &&
            p4::safety::communicationAssemblyExpired(
                nowMs, encoderState.firstFrameTimeMs,
                CAN_ENC_REASSEMBLY_TIMEOUT_MS)) {
            runtime.lastRejectReason = "timeout";
            runtime.lastRejectMask = encoderState.frameMask;
            reportCommunicationRule(
                sharedData,
                SafetyRuleId::CommunicationEncoderSnapshotInvalid,
                nowMs,
                &runtime.lastEncoderRuleMs,
                kAllEncoderFramesMask,
                encoderState.frameMask);
            resetEncoderReassembly(&encoderState);
        }

        if (tactileState.active &&
            p4::safety::communicationAssemblyExpired(
                nowMs, tactileState.firstFrameTimeMs,
                CAN_TAC_REASSEMBLY_TIMEOUT_MS)) {
            reportCommunicationRule(
                sharedData,
                SafetyRuleId::CommunicationTactileSnapshotInvalid,
                nowMs,
                &runtime.lastTactileRuleMs,
                kAllTactileFramesMask,
                tactileState.frameMask);
            resetTactileReassembly(&tactileState);
        }

        if (tactileFullState.active &&
            p4::safety::communicationAssemblyExpired(
                nowMs, tactileFullState.firstFrameTimeMs,
                CAN_TAC_FULL_REASSEMBLY_TIMEOUT_MS)) {
            resetTactileFullReassembly(&tactileFullState);
        }

        if (p4::safety::communicationAssemblyExpired(
                nowMs, lastCompleteErrorBatchTime,
                CAN_ERROR_TABLE_CLEAR_TIMEOUT_MS) &&
            rxBuffer.errorBitmap != 0) {
            memset(rxBuffer.errorFlags, 0, sizeof(rxBuffer.errorFlags));
            rxBuffer.errorBitmap = 0;
        }

        applyEncoderHealthTimeout(sharedData, encoderHealth, nowMs);

        if (p4::safety::communicationStreamStale(
                rxBuffer.isValid, nowMs, rxBuffer.timestamp, CAN_SNAPSHOT_TIMEOUT_MS)) {
            rxBuffer.isValid = false;
            rxBuffer.sampleTime = {};
            runtime.clockSync.reset();
            clearEncoderHealth(sharedData, encoderHealth);
            sharedData->canRxQueue.overwrite(rxBuffer);
            resetEncoderReassembly(&encoderState);
            FW_LOG_INFO_PRINTLN("[CAN HOTPLUG] encoder stream offline");
        }

        if ((uint32_t)(nowMs - lastTwaiHealthCheckMs) >= 100) {
            lastTwaiHealthCheckMs = nowMs;
            const CanControllerStatus statusInfo = canDriver.status();
            const uint32_t fifo = statusInfo.valid ? canDriver.rxFifoCount() : 0;
            logCanReceiveFault(runtime, statusInfo, fifo, nowMs);
            const uint32_t rawAge = nowMs - runtime.lastRawFrameMs;
            const bool shouldStop = statusInfo.running && rawAge >= CAN_RAW_TIMEOUT_MS;
            const bool retryDue = !runtime.twaiAttempted ||
                nowMs - runtime.lastTwaiAttemptMs >= CAN_RESTART_INTERVAL_MS;
            if (!retryDue || !(shouldStop || statusInfo.stopped || statusInfo.busOff)) {
                return true;
            }
            runtime.twaiAttempted = true;
            runtime.lastTwaiAttemptMs = nowMs;
            FW_LOG_WARN_PRINTF(
                "[CAN HOTPLUG] up=%lu state=%u rawAge=%lu id=0x%03lX fifo=%lu rxOverrun=%lu\r\n",
                (unsigned long)nowMs, (unsigned)statusInfo.state, (unsigned long)rawAge,
                (unsigned long)runtime.lastCanId, (unsigned long)fifo,
                (unsigned long)statusInfo.rxOverrunCount);

            rxBuffer.isValid = false;
            rxBuffer.sampleTime = {};
            runtime.clockSync.reset();
            memset(runtime.tactileStamp, 0, sizeof(runtime.tactileStamp));
            pendingFullValid = false;
            latestTactileData.isValid = false;
            clearEncoderHealth(sharedData, encoderHealth);
            sharedData->canRxQueue.overwrite(rxBuffer);
            if (statusInfo.busOff) {
                const int32_t result = canDriver.requestRecovery();
                FW_LOG_WARN_PRINTF("[CAN HOTPLUG] busOffRecovery=%ld\r\n", (long)result);
                return true;
            }
            const int32_t stopResult = shouldStop ? canDriver.stop() : 0;
            if (stopResult != 0) {
                FW_LOG_WARN_PRINTF("[CAN HOTPLUG] stop=%ld\r\n", (long)stopResult);
                return true;
            }
            const int32_t result = canDriver.restart();
            FW_LOG_WARN_PRINTF(shouldStop ? "[CAN HOTPLUG] stop=0 start=%ld\r\n"
                                          : "[CAN HOTPLUG] start=%ld\r\n", (long)result);
            if (result == 0) {
                resetEncoderReassembly(&encoderState);
                resetErrorDetailReassembly(&errorState);
                resetTactileReassembly(&tactileState);
                resetTactileFullReassembly(&tactileFullState);
            }
        }

    return true;
}
