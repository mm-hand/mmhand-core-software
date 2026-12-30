/**
 * @file HostCommService.cpp
 * @brief 实现上位机串口收包、命令分发和状态遥测发包服务。
 */
#include "HostCommService.h"
#include "HostProtocolCodec.h"
#include "HostCommandDispatcher.h"
#include "HostTelemetryPublisher.h"
#include "HostMultiTurnPublisher.h"
#include "HostAckPublisher.h"
#include "HostCalibrationCommandHandler.h"
#include "../../data/SafetyTypes.h"
#include "../../system/SystemRuntimeContext.h"
#include "../../system/rtos/SharedSafetyState.h"
#include "../../system/calibration/CalibrationMath.h"
#include "../../system/calibration/CalibrationRuntimeStore.h"
#include "../../system/calibration/ManualEncoderReferenceStore.h"
#include "../../config/protocol/HostProtocol.h"
#include "../../generated/UrdfJointLimits.generated.h"
#include "../../generated/ProductFingerprint.generated.h"
#include "../../hal/serial/HostSerialPort.h"
#include "../../config/DiagnosticsConfig.h"
#include "../../config/TaskConfig.h"
#include "../../config/topology/HardwareMap.h"
#include "../../system/rtos/AtomicValue.h"
#include "../../system/rtos/TaskSignal.h"
#include "../../system/log/FirmwareLog.h"
#include "../../system/ports/SystemEventPort.h"
#include "../../system/AppBootstrap.h"
#include "../../system/identity/DeviceIdentity.h"
#include "../../system/time/Clock.h"
#include "../../safety/policies/ProtocolContractPolicy.h"
#include "../../safety/policies/HandRestartPolicy.h"
#include "../../system/TaskRuntimeMetrics.h"
#include "../../config/RuntimeMonitorConfig.h"
#include "HostCommandRouter.h"
#include "HostFrameReader.h"
#include "../servo_bus/ServoMaintenance.h"
#include "../../safety/SafetyEventReporter.h"
#include "../../safety/policies/CommunicationSafetyPolicy.h"
#include "../../safety/SafetyEventStore.h"
#include <math.h>
#include <string.h>
using namespace p4::host;
/** 上位机通信跨周期状态；仅由 HostCommTask 单线程访问。 */
struct HostCommRuntimeContext {
    SystemRuntimeContext* sharedData;
    bool initialized;
    uint32_t lastTelemetryDispatchMs;
    bool telemetrySentInitialized;
    RemoteSensorData_t sensorRawData;
    MappedAngleData_t mappedAngleData;
    ControlTraceData_t controlTraceData;
    p4::host::HostFrameReader frameReader;
    uint8_t decodedFrame[kSerialRxBufferSize];
    uint32_t lastSensorTimestampSent;
    uint32_t lastControlTraceSequenceSent;
    uint32_t lastControlTraceTimestampSent;
    bool controlTraceSentInitialized;
    uint32_t lastEncoderRawTimestampSent;
    uint32_t lastServoPositionTimestampSent;
    uint32_t lastServoTelemetryTimestampSent;
    uint32_t lastOnlineCheckHash, lastOnlineCheckMs;
    bool onlineCheckSent;
    uint32_t lastFaultStatusSent;
    uint32_t lastFaultStatusSentMs;
    bool faultStatusSentInitialized;
    uint32_t lastSystemStatusTransitionSent;
    uint32_t lastFeedbackCollisionTransitionSent;
    uint32_t lastSystemStatusSentMs;
    bool systemStatusSentInitialized;
    uint32_t lastAdaptiveKpSentMs;
    bool adaptiveKpSentInitialized;
    uint32_t lastServoRouteGenerationSent;
    uint32_t lastManualReferenceSequenceSent;
    uint32_t lastManualReferenceValidMaskSent;
    uint8_t lastManualReferenceCommittedSent;
    uint32_t lastMotorAbsLimitHashSent;
    bool motorAbsLimitSentInitialized;
    uint32_t lastServoLogicalRangeHashSent;
    bool servoLogicalRangeSentInitialized;
    uint32_t lastTaskDiagWindowSequence;
    uint32_t sendingTaskDiagWindowSequence;
    uint8_t nextTaskDiagId;
    bool taskDiagSubscribed;
    bool controlTraceSubscribed;
    uint32_t lastTaskDiagRenewMs; ///< 最近一次独立诊断订阅/续订时间，不参与运动控制租约。
    uint32_t pendingStateSyncMask;
    uint32_t lastSafetyEventSequenceSent;
    uint32_t lastUpperFrameRejectEventMs; ///< COM-6005 限频时间戳。
    uint32_t pendingUartRxErrorFlags; ///< 尚未成功上报的 UART overflow/frame/parity 错误位。
};
static HostCommRuntimeContext g_hostCommRuntime;

// 只有 HostCommTask 能启动或结束事务；状态机和总线各提交一次带代次的确认。
static struct {
    uint32_t route, stop, servoStop, shortWrites, resets, drainedMs;
    bool okAttempted, drained;
} restart;

void beginHandRestart(SystemRuntimeContext* data, const uint8_t* frame, size_t length)
{
    if (length != 1 + generatedCommandPayloadLength(CMD_HAND_RESTART) ||
        !p4::system::handRestartMatches(p4::platform::deviceIdentity(),
            sharedAtomicLoad(&data->hardware_map_crc), p4::platform::bootIdentity(),
            (uint64_t(readU32BigEndian(frame + 1)) << 32) | readU32BigEndian(frame + 5),
            readU32BigEndian(frame + 9), readU32BigEndian(frame + 13), readU32BigEndian(frame + 17))) {
        sendProtoAckPacket(CMD_HAND_RESTART, data->system_state, PROTO_ACK_STATUS_INVALID_DATA);
        return;
    }
    if (servoMaintenanceBlocksCommands() || !p4::safety::handRestartSafe(data) ||
        !HostSerialPort::connected()) {
        sendProtoAckPacket(CMD_HAND_RESTART, data->system_state, PROTO_ACK_STATUS_UNSUPPORTED_MODE);
        return;
    }
    const auto usb = HostSerialPort::statistics();
    SharedSafetyGuard guard;
    restart = {data->servo_route_generation, data->emergency_stop_request_token,
               data->servo_emergency_stop_token, usb.shortWrites, usb.busResets, 0, false, false};
    sharedAtomicAddFetch(&data->handRestartToken, uint32_t{1});
    sharedAtomicStore(&data->handRestart, HandRestart::Requested);
}

static void stepHandRestart(SystemRuntimeContext* data, bool rxError)
{
    const auto phase = sharedAtomicLoad(&data->handRestart);
    const auto usb = HostSerialPort::statistics();
    const bool safe = !rxError && phase != HandRestart::Failed && HostSerialPort::connected() &&
        usb.shortWrites == restart.shortWrites && usb.busResets == restart.resets &&
        sharedAtomicLoad(&data->servo_route_generation) == restart.route &&
        sharedAtomicLoad(&data->emergency_stop_request_token) == restart.stop &&
        sharedAtomicLoad(&data->servo_emergency_stop_token) == restart.servoStop &&
        !servoMaintenanceBlocksCommands() && p4::safety::handRestartSafe(data);
    if (safe) {
        if (phase != HandRestart::Verified || hasPendingProtoAck() || !HostSerialPort::drained()) return;
        if (!restart.okAttempted) {
            restart.okAttempted = true;
            if (writeHandRestartOk(data->system_state)) return;
        } else {
            const uint32_t now = p4::platform::time::monotonicMillis();
            if (!restart.drained) {
                restart.drained = true;
                restart.drainedMs = now;
            }
            if (now - restart.drainedMs >= 200 && !sharedAtomicLoad(&data->emergency_stop_latched) &&
                !HostSerialPort::available()) restartPlatform();
            return;
        }
    }
    if (!restart.okAttempted)
        sendProtoAckPacket(CMD_HAND_RESTART, data->system_state, PROTO_ACK_STATUS_UNSUPPORTED_MODE);
    SharedSafetyGuard guard;
    sharedAtomicStore(&data->handRestart, HandRestart::Idle);
}

/** 计算静态 int32 数组的轻量摘要，用于发现“有效位不变但边界值改变”。 */
static uint32_t appendFnv1a(uint32_t hash, const void* data, size_t size)
{
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= 16777619UL;
    }
    return hash;
}
/** 根据已完成一致性拷贝的 ABS 限位快照计算摘要；本函数不得直接读取共享上下文。 */
static uint32_t motorAbsLimitStateHash(const int32_t* mins,
                                       const int32_t* maxs,
                                       uint32_t validMask)
{
    uint32_t hash = 2166136261UL;
    hash = appendFnv1a(hash, &validMask, sizeof(validMask));
    hash = appendFnv1a(hash, mins, sizeof(int32_t) * SERVO_TOTAL_NUM);
    return appendFnv1a(hash, maxs, sizeof(int32_t) * SERVO_TOTAL_NUM);
}
/** 根据已完成一致性拷贝的 logical range 快照计算摘要；用于变化触发上报。 */
static uint32_t servoLogicalRangeStateHash(const int32_t* mins,
                                           const int32_t* maxs,
                                           uint32_t validMask)
{
    uint32_t hash = 2166136261UL;
    hash = appendFnv1a(hash, &validMask, sizeof(validMask));
    hash = appendFnv1a(hash, mins, sizeof(int32_t) * SERVO_TOTAL_NUM);
    return appendFnv1a(hash, maxs, sizeof(int32_t) * SERVO_TOTAL_NUM);
}
void requestHostStateSync(uint32_t syncMask)
{
    if (syncMask == STATE_SYNC_ALL) {
        g_hostCommRuntime.systemStatusSentInitialized = false;
        g_hostCommRuntime.lastServoPositionTimestampSent = UINT32_MAX;
    }
    g_hostCommRuntime.pendingStateSyncMask |=
        syncMask & (uint32_t)STATE_SYNC_ALL;
}
void setHostTaskDiagSubscribed(bool subscribed, uint32_t nowMs)
{
    if (subscribed) {
        g_hostCommRuntime.lastTaskDiagRenewMs = nowMs;
        if (g_hostCommRuntime.taskDiagSubscribed) {
            // 周期续订不得清空发送进度，否则可能永远收不齐同一秒的七个任务包。
            return;
        }
        g_hostCommRuntime.taskDiagSubscribed = true;
    } else {
        g_hostCommRuntime.taskDiagSubscribed = false;
        g_hostCommRuntime.lastTaskDiagRenewMs = 0;
    }
    g_hostCommRuntime.lastTaskDiagWindowSequence = 0;
    g_hostCommRuntime.sendingTaskDiagWindowSequence = 0;
    g_hostCommRuntime.nextTaskDiagId = 0;
}

void setHostControlTraceSubscribed(bool subscribed, uint8_t divisor)
{
    auto* sharedData = g_hostCommRuntime.sharedData;
    if (sharedData) {
        sharedAtomicStore(&sharedData->controlTraceRecordingEnabled, (uint8_t)0);
        sharedData->controlTraceQueue.reset();
        sharedAtomicStore(&sharedData->controlTraceDivisor, divisor);
        sharedAtomicStore(&sharedData->controlTraceRecordingEnabled, (uint8_t)subscribed);
    }
    g_hostCommRuntime.controlTraceSubscribed = subscribed;
    if (subscribed) {
        // 强制发送订阅后的第一份最新快照。
        g_hostCommRuntime.lastControlTraceSequenceSent = 0;
        g_hostCommRuntime.lastControlTraceTimestampSent = 0;
        g_hostCommRuntime.controlTraceSentInitialized = false;
    }
}
bool initHostCommService(SystemRuntimeContext* sharedData)
{
    if (!sharedData) {
        return false;
    }
    memset(&g_hostCommRuntime, 0, sizeof(g_hostCommRuntime));
    g_hostCommRuntime.sharedData = sharedData;
    g_hostCommRuntime.lastServoRouteGenerationSent = 0xFFFFFFFFUL;
    g_hostCommRuntime.lastManualReferenceSequenceSent = 0xFFFFFFFFUL;
    g_hostCommRuntime.lastManualReferenceValidMaskSent = 0xFFFFFFFFUL;
    g_hostCommRuntime.lastManualReferenceCommittedSent = 0xFF;
    initHostMultiTurnPublisher();
    FW_LOG_INFO_PRINTLN("<<<SYS_READY>>>");
    g_hostCommRuntime.initialized = true;
    return true;
}
bool stepHostCommService(SystemRuntimeContext* sharedData,
                         uint32_t nowMs,
                         const HostCommStepRequest& request)
{
    if (!sharedData || !g_hostCommRuntime.initialized) {
        return false;
    }
    HostCommRuntimeContext& runtime = g_hostCommRuntime;
    auto& sensorRawData = runtime.sensorRawData;
    auto& mappedAngleData = runtime.mappedAngleData;
    auto& controlTraceData = runtime.controlTraceData;
    auto& frameReader = runtime.frameReader;
    auto& decodedFrame = runtime.decodedFrame;
    auto& lastSensorTimestampSent = runtime.lastSensorTimestampSent;
    auto& lastControlTraceSequenceSent = runtime.lastControlTraceSequenceSent;
    auto& lastEncoderRawTimestampSent = runtime.lastEncoderRawTimestampSent;
    auto& lastServoPositionTimestampSent = runtime.lastServoPositionTimestampSent;
    auto& lastServoTelemetryTimestampSent = runtime.lastServoTelemetryTimestampSent;
    auto& lastFaultStatusSent = runtime.lastFaultStatusSent;
    auto& lastFaultStatusSentMs = runtime.lastFaultStatusSentMs;
    auto& faultStatusSentInitialized = runtime.faultStatusSentInitialized;
    auto& lastSystemStatusTransitionSent = runtime.lastSystemStatusTransitionSent;
    auto& lastFeedbackCollisionTransitionSent = runtime.lastFeedbackCollisionTransitionSent;
    auto& lastSystemStatusSentMs = runtime.lastSystemStatusSentMs;
    auto& systemStatusSentInitialized = runtime.systemStatusSentInitialized;
    auto& lastServoRouteGenerationSent = runtime.lastServoRouteGenerationSent;
    auto& lastManualReferenceSequenceSent = runtime.lastManualReferenceSequenceSent;
    auto& lastManualReferenceValidMaskSent = runtime.lastManualReferenceValidMaskSent;
    auto& lastManualReferenceCommittedSent = runtime.lastManualReferenceCommittedSent;
    auto& lastMotorAbsLimitHashSent = runtime.lastMotorAbsLimitHashSent;
    auto& motorAbsLimitSentInitialized = runtime.motorAbsLimitSentInitialized;
    auto& lastServoLogicalRangeHashSent = runtime.lastServoLogicalRangeHashSent;
    auto& servoLogicalRangeSentInitialized = runtime.servoLogicalRangeSentInitialized;
    auto& lastTaskDiagWindowSequence = runtime.lastTaskDiagWindowSequence;
    auto& sendingTaskDiagWindowSequence = runtime.sendingTaskDiagWindowSequence;
    auto& nextTaskDiagId = runtime.nextTaskDiagId;
    auto& taskDiagSubscribed = runtime.taskDiagSubscribed;
    auto& pendingStateSyncMask = runtime.pendingStateSyncMask;
    auto& lastSafetyEventSequenceSent = runtime.lastSafetyEventSequenceSent;
    const bool processRx = request.periodicDue ||
        (request.wakeReasons & p4::runtime::wake::kHostRx) != 0U;
    if (processRx || sharedAtomicLoad(&sharedData->handRestart) != HandRestart::Idle) {
        runtime.pendingUartRxErrorFlags |= HostSerialPort::takeRxErrorFlags();
        bool rxError = runtime.pendingUartRxErrorFlags != 0;
        if (runtime.pendingUartRxErrorFlags != 0U &&
            p4::safety::communicationEventMayReport(
                nowMs,
                runtime.lastUpperFrameRejectEventMs,
                1000U)) {
            runtime.lastUpperFrameRejectEventMs = nowMs;
            p4::safety::reportSafetyRuleEvent(
                sharedData,
                SafetyRuleId::CommunicationUpperFrameRejected,
                0,
                (int32_t)(0x10000UL | runtime.pendingUartRxErrorFlags));
            runtime.pendingUartRxErrorFlags = 0U;
        }
        // 换手期间即使 TX 受阻也必须消费 STOP；逐帧解码，避免整批 RX 覆盖早到的 STOP。
        if (!retryPendingProtoAckPacket() && sharedData->handRestart == HandRestart::Idle) return true;
        size_t decodedLength = 0;
        while (HostSerialPort::available()) {
            const int value = HostSerialPort::readByte();
            if (value < 0) { rxError = true; break; }
            frameReader.push(static_cast<uint8_t>(value));
            while (frameReader.pop(decodedFrame, sizeof(decodedFrame), &decodedLength)) {
                dispatchHostCommand(sharedData, decodedFrame, decodedLength);
                if (!retryPendingProtoAckPacket() && sharedData->handRestart == HandRestart::Idle) return true;
            }
        }
        ProtocolFrameRejectReason frameRejectReason =
            ProtocolFrameRejectReason::None;
        const bool rejected = frameReader.takeRejectReason(&frameRejectReason);
        if (rejected &&
            p4::safety::communicationEventMayReport(
                nowMs,
                runtime.lastUpperFrameRejectEventMs,
                1000U)) {
            runtime.lastUpperFrameRejectEventMs = nowMs;
            p4::safety::reportSafetyRuleEvent(
                sharedData,
                SafetyRuleId::CommunicationUpperFrameRejected,
                0,
                (int32_t)frameRejectReason);
        }
        if (sharedAtomicLoad(&sharedData->handRestart) != HandRestart::Idle) {
            stepHandRestart(sharedData, rxError || rejected || frameReader.pending());
            return true;
        }
    }
    publishServoMaintenance();

    // RX 通知只负责尽快完成解帧、命令分发和 ACK。遥测与静态状态同步
    // 固定在 5 ms 周期，避免每个输入事件都触发一轮完整上行广播。
    if (!request.periodicDue) {
        return true;
    }
    if (runtime.telemetrySentInitialized &&
        (uint32_t)(nowMs - runtime.lastTelemetryDispatchMs) < HOST_TELEMETRY_PERIOD_MS) {
        return true;
    }
    runtime.lastTelemetryDispatchMs = nowMs;
    runtime.telemetrySentInitialized = true;

        // 50 ms 批次最多发送 8 帧；失败保留队首重试，控制任务永不等待串口。
        if (runtime.controlTraceSubscribed &&
            (!runtime.controlTraceSentInitialized ||
             (uint32_t)(nowMs -
                        runtime.lastControlTraceTimestampSent) >=
                 mmhand::config::diagnostics::kControlTracePublishPeriodMs)) {
            runtime.lastControlTraceTimestampSent = nowMs;
            runtime.controlTraceSentInitialized = true;
            for (uint8_t count = 0; count < 8 &&
                 sharedData->controlTraceQueue.peek(&controlTraceData); ++count) {
                if (!sendControlTracePacket(controlTraceData)) break;
                lastControlTraceSequenceSent = controlTraceData.sequence;
                sharedData->controlTraceQueue.receive(&controlTraceData);
            }
        }

        if (sharedData->mappedAngleQueue.peek(&mappedAngleData) &&
            (!runtime.controlTraceSubscribed || (uint32_t)(mappedAngleData.timestamp - lastSensorTimestampSent) >= 50) &&
            mappedAngleData.timestamp != lastSensorTimestampSent)
        {
            if (sendMappedAnglePacket(mappedAngleData)) {
                lastSensorTimestampSent = mappedAngleData.timestamp;
            }
        }

        if (sharedData->canRxQueue.peek(&sensorRawData) &&
            sensorRawData.timestamp != lastEncoderRawTimestampSent)
        {
            if (sendEncoderRawPacket(sensorRawData)) {
                lastEncoderRawTimestampSent = sensorRawData.timestamp;
            }
        }

        TactileZeroResult zeroResult;
        if (sharedData->tactileZeroResults.peek(&zeroResult) && sendTactileZeroResult(zeroResult)) {
            sharedData->tactileZeroResults.receive(&zeroResult);
        }

        RemoteTactileData_t tactileData;
        if (sharedData->tactileQueue.peek(&tactileData) && sendTactileSummaryPacket(tactileData)) {
            sharedData->tactileQueue.receive(&tactileData);
        }

        // 原生ABS位置快照。
        ServoAngleData_t servoPositionData;
        if (sharedData->servoFeedbackQueue.peek(&servoPositionData)) {
            if ((!runtime.controlTraceSubscribed ||
                 (uint32_t)(servoPositionData.timestamp -
                            lastServoPositionTimestampSent) >= 50) &&
                servoPositionData.timestamp != lastServoPositionTimestampSent &&
                sendServoPositionPackets(servoPositionData)) {
                lastServoPositionTimestampSent = servoPositionData.timestamp;
            }
        }

        ServoTelemetryData_t telemetryData = {};
        if (sharedData->servoTelemetryQueue.peek(&telemetryData) &&
            telemetryData.timestamp != lastServoTelemetryTimestampSent)
        {
            if (sendServoTelemetryPacket(telemetryData)) {
                lastServoTelemetryTimestampSent = telemetryData.timestamp;
            }
        }

        if (sharedData->servoTelemetryQueue.peek(&telemetryData)) {
            const uint32_t hash = appendFnv1a(2166136261UL, &telemetryData.onlineCheck,
                                             sizeof(telemetryData.onlineCheck));
            if (!runtime.onlineCheckSent || hash != runtime.lastOnlineCheckHash ||
                uint32_t(nowMs - runtime.lastOnlineCheckMs) >= 1000U ||
                (pendingStateSyncMask & STATE_SYNC_SERVO_ONLINE_STATUS)) {
                if (sendServoOnlineStatusPacket(telemetryData)) {
                    runtime.onlineCheckSent = true;
                    runtime.lastOnlineCheckHash = hash;
                    runtime.lastOnlineCheckMs = nowMs;
                    pendingStateSyncMask &= ~uint32_t(STATE_SYNC_SERVO_ONLINE_STATUS);
                }
            }
        }

        const uint32_t faultBitmap =
            sharedAtomicLoad(&sharedData->overload_fault_bitmap);
        const bool bitmapChanged =
            (!faultStatusSentInitialized) || (faultBitmap != lastFaultStatusSent);
        const bool heartbeatDue =
            (!faultStatusSentInitialized) || ((nowMs - lastFaultStatusSentMs) >= kFaultStatusHeartbeatMs);
        if (bitmapChanged || heartbeatDue) {
            if (sendFaultStatusPacket(sharedData, faultBitmap, telemetryData)) {
                lastFaultStatusSent = faultBitmap;
                lastFaultStatusSentMs = nowMs;
                faultStatusSentInitialized = true;
            }
        }


        const uint32_t stateTransitionCount = sharedData->state_transition_count;
        const uint32_t feedbackCollisionTransitionCount =
            sharedAtomicLoad(&sharedData->feedback_collision_transition_count);
        const bool systemStatusChanged =
            (!systemStatusSentInitialized) ||
            (stateTransitionCount != lastSystemStatusTransitionSent) ||
            (feedbackCollisionTransitionCount !=
             lastFeedbackCollisionTransitionSent);
        const bool systemStatusHeartbeatDue =
            (!systemStatusSentInitialized) ||
            ((nowMs - lastSystemStatusSentMs) >= kSystemStatusHeartbeatMs);
        if (systemStatusChanged || systemStatusHeartbeatDue) {
            if (sendSystemStatusPacket(sharedData)) {
                taskRuntimeMarkSystemStatusSent();
                lastSystemStatusTransitionSent = stateTransitionCount;
                lastFeedbackCollisionTransitionSent =
                    feedbackCollisionTransitionCount;
                lastSystemStatusSentMs = nowMs;
                systemStatusSentInitialized = true;
            }
        }

        // 1 Hz 自适应 Kp 快照；变化本身最慢 2 s，不需要更快。
        if (!runtime.adaptiveKpSentInitialized ||
            (uint32_t)(nowMs - runtime.lastAdaptiveKpSentMs) >= 1000u) {
            if (sendAdaptiveKpPacket(sharedData)) {
                runtime.lastAdaptiveKpSentMs = nowMs;
                runtime.adaptiveKpSentInitialized = true;
            }
        }

        const bool multiTurnSyncRequested =
            (pendingStateSyncMask & STATE_SYNC_MULTITURN_STATE) != 0;
        if (stepHostMultiTurnPublisher(sharedData, multiTurnSyncRequested)) {
            pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_MULTITURN_STATE);
        }


        // 每周期最多发送四条新事件，既不丢失规则证据，也不让突发诊断占满串口。
        SafetyEventRecord safetyEvents[4] = {};
        const size_t safetyEventCount = p4::safety::copySafetyEventsAfter(
            lastSafetyEventSequenceSent,
            safetyEvents,
            sizeof(safetyEvents) / sizeof(safetyEvents[0]));
        for (size_t i = 0; i < safetyEventCount; ++i) {
            if (sendSafetyEventPacket(
                    safetyEvents[i], p4::safety::safetyEventOverflowCount())) {
                lastSafetyEventSequenceSent = safetyEvents[i].sequence;
            } else {
                // 保持 sequence，不得越过失败事件发送后续事件。
                break;
            }
        }

        const uint32_t manualReferenceSequence =
            sharedAtomicLoad(&sharedData->manual_reference_revision);
        const uint32_t manualReferenceValidMask =
            sharedAtomicLoad(&sharedData->manual_reference_valid_bitmap);
        const uint8_t manualReferenceCommitted =
            sharedData->manual_reference_committed ? 1 : 0;
        const bool manualReferenceChanged =
            manualReferenceSequence != lastManualReferenceSequenceSent ||
            manualReferenceValidMask != lastManualReferenceValidMaskSent ||
            manualReferenceCommitted != lastManualReferenceCommittedSent;
        const bool manualReferenceSyncRequested =
            (pendingStateSyncMask & STATE_SYNC_MANUAL_REFERENCE) != 0;
        if (manualReferenceChanged || manualReferenceSyncRequested) {
            if (sendManualEncoderReferencePacket(sharedData)) {
                lastManualReferenceSequenceSent = manualReferenceSequence;
                lastManualReferenceValidMaskSent = manualReferenceValidMask;
                lastManualReferenceCommittedSent = manualReferenceCommitted;
                pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_MANUAL_REFERENCE);
            }
        }

        // 诊断窗口使用独立租约；控制心跳偶发抖动不能永久关闭 Task Runtime。
        if (taskDiagSubscribed &&
            (uint32_t)(nowMs - runtime.lastTaskDiagRenewMs) >
                kTaskRuntimeSubscriptionLeaseMs) {
            setHostTaskDiagSubscribed(false, nowMs);
        }
        // 仅在 RuntimeMonitor 冻结出新的一秒窗口后发送一组诊断；每次只发一个任务包，
        // 避免诊断窗口抢占正常状态、传感器和舵机协议带宽。
        const uint32_t latestTaskDiagWindow = taskRuntimeGetWindowSequence();
        if (taskDiagSubscribed && latestTaskDiagWindow != 0U &&
            latestTaskDiagWindow != lastTaskDiagWindowSequence &&
            latestTaskDiagWindow != sendingTaskDiagWindowSequence) {
            sendingTaskDiagWindowSequence = latestTaskDiagWindow;
            nextTaskDiagId = 0;
        }
        if (taskDiagSubscribed && sendingTaskDiagWindowSequence != 0U) {
            TaskRuntimeSnapshot runtimeDiag;
            if (taskRuntimeGetSnapshot(nextTaskDiagId, &runtimeDiag)) {
                if (runtimeDiag.windowSequence != sendingTaskDiagWindowSequence) {
                    // 发送过程中恰好切入下一秒窗口，丢弃半组旧包并从新窗口重新开始。
                    sendingTaskDiagWindowSequence = runtimeDiag.windowSequence;
                    nextTaskDiagId = 0;
                } else if (sendTaskRuntimePacket(runtimeDiag)) {
                    nextTaskDiagId =
                        (uint8_t)((nextTaskDiagId + 1) % TASK_RUNTIME_COUNT);
                    if (nextTaskDiagId == 0U) {
                        lastTaskDiagWindowSequence = sendingTaskDiagWindowSequence;
                        sendingTaskDiagWindowSequence = 0;
                    }
                }
            } else {
                sendingTaskDiagWindowSequence = 0;
            }
        }

        // 先在同一临界区内复制边界，再在临界区外计算摘要，避免长时间占用共享锁。
        int32_t rangeHashMins[SERVO_TOTAL_NUM];
        int32_t rangeHashMaxs[SERVO_TOTAL_NUM];
        uint32_t rangeHashValidMask = 0;
        {
            SharedSafetyGuard guard;
            memcpy(rangeHashMins,
                   sharedData->motor_abs_limit_min,
                   sizeof(rangeHashMins));
            memcpy(rangeHashMaxs,
                   sharedData->motor_abs_limit_max,
                   sizeof(rangeHashMaxs));
            rangeHashValidMask =
                sharedAtomicLoad(&sharedData->motor_abs_limit_valid_bitmap);
        }
        const uint32_t motorAbsLimitHash = motorAbsLimitStateHash(
            rangeHashMins,
            rangeHashMaxs,
            rangeHashValidMask);
        const bool motorAbsLimitSyncRequested =
            (pendingStateSyncMask & STATE_SYNC_MOTOR_ABS_LIMIT) != 0;
        if (!motorAbsLimitSentInitialized ||
            motorAbsLimitHash != lastMotorAbsLimitHashSent ||
            motorAbsLimitSyncRequested) {
            if (sendMotorAbsLimitPacket(sharedData)) {
                lastMotorAbsLimitHashSent = motorAbsLimitHash;
                motorAbsLimitSentInitialized = true;
                pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_MOTOR_ABS_LIMIT);
            }
        }

        {
            SharedSafetyGuard guard;
            memcpy(rangeHashMins,
                   sharedData->servo_logical_range_min,
                   sizeof(rangeHashMins));
            memcpy(rangeHashMaxs,
                   sharedData->servo_logical_range_max,
                   sizeof(rangeHashMaxs));
            rangeHashValidMask =
                sharedAtomicLoad(&sharedData->servo_logical_range_valid_bitmap);
        }
        const uint32_t servoLogicalRangeHash = servoLogicalRangeStateHash(
            rangeHashMins,
            rangeHashMaxs,
            rangeHashValidMask);
        const bool logicalRangeSyncRequested =
            (pendingStateSyncMask & STATE_SYNC_SERVO_LOGICAL_RANGE) != 0;
        if (!servoLogicalRangeSentInitialized ||
            servoLogicalRangeHash != lastServoLogicalRangeHashSent ||
            logicalRangeSyncRequested) {
            if (sendServoLogicalRangePacket(sharedData)) {
                lastServoLogicalRangeHashSent = servoLogicalRangeHash;
                servoLogicalRangeSentInitialized = true;
                pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_SERVO_LOGICAL_RANGE);
            }
        }

        // LUT 上传结果由命令处理器立即回包；重连或查询时仍可全量同步。
        const bool calibrationSyncRequested =
            (pendingStateSyncMask & STATE_SYNC_JOINT_CALIBRATION) != 0;
        bool calibrationSyncSucceeded = true;
        for (uint8_t jointIndex = 0;
             calibrationSyncRequested && jointIndex < ENCODER_TOTAL_NUM; ++jointIndex) {
            JointCalibrationRuntimeSnapshot snapshot;
            const bool snapshotValid =
                readJointCalibrationRuntimeSnapshot(jointIndex, &snapshot);
            if (snapshotValid && snapshot.result.success) {
                if (sendJointCalibSnapshotPacket(jointIndex)) {
                    // 本周期的映射角可能早于快照发送。强制下一周期再发一帧，
                    // 保证上位机在应用新快照后立即获得同一标定代次的 Current。
                    lastSensorTimestampSent = 0xFFFFFFFFUL;
                } else {
                    calibrationSyncSucceeded = false;
                }
            }
        }
        if (calibrationSyncRequested && calibrationSyncSucceeded) {
            pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_JOINT_CALIBRATION);
        }

        const uint32_t servoRouteGeneration =
            sharedAtomicLoad(&sharedData->servo_route_generation);
        const bool servoRouteSyncRequested =
            (pendingStateSyncMask & STATE_SYNC_SERVO_ROUTE) != 0;
        if (servoRouteGeneration != lastServoRouteGenerationSent ||
            servoRouteSyncRequested) {
            if (sendServoRouteStatusPacket(sharedData)) {
                lastServoRouteGenerationSent = servoRouteGeneration;
                pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_SERVO_ROUTE);
            }
        }

        if ((pendingStateSyncMask & STATE_SYNC_PRODUCT_FINGERPRINT) != 0) {
            const uint32_t topology = sharedAtomicLoad(&sharedData->hardware_map_crc);
            if (sendHandBindingPacket(topology) &&
                (!topology || sendProductFingerprintPacket(topology))) {
                pendingStateSyncMask &= ~((uint32_t)STATE_SYNC_PRODUCT_FINGERPRINT);
            }
        }

    return true;
}
