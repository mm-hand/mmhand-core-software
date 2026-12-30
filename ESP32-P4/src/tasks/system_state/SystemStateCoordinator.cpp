/**
 * @file SystemStateCoordinator.cpp
 * @brief 运行 P4 总状态编排器，处理事件、READY 门禁、故障和运动 owner 切换。
 */
#include "SystemStateCoordinator.h"
#include "../../system/ports/SystemEventPort.h"
#include "DirectCommandCoordinator.h"
#include "FeedbackReadyDiagnostics.h"
#include "HostLeaseSupervisor.h"
#include "../../safety/policies/SystemReadinessPolicy.h"
#include "../../safety/policies/SystemFaultPolicy.h"
#include "../../safety/policies/HandRestartPolicy.h"
#include "PullJointIntoWorkspaceController.h"
#include "../../system/ServiceCyclePolicy.h"
#include "../../safety/policies/HostLeaseSafetyPolicy.h"
#include "../../safety/policies/StateAdmissionPolicy.h"
#include "../../safety/SafetyRuleRegistry.h"

#include <math.h>
#include <string.h>

#include "../../config/SafetyConfig.h"
#include "../../generated/UrdfJointLimits.generated.h"
#include "../../config/topology/HardwareMap.h"
#include "../../system/rtos/AtomicValue.h"
#include "../../system/rtos/SharedSafetyState.h"
#include "../../system/log/FirmwareLog.h"
#include "../../system/TaskRuntimeMetrics.h"

#include "SystemEventDispatcher.h"
#include "../../system/ActuatorCommandGateway.h"

// 手动会话不走失联 ABS Hold。总线先闭锁并断力；状态任务随后撤销尚未准入和重复下发的目标。
static bool serviceManualTightening(SystemRuntimeContext* data)
{
    {
        SharedSafetyGuard guard;
        const auto& manual = data->manualTightening;
        if (!manual.active) return false;
        if (!manual.result) return true;
    }
    using namespace mmhand::system;
    clearPendingDirectCommand(data, DIRECT_REJECT_STALE);
    if (data->pending_direct_valid) return true;
    const bool running = data->system_state == SYSTEM_STATE_RUN_DIRECT;
    if (running && !retireDirectCommand(data, data->applied_direct_generation)) return true;
    p4::actuator::clearPending(data);
    if (running) setSystemState(data, idleOrReadyState(data));
    {
        SharedSafetyGuard guard;
        sharedAtomicStore(&data->applied_direct_generation, (uint32_t)0);
        sharedAtomicStore(&data->applied_direct_motor_mask, (uint32_t)0);
        data->manualTightening.active = false;
    }
    return true;
}


bool initSystemStateCoordinator(SystemStateCoordinatorContext* context,
                                SystemRuntimeContext* sharedData)
{
    if (!context || !sharedData) {
        return false;
    }
    memset(context, 0, sizeof(*context));
    setSystemState(sharedData, SYSTEM_STATE_UNCONTROLLABLE);
    context->initialized = true;
    return true;
}

/**
 * 推进一个顶层状态周期。事件顺序保持 E-STOP、普通事件、Pull Joint into Workspace、租约、
 * 故障汇总和 READY 重评估，避免重构改变原有状态迁移优先级。
 */
bool stepSystemStateCoordinator(SystemStateCoordinatorContext* context,
                                SystemRuntimeContext* sharedData,
                                const StateServiceInputSnapshot& input,
                                const ServiceOutputPort& output)
{
    (void)output;
    if (!context || !context->initialized || !sharedData) {
        return false;
    }
    if (!stateSnapshotIsConsistent(input)) {
        return false;
    }
    const uint32_t nowMs = input.nowMs;
    const auto restartToken = sharedAtomicLoad(&sharedData->handRestartToken);

        // E-STOP token 比普通队列优先，且只处理每个新 token 一次。
        const uint32_t emergencyStopToken =
            input.emergencyStopToken;
        if (emergencyStopToken != context->handledEmergencyStopToken) {
            context->handledEmergencyStopToken = emergencyStopToken;
            SystemEvent_t stopEvent{};
            stopEvent.event = SYSTEM_EVENT_STOP;
            stopEvent.timestamp = nowMs;
            stopEvent.token = emergencyStopToken;
            handleSystemEvent(sharedData, stopEvent);
        }

        SystemEvent_t event;
        // 单周期清空当前事件队列，保持状态切换延迟低于一个 10 ms 周期。
        while (sharedData->stateEventQueue.receive(&event)) {
            handleSystemEvent(sharedData, event);
        }

        // Pull Joint into Workspace 不再占用独立任务；状态机每 10 ms 调用一次，控制器内部
        // 保持原 50 ms 运动节拍，并通过统一 actuator mailbox 发送目标。
        p4::recovery::stepPullJointIntoWorkspaceController(sharedData, nowMs);

        // 所有舵机运动态都必须由桌面端公共心跳续租；ROS2 不另设消息超时。
        // 租约服务只推进 Hold 事务；状态迁移和持久化仍由总状态机端口统一执行。
        const p4::state::HostLeaseSupervisorPort hostLeasePort = {
            idleOrReadyState,
            setSystemState,
        };
        if (!serviceManualTightening(sharedData)) {
            p4::state::updateHostControlLease(sharedData, hostLeasePort);
        }

        const uint32_t faults = p4::safety::collectSystemFaults(sharedData);
        sharedAtomicStore(&sharedData->system_fault_bitmap, faults);

        const uint32_t blockingFaults =
            p4::safety::blockingFaultsForState(sharedData,
                                              sharedData->system_state,
                                              faults);
        if (stateOwnsMotionResources(sharedData) && blockingFaults != 0) {
            enterFaultHold(sharedData, blockingFaults);
        } else if (!stateOwnsMotionResources(sharedData)) {
            // 空闲态不锁死 READY；新反馈、active scope 或标定变化会自动更新状态。
            updateReadyStateIfIdle(sharedData);
        }

    // 已出队但仍在执行的旧事件也必须先收敛。
    if (sharedAtomicLoad(&sharedData->handRestart) == HandRestart::Requested) {
        const bool idle = !sharedData->pullJointIntoWorkspaceRuntime.active &&
            context->handledEmergencyStopToken == sharedData->emergency_stop_request_token &&
            p4::safety::handRestartSafe(sharedData);
        p4::safety::advanceHandRestart(sharedData, restartToken, HandRestart::Requested,
            idle ? HandRestart::Verify : HandRestart::Failed);
    }

    return true;
}
