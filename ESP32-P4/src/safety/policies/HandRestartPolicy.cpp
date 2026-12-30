/** @file HandRestartPolicy.cpp
 * @brief 复核换手门禁；不依赖 HMI 的模式判定，不要求已认账多圈坐标。
 */
#include "HandRestartPolicy.h"
#include "HostLeaseSafetyPolicy.h"
#include "SystemFaultPolicy.h"
#include "../../data/SafetyTypes.h"
#include "../../system/time/Clock.h"

namespace p4::safety {
bool handRestartSafe(SystemRuntimeContext* data)
{
    const auto empty = [](const auto& queue) { return queue.valid() && !queue.pending(); };
    if (!empty(data->stateEventQueue) || !empty(data->servoTargetQueue) ||
        !empty(data->tactileZeroRequests) || !empty(data->tactileZeroResults)) return false;
    const uint32_t faults = collectSystemFaults(data);
    const auto now = platform::time::monotonicMillis();
    constexpr uint32_t all = (1UL << SERVO_TOTAL_NUM) - 1;
    SharedSafetyGuard guard;
    const auto& manual = data->manualTightening;
    const auto state = data->system_state;
    return (state == SYSTEM_STATE_UNCONTROLLABLE || state == SYSTEM_STATE_IDLE ||
            state == SYSTEM_STATE_READY || state == SYSTEM_STATE_JOINT_BEYOND_WORKSPACE) &&
           system::isHostControlLeaseFresh(now, data->host_rx_heartbeat_ms) &&
           !data->control_enabled && data->servo_target_owner == SERVO_TARGET_OWNER_NONE &&
           !data->emergency_stop_latched && !data->system_fault_latched_bitmap &&
           !((data->system_fault_bitmap | faults) & ~SYSTEM_FAULT_MULTITURN_UNKNOWN) &&
           !data->overload_fault_bitmap && !data->servo_turn_overflow_bitmap &&
           !manual.armed && !manual.active && !manual.reportPending &&
           data->host_control_hold_status == HOST_CONTROL_HOLD_IDLE &&
           data->feedback_admission_status != FEEDBACK_ADMISSION_PENDING &&
           !data->feedback_recovery_pending && !data->pending_direct_valid &&
           data->pull_joint_into_workspace_status != PULL_JOINT_INTO_WORKSPACE_STATUS_RUNNING &&
           data->direct_target_request_generation == data->direct_target_result_generation &&
           data->servo_rebase_zero_request_token == data->servo_rebase_zero_result_token &&
           !data->servo_recovery_pending_bitmap && !data->servo_recovery_failed_bitmap &&
           !data->servo_route_conflict_bitmap && !data->servo_bus_overload_mask &&
           !data->servo_route_scan_state && data->servo_route_valid_bitmap == all &&
           data->servo_route_controllable_bitmap == all && data->servo_online_bitmap == all;
}
}
