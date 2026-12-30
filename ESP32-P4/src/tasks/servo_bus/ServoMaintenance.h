/** @file ServoMaintenance.h
 * @brief 声明串行舵机维护请求与普通命令互斥接口。
 */
#pragma once
#include <stdint.h>
struct SystemRuntimeContext;
// Request: big-endian token/session, then operation/bus/old/new.
// Operations: capability=0, begin=1, end=2, probe=3, rename=4, buzz=5,
// measured buzz=6 (new=192 counts) or 7 (new=180 degrees), one round trip.
// Measured success bytes 13/15 = outward/return |load| / 2.
bool submitServoMaintenance(const uint8_t* payload);
bool servoMaintenanceBlocksCommands();
bool stepServoMaintenance(SystemRuntimeContext* context, uint32_t nowMs);
void publishServoMaintenance();
void cancelServoMaintenance();
uint32_t takeServoMaintenanceChangedMask();
/** 维护动作阻塞总线后延长反馈新鲜度窗口，避免在线电机被误判离线。 */
void servoMaintenanceExtendFeedbackGrace(uint32_t nowMs);
