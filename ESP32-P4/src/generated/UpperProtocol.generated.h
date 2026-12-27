/**
 * @file UpperProtocol.generated.h
 * @brief 由 upper_protocol_schema.json 自动生成的 P4 协议常量和长度表。
 * @warning 禁止手工编辑；请运行 python tools/generate_upper_protocol.py。
 */
#ifndef MMHAND_UPPER_PROTOCOL_GENERATED_H
#define MMHAND_UPPER_PROTOCOL_GENERATED_H

#include <stddef.h>
#include <stdint.h>
#include "../config/DimensionsConfig.h"

inline constexpr uint8_t PROTOCOL_HEADER = 0xFE;
inline constexpr uint8_t kHostProtocolVersion = 12;
inline constexpr uint8_t PROTOCOL_TAIL = 0xFF;
inline constexpr int16_t PROTOCOL_DISCONNECT_SENTINEL = 32767;
inline constexpr size_t kP4TimestampBytes = 4;

static_assert(ENCODER_TOTAL_NUM == 21, "Protocol joint count drift");
static_assert(SERVO_TOTAL_NUM == 27, "Protocol motor count drift");


// 触觉阵列尺寸：PC 与 P4 只能从这里取，不得各写一份数字。
inline constexpr uint8_t TACTILE_GROUP_NUM_PROTOCOL = 5;
inline constexpr uint8_t TACTILE_SENSOR_PER_GROUP_PROTOCOL = 3;
inline constexpr uint8_t TACTILE_AXIS_NUM_PROTOCOL = 3;
inline constexpr uint8_t TACTILE_SENSOR0_TAXELS_PROTOCOL = 52;
inline constexpr uint8_t TACTILE_SENSOR1_TAXELS_PROTOCOL = 25;
inline constexpr uint8_t TACTILE_SENSOR2_TAXELS_PROTOCOL = 25;
static_assert(TACTILE_GROUP_NUM == TACTILE_GROUP_NUM_PROTOCOL, "Tactile group count drift");
static_assert(TACTILE_SENSOR_PER_GROUP == TACTILE_SENSOR_PER_GROUP_PROTOCOL, "Tactile module count drift");
static_assert(TACTILE_AXIS_NUM == TACTILE_AXIS_NUM_PROTOCOL, "Tactile axis count drift");
static_assert(TACTILE_SENSOR0_TAXELS == TACTILE_SENSOR0_TAXELS_PROTOCOL, "Tactile sensor 0 taxels drift");
static_assert(TACTILE_SENSOR1_TAXELS == TACTILE_SENSOR1_TAXELS_PROTOCOL, "Tactile sensor 1 taxels drift");
static_assert(TACTILE_SENSOR2_TAXELS == TACTILE_SENSOR2_TAXELS_PROTOCOL, "Tactile sensor 2 taxels drift");
// P4 -> Desktop 包类型。
inline constexpr uint8_t PACKET_TYPE_SERVO_MAINTENANCE = 0x1B; ///< 舵机维护事务结果
inline constexpr uint8_t PACKET_TYPE_SENSOR = 0x01; ///< 21 关节映射角与原始磁编采样时刻（S3、P4、CAN RTT）
inline constexpr uint8_t PACKET_TYPE_SERVO_POSITION = 0x03; ///< 27路原生有符号ABS与四总线采样时刻、轮次及状态
inline constexpr uint8_t PACKET_TYPE_SERVO_TELEM = 0x05; ///< 舵机遥测与四总线采样时刻、轮次及状态
inline constexpr uint8_t PACKET_TYPE_PROTO_ACK = 0x06; ///< 命令 ACK
inline constexpr uint8_t PACKET_TYPE_FAULT_STATUS = 0x07; ///< 过载位图、触发负载与每路 ERROR 字节
inline constexpr uint8_t PACKET_TYPE_TACTILE = 0x0A; ///< 五指触觉摘要及本轮采样时刻（S3、P4、CAN RTT）
inline constexpr uint8_t PACKET_TYPE_ENCODER_RAW = 0x0B; ///< 21 路磁编 raw 与采样时刻（S3、P4、CAN RTT）
inline constexpr uint8_t PACKET_TYPE_SYSTEM_STATUS = 0x0C; ///< 状态机与 owner
inline constexpr uint8_t PACKET_TYPE_MOTOR_ABS_LIMIT = 0x0D; ///< 标定 ABS 边界
inline constexpr uint8_t PACKET_TYPE_JOINT_CALIB_SNAPSHOT = 0x0E; ///< Auto/LUT 快照
inline constexpr uint8_t PACKET_TYPE_TACTILE_FULL = 0x0F; ///< 全量触觉阵列，T2 各分片携带同一批次采样时刻
inline constexpr uint8_t PACKET_TYPE_TASK_DIAG = 0x11; ///< RTOS 任务诊断
inline constexpr uint8_t PACKET_TYPE_MANUAL_ENCODER_REFERENCE = 0x12; ///< 21 路 Manual Min/Max
inline constexpr uint8_t PACKET_TYPE_SERVO_LOGICAL_RANGE = 0x13; ///< 27 路会话 logical range
inline constexpr uint8_t PACKET_TYPE_PRODUCT_FINGERPRINT = 0x14; ///< 产品配置指纹
inline constexpr uint8_t PACKET_TYPE_SERVO_ROUTE_STATUS = 0x15; ///< 动态舵机 BUS 路由、冲突、容量和扫描状态
inline constexpr uint8_t PACKET_TYPE_SAFETY_EVENT = 0x16; ///< 去重后的结构化安全规则事件
inline constexpr uint8_t PACKET_TYPE_CONTROL_TRACE = 0x18; ///< 同一控制周期的目标角、反馈角、舵机CMD和下位机时间
inline constexpr uint8_t PACKET_TYPE_SERVO_REBASE_ZERO_RESULT = 0x19; ///< 硬件ABS设零事务的最终token、成功失败位图；尾108字节保留区固定为0
inline constexpr uint8_t PACKET_TYPE_DIRECT_TARGET_RESULT = 0x1A; ///< 通用直控目标完成总线同步写后的事务结果，与机械到位独立
inline constexpr uint8_t PACKET_TYPE_CONTROL_PARAMETERS = 0x1C; ///< 参数应用/查询结果：block、状态、修订、CRC
inline constexpr uint8_t PACKET_TYPE_CONTROL_COMPONENTS = 0x1D; ///< 同周期PI、换向和慢反馈分量及采样分频
inline constexpr uint8_t PACKET_TYPE_ADAPTIVE_KP = 0x1F; ///< 21 路自适应 Kp 倍率与实际值
inline constexpr uint8_t PACKET_TYPE_SERVO_ONLINE_STATUS = 0x20; ///< 27路上线会话、固件主次版本和配置检查结果
inline constexpr uint8_t PACKET_TYPE_TACTILE_ZERO_RESULT = 0x21; ///< 触觉力标零结果：事务号、写入目标位图及回读通过位图
inline constexpr uint8_t PACKET_TYPE_CLOCK_SYNC = 0x22; ///< 校时回包，含请求序号及 P4 收发微秒时刻

// Desktop -> P4 命令及 ACK 状态。
inline constexpr uint8_t CMD_CLOCK_SYNC = 0xE3; ///< 只读校时请求，回显序号，不续期控制租约
inline constexpr uint8_t CMD_SERVO_MAINTENANCE = 0xF4; ///< 舵机维护会话、探测及单步改号
inline constexpr uint8_t CMD_ANGLE_CTRL = 0xCB; ///< 下发 21 路关节目标角（小端掩码+小端 float），mask=all 即全量
inline constexpr uint8_t CMD_START = 0xCC; ///< 申请当前活动范围的就绪状态，供上位机标定流程使用
inline constexpr uint8_t CMD_STOP = 0xCD; ///< 停止当前运行并撤销待执行目标
inline constexpr uint8_t CMD_RESET = 0xCE; ///< 清除允许恢复的系统故障锁存
inline constexpr uint8_t CMD_MOTOR_POS_ABS = 0xD3; ///< 通用logical ABS直控：token、实际电机位图、27路int32 counts、速度和加速度；token=0不跟踪，位图=0用当前scope
inline constexpr uint8_t CMD_ACTIVE_SCOPE = 0xD7; ///< 同步 active joint/motor mask 与 control enable
inline constexpr uint8_t CMD_RUN_FEEDBACK = 0xD8; ///< 申请状态机进入负反馈运行
inline constexpr uint8_t CMD_HOST_HEARTBEAT = 0xDC; ///< 刷新上位机在线计时器，不携带业务数据
inline constexpr uint8_t CMD_CALIB_LOAD_JOINT = 0xDF; ///< 恢复单关节唯一 Auto/LUT v5 快照（保留槽承载 angleK/angleB）
inline constexpr uint8_t CMD_CALIB_LOAD_LIMITS = 0xE0; ///< 批量恢复 27 路 ABS 标定范围与有效位图
inline constexpr uint8_t CMD_CLEAR_CALIBRATION = 0xE5; ///< 清除全部 Auto/LUT 标定结果，保留 Manual
inline constexpr uint8_t CMD_MANUAL_ENCODER_REFERENCE = 0xE6; ///< 写入或清除 21 组 Manual Min/Max 原始磁编值
inline constexpr uint8_t CMD_MANUAL_ENCODER_SINGLE = 0xE8; ///< 写入单个 Jxx 的 Manual Min/Max
inline constexpr uint8_t CMD_PULL_JOINT_INTO_WORKSPACE = 0xE9; ///< 按 21 位关节掩码启动 P4 Pull Joint into Workspace
inline constexpr uint8_t CMD_CLEAR_CALIBRATION_SCOPE = 0xEB; ///< 按电机位图清除关联关节 Auto/LUT
inline constexpr uint8_t CMD_STATE_SYNC_REQUEST = 0xED; ///< 按位请求静态状态、标定快照、路由和产品指纹
inline constexpr uint8_t CMD_DIAGNOSTICS_SUBSCRIBE = 0xEE; ///< 诊断订阅：bit0 任务诊断、bit1 控制 trace；1 字节分频
inline constexpr uint8_t CMD_MOTOR_ABS_ZERO = 0xF1; ///< 按非空电机位图用0x0B将当前位置设为ABS零点；标定页和Direct页共用
inline constexpr uint8_t CMD_MOTOR_DIRECT_RELEASE = 0xF2; ///< 结束当前普通直控并保留扭矩和故障；非零token匹配已执行事务，零匹配当前直控代际
inline constexpr uint8_t CMD_PROTOCOL_HELLO = 0xF3; ///< 双向版本及控制模型与反馈拓扑契约握手，不授权运动
inline constexpr uint8_t CMD_CONTROL_RELEASE = 0xF6; ///< 释放普通控制权，不锁存急停，不恢复旧目标
inline constexpr uint8_t CMD_CONTROL_PARAMETERS_SET = 0xF8; ///< 原子设置61个控制与输入滤波参数，版本7、修订、浮点数组、CRC32
inline constexpr uint8_t CMD_PARAMETERS_QUERY = 0xF9; ///< 按 block 读回参数修订/CRC（0=主参数，1=ramp）
inline constexpr uint8_t CMD_CONTROL_RAMP_PARAMETERS_SET = 0xFB; ///< 原子设置11个渐进快速换向参数（B0/vB/超时），版本2、修订、浮点数组、CRC32
inline constexpr uint8_t CMD_TRUST_MULTITURN = 0xE1; ///< 按电机位图把当前原生ABS认作标定坐标系（不写电机）；上位机对账平移标定后使用，P4清除对应多圈未知位
inline constexpr uint8_t CMD_TACTILE_FORCE_ZERO = 0xE2; ///< 经 S3 对在线触觉传感器执行力标零
inline constexpr uint8_t PROTO_ACK_STATUS_OK = 0; ///< 命令已同步执行成功
inline constexpr uint8_t PROTO_ACK_STATUS_UNSUPPORTED_MODE = 1; ///< 当前状态或 owner 不允许该命令
inline constexpr uint8_t PROTO_ACK_STATUS_QUEUED = 2; ///< 异步请求已入队，最终结果看状态包
inline constexpr uint8_t PROTO_ACK_STATUS_MANUAL_REFERENCE_REQUIRED = 3; ///< 缺少目标关节 Manual Min/Max
inline constexpr uint8_t PROTO_ACK_STATUS_INVALID_DATA = 4; ///< 字段、长度、索引或数值范围非法
inline constexpr uint8_t PROTO_ACK_STATUS_MANUAL_CRC_MISMATCH = 6; ///< Auto 快照绑定的 Manual CRC 不一致
inline constexpr uint8_t PROTO_ACK_STATUS_CONTRACT_MISMATCH = 8; ///< 协议版本或运动模型契约未匹配
inline constexpr uint8_t PROTO_ACK_STATUS_CALIBRATION_REQUIRED = 7; ///< 缺少目标关节有效 Auto/LUT
inline constexpr uint8_t PROTO_ACK_STATUS_EMERGENCY_STOP_LATCHED = 9; ///< 急停仍锁存，需先显式清除故障；请求未执行
inline constexpr uint8_t MANUAL_SAVE_STATUS_NONE = 0; ///< 本次上电尚未收到桌面端 Manual 数据
inline constexpr uint8_t MANUAL_SAVE_STATUS_OK = 1; ///< 最近一次 Manual 已提交到 P4 RAM 并完成校验
inline constexpr uint8_t MANUAL_SAVE_STATUS_FAILED = 2; ///< 最近一次 Manual RAM 提交或校验失败
inline constexpr uint8_t STATE_SYNC_MANUAL_REFERENCE = 1; ///< 同步 21 路 Manual Min/Max
inline constexpr uint8_t STATE_SYNC_MOTOR_ABS_LIMIT = 2; ///< 同步 27 路 ABS Limit
inline constexpr uint8_t STATE_SYNC_SERVO_LOGICAL_RANGE = 4; ///< 同步 27 路逻辑行程
inline constexpr uint8_t STATE_SYNC_JOINT_CALIBRATION = 8; ///< 同步全部有效 Auto/LUT 标定快照
inline constexpr uint8_t STATE_SYNC_SERVO_ROUTE = 16; ///< 同步动态舵机 BUS 路由
inline constexpr uint8_t STATE_SYNC_PRODUCT_FINGERPRINT = 32; ///< 同步产品配置指纹
inline constexpr uint8_t STATE_SYNC_MULTITURN_STATE = 64; ///< 同步多圈恢复、logical ABS设零及上位机标定目标的最终结果
inline constexpr uint8_t STATE_SYNC_ALL = 255; ///< 同步全部静态运行契约
inline constexpr uint8_t STATE_SYNC_SERVO_ONLINE_STATUS = 128; ///< 同步电机上线检查结果

// 固定 payload 长度；单位 byte，不包含命令字本身。
inline constexpr size_t kFloatPayloadBytes = 88;
inline constexpr size_t kMotorPosAbsPayloadBytes = 119;
inline constexpr size_t kActiveScopePayloadBytes = 9;
inline constexpr size_t kTrustMultiTurnPayloadBytes = 4;
inline constexpr size_t kCalibLoadJointPayloadBytes = 188;
inline constexpr size_t kCalibLoadLimitsPayloadBytes = 224;
inline constexpr size_t kManualEncoderReferencePayloadBytes = 85;
inline constexpr size_t kManualEncoderSinglePayloadBytes = 5;
inline constexpr size_t kPullJointIntoWorkspacePayloadBytes = 4;
inline constexpr size_t kClearCalibrationScopePayloadBytes = 4;
inline constexpr size_t kMotorAbsZeroPayloadBytes = 4;
inline constexpr size_t kMotorDirectReleasePayloadBytes = 4;
inline constexpr size_t kStateSyncRequestPayloadBytes = 4;
inline constexpr size_t kDiagnosticsSubscribePayloadBytes = 2;
inline constexpr size_t kSerialRxBufferSize = 1024;
inline constexpr int32_t kEncoderModulo = 16384;

/** 查询固定命令 payload 长度；未知命令返回 SIZE_MAX。 */
inline constexpr size_t generatedCommandPayloadLength(uint8_t command)
{
    switch (command) {
        case CMD_CLOCK_SYNC: return 4;
        case CMD_SERVO_MAINTENANCE: return 12;
        case CMD_ANGLE_CTRL: return kFloatPayloadBytes;
        case CMD_START: return 0;
        case CMD_STOP: return 0;
        case CMD_RESET: return 0;
        case CMD_MOTOR_POS_ABS: return kMotorPosAbsPayloadBytes;
        case CMD_ACTIVE_SCOPE: return kActiveScopePayloadBytes;
        case CMD_RUN_FEEDBACK: return 0;
        case CMD_HOST_HEARTBEAT: return 0;
        case CMD_CALIB_LOAD_JOINT: return kCalibLoadJointPayloadBytes;
        case CMD_CALIB_LOAD_LIMITS: return kCalibLoadLimitsPayloadBytes;
        case CMD_CLEAR_CALIBRATION: return 0;
        case CMD_MANUAL_ENCODER_REFERENCE: return kManualEncoderReferencePayloadBytes;
        case CMD_MANUAL_ENCODER_SINGLE: return kManualEncoderSinglePayloadBytes;
        case CMD_PULL_JOINT_INTO_WORKSPACE: return kPullJointIntoWorkspacePayloadBytes;
        case CMD_CLEAR_CALIBRATION_SCOPE: return kClearCalibrationScopePayloadBytes;
        case CMD_STATE_SYNC_REQUEST: return kStateSyncRequestPayloadBytes;
        case CMD_DIAGNOSTICS_SUBSCRIBE: return kDiagnosticsSubscribePayloadBytes;
        case CMD_MOTOR_ABS_ZERO: return kMotorAbsZeroPayloadBytes;
        case CMD_MOTOR_DIRECT_RELEASE: return kMotorDirectReleasePayloadBytes;
        case CMD_PROTOCOL_HELLO: return 9;
        case CMD_CONTROL_RELEASE: return 0;
        case CMD_CONTROL_PARAMETERS_SET: return 253;
        case CMD_PARAMETERS_QUERY: return 1;
        case CMD_CONTROL_RAMP_PARAMETERS_SET: return 53;
        case CMD_TRUST_MULTITURN: return kTrustMultiTurnPayloadBytes;
        case CMD_TACTILE_FORCE_ZERO: return 4;
        default: return SIZE_MAX;
    }
}

/** 未握手时拒绝运动和运动配置命令。 */
inline constexpr bool generatedCommandRequiresHandshake(uint8_t command)
{
    switch (command) {
        case CMD_SERVO_MAINTENANCE: return true;
        case CMD_ANGLE_CTRL: return true;
        case CMD_START: return true;
        case CMD_MOTOR_POS_ABS: return true;
        case CMD_RUN_FEEDBACK: return true;
        case CMD_CALIB_LOAD_JOINT: return true;
        case CMD_CALIB_LOAD_LIMITS: return true;
        case CMD_MANUAL_ENCODER_REFERENCE: return true;
        case CMD_MANUAL_ENCODER_SINGLE: return true;
        case CMD_PULL_JOINT_INTO_WORKSPACE: return true;
        case CMD_MOTOR_ABS_ZERO: return true;
        case CMD_CONTROL_RELEASE: return true;
        case CMD_CONTROL_PARAMETERS_SET: return true;
        case CMD_PARAMETERS_QUERY: return true;
        case CMD_CONTROL_RAMP_PARAMETERS_SET: return true;
        case CMD_TRUST_MULTITURN: return true;
        case CMD_TACTILE_FORCE_ZERO: return true;
        default: return false;
    }
}

inline constexpr uint32_t kFaultStatusHeartbeatMs = 200; ///< 对应上行包无变化时的强制心跳周期，单位 ms。
inline constexpr uint32_t kSystemStatusHeartbeatMs = 200; ///< 对应上行包无变化时的强制心跳周期，单位 ms。

#endif // MMHAND_UPPER_PROTOCOL_GENERATED_H
