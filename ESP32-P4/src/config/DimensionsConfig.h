/**
 * @file DimensionsConfig.h
 * @brief 定义灵巧手固件在编译期固定的数据规模。
 * @details
 * - 本文件只保存数组维度和协议固定容量，不保存运行时状态。
 * - 修改关节数、舵机数或触觉规模会改变上下位机协议，必须同步评审。
 */
#ifndef MMHAND_DIMENSIONS_CONFIG_H
#define MMHAND_DIMENSIONS_CONFIG_H

#include <stdint.h>

inline constexpr uint8_t ENCODER_TOTAL_NUM = 21;       ///< 磁编码器及逻辑关节总数。
inline constexpr uint8_t SERVO_TOTAL_NUM = 27;         ///< 飞特舵机通道总数。
inline constexpr uint8_t JOINT_COUNT = ENCODER_TOTAL_NUM; ///< 供控制域使用的关节数别名。
inline constexpr uint8_t MAX_JOINT_ACTUATORS = 2;      ///< 一个关节最多关联两台拮抗舵机。
inline constexpr uint8_t NUM_BUSES = 4;                ///< 独立飞特 UART 总线数量。
inline constexpr uint8_t MAX_SERVOS_PER_BUS = 12;      ///< 单条 BUS 允许参与控制的舵机硬上限。
inline constexpr uint8_t MAX_SERVO_ID = 26;            ///< 当前产品只接受 ID0..ID26，对应 M00..M26。

inline constexpr uint8_t TACTILE_GROUP_NUM = 5;        ///< 五根手指对应的触觉组数。
inline constexpr uint8_t TACTILE_SENSOR_PER_GROUP = 3; ///< 每根手指的触觉模组数。
inline constexpr uint8_t TACTILE_AXIS_NUM = 3;         ///< 每个 taxel 的三轴力分量数。
inline constexpr uint16_t TACTILE_SUMMARY_BYTES =
    TACTILE_GROUP_NUM * TACTILE_SENSOR_PER_GROUP * TACTILE_AXIS_NUM;

static_assert(SERVO_TOTAL_NUM <= 32, "Motor bitmap uses uint32_t");
static_assert(ENCODER_TOTAL_NUM <= 32, "Joint bitmap uses uint32_t");

#endif // MMHAND_DIMENSIONS_CONFIG_H
