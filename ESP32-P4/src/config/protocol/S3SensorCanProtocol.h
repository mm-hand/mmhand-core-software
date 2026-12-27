/**
 * @file S3SensorCanProtocol.h
 * @brief 定义 ESP32-P4 与 ESP32-S3 之间 CAN 传感器协议的稳定帧布局。
 * @details 本文件只描述 CAN ID、分帧长度和重组超时，不持有驱动对象，也不执行收包。
 *          任务层和业务层不得重复声明这些常量，协议调整必须集中在此处完成。
 */
#ifndef P4_CONFIG_PROTOCOL_SENSOR_CAN_PROTOCOL_H
#define P4_CONFIG_PROTOCOL_SENSOR_CAN_PROTOCOL_H

#include <stdint.h>

#include "../../data/JointTypes.h"
#include "../../data/TelemetryTypes.h"

// 磁编码器：21 路 uint16 原始值按每帧 4 路拆包，最后使用独立 CRC 元数据帧确认整批有效。
constexpr uint16_t CAN_ID_ENC_BASE = 0x100;
constexpr uint16_t CAN_ID_ENC_LAST = CAN_ID_ENC_BASE + (ENCODER_TOTAL_NUM + 3) / 4 - 1;
constexpr uint16_t CAN_ID_ENC_CRC = CAN_ID_ENC_LAST + 1;
constexpr uint8_t CAN_ENC_FRAME_COUNT = (ENCODER_TOTAL_NUM + 3) / 4;
constexpr uint8_t CAN_ENC_PAYLOAD_BYTES = ENCODER_TOTAL_NUM * 2;
constexpr uint8_t CAN_ENC_CRC_DLC = 8;
// 0x105 剩余 6 字节填 S3 微秒，0x106 第 5..7 字节填版本和扩展 CRC16。
constexpr uint8_t CAN_ENC_TIME_BYTES = 6;
constexpr uint8_t CAN_ENC_TIME_VERSION = 1;
constexpr uint16_t CAN_ID_CLOCK_REQUEST = 0x107; // uint16 BE token + uint48 BE P4 微秒
constexpr uint16_t CAN_ID_CLOCK_REPLY = 0x108;   // token + uint48 BE S3 微秒
constexpr uint16_t CAN_ID_CLOCK_UPDATE = 0x109;  // BE token、响应相对请求偏移 (i16 us)、RTT (us)、年龄 (ms)
constexpr uint32_t CAN_ENC_REASSEMBLY_TIMEOUT_MS = 20;

// 磁编码器错误详情：三帧覆盖 21 路，每帧格式为 [seq][7 个 error code]。
constexpr uint16_t CAN_ID_ERROR_DETAIL_BASE = 0x1F0;
constexpr uint16_t CAN_ID_ERROR_DETAIL_LAST = 0x1F2;
constexpr uint8_t CAN_ERROR_DETAIL_FRAME_COUNT = 3;
constexpr uint8_t CAN_ERROR_DETAIL_CODES_PER_FRAME = 7;
constexpr uint8_t CAN_ERROR_DETAIL_DLC = 8;
constexpr uint32_t CAN_ERROR_REASSEMBLY_TIMEOUT_MS = 100;
constexpr uint32_t CAN_ERROR_TABLE_CLEAR_TIMEOUT_MS = 300;

// 触觉摘要：45字节三维力、15位模块有效位图和CRC16按[seq][7字节]拆成七帧。
constexpr uint16_t CAN_ID_TAC_SUMMARY_BASE = 0x240;
constexpr uint16_t CAN_ID_TAC_SUMMARY_LAST = 0x246;
constexpr uint8_t CAN_TAC_SUMMARY_FRAME_COUNT = 7;
constexpr uint8_t CAN_TAC_SUMMARY_PAYLOAD_PER_FRAME = 7;
constexpr uint8_t CAN_TAC_SUMMARY_DLC = 8;
constexpr uint32_t CAN_TAC_REASSEMBLY_TIMEOUT_MS = 80;
constexpr uint8_t CAN_TAC_SUMMARY_VALID_MASK_BYTES = 2;
constexpr uint8_t CAN_TAC_SUMMARY_CRC_BYTES = 2;
constexpr uint16_t CAN_TAC_SUMMARY_CRC_INPUT_BYTES =
    TACTILE_SUMMARY_BYTES + CAN_TAC_SUMMARY_VALID_MASK_BYTES;
constexpr uint16_t CAN_TAC_SUMMARY_PACKET_BYTES =
    CAN_TAC_SUMMARY_CRC_INPUT_BYTES + CAN_TAC_SUMMARY_CRC_BYTES;
constexpr uint16_t CAN_ID_TAC_ZERO_REQUEST = 0x247; // uint32 BE token
constexpr uint16_t CAN_ID_TAC_ZERO_RESULT = 0x248;  // token, attempted, verified (all BE)
constexpr uint16_t CAN_ID_TAC_TIME = 0x249;         // seq + uint48 BE S3 微秒 + 扩展 CRC16 低字节
constexpr uint16_t CAN_ID_TAC_RAW_DIAG = 0x3F0;

// 触觉全量：不完整批次超时后整批丢弃，禁止将不同 seq 的数据拼成一帧快照。
constexpr uint16_t CAN_ID_TAC_FULL_DUMP_BASE = 0x400;
constexpr uint8_t CAN_TAC_FULL_PAYLOAD_PER_FRAME = 7;
constexpr uint8_t CAN_TAC_FULL_DLC = 8;
constexpr uint16_t CAN_TAC_FULL_FRAME_COUNT =
    (TACTILE_FULL_BYTES + CAN_TAC_FULL_PAYLOAD_PER_FRAME - 1) / CAN_TAC_FULL_PAYLOAD_PER_FRAME;
constexpr uint16_t CAN_ID_TAC_FULL_DUMP_LAST = CAN_ID_TAC_FULL_DUMP_BASE + CAN_TAC_FULL_FRAME_COUNT - 1;
constexpr uint16_t CAN_TAC_FULL_FRAME_MASK_BYTES = (CAN_TAC_FULL_FRAME_COUNT + 7) / 8;
constexpr uint32_t CAN_TAC_FULL_REASSEMBLY_TIMEOUT_MS = 400;

#endif // P4_CONFIG_PROTOCOL_SENSOR_CAN_PROTOCOL_H
