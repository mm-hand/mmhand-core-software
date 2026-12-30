/**
 * @file HostCommService.h
 * @brief 声明上位机协议收发服务的运行入口。
 * @details Task 层只提供调度入口，协议解析、命令路由和遥测节奏由该服务维护。
 */
#ifndef P4_TASKS_HOST_COMM_HOST_COMM_SERVICE_H
#define P4_TASKS_HOST_COMM_HOST_COMM_SERVICE_H

#include <stdint.h>
#include <stddef.h>

struct SystemRuntimeContext;

/** 区分 RX 事件快速路径和 5 ms 遥测维护周期。 */
struct HostCommStepRequest {
    uint32_t wakeReasons; ///< TaskSignal 合并后的 kHost* 原因位。
    bool periodicDue;     ///< true 时发送遥测并推进持久化结果等周期事务。
};

/** 初始化上位机通信服务的协议状态；不进入任务循环。 */
bool initHostCommService(SystemRuntimeContext* sharedData);

/** 处理一轮收包、命令分发和遥测发布。 */
bool stepHostCommService(SystemRuntimeContext* sharedData,
                         uint32_t nowMs,
                         const HostCommStepRequest& request);

/**
 * 请求上行服务补发指定静态状态。
 *
 * 该接口只设置 HostCommTask 私有的待发送位图，不直接写串口，避免命令分发
 * 阻塞在多包标定快照发送上。位定义由唯一协议 schema 的 STATE_SYNC_* 给出。
 */
void requestHostStateSync(uint32_t syncMask);
void beginHandRestart(SystemRuntimeContext* data, const uint8_t* frame, size_t length);

/**
 * 打开、续订或关闭 Task Runtime 诊断流。
 * 重复打开只更新独立诊断租约，不能重置正在发送的七包窗口。
 */
void setHostTaskDiagSubscribed(bool subscribed, uint32_t nowMs);

/** 打开或关闭同周期目标/反馈控制跟踪流。 */
void setHostControlTraceSubscribed(bool subscribed, uint8_t divisor = 5);

#endif // P4_TASKS_HOST_COMM_HOST_COMM_SERVICE_H
