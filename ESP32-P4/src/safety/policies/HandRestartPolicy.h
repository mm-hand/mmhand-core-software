/** @file HandRestartPolicy.h
 * @brief 换手期间只允许无控制权、无待执行事务且反馈完整的空闲系统。
 */
#pragma once
#include "../../system/SystemRuntimeContext.h"
#include "../../system/rtos/SharedSafetyState.h"

namespace p4::safety {
bool handRestartSafe(SystemRuntimeContext* data);

// 只提交本次请求的结果，超时或 STOP 后的迟到回执无效。
inline void advanceHandRestart(SystemRuntimeContext* data, uint32_t token,
                               HandRestart from, HandRestart to)
{
    SharedSafetyGuard guard;
    if (data->handRestartToken == token && data->handRestart == from)
        sharedAtomicStore(&data->handRestart, to);
}
}
