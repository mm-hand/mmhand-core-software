/**
 * @file ProtocolContractPolicy.h
 * @brief 纯函数验证上位机与 P4 的协议和运动模型契约，不授予运动许可。
 */
#pragma once
#include "../../generated/ProductFingerprint.generated.h"
#include "../../generated/UpperProtocol.generated.h"

namespace p4::system {
inline bool protocolContractMatches(uint8_t version, uint32_t model, uint32_t topology,
                                    uint32_t boundTopology)
{
    static_assert(kProductHardwareMapCrc && kProductRightHardwareMapCrc &&
                  kProductHardwareMapCrc != kProductRightHardwareMapCrc);
    return version == kHostProtocolVersion && model == kProductControlModelCrc &&
           (topology == kProductHardwareMapCrc || topology == kProductRightHardwareMapCrc) &&
           (!boundTopology || boundTopology == topology);
}
}
