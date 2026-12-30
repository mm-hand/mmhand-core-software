/**
 * @file ProtocolContractPolicy.h
 * @brief 纯函数验证上位机与 P4 的协议和运动模型契约，不授予运动许可。
 */
#pragma once
#include "../../generated/ProductFingerprint.generated.h"
#include "../../generated/UpperProtocol.generated.h"

namespace p4::system {
inline bool handRestartMatches(uint64_t device, uint32_t bound, uint32_t boot,
                               uint64_t requestedDevice, uint32_t current,
                               uint32_t target, uint32_t requestedBoot)
{
    return device && boot && requestedDevice == device && requestedBoot == boot &&
           current == bound &&
           ((current == kProductHardwareMapCrc && target == kProductRightHardwareMapCrc) ||
            (current == kProductRightHardwareMapCrc && target == kProductHardwareMapCrc));
}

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
