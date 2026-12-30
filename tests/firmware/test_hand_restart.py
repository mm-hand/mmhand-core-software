"""Exercise the P4 restart contract without a serial port or a device."""

import shutil
import subprocess
from pathlib import Path

from desktop.core.protocol import HandBinding, build_hand_restart_cmd

P4 = Path(__file__).resolve().parents[2] / "ESP32-P4/src"
HOST = P4 / "tasks/host_comm"


def test_restart_identity_and_idle_gate(tmp_path: Path) -> None:
    compiler = shutil.which("g++") or shutil.which("clang++") or shutil.which("cl")
    assert compiler, "A native C++17 compiler is required"
    binding = HandBinding("123456780000002A", 0xCC2DB96D, 7)
    frame = build_hand_restart_cmd(binding, "right")
    source = tmp_path / "restart.cpp"
    source.write_text(
        r'''
#include <cassert>
#include "safety/policies/ProtocolContractPolicy.h"
#include "tasks/host_comm/HostFrameReader.h"
#include "tasks/host_comm/HostProtocolCodec.h"
#include "data/ActuatorTypes.h"
#include "data/SystemTypes.h"

// Substitute only the RTOS channels, clock, lock and fault sampling.
#define P4_RUNTIME_CHANNELS_INTER_TASK_CHANNELS_H
struct Queue {
    bool busy = false;
    bool valid() const { return true; }
    bool pending() const { return busy; }
};
struct InterTaskChannels { Queue stateEventQueue, servoTargetQueue, tactileZeroRequests, tactileZeroResults; };
#define SHARED_SAFETY_STATE_H
struct SharedSafetyGuard {};
template<class T> void sharedAtomicStore(volatile T* dst, T v) { *dst = v; }
#define P4_PLATFORM_TIME_CLOCK_H
namespace p4::platform::time { uint32_t monotonicMillis() { return 1500; } }
#include "safety/policies/HandRestartPolicy.cpp"
uint32_t p4::safety::collectSystemFaults(SystemRuntimeContext*) { return SYSTEM_FAULT_MULTITURN_UNKNOWN; }

int main() {
    using namespace p4::host;
    using namespace p4::safety;
    using p4::system::handRestartMatches;
    constexpr uint64_t id = 0x123456780000002AULL;
    constexpr uint32_t L = kProductHardwareMapCrc, R = kProductRightHardwareMapCrc;
    HostFrameReader reader;
    uint8_t wire[] = {FRAME};
    uint8_t out[21];
    size_t len = 0;
    for (auto byte : wire) reader.push(byte);
    assert(reader.pop(out, sizeof(out), &len) && !reader.pending());
    assert(len == sizeof(out) && out[0] == CMD_HAND_RESTART);
    assert(handRestartMatches(id, L, 7, uint64_t(readU32BigEndian(out+1)) << 32 | readU32BigEndian(out+5),
                              readU32BigEndian(out+9), readU32BigEndian(out+13), readU32BigEndian(out+17)));
    assert(handRestartMatches(id, R, 7, id, R, L, 7));
    assert(!handRestartMatches(id, L, 7, 42, L, R, 7));
    assert(!handRestartMatches(0, L, 7, 0, L, R, 7));
    assert(!handRestartMatches(id, L, 7, id, L, R, 6));
    assert(!handRestartMatches(id, L, 0, id, L, R, 0));
    assert(!handRestartMatches(id, 0, 7, id, 0, R, 7));
    assert(!handRestartMatches(id, L, 7, id, R, L, 7));
    assert(!handRestartMatches(id, L, 7, id, L, L, 7));
    assert(!handRestartMatches(id, L, 7, id, L, R ^ 1, 7));
    ProtocolFrameRejectReason reason;
    reader.push(0);
    reader.push(PROTOCOL_HEADER);
    assert(!reader.pop(out, sizeof(out), &len) && reader.pending());
    assert(reader.takeRejectReason(&reason) && reason == ProtocolFrameRejectReason::InvalidHeader);

    SystemRuntimeContext data{};
    data.host_rx_heartbeat_ms = 500;
    data.servo_route_valid_bitmap = data.servo_route_controllable_bitmap = data.servo_online_bitmap = (1UL << SERVO_TOTAL_NUM) - 1;
    for (int state = 0; state < 256; ++state) {
        data.system_state = state;
        assert(handRestartSafe(&data) == (state == SYSTEM_STATE_IDLE || state == SYSTEM_STATE_READY ||
            state == SYSTEM_STATE_UNCONTROLLABLE || state == SYSTEM_STATE_JOINT_BEYOND_WORKSPACE));
    }
    data.system_state = SYSTEM_STATE_IDLE;
    auto rejects = [&](auto& field, auto value) {
        auto old = field;
        field = value;
        assert(!handRestartSafe(&data));
        field = old;
    };
    rejects(data.host_rx_heartbeat_ms, 499);
    rejects(data.control_enabled, 1);
    rejects(data.emergency_stop_latched, 1);
    rejects(data.servo_target_owner, SERVO_TARGET_OWNER_CONTROL);
    rejects(data.servoTargetQueue.busy, true);
    rejects(data.stateEventQueue.busy, true);
    rejects(data.manualTightening.active, true);
    rejects(data.servo_rebase_zero_request_token, 1);
    rejects(data.servo_recovery_pending_bitmap, 1);
    rejects(data.system_fault_bitmap, SYSTEM_FAULT_CAN_OFFLINE);
    rejects(data.servo_route_scan_state, 1);
    rejects(data.servo_route_controllable_bitmap, 1);
    rejects(data.servo_online_bitmap, 1);
    assert(handRestartSafe(&data));
    data.handRestart = HandRestart::Verify;
    data.handRestartToken = 3;
    advanceHandRestart(&data, 2, HandRestart::Verify, HandRestart::Verified);
    assert(data.handRestart == HandRestart::Verify);
    advanceHandRestart(&data, 3, HandRestart::Verify, HandRestart::Failed);
    advanceHandRestart(&data, 3, HandRestart::Verify, HandRestart::Verified);
    assert(data.handRestart == HandRestart::Failed);
}
'''.replace("{FRAME}", "{" + ",".join(map(str, frame)) + "}"), encoding="utf-8")
    exe = tmp_path / "restart.exe"
    sources = [source, HOST / "HostFrameReader.cpp", HOST / "HostProtocolCodec.cpp",
               P4 / "safety/policies/HostLeaseSafetyPolicy.cpp"]
    if Path(compiler).stem.lower() == "cl":
        args = ["/std:c++17", "/EHsc", "/utf-8", f"/I{P4}", *sources, f"/Fe{exe}"]
    else:
        args = ["-std=c++17", f"-I{P4}", *sources, "-o", exe]
    subprocess.run([compiler, *args], check=True, cwd=tmp_path)
    subprocess.run([exe], check=True, cwd=tmp_path)


def test_stop_preempts_restart_and_ack_is_not_replayed() -> None:
    dispatcher = (HOST / "HostCommandDispatcher.cpp").read_text(encoding="utf-8")
    service = (HOST / "HostCommService.cpp").read_text(encoding="utf-8")
    ack = (HOST / "HostAckPublisher.cpp").read_text(encoding="utf-8")
    assert "!= HandRestart::Idle && cmd != CMD_STOP" in dispatcher
    assert "writeProtoAckPacket(CMD_HAND_RESTART, state, PROTO_ACK_STATUS_OK)" in ack
    assert "restart.okAttempted = true;" in service
    assert service.index("HostSerialPort::drained()") < service.index("writeHandRestartOk(")
    assert service.index("now - restart.drainedMs >= 200") < service.index("restartPlatform()")
    assert service.index("sendHandBindingPacket(topology)") < service.index("!topology || sendProductFingerprintPacket(topology)")
