"""Exercise P4 manual winding against a fake servo register, without hardware."""

import shutil
import subprocess
from pathlib import Path

from tools.precommit_checks import compiler_environment


SRC = Path(__file__).resolve().parents[2] / 'ESP32-P4/src'
SERVICE = (SRC / 'tasks/servo_bus/ServoBusService.cpp').read_text(encoding='utf-8')
DRIVER = (SRC / 'hal/servo/FeetechServoDriver.h').read_text(encoding='utf-8')


NATIVE = r'''
#include "data/ManualTightening.h"
#include "hal/servo/ServoValue.h"
#include "config/DimensionsConfig.h"
#include <cassert>

static unsigned locked, nowMs = 100, emergencies;
struct SharedSafetyGuard {
    SharedSafetyGuard() { assert(!locked); ++locked; }
    ~SharedSafetyGuard() { --locked; }
};
namespace p4::platform::time { unsigned monotonicMillis() { return nowMs; } }
namespace p4::runtime::wake { constexpr int kStateEvent = 1; }
constexpr int DIRECT_TARGET_APPLY_REJECTED = 3, kFeedbackStaleTimeoutMs = 100;
constexpr int SMS_STS_TORQUE_ENABLE = 40;
struct SystemRuntimeContext {
    ManualTightening manualTightening;
    unsigned direct_target_result_generation = 1, direct_target_request_generation = 1;
    unsigned direct_target_result_token = 71, direct_target_status = 2;
    unsigned direct_reject_reason = 0, multi_turn_unknown_bitmap = 0, emergency_stop_latched = 0;
    struct { void notify(int) { assert(!locked); } } systemStateWake;
    bool pending = true;
};
namespace p4::actuator {
    void clearPending(SystemRuntimeContext* d) { assert(!locked); d->pending = false; }
}
void requestEmergencyStop(SystemRuntimeContext*) { assert(!locked); ++emergencies; }
struct ParallelServoFeedbackCycle {
    bool reading = true;
    bool active() { return reading; }
    void abort() { assert(!locked); reading = false; }
};
struct ServoRoute { uint8_t servoId; };
struct ServoTargetBatch_t { unsigned directGeneration = 1, count = 1, directToken = 71; };
struct Driver {
    struct { bool online = true, absoluteReliable = true; int16_t load = 199; unsigned lastUpdate = 100; } fb;
    auto& getFeedback(uint8_t id) { assert(id == 7); return fb; }
    bool isFaulted(uint8_t) { return false; }
    bool _serial = true, _torqueDisabled[27] = {}, queued = true;
    void clearQueuedTargets() { assert(!locked); queued = false; }
    struct {
        int writes = 0, reads = 0, readback = 0, ack = 1;
        int EnableTorque(int id, int enable) {
            assert(!locked && id == 7 && !enable); ++writes; return ack;
        }
        int readByte(int id, int reg) {
            assert(!locked && id == 7 && reg == SMS_STS_TORQUE_ENABLE); ++reads; return readback;
        }
    } _sms;
    /* TORQUE */
} driver;
Driver* resolveMotorDriver(uint8_t motor, ServoRoute* route, bool requireControl) {
    assert(!locked && motor == 25 && !requireControl);
    route->servoId = 7;  // Deliberately different from M25.
    return &driver;
}
/* SERVICE */

int main() {
    constexpr unsigned mask = 1UL << 25;
    using M = ManualTightening;
    M policy;
    assert(!policy.accept(71, 71, 25, 0));
    policy.armed = true;
    assert(!policy.accept(71, 72, 25, 0));
    assert(policy.accept(UINT32_MAX, UINT32_MAX, 25, UINT32_MAX - 10));
    assert(policy.accept(UINT32_MAX, 1, 25, 10));
    assert(!policy.accept(UINT32_MAX, 1, 25, 12));
    assert(!policy.accept(UINT32_MAX, 2, 26, 12));
    assert(!policy.accept(11, 2, 25, 12));
    assert(!policy.accept(UINT32_MAX, 2, 25, 210));
    policy.check(210, true, 0);
    assert(policy.reason == M::Aborted);

    for (int scenario = 0; scenario < 12; ++scenario) {
        SystemRuntimeContext d;
        auto& m = d.manualTightening;
        ParallelServoFeedbackCycle cycle;
        ServoTargetBatch_t batch;
        driver = {}; emergencies = 0; nowMs = 100;
        assert(manualBatchAllowed(&d, batch, 3));  // Ordinary DIRECT is unaffected.
        m.armed = true;
        assert(m.accept(71, 71, 25, nowMs));
        assert(!m.requestOff(72, 25) && !m.requestOff(71, 26));
        assert(manualBatchAllowed(&d, batch, mask));
        assert(!manualBatchAllowed(&d, batch, mask | 1));
        assert(!manualBatchAllowed(&d, {1, 1, 70}, mask));
        serviceManualCut(&d, cycle);
        assert(!m.reason && !driver._sms.writes && d.pending && cycle.active());
        int expected = M::Aborted;
        switch (scenario) {
        case 0: driver.fb.load = 200; expected = M::Load; break;
        case 1: driver.fb.load = -200; expected = M::Load; break;
        case 2: driver.fb.load = 1024 + 200; expected = M::Load; break;
        case 3: assert(m.requestOff(71, 25)); expected = M::Requested; break;
        case 4: nowMs += 200; driver.fb.lastUpdate = nowMs; break;
        case 5: nowMs += 100; break;
        case 6: driver.fb.absoluteReliable = false; break;
        case 7: d.direct_target_status = DIRECT_TARGET_APPLY_REJECTED; break;
        case 8: nowMs += 12000; m.lastCommandMs = driver.fb.lastUpdate = nowMs; break;
        case 9: driver.fb.load = 201; driver._sms.readback = 1; expected = M::Failed; break;
        case 10: driver.fb.load = 201; driver._sms.readback = -1; expected = M::Failed; break;
        case 11: driver.fb.load = 201; driver._sms.ack = 0; expected = M::Load; break;
        }
        serviceManualCut(&d, cycle);
        assert(m.result == expected && m.reportPending && !d.pending && !driver.queued && !cycle.active());
        assert(emergencies == (expected == M::Failed));
        assert(driver._sms.reads == (expected == M::Failed ? 3 : 1));
        if (expected != M::Failed) assert(driver._torqueDisabled[7]);
        assert(!manualBatchAllowed(&d, batch, mask));
        driver.fb.load = 0;
        assert(!m.accept(71, 72, 25, nowMs));
        m.reportPending = false;
        assert(m.requestOff(71, 25) && m.reportPending && m.result == expected);
        serviceManualCut(&d, cycle);
        assert(driver._sms.writes == driver._sms.reads && driver._sms.writes == (expected == M::Failed ? 3 : 1));
        m.active = false;
        assert(!m.accept(99, 99, 25, nowMs));
        m.armed = true;
        assert(!m.accept(99, 99, 25, nowMs));
        m.reportPending = false;
        assert(!m.accept(71, 71, 25, nowMs));
        assert(m.accept(99, 99, 25, nowMs) && !m.result && !m.reason);
        assert(!m.requestOff(71, 25));
    }
}
'''


def test_manual_torque_cut(tmp_path):
    env = compiler_environment()
    compiler = next((path for name in ('g++', 'clang++', 'cl')
                     if (path := shutil.which(name, path=env.get('PATH')))), None)
    assert compiler is not None
    source, exe = tmp_path / 'cut.cpp', tmp_path / 'cut.exe'
    torque = DRIVER[DRIVER.index('bool setTorqueEnabled('):DRIVER.index('\n    }', DRIVER.index('bool cutTorqueVerified(')) + 6]
    service = SERVICE[SERVICE.index('static void serviceManualCut('):SERVICE.index('/**', SERVICE.index('static bool manualBatchAllowed('))]
    source.write_text(NATIVE.replace('/* TORQUE */', torque).replace('/* SERVICE */', service), encoding='utf-8')
    if Path(compiler).stem.lower() == 'cl':
        args = ['/std:c++17', '/EHsc', '/utf-8', f'/I{SRC}', str(source), f'/Fe{exe}']
    else:
        args = ['-std=c++17', f'-I{SRC}', str(source), '-o', str(exe)]
    subprocess.run([compiler, *args], check=True, cwd=tmp_path, env=env, timeout=120)
    subprocess.run([exe], check=True, cwd=tmp_path, env=env, timeout=10)


def test_cut_precedes_target_consumption_and_rechecks_before_sync_write():
    collect = SERVICE.index('runtime.feedbackCycle.collect(')
    check = SERVICE.index('serviceManualCut(sharedData,', collect)
    assert collect < check < SERVICE.index('p4::actuator::receiveLatest(', collect)
    stage = SERVICE.index('->setTarget(')
    assert SERVICE.index('!manualBatchAllowed(') < stage
    assert stage < SERVICE.index('!manualBatchAllowed(', stage) < SERVICE.index('->syncWriteAll()', stage)
