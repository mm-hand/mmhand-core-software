"""Offline P4 RAM restore: decode actual V4 telemetry, never open a serial port."""
import struct
import time

import pytest

from desktop.core import core_logic, protocol as p
from desktop.core.angle_mapping import get_spec
from desktop.core.calibration_snapshot import (
    empty_snapshot, get_joint, joint_mask_for_motor_mask, pack_auto, seal_snapshot,
)
from desktop.core.communication.state_reducer import StateReducer
from desktop.core.host_calibration.config import joint_motors
from desktop.core.motor_mapping import motor_tendon_shorten_abs_sign
from desktop.paths import active_calibration_path


def bundle(*manual, auto=()):
    data = empty_snapshot({'device_id': '0000123456789ABC'})
    for j in manual:
        entry = get_joint(data, j, create=True)
        entry['manual'] = dict(min_raw=16000, max_raw=1616)  # crosses encoder zero
        if j in auto:
            low, high = get_spec(j).urdf_range_deg
            motors = list(joint_motors(j))
            entry['auto'] = pack_auto(j, dict(
                success=True, angleK=(high - low) / 2000, angleB=low,
                autoMinRaw=16001, autoMaxRaw=1615,
                manualReferenceCrc=p.manual_encoder_reference_entry_crc(j, 16000, 1616),
                tendonLutValid=True, tendonLutCount=3, tendonLutAngleStepDeg=(high - low) / 2,
                tendonLutMotor=(motors + [255])[:2],
                tendonLutMotorAbs=[[100, 1010, 900], [-280, -480, -979]],
            ))
    return seal_snapshot(data)


class Ram:
    """Model changed-Manual invalidation and success-only STATE_SYNC packets."""

    def __init__(self):
        self.controller = core_logic.HandController()
        self.controller.comm = self
        self.controller._applied_output_margins = (61, 707, 1200)
        self.state = self.controller.current_state
        self.reducer = StateReducer()
        self.manual, self.auto = {}, {}
        self.commands = []
        self.fault = None

    def send_command(self, cmd):
        self.commands.append(cmd)
        if cmd == 'clear_manual_encoder_reference':
            self.manual.clear()
            self.auto.clear()
        elif cmd[0] == 'manual_encoder_single':
            _, j, lo, hi = cmd
            assert lo != hi
            if self.manual.get(j) != (lo, hi):
                self.auto.pop(j, None)
            self.manual[j] = (lo, hi)
        elif cmd[0] == 'clear_calibration_scope':
            assert not cmd[1] & self.state.multi_turn_unknown_bitmap
            for j in list(self.auto):
                if joint_mask_for_motor_mask(cmd[1]) & (1 << j):
                    self.auto.pop(j)
        elif cmd[0] == 'calib_load_joint':
            result = cmd[1]
            self.auto[result['joint']] = result
        elif cmd[0] == 'state_sync':
            self.publish(cmd[1])
        else:
            assert cmd == 'stop'
        return True

    def wait_for_ack(self, code, timeout, *, received_after_monotonic):
        assert 0 < received_after_monotonic <= time.monotonic()
        if code == p.CMD_MANUAL_ENCODER_SINGLE:
            if self.fault == 'stop':
                self.controller.stop()
            if self.fault == 'reject':
                return code, 0, 1, time.time()
        return code, 0, p.PROTO_ACK_STATUS_OK, time.time()

    def publish(self, flags):
        assert flags & p.STATE_SYNC_MOTOR_ABS_LIMIT and flags & p.STATE_SYNC_MANUAL_REFERENCE
        pairs = [self.manual.get(j, (0, 0)) for j in range(p.ENCODER_COUNT)]
        mask = sum(1 << j for j in self.manual)
        crc = p.manual_encoder_reference_crc(*zip(*pairs)) if mask else 0
        auto = sum(1 << j for j in self.auto)
        body = struct.pack('>BIIIBIB', 4, mask, crc, 1, bool(mask), auto, bool(mask))
        body += b''.join(struct.pack('>HH', *pair) for pair in pairs)
        assert self.reducer._apply_manual_reference(None, self.state, body, 0, 0)
        limits = {}
        for j, result in self.auto.items():
            motors = joint_motors(j)
            for m, row in zip(motors, result['tendonLutMotorAbs']):
                low, high = (1200, 1200) if len(motors) == 2 else (61, 707)
                if motor_tendon_shorten_abs_sign(m) < 0:
                    low, high = high, low
                limits[m] = (min(row) - low, max(row) + high)
        final = flags & p.STATE_SYNC_JOINT_CALIBRATION
        if not (final and self.fault == 'missing limits'):
            body = struct.pack('>I', sum(1 << m for m in limits))
            body += b''.join(struct.pack('>ii', *limits.get(m, (0, 0))) for m in range(p.MOTOR_COUNT))
            assert self.reducer._apply_motor_abs_limit(None, self.state, body, 0, 0)
        if final:
            for j, result in self.auto.items():
                if self.fault == 'missing joint' and j == 0:
                    continue
                body = p.build_calib_load_joint_cmd(result)[3:-1] + bytes(13)
                assert self.reducer._apply_joint_calibration_snapshot(None, self.state, body, 0, 0)
                if self.fault == 'bad LUT':
                    self.state.joint_calib_results[j]['tendonLutMotorAbs'][0][1] += 1
                if self.fault == 'bad limits':
                    self.state.motor_abs_limit_min[joint_motors(j)[0]] += 1


def test_empty_p4_accepts_partial_manual_and_verifies_single_and_dual_luts():
    ram = Ram()
    ok, reason = ram.controller.load_calibration_snapshot(bundle(0, 1, 2, auto=(0, 1)), replace_mask=15)
    assert ok, reason
    assert set(ram.manual) == {0, 1, 2}
    assert set(ram.auto) == {0, 1}
    assert 'clear_manual_encoder_reference' not in ram.commands
    assert not active_calibration_path().exists()


def test_same_manual_clears_only_replaced_auto_and_cached_result():
    ram = Ram()
    load = ram.controller.load_calibration_snapshot
    assert load(bundle(0, 1, auto=(0, 1)))[0]
    ram.commands.clear()
    assert load(bundle(1), replace_mask=2)[0]
    assert [cmd[0] for cmd in ram.commands] == ['state_sync', 'clear_calibration_scope', 'state_sync']
    assert set(ram.auto) == {0}
    assert ram.state.joint_calib_results[1] is None
    assert ram.state.joint_calib_results[0]['success']


def test_removed_manual_rebuilds_complete_merged_bundle_not_local_file():
    ram = Ram()
    load = ram.controller.load_calibration_snapshot
    assert load(bundle(0, 1, auto=(0, 1)))[0]
    path = active_calibration_path()
    path.write_bytes(b'local calibration')
    assert load(bundle(0, auto=(0,)), replace_mask=2)[0]
    assert 'clear_manual_encoder_reference' in ram.commands
    assert set(ram.manual) == set(ram.auto) == {0}
    assert path.read_bytes() == b'local calibration'


def test_preserve_ram_only_outside_scope_even_when_old_auto_cannot_be_cleared_locally():
    ram = Ram()
    load = ram.controller.load_calibration_snapshot
    assert load(bundle(0, 1, auto=(0, 1)))[0]
    ram.commands.clear()
    ram.state.multi_turn_unknown_bitmap = (1 << p.MOTOR_COUNT) - 1
    ok, reason = load(bundle(1), replace_mask=2)
    assert not ok and 'RAM-only' in reason
    assert set(ram.auto) == {0, 1}
    assert all(cmd[0] == 'state_sync' for cmd in ram.commands)


@pytest.mark.parametrize('fault', ['missing joint', 'missing limits', 'bad LUT', 'bad limits'])
def test_readback_cannot_use_stale_or_wrong_data(monkeypatch, fault):
    ram = Ram()
    data = bundle(0, 1, auto=(0, 1))
    assert ram.controller.load_calibration_snapshot(data)[0]
    monkeypatch.setattr(core_logic, 'MANUAL_REFERENCE_ACK_TIMEOUT_S', .01)
    ram.fault = fault
    ok, reason = ram.controller.load_calibration_snapshot(data)
    assert not ok and 'readback' in reason


@pytest.mark.parametrize('fault', ['cancel', 'stop', 'reject'])
def test_interrupt_does_not_upload_remaining_joints(fault):
    ram = Ram()
    ram.fault = fault
    ok, _ = ram.controller.load_calibration_snapshot(
        bundle(0, 1, auto=(1,)), cancelled=lambda: fault == 'cancel' and bool(ram.manual))
    assert not ok and not ram.auto
    assert set(ram.manual) == {0}
