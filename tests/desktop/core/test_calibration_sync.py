"""Exercise local import, reconnect and the passive scheduler without serial hardware."""
import json
import time
from unittest.mock import Mock

from _conftest_support import wait_operation
from _clock_helpers import stamp
from desktop.core import protocol as p
from desktop.core.calibration_snapshot import read_snapshot
from test_v8_restore import Ram, bundle


def load(hand, *joints):
    preview = hand.request_calibration_preview('module.json', json.dumps(bundle(*joints)).encode())
    assert wait_operation(hand, preview)['status'] == 'SUCCESS'
    assert wait_operation(hand, hand.request_calibration_import(preview.operation_id))['status'] == 'SUCCESS'


def connect(hand, monkeypatch):
    ram = Ram()
    ram.controller = hand._controller
    ram.state = state = ram.controller.current_state
    ram.controller.comm = ram
    ram._protocol_compatible = True
    state.has_product_fingerprint = True
    identity = bundle(0)['identity']
    state.product_fingerprint = dict(identity['product_fingerprint'], device_id=identity['device_id'],
                                     protocol_version=p.HOST_PROTOCOL_VERSION)
    stamp(state, 'system_status_last_rx_ts')
    monkeypatch.setattr(hand, 'is_comm_connected', lambda: True)
    monkeypatch.setattr(ram, 'disconnect', lambda: None, raising=False)
    hand._control_parameter_sync = 'APPLIED'
    return ram


def tick(hand):
    stamp(hand.get_current_state(), 'system_status_last_rx_ts')
    hand._schedule_calibration_sync()
    deadline = time.monotonic() + 3
    while hand._application_busy and time.monotonic() < deadline:
        time.sleep(.005)
    assert not hand._application_busy


def test_offline_replacements_coalesce_and_sync_once_on_compatible_connection(hand, monkeypatch):
    hand._sync_calibration = True
    monkeypatch.setattr(hand, 'is_comm_connected', lambda: False)
    load(hand, 0, 1)
    load(hand, 1)
    load(hand, 12)
    tick(hand)
    assert hand._calibration_sync.startswith('PENDING')
    assert hand._controller._calibration_sync_pending
    ram = connect(hand, monkeypatch)
    ram.manual = {0: (50, 1200)}
    hand._control_parameter_sync = 'PENDING'
    tick(hand)
    assert not ram.commands
    hand._control_parameter_sync = 'APPLIED'
    ram.state.control_enabled = True
    tick(hand)
    assert not ram.commands
    ram.state.control_enabled = False
    tick(hand)
    assert hand._calibration_sync.startswith('APPLIED'), hand._calibration_sync
    assert set(ram.manual) == {1, 12}
    assert not hand._controller._calibration_sync_pending
    first = list(ram.commands)
    tick(hand)
    assert ram.commands == first
    assert all(op == 'clear_manual_encoder_reference' or op[0] in ('manual_encoder_single', 'state_sync') for op in first)
    ram.controller.comm = None


def test_online_replacement_failure_is_not_retried_or_rolled_back(hand, monkeypatch):
    hand._sync_calibration = True
    ram = connect(hand, monkeypatch)
    load(hand, 1)
    assert not ram.commands
    ram.fault = 'reject'
    tick(hand)
    assert hand._calibration_sync.startswith('FAILED')
    assert read_snapshot(hand.calibration_snapshot_path)['fingers']['little']['J01']['manual']
    assert not hand.request_enable().accepted
    first = list(ram.commands)
    tick(hand)
    assert ram.commands == first
    ram.fault = None
    load(hand, 2)
    tick(hand)
    assert hand._calibration_sync.startswith('APPLIED') and set(ram.manual) == {2}
    ram.controller.comm = None


def test_stop_cancels_pending_without_reset_and_foreign_identity_never_writes(hand, monkeypatch):
    hand._sync_calibration = True
    ram = connect(hand, monkeypatch)
    load(hand, 1)
    hand.stop_motion()
    tick(hand)
    assert not ram.commands and hand._calibration_sync.startswith('PENDING')
    hand._estop_requested_at = 0
    ram.state.product_fingerprint['device_id'] = '0000123456789ABD'
    tick(hand)
    assert hand._calibration_sync.startswith('FAILED') and not ram.commands
    ram.controller.comm = None


def test_explicit_new_connection_after_disconnect_can_sync_but_never_resets_stop(hand, monkeypatch):
    hand._sync_calibration = True
    ram = connect(hand, monkeypatch)
    load(hand, 1)
    hand.stop_motion(source='disconnect P4')
    monkeypatch.setattr(hand._controller, 'initialize', Mock(return_value=True))
    assert hand.connect('SIMULATED')
    tick(hand)
    assert hand._calibration_sync.startswith('APPLIED'), hand._calibration_sync
    assert hand._estop_requested_at and set(ram.manual) == {1}
    assert all(op[0] in ('state_sync', 'manual_encoder_single') for op in ram.commands)
    ram.controller.comm = None
