"""The desktop uses anatomical joint IDs; the controller and files use P4 channels."""
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from _clock_helpers import stamp
from _conftest_support import make_hand, wait_operation
from desktop.core.angle_mapping import get_spec
from desktop.core.calibration_snapshot import (
    CalibrationSnapshotStore, _empty_v7_snapshot, atomic_write_snapshot, update_manual_snapshot,
)
from desktop.core.communication.feedback_history import TimestampedFeedbackHistory
from desktop.core.contact_calibration import initial_mappings, save_contact
from desktop.core.host_calibration.runtime import HostCalibrationIO
from desktop.core.joint_order import display_joint_labels, joint_order, remap_mask
from desktop.core.kinematics import JOINT_NAMES, model_angles_from_control, model_endpoints
from desktop.core.protocol import ControlMode, SERVO_TARGET_OWNER_CONTROL, SYSTEM_STATE_RUN_FEEDBACK


@pytest.fixture
def right(monkeypatch, tmp_path):
    hand = make_hand(monkeypatch, tmp_path, hand_side='right')
    yield hand
    hand.close_application()


def test_finger_groups_and_masks_round_trip_without_reversing_joints():
    assert joint_order('left') == tuple(range(21))
    order = joint_order('right')
    assert [order[j:j+4] for j in range(0, 16, 4)] == [
        (12, 13, 14, 15), (8, 9, 10, 11), (4, 5, 6, 7), (0, 1, 2, 3)]
    assert order[16:] == (16, 17, 18, 19, 20)
    for joint, channel in enumerate(order):
        assert order[channel] == joint
        assert remap_mask(1 << joint, order) == 1 << channel


def test_feedback_and_status_follow_index_while_motor_ids_stay_physical(right):
    state = right.current_state
    state.has_sensor_data = state.has_encoder_health_status = state.has_active_scope_status = True
    state.control_enabled = True
    state.servo_target_owner = SERVO_TARGET_OWNER_CONTROL
    state.control_mode = ControlMode.JOINT_ANGLE.value
    state.system_state = SYSTEM_STATE_RUN_FEEDBACK
    state.encoder_mapped_p4_time_ms = state.p4_time_ms
    state.encoder_mapped_last_rx_ts = time.time()
    stamp(state, 'encoder_mapped_last_rx_ts')
    state.encoders[0].raw = 456
    state.encoders[0].angle_error = False
    state.encoders[0].target_angle_deg = -18
    state.active_joint_mask = state.feedback_collision_hold_bitmap = 1
    state.encoder_fault_bitmap = 2
    state.adaptive_kp_scale[0] = 1.25
    right._application_observe(state)
    snapshot = right.application_snapshot(include_curves=True)
    pinky, index = snapshot['joints'][0], snapshot['joints'][12]
    assert (index['joint'], index['channel'], index['name']) == (12, 0, get_spec(12).joint_name)
    assert index['raw'] == 12000 and pinky['raw'] is None
    assert index['angle'] == state.encoders[0].current_angle_deg == snapshot['curves'][-1]['angles'][12]
    assert index['target'] == snapshot['curves'][-1]['targets'][12] == -18
    assert index['collision_detected'] and not pinky['collision_detected']
    assert index['feedback_control_status'] == 'ENABLED' and pinky['feedback_control_status'] == 'DISABLED'
    assert index['motors'] == [0, 1] and pinky['motors'] == [15, 16]
    assert snapshot['motors'][0]['joint'] == 12 and snapshot['motors'][15]['joint'] == 0
    assert snapshot['joints'][13]['encoder'] == 'FAULT'
    assert snapshot['adaptive_kp']['scale'][12] == 1.25
    assert (index['min'], index['max']) == get_spec(0).urdf_range_deg


def test_calibration_messages_use_the_display_joint_but_keep_p4_evidence(right, monkeypatch):
    state = right.current_state
    state.calibration_warning_bitmap = 1
    state.joint_calib_results[0] = {'assemblyWarningReason': 1}
    monkeypatch.setattr(right._calibration_workflow, 'last_diagnostic', lambda: (1, 1, 0, 0, 0, 0, 0, 1))
    calibration = right.application_snapshot()['calibration']
    assert 'J12:' in calibration['warning']['message']
    assert 'J00:' in calibration['warning']['event_detail']
    assert 'Affected: J12, M00' in calibration['diagnostic']['lines']
    assert display_joint_labels('J00 J12 M00 J20', joint_order('right')) == 'J12 J00 M00 J20'


def test_pose_and_sparse_commands_reach_controller_in_p4_order(right, monkeypatch):
    send = Mock(return_value=True)
    monkeypatch.setattr(right._controller, 'send_target_angles_and_run_feedback', send)
    assert right.select_joints([12, 9, 20]).accepted
    assert not right.select_joints([-1]).accepted
    assert right.application_snapshot()['selected_joints'] == [9, 12, 20]
    mask = 1 | (1 << 5) | (1 << 20)
    right.current_state.active_joint_mask = mask
    values = list(range(21))
    assert wait_operation(right, right.request_pose(values))['status'] == 'SUCCESS'
    send.assert_called_once_with([*range(12, 16), *range(8, 12), *range(4, 8), *range(4), *range(16, 21)],
                                 live=True, joint_mask=mask)
    send.reset_mock()
    right.current_state.set_target_angles(values)
    operation = wait_operation(right, right.request_targets({12: -35}))
    assert operation['status'] == 'SUCCESS' and operation['scope'] == 'Joints 0x001000'
    send.assert_called_once_with([-35, *range(1, 21)], live=True, joint_mask=1)
    assert not right.request_pose(values, joint_mask=(1 << 21) | 1).accepted
    assert not right.request_pose(values, joint_mask=-1).accepted
    assert wait_operation(right, right.request_targets({0: 3}))['status'] == 'FAILED'
    assert send.call_count == 1


def test_capture_and_selected_calibration_use_physical_channel_zero(right, monkeypatch):
    writer = Mock(return_value=True)
    monkeypatch.setattr(right, 'set_manual_encoder_reference', writer)
    state = right.current_state
    for endpoint, value in [('min', 11000), ('max', 12000)]:
        state.encoders[0].raw_sensor = value
        saved = wait_operation(right, right.request_manual_capture(12, endpoint))
        assert saved['status'] == 'SUCCESS' and saved['scope'] == 'J12'
    assert writer.call_args.args == (0, 11000, 12000)
    rows = right.application_snapshot()['joints']
    assert rows[12]['manual_min'] == 11000 and rows[0]['manual_min'] is None
    right.select_joints([12])
    assert 'J12' in right.request_calibration().message
    state.manual_reference_valid_bitmap = 1
    state.manual_reference_min_raw[0], state.manual_reference_max_raw[0] = 11000, 12000
    start = Mock(return_value=False)
    monkeypatch.setattr(right, 'begin_calibration_workflow', start)
    wait_operation(right, right.request_calibration())
    start.assert_called_once_with(joint_mask=1, motor_mask=3)


def test_import_shows_logical_scope_but_submits_the_original_channels(right, monkeypatch):
    payload = dict(active_joint_mask=1, active_motor_mask=3)
    right._import_previews['token'] = dict(name='right.json', payload=payload)
    start = Mock(return_value=False)
    monkeypatch.setattr(right, 'begin_calibration_import', start)
    preview = right.application_snapshot()['import_preview']
    assert preview['joints'] == 1 << 12 and preview['motors'] == 3
    operation = wait_operation(right, right.request_calibration_import('token'))
    assert operation['scope'] == 'File joints 0x001000'
    start.assert_called_once_with(payload, 'right.json')


def test_calibration_feedback_reorders_raw_values_and_validity_not_history_or_touch(right):
    history = TimestampedFeedbackHistory()
    right._controller.comm = Mock(feedback_history=history)
    cursor, _ = right.read_contact_feedback()
    raw = history.record('encoder_raw', 10, tuple(range(21)), 1, time.time())
    touch = history.record('tactile_summary', 11, tuple(range(45)), 2, time.time())
    cursor, (frame, summary) = right.read_contact_feedback(cursor)
    assert frame.values[12] == 0 and frame.valid_mask == 1 << 12
    assert raw.values[12] == 12 and raw.valid_mask == 1 and summary == touch
    assert right.read_contact_feedback(cursor) == (cursor, ())


def test_native_model_and_optional_fit_use_physical_control_limits(tmp_path):
    for end in (0, 1):
        angles = [get_spec(c).urdf_range_deg[end] for c in joint_order('right')]
        assert model_angles_from_control(angles, 'right') == pytest.approx([model_endpoints(j)[end] for j in range(21)])
    path = tmp_path / 'right.mmcal.json'
    atomic_write_snapshot(path, _empty_v7_snapshot())
    update_manual_snapshot(path, valid_mask=1, min_raw=[1000] * 21, max_raw=[5000] * 21, updated_joint_mask=1)
    mappings = initial_mappings()
    fit = dict(names=JOINT_NAMES, joints=[12], k=[m['k'] for m in mappings], b=[m['b'] for m in mappings], origins={})
    endpoints = ((1000,) * 21, (5000,) * 21)
    save_contact(path, fit, endpoints=endpoints, hand_side='right')
    with pytest.raises(ValueError, match='Manual Min/Max'):
        save_contact(path, fit, endpoints=endpoints, hand_side='left')
    io = SimpleNamespace(hand_side='right', snapshot_store=CalibrationSnapshotStore(path), _contact_kb=None)
    low, high = get_spec(0).urdf_range_deg
    assert HostCalibrationIO.contact_kb(io, 0) == pytest.approx(((high - low) / 4000, low))
    assert HostCalibrationIO.contact_kb(io, 12) is None
