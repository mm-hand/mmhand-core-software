"""P4 already converted S3 channels. Never permute right-hand joints again."""
import time
from unittest.mock import Mock

import pytest

from _clock_helpers import stamp
from _conftest_support import make_hand, wait_operation
from desktop.core.angle_mapping import get_spec
from desktop.core.calibration_snapshot import (
    CalibrationSnapshotStore, _empty_v7_snapshot, atomic_write_snapshot, seal_snapshot, update_manual_snapshot,
)
from desktop.core.communication.feedback_history import TimestampedFeedbackHistory
from desktop.core.contact_calibration import initial_mappings, save_contact
from desktop.core.host_calibration.runtime import HostCalibrationIO
from desktop.core.host_calibration.config import joint_motors
from desktop.core.host_calibration.flow import selected_joints
from desktop.core.kinematics import JOINT_NAMES, model_angles_from_control, model_endpoints
from desktop.core.protocol import ControlMode, SERVO_TARGET_OWNER_CONTROL, SYSTEM_STATE_RUN_FEEDBACK, protocol_contract


@pytest.fixture
def right(monkeypatch, tmp_path):
    hand = make_hand(monkeypatch, tmp_path, hand_side='right')
    yield hand
    hand.close_application()


def test_joint_and_motor_only_calibration_selections_agree():
    pairs = [(0, 1), (2,), (3,), (4,), (5, 6), (7,), (8,), (9,),
             (10, 11), (12,), (13,), (14,), (15, 16), (17,), (18,), (19,),
             (20, 21), (22,), (23,), (24,), (25, 26)]
    for joint, motors in enumerate(pairs):
        assert joint_motors(joint) == motors
        for motor in motors:
            assert selected_joints(0, 1 << motor) == (joint,)


def test_feedback_and_status_follow_pinky_without_second_swap(right):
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
    assert (pinky['joint'], pinky['channel'], pinky['name']) == (0, 0, get_spec(0).joint_name)
    assert pinky['raw'] == 12000 and index['raw'] is None
    assert pinky['angle'] == state.encoders[0].current_angle_deg == snapshot['curves'][-1]['angles'][0]
    assert pinky['target'] == snapshot['curves'][-1]['targets'][0] == -18
    assert pinky['collision_detected'] and not index['collision_detected']
    assert pinky['feedback_control_status'] == 'ENABLED' and index['feedback_control_status'] == 'DISABLED'
    assert pinky['motors'] == [0, 1] and index['motors'] == [15, 16]
    assert snapshot['motors'][0]['joint'] == 0 and snapshot['motors'][15]['joint'] == 12
    assert snapshot['joints'][1]['encoder'] == 'FAULT'
    assert snapshot['adaptive_kp']['scale'][0] == 1.25
    assert (pinky['min'], pinky['max']) == get_spec(0).urdf_range_deg


def test_calibration_messages_match_p4_evidence(right, monkeypatch):
    state = right.current_state
    state.calibration_warning_bitmap = 1
    state.joint_calib_results[0] = {'assemblyWarningReason': 1}
    monkeypatch.setattr(right._calibration_workflow, 'last_diagnostic', lambda: (1, 1, 0, 0, 0, 0, 0, 1))
    calibration = right.application_snapshot()['calibration']
    assert 'J00:' in calibration['warning']['message']
    assert 'J00:' in calibration['warning']['event_detail']
    assert 'Affected: J00, M00' in calibration['diagnostic']['lines']


def test_pose_and_sparse_commands_reach_controller_in_p4_order(right, monkeypatch):
    send = Mock(return_value=True)
    monkeypatch.setattr(right._controller, 'send_target_angles_and_run_feedback', send)
    assert right.select_joints([0, 5, 20]).accepted
    assert not right.select_joints([-1]).accepted
    assert right.application_snapshot()['selected_joints'] == [0, 5, 20]
    mask = 1 | (1 << 5) | (1 << 20)
    right.current_state.active_joint_mask = mask
    values = list(range(21))
    assert wait_operation(right, right.request_pose(values))['status'] == 'SUCCESS'
    send.assert_called_once_with(values, live=True, joint_mask=mask)
    send.reset_mock()
    right.current_state.set_target_angles(values)
    operation = wait_operation(right, right.request_targets({0: -35}))
    assert operation['status'] == 'SUCCESS' and operation['scope'] == 'Joints 0x000001'
    send.assert_called_once_with([-35, *range(1, 21)], live=True, joint_mask=1)
    assert not right.request_pose(values, joint_mask=(1 << 21) | 1).accepted
    assert not right.request_pose(values, joint_mask=-1).accepted
    assert wait_operation(right, right.request_targets({12: 3}))['status'] == 'FAILED'
    assert send.call_count == 1


def test_capture_and_selected_calibration_use_physical_channel_zero(right, monkeypatch):
    writer = Mock(return_value=True)
    monkeypatch.setattr(right, 'set_manual_encoder_reference', writer)
    state = right.current_state
    for endpoint, value in [('min', 11000), ('max', 12000)]:
        state.encoders[0].raw_sensor = value
        saved = wait_operation(right, right.request_manual_capture(0, endpoint))
        assert saved['status'] == 'SUCCESS' and saved['scope'] == 'J00'
    assert writer.call_args.args == (0, 11000, 12000)
    rows = right.application_snapshot()['joints']
    assert rows[0]['manual_min'] == 11000 and rows[12]['manual_min'] is None
    right.select_joints([0])
    assert 'J00' in right.request_calibration().message
    state.manual_reference_valid_bitmap = 1
    state.manual_reference_min_raw[0], state.manual_reference_max_raw[0] = 11000, 12000
    start = Mock(return_value=False)
    monkeypatch.setattr(right, 'begin_calibration_workflow', start)
    wait_operation(right, right.request_calibration())
    start.assert_called_once_with(joint_mask=1, motor_mask=3)


def test_import_previews_and_submits_the_same_scope(right, monkeypatch):
    payload = dict(active_joint_mask=1, active_motor_mask=3)
    right._import_previews['token'] = dict(name='right.json', payload=payload)
    start = Mock(return_value=False)
    monkeypatch.setattr(right, 'begin_calibration_import', start)
    preview = right.application_snapshot()['import_preview']
    assert preview['joints'] == 1 and preview['motors'] == 3
    operation = wait_operation(right, right.request_calibration_import('token'))
    assert operation['scope'] == 'File joints 0x000001'
    start.assert_called_once_with(payload, 'right.json')


def test_same_device_old_s3_order_cannot_restore_manual_or_lut(right):
    controller = right._controller
    controller.comm = Mock()
    state = controller.current_state
    version, model, topology = protocol_contract('right')
    state.has_product_fingerprint = True
    state.product_fingerprint = dict(device_id='0000123456789ABC', protocol_version=version,
                                     schema_version=2, manual_scaled_mapping_version=5,
                                     control_model_crc=model, hardware_map_crc=topology)
    saved = dict(_empty_v7_snapshot(), **controller.calibration_data_identity)
    saved['product_fingerprint']['hardware_map_crc'] = protocol_contract('left')[2]
    saved['manual_reference_valid_bitmap'] = '0x1'
    saved['manual_reference_min_raw'][0], saved['manual_reference_max_raw'][0] = 1000, 5000
    saved = seal_snapshot(saved)
    for restore in (controller.restore_manual_references_from_snapshot, controller.load_calibration_snapshot):
        ok, reason = restore(saved)
        assert not ok and 'contract mismatch' in reason
    assert not controller.comm.mock_calls


def test_contact_keeps_p4_raw_values_validity_and_touch_order(right):
    history = TimestampedFeedbackHistory()
    right._controller.comm = Mock(feedback_history=history)
    cursor, _ = right.read_contact_feedback()
    raw = history.record('encoder_raw', 10, tuple(range(21)), 1, time.time())
    touch = history.record('tactile_summary', 11, tuple(range(45)), 2, time.time())
    cursor, (frame, summary) = right.read_contact_feedback(cursor)
    assert frame == raw
    assert raw.values[12] == 12 and raw.valid_mask == 1 and summary == touch
    assert right.read_contact_feedback(cursor) == (cursor, ())


def test_native_model_and_optional_fit_use_physical_control_limits(tmp_path):
    for end in (0, 1):
        angles = [get_spec(c).urdf_range_deg[end] for c in range(21)]
        assert model_angles_from_control(angles, 'right') == pytest.approx([model_endpoints(j)[end] for j in range(21)])
    path = tmp_path / 'right.mmcal.json'
    atomic_write_snapshot(path, _empty_v7_snapshot())
    update_manual_snapshot(path, valid_mask=1, min_raw=[1000] * 21, max_raw=[5000] * 21, updated_joint_mask=1)
    mappings = initial_mappings()
    fit = dict(names=JOINT_NAMES, joints=[0], k=[m['k'] for m in mappings], b=[m['b'] for m in mappings], origins={})
    endpoints = ((1000,) * 21, (5000,) * 21)
    save_contact(path, fit, endpoints=endpoints, hand_side='right')
    with pytest.raises(ValueError, match='Manual Min/Max'):
        save_contact(path, dict(fit, joints=[12]), endpoints=endpoints, hand_side='right')
    io = HostCalibrationIO(Mock(hand_side='right'), lambda: False, 1, 3, snapshot_store=CalibrationSnapshotStore(path))
    low, high = get_spec(0).urdf_range_deg
    assert io.contact_kb(0) == pytest.approx(((high - low) / 4000, low))
    assert io.contact_kb(12) is None
