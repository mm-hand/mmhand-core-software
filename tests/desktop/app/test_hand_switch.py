"""Offline checks for replacing the active hand without restarting the desktop."""
from unittest.mock import Mock, call

import pytest

from desktop.app import ui_runner
from desktop.core import application_actions, comm_layer, session_log
from desktop.core.calibration_snapshot import CalibrationSnapshotError
from desktop.core.hand_backend import HandBackend
from desktop.core.host_calibration.runtime import HostCalibrationIO, MOTOR_COUNT


@pytest.fixture
def session(tmp_path, monkeypatch):
    monkeypatch.setattr(comm_layer, 'list_ports', lambda: ())
    monkeypatch.setattr(application_actions, 'CURRENT_PATH', tmp_path / 'control_parameters.json')
    monkeypatch.setattr(application_actions, 'RUN_DATA_DIR', tmp_path / 'logs')
    monkeypatch.setattr(session_log, 'LOG_DIR', tmp_path / 'logs')
    monkeypatch.setattr(session_log, '_SESSION_LOG', session_log.SessionLog())
    monkeypatch.setattr(HandBackend, 'connect', Mock(side_effect=AssertionError('unexpected P4 connect')))
    monkeypatch.setattr(HandBackend, 'connect_tactile_serial', Mock(side_effect=AssertionError('unexpected S3 connect')))
    session_log.start_session_log(str(tmp_path / 'logs'))
    active = ui_runner._HandSession(HandBackend(), ros2_enabled=False)
    try:
        yield active
    finally:
        active.close()
        HandBackend.connect.assert_not_called()
        HandBackend.connect_tactile_serial.assert_not_called()


def test_switch_roundtrip_keeps_files_but_not_commands_or_drafts(session, monkeypatch, tmp_path):
    left = session.hand
    assert left.hand_side == 'left' and not left.hand_switch_blocker()
    monkeypatch.setattr(left, 'stop_motion', Mock())
    monkeypatch.setattr(left, 'shutdown', Mock())
    session.switch(left, 'left')
    assert session.hand is left
    left._manual_drafts[0] = (100, 200)
    left._import_previews['token'] = 'left only'
    default = left.control_parameter_snapshot()
    assert left.request_restore_control_defaults().accepted
    saved = left.control_parameter_snapshot()
    assert saved['revision'] == default['revision'] + 1
    assert left.calibration_snapshot_path == tmp_path / 'calibration_bundle.mmcal.json'
    left.calibration_snapshot_path.write_bytes(b'left only')
    session_log.log_session('TEST', 'left-only text')

    legacy = tmp_path / 'right' / 'calibration_bundle.mmcal.json'
    legacy.parent.mkdir(exist_ok=True)
    legacy.write_bytes(b'old S3 order')
    session.switch(left, 'right')
    right = session.hand
    assert right.hand_side == 'right' and not right.hand_switch_blocker()
    assert left.application_closed and not left._discovery_thread.is_alive()
    left.stop_motion.assert_not_called()
    left.shutdown.assert_not_called()
    assert not left.request_connect('COM-FAKE').accepted
    assert not left.request_save_control_parameters(default).accepted
    assert not left.request_restore_control_defaults().accepted
    assert right._replay_service.backend is right
    assert not right._manual_drafts and not right._import_previews
    assert right.control_parameter_snapshot() == default
    assert right._control_parameters.path == tmp_path / 'right' / 'control_parameters.json'
    assert right.run_data_dir == tmp_path / 'logs' / 'right'
    assert not any('left-only text' in line for line in right.log_since()['lines'])
    session_log.log_session('TEST', 'right-only text')
    path = tmp_path / 'right' / 'calibration_bundle.p4-joints.mmcal.json'
    assert right.calibration_snapshot_path == right._controller._multiturn_store.path == path
    assert not path.exists()
    assert right.calibration_storage_paths()['default'] == str(path)
    # A path override in the workflow would inadvertently bypass the P4 identity gate.
    with pytest.raises(CalibrationSnapshotError, match='device identity'):
        right._calibration_workflow._validate_device_identity({})
    io = HostCalibrationIO(right._controller, lambda: False, 1, 1)
    assert io.snapshot_store.path == path
    io._log_publish_targets(1, 1, [0] * MOTOR_COUNT, [0] * MOTOR_COUNT)
    assert io._publish_log_path.parent == tmp_path / 'right' / 'diag'
    with pytest.raises(RuntimeError, match='closed'):
        session.switch(left, 'left')
    assert session.hand is right
    session.switch(right, 'left')
    assert right.application_closed and session.hand is not left
    assert session.hand.control_parameter_snapshot() == saved
    assert session.hand.calibration_snapshot_path.read_bytes() == b'left only'
    assert legacy.read_bytes() == b'old S3 order'
    assert session.hand.run_data_dir == tmp_path / 'logs'
    assert not any('right-only text' in line for line in session.hand.log_since()['lines'])
    log, = right.run_data_dir.glob('session_*.log')
    assert 'right-only text' in log.read_text(encoding='utf-8')
    assert 'left-only text' not in log.read_text(encoding='utf-8')


@pytest.mark.parametrize('field, value', [
    ('_connected_at_monotonic', 1.0), ('_p4_reconnect_identity', ('unplugged',)),
    ('tactile_comm', Mock(is_connected=Mock(return_value=False))),
    ('_application_busy', 'pending'), ('_manual_transaction_active', True),
    ('_calibration_operation_id', 'calibrating'), ('_import_operation_id', 'loading'),
    ('_replay_motion_active', True), ('_ros2_output_armed', True),
])
def test_switch_rejected_while_link_or_operation_active(session, field, value, monkeypatch):
    hand = session.hand
    monkeypatch.setattr(hand, field, value)
    with pytest.raises(RuntimeError, match='Disconnect|Wait'):
        session.switch(hand, 'right')
    assert session.hand is hand and not hand.application_closed


def test_guard_rechecks_after_preparing_new_hand(session, monkeypatch):
    left = session.hand
    replacement = HandBackend(hand_side='right')

    def prepare(**_):
        left._application_busy = 'connection just submitted'
        return replacement

    monkeypatch.setattr(ui_runner, 'HandBackend', prepare)
    with pytest.raises(RuntimeError, match='Wait'):
        session.switch(left, 'right')
    assert session.hand is left and not left.application_closed
    assert replacement.application_closed and not replacement._discovery_thread.is_alive()


def test_invalid_side_or_storage_error_keeps_active_hand(session, monkeypatch):
    left = session.hand
    with pytest.raises(ValueError, match='Unknown hand'):
        session.switch(left, '../other')
    monkeypatch.setattr(ui_runner, 'HandBackend', Mock(side_effect=OSError('storage unavailable')))
    with pytest.raises(OSError, match='storage unavailable'):
        session.switch(left, 'right')
    assert session.hand is left and not left.hand_switch_blocker()


def test_ros_bridge_rebinds_only_after_old_bridge_stops(session, monkeypatch):
    old, new = Mock(), Mock()
    factory = Mock(side_effect=[old, new])
    monkeypatch.setattr(ui_runner, 'Ros2JointTargetBridge', factory)
    session._ros2_enabled = True
    session._start_bridge()
    left = session.hand
    session.switch(left, 'right')
    assert factory.call_args_list == [call(left), call(session.hand)]
    old.stop.assert_called_once()
    new.start.assert_called_once()
    new.stop.assert_not_called()
    session.close()
    new.stop.assert_called_once()
