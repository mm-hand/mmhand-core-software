"""One coordinate request; P4 owns hardware execution and per-motor outcomes."""

from _clock_helpers import stamp

import time
from unittest.mock import Mock, call

import pytest

from desktop.core import core_logic
from desktop.core.core_logic import HandController
from desktop.core.calibration_snapshot import (
    atomic_write_snapshot, auto_mask, empty_snapshot, get_joint, invalidate_calibration_snapshot_scope,
    manual_fields, read_snapshot,
)
from _bundle_helpers import add_auto
from desktop.core.protocol import (
    CMD_RESET,
    HOST_PROTOCOL_VERSION, PROTO_ACK_STATUS_QUEUED, STATE_SYNC_MULTITURN_STATE,
    SYSTEM_STATE_IDLE,
)


@pytest.fixture
def controller(monkeypatch):
    result = HandController()
    result.comm = Mock()
    result.comm.send_command.return_value = True
    state = result.current_state
    state.has_product_fingerprint = True
    state.product_fingerprint = {"device_id": "0000123456789ABC", "protocol_version": HOST_PROTOCOL_VERSION,
                                 "schema_version": 2, "feedback_mapping_version": 3, "hardware_map_crc": 7}
    state.has_system_status_data = state.has_servo_route_status = True
    state.system_state = SYSTEM_STATE_IDLE
    state.system_status_last_rx_ts = time.time()
    stamp(state, 'system_status_last_rx_ts')
    state.servo_online_bitmap = state.servo_route_controllable_bitmap = 7
    state.has_servo_rebase_zero_result = True
    state.servo_rebase_zero_result_token = 7
    state.has_servo_angle_data = True
    state.servo_feedback_p4_time_ms = 100
    result._invalidate_servo_rebase_zero_anchors = Mock()
    result._persist_multiturn_state = Mock(return_value=True)
    monkeypatch.setattr(core_logic, "invalidate_calibration_snapshot_scope", Mock())
    monkeypatch.setattr(core_logic, "SERVO_REBASE_ZERO_RESULT_TIMEOUT_S", 0)
    return result


def publish(controller, mask, success, *, token=None):
    state = controller.current_state
    state.system_status_last_rx_ts = time.time()
    stamp(state, 'system_status_last_rx_ts')
    token = state.servo_rebase_zero_result_token + 1 if token is None else token
    state.servo_rebase_zero_result_token = token
    state.servo_rebase_zero_success_mask = success
    state.servo_rebase_zero_failed_mask = mask & ~success
    state.servo_rebase_zero_result_last_rx_ts = time.time()
    stamp(state, 'servo_rebase_zero_result_last_rx_ts')
    state.servo_rebase_zero_result_p4_time_ms = token * 100
    state.servo_feedback_p4_time_ms = token * 100 + 1
    state.multi_turn_unknown_bitmap = mask & ~success
    return state


def scripted_ack(controller, successes):
    outcomes = iter(successes)
    command_name = "servo_rebase_zero"

    def ack(command, _timeout, received_after_monotonic):
        if command == CMD_RESET:
            return command, SYSTEM_STATE_IDLE, PROTO_ACK_STATUS_QUEUED, received_after_monotonic
        commands = [c.args[0] for c in controller.comm.send_command.call_args_list
                    if isinstance(c.args[0], tuple) and c.args[0][0] in (command_name, "motor_abs_zero")]
        mask = commands[-1][1]
        publish(controller, mask, next(outcomes))
        return command, SYSTEM_STATE_IDLE, PROTO_ACK_STATUS_QUEUED, received_after_monotonic

    controller.comm.wait_for_ack.side_effect = ack


@pytest.mark.parametrize("direct", [False, True])
def test_partial_result_is_reported_without_desktop_rewrite(controller, direct):
    scripted_ack(controller, [1, 2, 4])
    result = controller.zero_direct_motor_abs(7) if direct else controller.rebase_servo_abs_zero(7)
    command = "motor_abs_zero" if direct else "servo_rebase_zero"
    assert not result.ok and result.success_motor_mask == 1 and result.failed_motor_mask == 6
    assert result.result_token == 8
    assert controller.comm.send_command.call_args_list == [
        call((command, 7)),
    ]
    assert controller.get_servo_abs_zero_generations()[:3] == (1, 0, 0)
    assert controller._servo_rebase_zero_unresolved_mask == 0


def test_failed_subset_preserves_success_and_reports_remaining_motor(controller):
    scripted_ack(controller, [1, 0, 0])
    result = controller.rebase_servo_abs_zero(3)
    assert not result.ok and result.success_motor_mask == 1 and result.failed_motor_mask == 2
    assert result.result_token == 8 and "failed" in result.message and "M01" in result.message
    assert controller.comm.send_command.call_args_list == [
        call(("servo_rebase_zero", 3)),
    ]
    assert controller.get_servo_abs_zero_generations()[:2] == (1, 0)


@pytest.mark.parametrize("direct", [False, True])
def test_fresh_rejection_preserves_old_coordinates_without_retry(controller, direct):
    controller._multiturn_anchor_capture_blocked_mask = 2
    controller._multiturn_anchor_capture_pending_mask = 1
    controller.comm.wait_for_ack.side_effect = (
        lambda cmd, _timeout, received_after_monotonic: (cmd, SYSTEM_STATE_IDLE, 1, received_after_monotonic))
    result = controller.zero_direct_motor_abs(1) if direct else controller.rebase_servo_abs_zero(1)
    command = "motor_abs_zero" if direct else "servo_rebase_zero"
    assert not result.ok and "rejected" in result.message
    assert controller.comm.send_command.call_args_list == [call((command, 1))]
    assert controller._servo_rebase_zero_unresolved_mask == 0
    assert controller._multiturn_anchor_capture_blocked_mask == 2
    assert controller._multiturn_anchor_capture_pending_mask == 1
    controller._invalidate_servo_rebase_zero_anchors.assert_not_called()


@pytest.mark.parametrize("ack_kind", ["lost", "wrong_command", "old_timestamp"])
def test_unknown_result_queries_once_and_never_rewrites(controller, ack_kind):
    def ack(cmd, _timeout, received_after_monotonic):
        if ack_kind in ("lost", "old_timestamp"):  # Tracker filters pre-send ACKs.
            return None
        return (CMD_RESET if ack_kind == "wrong_command" else cmd,
                SYSTEM_STATE_IDLE, 1, received_after_monotonic - 1 if ack_kind == "old_timestamp" else received_after_monotonic)

    controller.comm.wait_for_ack.side_effect = ack
    result = controller.rebase_servo_abs_zero(3)
    assert not result.ok and controller._servo_rebase_zero_unresolved_mask == 3
    commands = controller.comm.send_command.call_args_list
    assert commands.count(call(("servo_rebase_zero", 3))) == 1
    assert commands.count(call(("state_sync", STATE_SYNC_MULTITURN_STATE))) == 1
    assert not controller.zero_direct_motor_abs(3).ok
    assert controller.comm.send_command.call_args_list.count(call(("servo_rebase_zero", 3))) == 1


def test_result_query_recovers_original_transaction_without_new_write(controller):
    controller.comm.wait_for_ack.return_value = None
    queries = 0

    def send(command):
        nonlocal queries
        if command == ("state_sync", STATE_SYNC_MULTITURN_STATE):
            queries += 1
            if queries == 1:
                publish(controller, 3, 3)
        return True

    controller.comm.send_command.side_effect = send
    assert controller.rebase_servo_abs_zero(3).ok
    assert queries == 1
    assert controller.comm.send_command.call_args_list.count(call(("servo_rebase_zero", 3))) == 1


@pytest.mark.parametrize("change", ["stop", "owner", "device", "connection"])
def test_cancellation_or_safety_change_after_result_prevents_next_write(controller, change):
    scripted_ack(controller, [1])
    capture = controller._service_servo_rebase_zero_capture

    def changed_capture(state):
        capture(state)
        if change == "stop":
            controller.stop()
        elif change == "owner":
            controller.current_state.servo_target_owner = 1
        elif change == "device":
            controller.current_state.product_fingerprint["device_id"] = "0000FEDCBA987654"
        else:
            controller._servo_abs_zero_connection_generation += 1

    controller._service_servo_rebase_zero_capture = changed_capture
    result = controller.rebase_servo_abs_zero(3)
    assert not result.ok and result.success_motor_mask == 1 and result.failed_motor_mask == 2
    commands = [c.args[0] for c in controller.comm.send_command.call_args_list
                if isinstance(c.args[0], tuple) and c.args[0][0] == "servo_rebase_zero"]
    assert commands == [("servo_rebase_zero", 3)]


def test_unsaved_success_blocks_retry_without_repeating_zero(controller):
    scripted_ack(controller, [1])
    controller._persist_multiturn_state.return_value = False
    result = controller.rebase_servo_abs_zero(3)
    assert not result.ok and result.success_motor_mask == 1 and "save unconfirmed" in result.message
    assert controller._servo_rebase_zero_capture_mask == 1
    controller.comm.send_command.assert_called_once_with(("servo_rebase_zero", 3))


@pytest.mark.parametrize("bad_result", ["old_token", "skipped_token", "missing_motor", "extra_motor", "old_rx"])
def test_unrelated_final_result_does_not_complete_or_allow_retry(controller, bad_result):
    def ack(cmd, _timeout, received_after_monotonic):
        state = publish(controller, 3, 3)
        if bad_result == "old_token":
            state.servo_rebase_zero_result_token = 7
        elif bad_result == "skipped_token":
            state.servo_rebase_zero_result_token = 9
        elif bad_result == "missing_motor":
            state.servo_rebase_zero_success_mask = 1
        elif bad_result == "extra_motor":
            state.servo_rebase_zero_success_mask = 7
        else:
            state.servo_rebase_zero_result_last_rx_ts = received_after_monotonic - 1
            stamp(state, 'servo_rebase_zero_result_last_rx_ts')
        return cmd, SYSTEM_STATE_IDLE, PROTO_ACK_STATUS_QUEUED, received_after_monotonic

    controller.comm.wait_for_ack.side_effect = ack
    assert not controller.rebase_servo_abs_zero(3).ok
    assert controller._servo_rebase_zero_unresolved_mask == 3
    assert controller.comm.send_command.call_args_list.count(call(("servo_rebase_zero", 3))) == 1


@pytest.mark.parametrize("command_name", ["servo_rebase_zero", "motor_abs_zero"])
@pytest.mark.parametrize("ending", ["stop", "caller_cancel", "timeout"])
def test_unknown_or_cancelled_write_invalidates_only_active_motor_and_its_auto(
    controller, monkeypatch, tmp_path, command_name, ending,
):
    identity = controller.calibration_data_identity
    snapshot = empty_snapshot(identity)
    snapshot['anchors'] = {'M00': 9000, 'M01': 8000, 'M02': 7000}
    add_auto(snapshot, 0, M00=[9000, 9100], M01=[8000, 7900])
    add_auto(snapshot, 1, M02=[7000, 7100])
    atomic_write_snapshot(controller.calibration_snapshot_path, snapshot)
    assert controller._multiturn_recovery_anchors(controller.current_state)[0] == 7

    foreign = tmp_path / 'other' / controller.calibration_snapshot_path.name
    other = dict(snapshot, identity=dict(snapshot['identity'], device_id='0000FEDCBA987654'))
    atomic_write_snapshot(foreign, other)
    original = foreign.read_bytes()
    monkeypatch.setattr(core_logic, "invalidate_calibration_snapshot_scope", invalidate_calibration_snapshot_scope)
    controller._invalidate_servo_rebase_zero_anchors = (
        HandController._invalidate_servo_rebase_zero_anchors.__get__(controller))
    cancelled = [False]

    def ack(cmd, _timeout, received_after_monotonic):
        if cmd != CMD_RESET:
            if ending == "stop":
                controller.stop()
            elif ending == "caller_cancel":
                cancelled[0] = True
        return cmd, SYSTEM_STATE_IDLE, PROTO_ACK_STATUS_QUEUED, received_after_monotonic

    controller.comm.wait_for_ack.side_effect = ack
    cancel_check = lambda: cancelled[0]
    if command_name == "motor_abs_zero":
        assert not controller.zero_direct_motor_abs(1, cancelled=cancel_check).ok
    else:
        assert not controller.rebase_servo_abs_zero(1, cancelled=cancel_check).ok
    assert controller._multiturn_recovery_anchors(controller.current_state)[0] == 6
    after = read_snapshot(controller.calibration_snapshot_path)
    assert after['anchors'] == {'M01': 8000, 'M02': 7000}
    assert auto_mask(after) == 1 << 1
    assert get_joint(after, 1) == get_joint(snapshot, 1)
    assert manual_fields(after) == manual_fields(snapshot)
    assert foreign.read_bytes() == original
    assert controller.comm.send_command.call_args_list.count(call((command_name, 1))) == 1


@pytest.mark.parametrize("command_name", ["servo_rebase_zero", "motor_abs_zero"])
def test_fresh_rejection_and_stop_preserve_unaccepted_anchor_and_prevent_retry(controller, command_name):
    controller._multiturn_anchor_capture_blocked_mask = 2
    controller._multiturn_anchor_capture_pending_mask = 1

    def ack(cmd, _timeout, received_after_monotonic):
        if cmd == CMD_RESET:
            return cmd, SYSTEM_STATE_IDLE, PROTO_ACK_STATUS_QUEUED, received_after_monotonic
        controller.stop()
        return cmd, SYSTEM_STATE_IDLE, 1, received_after_monotonic

    controller.comm.wait_for_ack.side_effect = ack
    if command_name == "motor_abs_zero":
        assert not controller.zero_direct_motor_abs(1).ok
    else:
        assert not controller.rebase_servo_abs_zero(1).ok
    assert controller._servo_rebase_zero_unresolved_mask == 0
    assert controller._multiturn_anchor_capture_blocked_mask == 2
    assert controller._multiturn_anchor_capture_pending_mask == 1
    controller._invalidate_servo_rebase_zero_anchors.assert_not_called()
    core_logic.invalidate_calibration_snapshot_scope.assert_not_called()
    assert controller.comm.send_command.call_args_list.count(call((command_name, 1))) == 1


@pytest.mark.parametrize("command_name", ["servo_rebase_zero", "motor_abs_zero"])
def test_changed_device_unknown_write_never_invalidates_new_device_anchors(controller, command_name):
    def ack(cmd, _timeout, received_after_monotonic):
        if cmd != CMD_RESET:
            controller.current_state.product_fingerprint["device_id"] = "0000FEDCBA987654"
        return cmd, SYSTEM_STATE_IDLE, PROTO_ACK_STATUS_QUEUED, received_after_monotonic

    controller.comm.wait_for_ack.side_effect = ack
    if command_name == "motor_abs_zero":
        assert not controller.zero_direct_motor_abs(1).ok
    else:
        assert not controller.rebase_servo_abs_zero(1).ok
    controller._invalidate_servo_rebase_zero_anchors.assert_not_called()
    core_logic.invalidate_calibration_snapshot_scope.assert_not_called()
