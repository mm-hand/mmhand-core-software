"""Guidance preserves evidence and never mistakes event history for live truth."""
import json
from pathlib import Path

import pytest

from desktop.core.data_models import HandModel
from desktop.core.safety_rules import safety_rule_table
from desktop.core.user_issues import (
    IssueMessage, guidance, host_issue, issue_text, operation_issue, rule_issue, snapshot_issues,
)


@pytest.mark.parametrize("message", [
    "servo ABS rebase partly completed; failed: M14,M17; new trusted feedback/JSON save unconfirmed",
    "servo ABS rebase failed: M14,M17",
])
def test_zero_failure_identifies_motors_even_when_save_is_pending(message):
    issue = operation_issue(message)
    assert issue.code == "HOST_ABS_REBASE_FAILED"
    assert "M14" in issue.text() and "M17" in issue.text()
    assert issue.details["original_message"] == message


def test_servo_config_log_is_keyed_by_channel_bus_and_session():
    from desktop.core.comm_layer import LowerComputerComm
    comm = LowerComputerComm("")
    comm._firmware_text_buffer.extend(
        b"[SERVO CONFIG FAILED] M17 bus=0 gen=2 reg=33 actual=1 expected=0 attempts=3/3")
    comm._flush_firmware_log_text()
    assert comm.servo_config_errors[17] == (0, 2, "reg=33 actual=1 expected=0 attempts=3/3")


def test_verified_servo_changes_are_scoped_to_bus_and_session():
    from desktop.core.comm_layer import LowerComputerComm
    comm = LowerComputerComm("")
    for gen, reg in ((1, 33), (2, 21), (2, 28)):
        comm._firmware_text_buffer.extend(
            f"[SERVO CONFIG] M17 bus=0 gen={gen} reg={reg} 16->32".encode())
        comm._flush_firmware_log_text()
    assert comm.servo_config_changes[17] == (0, 2, "21:16->32, 28:16->32")


def test_live_servo_config_failure_preserves_register_evidence():
    state = HandModel()
    state.has_servo_online_status = True
    state.servo_online_bitmap = 1 << 17
    state.servo_online_check[17] = 4
    state.servo_online_generation[17] = 2
    state.servo_route_bus[17] = 0
    snapshot = {'servo_config_errors': {17: (0, 2, 'reg=33 actual=1 expected=0 attempts=3/3')}}
    issue = snapshot_issues(state, snapshot, fresh=True)[0]
    assert issue['scope'] == 'M17' and 'reg=33' in issue['detail']
    state.servo_online_generation[17] = 3
    assert 'reg=33' not in snapshot_issues(state, snapshot, fresh=True)[0]['detail']
    state.servo_online_check[17] = 1
    assert not snapshot_issues(state, snapshot, fresh=True)


def test_every_active_rule_has_plain_english_actionable_guidance():
    table = safety_rule_table()
    assert len(table) == 73
    assert set(guidance()['rules']) == {str(i) for i in table}
    for rule_id in table:
        issue = rule_issue(rule_id)
        assert issue.title and issue.impact and 1 <= len(issue.steps) <= 3
        assert all(step.strip() for step in issue.steps)
        assert issue.code == table[rule_id]['code']
        assert issue.details['rule_id'] == rule_id
        assert issue.status == 'History'


def test_all_host_calibration_diagnostics_have_guidance():
    from desktop.core.calibration_diagnostics import CALIBRATION_DIAGNOSTICS
    assert {f'HOST_CALIB_{r}' for r in CALIBRATION_DIAGNOSTICS} <= set(guidance()['host'])
    for reason in CALIBRATION_DIAGNOSTICS:
        issue = operation_issue('raw calibration evidence', diagnostic_reason=reason)
        assert issue.code == f'HOST_CALIB_{reason}'
        assert 1 <= len(issue.steps) <= 3
    assert 'timed out' in operation_issue('', diagnostic_reason=39).title
    assert 'exchange' in operation_issue('', diagnostic_reason=34).title


def test_unknown_failure_does_not_claim_a_physical_cause_or_encourage_blind_retry():
    message = 'servo rebase rejected: status=142'
    issue = operation_issue(message)
    assert issue.code == 'HOST_ACTION_FAILED'
    assert issue.details['original_message'] == message
    assert 'Please try again' not in issue.text()
    # A suggestion to check a latch is not confirmation of a latch.
    assert operation_issue('Check the P4 rejection reason; clear a latched STOP explicitly with Clear Faults.').code == 'HOST_ACTION_FAILED'


def test_explicit_stop_rejection_uses_the_rule_guidance():
    issue = operation_issue(IssueMessage('F1 rejected status=9', 'ACT-1005'))
    assert issue.code == 'ACT-1005'
    assert 'clear of obstacles' in issue.text() and 'Retry the action' in issue.text()
    assert issue.details['original_message'] == 'F1 rejected status=9'
    assert operation_issue(IssueMessage('reason=3', 'ROP-3403')).code == 'ROP-3403'


@pytest.mark.parametrize('message,code', [
    ('servo ABS rebase failed: M00', 'HOST_ABS_REBASE_FAILED'),
    ('selected servo feedback recovery failed: offline=0x20', 'HOST_FEEDBACK_RECOVERY_FAILED'),
    ('servo ABS rebase result timed out; original transaction remains unresolved', 'HOST_RESULT_UNKNOWN'),
    ('servo ABS rebase partly completed', 'HOST_RESULT_PARTIAL'),
    ('Tactile force zeroing failed: P4 did not acknowledge tactile zeroing', 'HOST_TACTILE_ZERO_NO_ACK'),
    ('Tactile force zeroing failed: No tactile zeroing result from S3', 'HOST_TACTILE_ZERO_NO_RESULT'),
])
def test_known_operation_outcomes_remain_distinct(message, code):
    assert operation_issue(message).code == code


@pytest.mark.parametrize('message', [
    'No online, routable motors to initialize. Check the motor buses.',
    'Motors are online but their configuration check has not finished. Check the motor bus and retry.',
    'selected motor offline, unroutable or Turn Unknown',
    'selected motor firmware/configuration check has not passed',
    'waiting for logical ABS and routes',
    'Motor scope setup failed',
])
def test_motor_readiness_rejections_keep_a_specific_explanation(message):
    issue = operation_issue(message)
    assert issue.code == 'HOST_MOTORS_NOT_READY'
    assert issue.severity == 'Blocking' and 1 <= len(issue.steps) <= 3


def test_snapshots_coalesce_related_motors_and_keep_history_separate():
    state = HandModel(active_motor_mask=3, servo_online_bitmap=0)
    state.safety_event_history = [dict(rule_id=1008, motor_channel=0, sequence=12)]
    issues = snapshot_issues(state, {}, fresh=True)
    assert len(issues) == 2
    current, historical = issues
    assert current['scope'] == 'M00, M01' and current['count'] == 2
    assert len(current['details']['evidence']) == 2
    assert historical['status'] == 'History'
    state.servo_online_bitmap = 3
    issues = snapshot_issues(state, {}, fresh=True)
    assert len(issues) == 1 and issues[0]['status'] == 'History'
    # Stale data is not proof of recovery; event evidence remains available.
    assert snapshot_issues(state, {}, fresh=False)[0]['status'] == 'History'


def test_selected_motors_are_checked_even_outside_active_motion_scope():
    issues = snapshot_issues(HandModel(), {'selected_motors': [26]}, fresh=True)
    assert issues[0]['scope'] == 'M26'


def test_coalescing_keeps_the_most_severe_rule_and_all_evidence():
    state = HandModel()
    state.safety_event_history = [dict(rule_id=1001, motor_channel=0),
                                  dict(rule_id=2002, motor_channel=1)]
    issue = snapshot_issues(state, {}, fresh=True)[0]
    assert issue['severity'] == 'Emergency' and issue['code'] == 'CTL-2002'
    assert issue['count'] == 2 and len(issue['details']['evidence']) == 2


def test_assembly_current_issue_requires_a_valid_result_and_p4_warning_bits():
    state = HandModel()
    state.joint_calib_results[1] = dict(success=True, assemblyWarningReason=1)
    assert not snapshot_issues(state, {}, fresh=True)
    state.auto_calibration_valid_bitmap = 2
    issues = snapshot_issues(state, {}, fresh=True)
    assert issues[0]['code'] == 'CAW-4101'
    state.joint_calib_results[1] = dict(success=True, assemblyWarningReason=0,
        autoMinOffsetCounts=5000, autoMaxShortfallCounts=5000)
    assert not snapshot_issues(state, {}, fresh=True)


def test_safety_catalog_reserves_history_ids_without_runtime_definitions():
    path = Path(__file__).resolve().parents[3] / 'desktop/resources/config/safety_rules.archive.json'
    archive = json.loads(path.read_text())['rules']
    assert len(archive) == 30 and len({r['rule_id'] for r in archive}) == 30
    assert not ({r['rule_id'] for r in archive} & set(safety_rule_table()))
    for item in archive:
        assert rule_issue(item['rule_id'], status='Current issue').status == 'History'


def test_user_issue_does_not_mutate_event_evidence():
    event = {'rule_id': 1008, 'nested': {'value': 4}}
    issue = rule_issue(1008, details=event).to_dict()
    issue['details']['nested']['value'] = 100
    assert event['nested']['value'] == 4


def test_issue_text_puts_detail_above_impact():
    issue = rule_issue(3102, scope='M10-M14', detail='M10-M14 · BUS2 0 devices').to_dict()
    assert issue_text(issue).splitlines()[:2] == [
        'What you see: Selected motors are not ready', 'M10-M14 · BUS2 0 devices']


def test_issue_text_uses_three_labelled_paragraphs():
    lines = issue_text(rule_issue(3102, scope='M10-M14', detail='M10-M14 · BUS2 0 devices').to_dict()).splitlines()
    assert lines[0] == 'What you see: Selected motors are not ready'
    assert lines[1] == 'M10-M14 · BUS2 0 devices'
    assert lines[2].startswith('Cause: ')
    assert lines[3] == 'Fix:'
    assert lines[4].startswith('1. ')
    assert issue_text(None) == ''


@pytest.mark.parametrize(('message', 'code'), (
    ('Wait for calibration to finish before changing control parameters', 'HOST_OPERATION_BUSY'),
    ('P4 did not acknowledge control handover', 'HOST_OPERATION_BUSY'),
    ('A maintenance or recovery operation owns the device', 'HOST_OPERATION_BUSY'),
    ('An operation is running. Wait for it to finish before authorizing ROS Input.', 'HOST_OPERATION_BUSY'),
    ('P4 is still scanning the servo buses; wait for the scan to finish.', 'HOST_MOTORS_NOT_READY'),
    ('Servo feedback is not available yet; wait for the next feedback frame.', 'HOST_MOTORS_NOT_READY'),
    ('Motor position feedback is not fresh; wait for the next feedback frame.', 'HOST_MOTORS_NOT_READY'),
    ('No motors were found', 'HOST_MOTORS_NOT_READY'),
    ('Current ABS is stale or untrusted', 'HOST_MOTORS_NOT_READY'),
    ('Joint selection is out of range', 'HOST_SELECTION_EMPTY'),
    ('Select a valid joint scope', 'HOST_SELECTION_EMPTY'),
    ('Targets must contain 21 finite angle values', 'HOST_SELECTION_EMPTY'),
    ('Select a device. The port is never changed automatically.', 'HOST_SELECTION_EMPTY'),
    ('Cannot reset motor positions while Stop is active. Check the hand, click Clear Faults, then retry the original action.',
     'ACT-1005'),
))
def test_common_fallbacks_now_name_their_cause(message, code):
    assert operation_issue(message).code == code


def test_motor_guidance_tells_the_user_to_power_cycle():
    for rule_id in (1008, 3102, 3106):
        steps = ' '.join(rule_issue(rule_id).steps).lower()
        assert 'power-cycle' in steps


def test_snapshot_issues_lists_faulted_motor():
    state = HandModel()
    state.servo_online_bitmap = 1 << 11
    state.servo_route_state[11] = 6
    snapshot = {'selected_motors': [11], 'joints': [], 'operations': [],
                'connections': {'p4': {'port': '/dev/null'}}}
    issues = snapshot_issues(state, snapshot, fresh=True)
    assert any(issue['code'] == 'DIR-3106' and 'M11' in issue['scope'] for issue in issues)
