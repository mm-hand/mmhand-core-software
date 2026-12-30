"""原 P4 串行调度和 UI 默认入口的宿主迁移回归。"""

import queue
import threading
from unittest.mock import MagicMock

import pytest

from desktop.core import calibration_workflow
from desktop.core.calibration_workflow import CalibrationWorkflowService
from desktop.core.data_models import HandModel
from desktop.core.host_calibration import dual_motor, flow
from desktop.core.host_calibration.config import AutoCalibrationParams, kAbsRebaseRetryCounts


class _IO:
    rebase_retry_requested = False

    def __init__(self):
        self.calls = []
        self.running = True
        self.prepare_ok = True
        self.commit_ok = True
        self.finish_ok = True
        self.feedback_ok = True

    def trace(self, *args, **kwargs):
        self.calls.append(("trace", args, kwargs))

    def set_workspace_read_mask(self, mask):
        self.calls.append(("workspace", mask))

    def preflight_finger_aa(self, joints):
        return True

    def finger_aa_motor_mask(self, joints):
        return 0

    def session_state(self, status, **fields):
        self.calls.append(("state", status, fields))

    def wait_servo_recovery(self, mask):
        self.calls.append(("servo", mask))
        return self.feedback_ok

    def wait_encoder_recovery(self, mask):
        self.calls.append(("encoder", mask))
        return self.feedback_ok

    def owns_control(self):
        return self.running

    def prepare_coordinates(self, joints, mask):
        self.calls.append(('batch_coordinates', tuple(joints), mask))
        return self.preflight_finger_aa(joints)

    def rebase_joint_for_retry(self, joint, mask):
        self.calls.append(('boundary_rebase', joint, mask))
        return True

    def prepare_joint(self, joint, mask):
        self.calls.append(("prepare", joint, mask))
        return self.prepare_ok, "zero prepared"

    def commit_joint(self, joint, result, limits):
        self.calls.append(("commit", joint, result, limits))
        return self.commit_ok, "saved"

    def finish_session(self, success, completed, failed):
        self.calls.append(("finish", success, completed, failed))
        return self.finish_ok, "rope ready" if self.finish_ok else "pull joint into workspace failed"

    def diag(self, *args):
        self.calls.append(("diag", args))

    def diag_if_empty(self, *args):
        self.calls.append(("diag_if_empty", args))


def _mask(joints):
    return sum(flow.calibration_joint_motor_mask(joint) for joint in joints)


def _success():
    return {"success": True, "aborted": False, "result": {"success": True},
            "limits": {0: (-1000, 1000)}}


@pytest.fixture
def machines(monkeypatch):
    calls = []
    outcomes = {}
    monkeypatch.setattr(flow, "build_dynamic_workspace_motor_mask",
                        lambda io, joints, **_: 0)

    def single(io, joint, params, ordered, failed, index, selected):
        calls.append(("single", joint, tuple(ordered), failed, index, selected, params))
        return outcomes.get(joint, _success())

    def dual(io, joint, index, count, selected, params):
        calls.append(("dual", joint, index, count, selected, params))
        return outcomes.get(joint, _success())

    monkeypatch.setattr(flow, "run_single", single)
    monkeypatch.setattr(flow, "run_dual", dual)
    return calls, outcomes


def test_j07_runs_single_with_no_helper_feedback_or_workspace(machines, monkeypatch):
    io = _IO()  # This IO deliberately has no helper snapshot or route data.
    calls, _ = machines
    monkeypatch.setattr(flow, "build_dynamic_workspace_motor_mask",
                        dual_motor.build_dynamic_workspace_motor_mask)
    results = []
    session = flow.run(io, 1 << 7, _mask((7,)),
                       lambda joint, outcome: results.append((joint, outcome)))
    assert session.success
    assert [item[1] for item in calls if item[0] == "single"] == [7]
    assert not any(item[0] == "dual" for item in calls)
    assert all(item[1] == 0 for item in io.calls if item[0] == "workspace")
    assert [item for item in io.calls if item[0] == "servo"] == [
        ("servo", 1 << 9), ("servo", 1 << 9),
    ]
    assert [item for item in io.calls if item[0] == "prepare"] == [
        ("prepare", 7, 1 << 9),
    ]
    assert [joint for joint, _ in results] == [7]


def test_mixed_single_and_side_sway_batch_keeps_only_side_sway_workspace(
        machines, monkeypatch):
    io = _IO()
    calls, _ = machines
    io.snapshot = lambda: {"servo_feedback_age_ms": 0,
                          "servo_online_bitmap": (1 << 27) - 1,
                          "multi_turn_unknown_bitmap": 0}
    monkeypatch.setattr(flow, "build_dynamic_workspace_motor_mask",
                        dual_motor.build_dynamic_workspace_motor_mask)
    session = flow.run(io, (1 << 7) | (1 << 8), _mask((7, 8)), lambda *_: None)
    workspace = _mask(dual_motor.WORKSPACE_DUAL_JOINTS)
    assert session.success
    assert [item[1] for item in calls if item[0] == "single"] == [7]
    assert [item[1] for item in calls if item[0] == "dual"] == [8]
    assert ("workspace", workspace) in io.calls
    assert [item for item in io.calls if item[0] == "servo"] == [
        ("servo", _mask((7, 8))), ("servo", _mask((7, 8)) | workspace),
    ]


def test_original_mechanical_order_and_one_commit_per_completed_joint(machines):
    io = _IO()
    calls, _ = machines
    joints = (0, 1, 14, 16, 17, 20)
    results = []
    session = flow.run(io, sum(1 << j for j in joints), _mask(joints),
                       lambda j, out: results.append((j, out)))

    expected = (0, 1, 14, 20, 16, 17)
    assert session.success and session.ordered_joints == expected
    assert [item[1] for item in calls if item[0] in ("single", "dual")] == list(expected)
    assert [item[1] for item in io.calls if item[0] == "prepare"] == list(expected)
    assert [item[1] for item in io.calls if item[0] == "commit"] == list(expected)
    assert io.calls.index(("servo", _mask(joints))) < next(
        i for i, item in enumerate(io.calls) if item[0] == "prepare"
    )
    assert session.terminal_status == "SUCCESS"
    assert io.calls[-2] == ("finish", True, sum(1 << j for j in joints), 0)


def test_motor_only_selection_infers_the_complete_joint_group(machines):
    io = _IO()
    session = flow.run(io, 0, 1, lambda *_: None)
    assert session.ordered_joints == (0,)
    assert ("prepare", 0, 3) in io.calls


def test_dual_and_single_joints_use_original_speed_and_motion_window(machines):
    io = _IO()
    calls, _ = machines
    joints = (0, 4, 8, 12, 16, 20, 1)
    session = flow.run(io, sum(1 << j for j in joints), _mask(joints), lambda *_: None)
    assert session.success
    for call in calls:
        if call[0] not in ("single", "dual"):
            continue
        params = call[-1]
        assert (params.tightenSpeedCountsPerSec, params.servoSpeed) == (400, 400)
        assert params.windowMs == 200
        assert params.servoAcc == 20


def test_explicit_joint_machine_parameters_are_preserved(machines):
    io = _IO()
    calls, _ = machines
    params = AutoCalibrationParams(tightenSpeedCountsPerSec=150, servoSpeed=150)
    session = flow.run(io, 1, _mask((0,)), lambda *_: None, params=params)
    assert session.success
    assert next(call[-1] for call in calls if call[0] == "dual") is params


def test_single_failure_continues_and_preserves_successful_results(machines):
    io = _IO()
    calls, outcomes = machines
    outcomes[1] = {"success": False, "aborted": False,
                   "reason": "endpoint failed", "result": None, "limits": {}}
    session = flow.run(io, (1 << 1) | (1 << 2), _mask((1, 2)), lambda *_: None)

    assert not session.success
    assert session.failed_joint_mask == 1 << 1
    assert session.completed_joint_mask == 1 << 2
    assert [item[1] for item in io.calls if item[0] == "commit"] == [2]
    assert [item for item in calls if item[0] == "single"][1][3] == 1 << 1
    assert session.records[0]["has_next_joint"] is True


def test_dual_failure_blocks_only_its_finger(machines):
    io = _IO()
    calls, outcomes = machines
    outcomes[0] = {"success": False, "aborted": False,
                   "reason": "mechanical fault", "result": None, "limits": {}}
    session = flow.run(io, (1 << 0) | (1 << 1) | (1 << 14), _mask((0, 1, 14)),
                       lambda *_: None)
    assert not session.success
    assert session.failed_joint_mask == (1 << 0) | (1 << 1)
    assert session.blocked_joint_mask == 1 << 1
    assert [item[1] for item in calls if item[0] in ("single", "dual")] == [0, 14]
    assert [item[1] for item in io.calls if item[0] == "commit"] == [14]


def test_aborted_joint_stops_the_session(machines):
    io = _IO()
    calls, outcomes = machines
    outcomes[1] = {"success": False, "aborted": True,
                   "reason": "control lost", "result": None, "limits": {}}
    session = flow.run(io, (1 << 1) | (1 << 14), _mask((1, 14)), lambda *_: None)
    assert not session.success
    assert [item[1] for item in calls if item[0] in ("single", "dual")] == [1]
    assert not any(item[0] == "commit" for item in io.calls)


@pytest.mark.parametrize("step", ["prepare", "commit"])
def test_zero_or_writeback_failure_stops_the_session(machines, step):
    io = _IO()
    setattr(io, step + "_ok", False)
    session = flow.run(io, (1 << 1) | (1 << 2), _mask((1, 2)), lambda *_: None)
    assert not session.success and session.failed_joint_mask == 1 << 1
    assert [item[1] for item in io.calls if item[0] == "prepare"] == [1]
    assert session.records[0]["aborted"] is True


def test_preflight_failure_does_not_move_or_zero_a_joint(machines):
    io = _IO()
    io.feedback_ok = False
    session = flow.run(io, 1 << 1, _mask((1,)), lambda *_: None)
    assert not session.success
    assert not any(item[0] in ("prepare", "commit") for item in io.calls)
    assert ("finish", False, 0, 0) in io.calls


def test_preflight_failure_exposes_actual_recovery_cause(machines):
    io = _IO()
    io.feedback_ok = False
    io.feedback_recovery_error = 'maintenance RESET timeout/reject'
    session = flow.run(io, 1 << 1, _mask((1,)), lambda *_: None)
    assert session.message == 'selected servo feedback recovery failed: maintenance RESET timeout/reject'


def test_cancel_between_joints_stops_and_keeps_the_committed_joint(machines):
    io = _IO()
    session = flow.run(io, (1 << 1) | (1 << 2), _mask((1, 2)),
                       lambda *_: setattr(io, "running", False))
    assert session.cancelled and not session.success
    assert session.completed_joint_mask == 1 << 1
    assert [item[1] for item in io.calls if item[0] == "prepare"] == [1]


@pytest.mark.parametrize("step", ["prepare", "commit", "motion"])
def test_cancel_during_joint_keeps_prior_results_without_new_failure(machines, monkeypatch, step):
    io = _IO()
    io.cancelled = False
    io.is_cancelled = lambda: io.cancelled
    _, outcomes = machines
    # 原策略允许单舵机失败后继续；取消也不能抹掉此前的真实失败记录。
    outcomes[1] = {"success": False, "aborted": False,
                   "reason": "earlier mechanical fault", "result": None, "limits": {}}
    if step == "motion":
        original_single = flow.run_single

        def single(*args):
            if args[1] == 3:
                io.cancelled = True
                return {"success": False, "aborted": True,
                        "reason": "calibration cancelled", "result": None, "limits": {}}
            return original_single(*args)

        monkeypatch.setattr(flow, "run_single", single)
    else:
        original = getattr(io, step + "_joint")

        def cancel_on_third(joint, *args):
            if joint == 3:
                io.calls.append((step, joint, *args))
                io.cancelled = True
                return False, "logical ABS zero applied; feedback wait cancelled"
            return original(joint, *args)

        setattr(io, step + "_joint", cancel_on_third)
    session = flow.run(io, sum(1 << j for j in (1, 2, 3, 4)), _mask((1, 2, 3, 4)),
                       lambda *_: None)
    assert session.cancelled and not session.success
    assert session.completed_joint_mask == 1 << 2
    assert session.failed_joint_mask == 1 << 1
    assert session.records[0]["reason"] == "earlier mechanical fault"
    assert session.records[-1]["joint"] == 3
    assert session.records[-1]["cancelled"]
    assert not session.records[-1]["has_next_joint"]
    assert not any(call[0] == "diag_if_empty" for call in io.calls)
    assert not any(call[0] == "diag" for call in io.calls)
    assert [call[1] for call in io.calls if call[0] == "prepare"] == [1, 2, 3]


def test_cancel_during_preflight_is_reported_as_cancelled_without_joint_failure(machines):
    io = _IO()
    io.feedback_ok = False
    io.is_cancelled = lambda: True
    session = flow.run(io, 1 << 1, _mask((1,)), lambda *_: None)
    assert session.cancelled and not session.success
    assert session.failed_joint_mask == session.completed_joint_mask == 0
    assert "cancelled" in session.message
    assert not any(call[0] in ("prepare", "commit", "diag_if_empty") for call in io.calls)


def test_pull_joint_into_workspace_failure_is_warn_with_valid_calibration_kept(machines):
    io = _IO()
    io.finish_ok = False
    session = flow.run(io, 1 << 1, _mask((1,)), lambda *_: None)
    assert session.success and session.terminal_status == "WARN"
    assert "pull joint into workspace failed" in session.message
    assert session.completed_joint_mask == 1 << 1


def test_exception_always_releases_workspace_and_finishes_session(machines, monkeypatch):
    io = _IO()

    def crash(*_):
        raise RuntimeError("unexpected feedback failure")

    monkeypatch.setattr(flow, "run_single", crash)
    with pytest.raises(RuntimeError, match="unexpected feedback"):
        flow.run(io, 1 << 1, _mask((1,)), lambda *_: None)
    assert ("finish", False, 0, 0) in io.calls
    assert io.calls[-3] == ("workspace", 0)


def test_ui_default_workflow_uses_host_io_and_ignores_p4_idle(tmp_path, monkeypatch):
    entered = threading.Event()
    release = threading.Event()
    io = _IO()

    class Controller:
        current_state = HandModel()
        state_lock = threading.RLock()

        def create_host_calibration_io(self, cancel_check, joint_mask, motor_mask, **kwargs):
            self.factory = (cancel_check, joint_mask, motor_mask, kwargs)
            return io


    def host_run(calib_io, joint_mask, motor_mask, on_joint, *, on_joint_started):
        assert calib_io is io
        on_joint_started(1, _mask((1,)))
        entered.set()
        assert release.wait(2)
        on_joint(1, {**_success(), "motor_mask": _mask((1,)),
                     "sequence_index": 0, "sequence_count": 1,
                     "completed_joint_mask": 1 << 1, "failed_joint_mask": 0,
                     "has_next_joint": False})
        return flow.CalibrationSessionResult(True, 1 << 1, 0, (1,),
                                              message="complete", terminal_status="SUCCESS")

    monkeypatch.setattr(calibration_workflow, "run_host_calibration", host_run)
    controller = Controller()
    service = calibration_workflow.CalibrationWorkflowService(controller, tmp_path / "calib.json")
    events = queue.Queue()
    service.register_callback(events.put)
    assert service.begin_calibration(joint_mask=1 << 1, motor_mask=_mask((1,)),
                                     baseline_state=HandModel())
    assert entered.wait(2)
    assert service._operation == "host_calibration"
    release.set()
    completed = None
    while completed is None:
        event = events.get(timeout=2)
        if event.phase == "calibration_complete":
            completed = event
    assert completed.ok and completed.details["completed_joint_mask"] == 1 << 1
    assert completed.details["blocked_joint_mask"] == 0
    assert controller.factory[3]["snapshot_store"] is service._store
    service._executor.shutdown(wait=True)


def test_cancel_keeps_external_output_blocked_until_host_worker_finishes(tmp_path, monkeypatch):
    entered = threading.Event()
    release = threading.Event()

    class Controller:
        def create_host_calibration_io(self, *_args, **_kwargs):
            return _IO()

    def host_run(*_args, **_kwargs):
        entered.set()
        assert release.wait(2)
        return flow.CalibrationSessionResult(False, cancelled=True)

    monkeypatch.setattr(calibration_workflow, 'run_host_calibration', host_run)
    service = calibration_workflow.CalibrationWorkflowService(Controller(), tmp_path / 'calib.json')
    args = dict(joint_mask=2, motor_mask=4, baseline_state=HandModel())
    assert service.begin_calibration(**args)
    assert entered.wait(2)
    service.cancel()
    assert service.is_host_calibration_active()
    assert not service.begin_calibration(**args)
    release.set()
    service._executor.shutdown(wait=True)
    assert not service.is_host_calibration_active()






def test_begin_calibration_auto_includes_missing_aa_dependency(tmp_path, monkeypatch):
    captured = {}
    entered = threading.Event()

    class Controller:
        current_state = HandModel()
        state_lock = threading.RLock()
        calibration_data_identity = {}

        def create_host_calibration_io(self, cancel_check, joint_mask, motor_mask, **kwargs):
            captured['factory_joint_mask'] = joint_mask
            captured['factory_motor_mask'] = motor_mask
            return _IO()

    def host_run(calib_io, joint_mask, motor_mask, on_joint, *, on_joint_started):
        captured['expanded_joint_mask'] = joint_mask
        captured['expanded_motor_mask'] = motor_mask
        entered.set()
        return flow.CalibrationSessionResult(
            True, joint_mask, 0, tuple(range(21)), message='complete',
            terminal_status='SUCCESS')

    monkeypatch.setattr(calibration_workflow, 'run_host_calibration', host_run)
    service = CalibrationWorkflowService(Controller(), tmp_path / 'calib.json')
    monkeypatch.setattr(service._store, 'exists', lambda: True)
    monkeypatch.setattr(service._store, 'load', lambda: {'joint_calib_results': [None] * 21})

    baseline = HandModel()
    baseline.manual_reference_valid_bitmap = (1 << 21) - 1
    baseline.manual_reference_min_raw = [10000] * 21
    baseline.manual_reference_max_raw = [6000] * 21

    assert service.begin_calibration(
        joint_mask=1 << 13, motor_mask=1 << 17, baseline_state=baseline)
    assert entered.wait(2)
    service._executor.shutdown(wait=True)

    # J13 needs J12; the host snapshot has no usable J12 result, so J12 is
    # calibrated in the same transaction before J13.
    assert captured['expanded_joint_mask'] & (1 << 12)
    assert captured['expanded_joint_mask'] & (1 << 13)
    assert captured['factory_joint_mask'] == captured['expanded_joint_mask']
    assert captured['expanded_motor_mask'] & ((1 << 15) | (1 << 16))


def test_executor_submit_failure_rolls_back_host_flags(tmp_path):
    service = calibration_workflow.CalibrationWorkflowService(MagicMock(), tmp_path / 'calib.json')
    service._executor.shutdown(wait=True)
    assert not service.begin_calibration(
        joint_mask=2, motor_mask=4, baseline_state=HandModel())
    assert not service.is_host_calibration_active()
    assert service._operation == ''


def test_abs_rebase_retry_rezeros_and_reruns_the_joint(machines, monkeypatch):
    io = _IO()
    attempts = []

    def single(io_, joint, params, ordered, failed, index, selected):
        attempts.append(len(attempts) + 1)
        if len(attempts) < 3:
            io_.rebase_retry_requested = True
            return {"success": False, "aborted": True, "reason": "ABS limit",
                    "result": None, "limits": {}}
        io_.rebase_retry_requested = False
        return _success()

    monkeypatch.setattr(flow, "run_single", single)
    session = flow.run(io, 1 << 7, _mask((7,)), lambda *_: None)
    assert session.success
    assert len(attempts) == 3
    assert len([call for call in io.calls if call[0] == "prepare"]) == 3
    assert len([call for call in io.calls if call[0] == "commit"]) == 1
    assert [call[1][0] for call in io.calls if call[0] == "trace"] == [
        "ABS_REBASE_RETRY", "ABS_REBASE_RETRY"]


def test_abs_rebase_retry_gives_up_after_the_configured_attempts(machines, monkeypatch):
    io = _IO()
    attempts = []

    def single(io_, joint, params, ordered, failed, index, selected):
        attempts.append(1)
        io_.rebase_retry_requested = True
        return {"success": False, "aborted": True, "reason": "ABS limit",
                "result": None, "limits": {}}

    monkeypatch.setattr(flow, "run_single", single)
    session = flow.run(io, 1 << 7, _mask((7,)), lambda *_: None)
    assert not session.success
    assert len(attempts) == kAbsRebaseRetryCounts + 1
    assert len([call for call in io.calls if call[0] == "prepare"]) == kAbsRebaseRetryCounts + 1
    assert not any(call[0] == "commit" for call in io.calls)


def test_abs_rebase_retry_is_not_triggered_by_other_failures(machines, monkeypatch):
    io = _IO()
    monkeypatch.setattr(flow, "run_single", lambda *args: {
        "success": False, "aborted": True, "reason": "other",
        "result": None, "limits": {}})
    session = flow.run(io, 1 << 7, _mask((7,)), lambda *_: None)
    assert not session.success
    assert len([call for call in io.calls if call[0] == "prepare"]) == 1
