import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from desktop.core.angle_mapping import get_spec, urdf_manual_scaled_mapping_metadata
from desktop.core.data_models import HandModel
from desktop.core.protocol import manual_encoder_reference_entry_crc
from desktop.replay.replay_controller import (
    REPLAY_TIMELINE_REBASE_THRESHOLD_SECONDS,
    ReplayController,
    replay_start_state_allowed,
)
from desktop.replay.replay_models import ReplayFrame, ReplayTrace
from desktop.core.joint_target_adapter import active_mapping_identity
from desktop.core.protocol import (
    ENCODER_COUNT,
    SYSTEM_STATE_READY,
    SYSTEM_STATE_RUN_FEEDBACK,
)


def _trace(active_joint_mask=1, frames=None):
    return ReplayTrace(
        path=Path("teleop.csv"),
        active_joint_mask=active_joint_mask,
        frames=frames
        or [
            ReplayFrame(0.0, [10.0] * ENCODER_COUNT),
            ReplayFrame(0.03, [15.0] * ENCODER_COUNT),
            ReplayFrame(0.06, [16.0] * ENCODER_COUNT),
        ],
    )


def _ready_state(active_mask=1, calibrated_mask=None):
    calibrated_mask = active_mask if calibrated_mask is None else calibrated_mask
    mapping_version, urdf_crc = urdf_manual_scaled_mapping_metadata()
    state = HandModel()
    state.system_state = SYSTEM_STATE_READY
    state.active_joint_mask = active_mask
    state.feedback_collision_hold_bitmap = 0
    state.manual_reference_committed = True
    state.manual_reference_valid_bitmap = calibrated_mask
    state.auto_calibration_valid_bitmap = calibrated_mask
    for joint in range(ENCODER_COUNT):
        if not (calibrated_mask & (1 << joint)):
            continue
        spec = get_spec(joint)
        state.manual_reference_min_raw[joint] = 1000 + joint
        state.manual_reference_max_raw[joint] = 5000 + joint
        state.joint_calib_results[joint] = {
            "success": True,
            "mappingVersion": mapping_version,
            "urdfConfigCrc": urdf_crc,
            "manualReferenceCrc": manual_encoder_reference_entry_crc(
                joint,
                state.manual_reference_min_raw[joint],
                state.manual_reference_max_raw[joint],
            ),
            "currentMinDeg": spec.urdf_range_deg[0],
            "currentMaxDeg": spec.urdf_range_deg[1],
            "angleMin": spec.urdf_range_deg[0],
            "angleMax": spec.urdf_range_deg[1],
            "angleK": (spec.urdf_range_deg[1] - spec.urdf_range_deg[0]) / 4000.0,
            "angleB": spec.urdf_range_deg[0],
            "manualSpanCounts": 4000,
            "hasManualScaledV4Fields": True,
        }
    return state


class _Backend:
    def __init__(
        self,
        system_state=SYSTEM_STATE_READY,
        active_mask=1,
        calibrated_mask=None,
    ):
        self.state = _ready_state(active_mask, calibrated_mask)
        self.state.system_state = system_state
        self.sent = []
        self.token = 7
        self.valid = True

    def get_state_snapshot(self):
        return self.state

    def begin_replay_motion(self):
        self.token += 1
        self.valid = True
        return True, self.token, "ok"

    def replay_motion_token_valid(self, token):
        return self.valid and token == self.token

    def cancel_replay_motion(self, _reason):
        self.valid = False
        return True

    def replay_feedback_issue(self, state, mask):
        return "P4 fault" if state.system_fault_bitmap else ""

    def end_replay_motion(self, token, *, discard_pending=False):
        if self.replay_motion_token_valid(token):
            self.valid = False
            self.discarded = discard_pending

    def send_joint_targets(self, targets, **kwargs):
        self.sent.append((list(targets), kwargs))
        self.state.system_state = SYSTEM_STATE_RUN_FEEDBACK
        return SimpleNamespace(sent=True, message="")


def test_replay_start_state_allows_ready_and_run_feedback():
    assert replay_start_state_allowed(SYSTEM_STATE_READY)
    assert replay_start_state_allowed(SYSTEM_STATE_RUN_FEEDBACK)
    assert not replay_start_state_allowed(-1)
    assert not replay_start_state_allowed("bad")


def test_replay_requires_startable_system_state():
    backend = _Backend(system_state=-1)
    controller = ReplayController(backend)

    ok, message = controller.start(_trace())

    assert ok is False
    assert "READY or RUN_FEEDBACK" in message
    assert backend.sent == []


def test_replay_sends_complete_trace_and_finishes():
    backend = _Backend()
    controller = ReplayController(backend)

    ok, _ = controller.start(_trace())
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok is True
    sent_values = [row[0][0] for row in backend.sent]
    assert len(sent_values) == 7
    assert sent_values[0] == 10.0
    assert sent_values[-1] == 16.0
    assert sent_values == sorted(sent_values)
    assert backend.sent[-1][1]["source"].startswith("Replay:")
    assert backend.sent[-1][1]["command_joint_mask"] == 1
    assert controller.status().state == "completed"
    assert controller.status().current_targets[0] == 16.0


def test_replay_can_start_again_after_completed_run():
    backend = _Backend()
    controller = ReplayController(backend)

    ok, _ = controller.start(_trace())
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)
    first_count = len(backend.sent)

    assert ok is True
    assert controller.status().state == "completed"
    assert backend.state.system_state == SYSTEM_STATE_RUN_FEEDBACK

    ok, _ = controller.start(_trace())
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok is True
    assert controller.status().state == "completed"
    assert len(backend.sent) == first_count * 2


def test_collision_hold_keeps_replay_running_for_retreat_frames(monkeypatch):
    backend = _Backend()
    controller = ReplayController(backend)
    original_send = backend.send_joint_targets

    def send_and_collide(targets, **kwargs):
        result = original_send(targets, **kwargs)
        backend.state.feedback_collision_hold_bitmap = 1
        return result

    backend.send_joint_targets = send_and_collide
    ok, _ = controller.start(_trace())
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok is True
    assert controller.status().state == "completed"
    assert len(backend.sent) == 7


def test_replay_sends_discrete_ui_command_once():
    backend = _Backend()
    controller = ReplayController(backend)
    trace = ReplayTrace(
        path=Path("single-ui-command.csv"),
        active_joint_mask=1,
        frames=[
            ReplayFrame(
                0.0,
                [12.0] * ENCODER_COUNT,
                frame_kind="discrete",
                source_kind="ui_feedback",
                stream_id="event-1",
                command_joint_mask=1,
            )
        ],
    )

    ok, _ = controller.start(trace)
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok is True
    assert len(backend.sent) == 1
    assert backend.sent[0][0][0] == 12.0


def test_replay_intersects_csv_scope_with_current_scope():
    backend = _Backend(active_mask=1, calibrated_mask=1)
    controller = ReplayController(backend)
    trace = _trace(active_joint_mask=0b11)

    ok, _ = controller.start(trace)
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok
    assert all(kwargs["command_joint_mask"] == 1 for _, kwargs in backend.sent)
    assert controller.status().effective_joint_mask == 1
    assert controller.status().skipped_joint_mask == 0b10


def test_replay_forwards_out_of_range_keyframes_to_p4():
    backend = _Backend(active_mask=0b11, calibrated_mask=1)
    controller = ReplayController(backend)
    low = [-100.0] * ENCODER_COUNT
    high = [1000.0] * ENCODER_COUNT
    trace = _trace(
        active_joint_mask=0b11,
        frames=[
            ReplayFrame(0.0, low, command_joint_mask=0b11),
            ReplayFrame(0.01, high, command_joint_mask=0b11),
        ],
    )

    ok, _ = controller.start(trace)
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok
    assert controller.status().effective_joint_mask == 0b11
    assert controller.status().skipped_joint_mask == 0
    assert controller.status().clamped_sample_count == 0
    assert backend.sent[0][0][0] == -100.0
    assert backend.sent[-1][0][:2] == [1000.0, 1000.0]


def test_replay_rebases_timeline_instead_of_aborting(monkeypatch):
    backend = _Backend()
    controller = ReplayController(backend)
    monkeypatch.setattr(
        "desktop.replay.replay_controller.REPLAY_TIMELINE_REBASE_THRESHOLD_SECONDS",
        -1.0,
    )

    ok, _ = controller.start(_trace())
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok
    assert controller.status().state == "completed"
    assert controller.status().timeline_rebase_count > 0
    assert len(backend.sent) == 7
    assert REPLAY_TIMELINE_REBASE_THRESHOLD_SECONDS == 0.25


def test_matching_joint_order_allows_mapping_and_range_changes():
    backend = _Backend()
    controller = ReplayController(backend)
    mapping = active_mapping_identity()
    trace = _trace()
    trace.joint_order_crc = mapping.joint_order_crc
    trace.mapping_id = "renamed-model"
    trace.mapping_version = mapping.mapping_version + 1
    trace.urdf_crc = mapping.urdf_config_crc ^ 1

    ok, _ = controller.start(trace)
    deadline = time.monotonic() + 1.0
    while controller.is_running() and time.monotonic() < deadline:
        time.sleep(0.01)

    assert ok
    assert controller.status().state == "completed"
    warnings = "; ".join(controller.status().warnings)
    assert "mapping_id differs" in warnings
    assert "mapping_version differs" in warnings
    assert "URDF range CRC differs" in warnings


def test_mismatched_joint_order_is_rejected():
    backend = _Backend()
    controller = ReplayController(backend)
    mapping = active_mapping_identity()
    trace = _trace()
    trace.joint_order_crc = mapping.joint_order_crc ^ 1

    ok, message = controller.start(trace)

    assert not ok
    assert "joint order" in message
    assert backend.sent == []


def _wait_for(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, "Replay did not reach the expected state"
        time.sleep(.002)


def _pose():
    return _trace(frames=[ReplayFrame(0, [12.] * ENCODER_COUNT, frame_kind="discrete")])


def test_finite_loop_returns_only_recorded_joints_and_keeps_one_token():
    backend = _Backend(active_mask=7)
    controller = ReplayController(backend)
    trace = _trace(7, frames=[
        ReplayFrame(0, [10.] * ENCODER_COUNT, command_joint_mask=1),
        ReplayFrame(.01, [20.] * ENCODER_COUNT, command_joint_mask=2),
        ReplayFrame(.02, [15.] * ENCODER_COUNT, command_joint_mask=3),
    ])
    try:
        assert controller.start(trace, repeat_count=2, interval_s=.02)[0]
        _wait_for(lambda: not controller.is_running(), timeout=4)
        status = controller.status()
        assert (status.state, status.round_index, status.repeat_count) == ("completed", 2, 2)
        assert (status.frame_index, status.total_frames) == (3, 3)
        assert backend.token == 8 and not backend.valid and not backend.discarded
        assert {kw["motion_token"] for _, kw in backend.sent} == {8}
        masks = [kw["command_joint_mask"] for _, kw in backend.sent]
        assert masks[:3] == masks[-3:] == [1, 2, 3]
        assert set(masks[3:-3]) == {3}
        values = [v[:2] for v, _ in backend.sent]
        assert values[-1] == [15., 15.]
        assert values[-4] == [10., 20.]
        for a, b in zip(values[2:-4], values[3:-3]):
            assert 0 < a[0] - b[0] <= .301
            assert 0 < b[1] - a[1] <= .301
    finally:
        controller.shutdown()


def test_infinite_single_pose_yields_and_stops_without_an_extra_hold():
    backend = _Backend()
    controller = ReplayController(backend)
    started = time.monotonic()
    try:
        assert controller.start(_pose(), repeat_count=0)[0]
        _wait_for(lambda: controller.status().round_index >= 3)
        assert time.monotonic() - started >= .018
        assert not controller.start(_pose())[0]
        assert controller.stop()
        count = len(backend.sent)
        _wait_for(lambda: not controller.is_running())
        assert len(backend.sent) == count
        assert backend.discarded and not backend.valid and backend.token == 8
        assert controller.status().state == "aborted"
    finally:
        controller.shutdown()


@pytest.mark.parametrize("interrupt", ["stop", "preempt", "fault", "scope"])
def test_interrupt_long_interval_never_rearms(interrupt):
    backend = _Backend()
    controller = ReplayController(backend)
    try:
        assert controller.start(_pose(), repeat_count=0, interval_s=60)[0]
        _wait_for(lambda: controller.status().message == "Waiting between rounds")
        if interrupt == "stop":
            assert controller.stop()
        elif interrupt == "preempt":
            backend.cancel_replay_motion("manual")
        elif interrupt == "fault":
            backend.state.system_fault_bitmap = 1
        else:
            backend.state.active_joint_mask = 0
        _wait_for(lambda: not controller.is_running())
        assert controller.status().state == "aborted"
        assert len(backend.sent) == 1 and backend.token == 8
    finally:
        controller.shutdown()


def test_stop_during_return_preserves_last_sent_pose():
    backend = _Backend()
    controller = ReplayController(backend)
    try:
        assert controller.start(_trace(), repeat_count=0)[0]
        _wait_for(lambda: len(backend.sent) >= 9)
        assert controller.stop()
        _wait_for(lambda: not controller.is_running())
        status = controller.status()
        assert status.state == "aborted" and status.round_index == 1
        assert 10 < status.current_targets[0] < 16
        assert list(status.current_targets) == backend.sent[-1][0]
    finally:
        controller.shutdown()
