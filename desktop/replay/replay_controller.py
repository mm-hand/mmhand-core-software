"""replay_controller.py - MMHand Desktop 模块契约。

职责：按 CSV 原始时间轴调度完整动作轨迹并处理停止和重定位。
线程：解析在调用线程执行，播放调度在 Replay 工作线程执行。
输入：运行 CSV、模型契约、活动关节范围和播放控制事件。
输出：带时间轴的稀疏关节帧、进度、诊断和停止结果。
状态所有权：轨迹对象由 ReplayService 拥有；设备运行状态只读且归 HandBackend。
禁止依赖：禁止依赖 GUI、串口和 ROS2，禁止直接修改 HandModel 或下位机状态。
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import threading
import time
from typing import Callable, Iterator, List, Optional, Tuple

from desktop.core.hand_backend import HandBackend
from desktop.core.protocol import (
    ENCODER_COUNT,
    SYSTEM_STATE_READY,
    SYSTEM_STATE_RUN_FEEDBACK,
)
from desktop.core.joint_target_adapter import active_mapping_identity

from .replay_models import ALL_JOINTS_MASK, ReplayFrame, ReplayPreparation, ReplayTrace


# 等待下一原始帧期间仍按50 ms检查一次Stop和P4运行状态。
REPLAY_WAIT_POLL_SECONDS = 0.05
# Windows调度落后超过该值时整体后移时间轴，禁止突发补发积压姿态。
REPLAY_TIMELINE_REBASE_THRESHOLD_SECONDS = 0.25
# 20 Hz记录关键帧之间按10 ms插值，下位机闭环控制仍保持100 Hz。
REPLAY_OUTPUT_PERIOD_SECONDS = 0.01
# 大于该间隔视为原动作暂停或采集间断，不跨越空白区缓慢插值。
REPLAY_MAX_INTERPOLATION_GAP_SECONDS = 0.2
# Smoothstep has peak slope 1.5. Limit the nominal return speed in target space.
REPLAY_RETURN_PEAK_DEG_S = 30.0
REPLAY_RETURN_MIN_S = 0.5
REPLAY_START_SYSTEM_STATES = (SYSTEM_STATE_READY, SYSTEM_STATE_RUN_FEEDBACK)


def replay_start_state_allowed(system_state: object) -> bool:
    """Replay首次启动或重复启动时，P4必须处于可接管的负反馈状态。"""
    try:
        value = int(system_state)
    except (TypeError, ValueError):
        return False
    return value in REPLAY_START_SYSTEM_STATES


@dataclass(frozen=True)
class ReplayStatus:
    state: str = "idle"
    message: str = "Replay idle"
    round_index: int = 0
    repeat_count: int = 1
    frame_index: int = 0
    total_frames: int = 0
    elapsed_s: float = 0.0
    duration_s: float = 0.0
    current_targets: Tuple[float, ...] = ()
    current_joint_mask: int = 0
    source_joint_mask: int = 0
    effective_joint_mask: int = 0
    skipped_joint_mask: int = 0
    clamped_joint_mask: int = 0
    clamped_sample_count: int = 0
    timeline_rebase_count: int = 0
    timeline_shift_s: float = 0.0
    warnings: Tuple[str, ...] = ()


@dataclass(frozen=True)
class ReplayOutputSample:
    """Replay线程实际发送的一帧；连续关键帧之间可包含插值样本。"""

    time_s: float
    targets: Tuple[float, ...]
    command_joint_mask: int


class _ReplayAborted(Exception):
    """Expected cancellation, device rejection or loss of ownership."""


class ReplayController:
    """管理Replay控制权、时间调度和运行期安全门禁。"""

    def __init__(
        self,
        backend: HandBackend,
        *,
        event_sink: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self.backend = backend
        self._event_sink = event_sink
        self._lock = threading.RLock()
        self._status = ReplayStatus()
        self._thread: Optional[threading.Thread] = None
        self._stop_event: Optional[threading.Event] = None
        self._token = None

    def set_event_sink(self, sink: Optional[Callable[[str, str], None]]) -> None:
        self._event_sink = sink

    def status(self) -> ReplayStatus:
        with self._lock:
            return self._status

    def is_running(self) -> bool:
        with self._lock:
            return self._stop_event is not None or bool(self._thread and self._thread.is_alive())

    @staticmethod
    def options_error(repeat_count, interval_s) -> str:
        if (type(repeat_count) not in (int, float) or not 0 <= repeat_count <= 9999
                or int(repeat_count) != repeat_count):
            return "Repeat Count must be a whole number from 0 (infinite) to 9999"
        if type(interval_s) not in (int, float) or not 0 <= interval_s <= 3600:
            return "Interval must be between 0 and 3600 seconds"
        return ""

    def start(self, trace: ReplayTrace, *, expected_application_epoch=None,
              repeat_count=1, interval_s=0.0) -> tuple[bool, str]:
        reason = self.options_error(repeat_count, interval_s)
        if reason:
            return False, reason
        repeat_count = int(repeat_count)
        stop_event = threading.Event()
        with self._lock:
            if self.is_running():
                return False, "Replay is already running"
            self._stop_event = stop_event
        # A large trace may take seconds to expand. Keep status and STOP
        # responsive; never grant a token to a cancelled preparation.
        try:
            trace.validate()
            state = self.backend.get_state_snapshot()
            reason, preparation, output_samples = self._prepare_replay(trace, state)
        except Exception:
            with self._lock:
                self._stop_event = None
            raise
        with self._lock:
            self._stop_event = None
            if stop_event.is_set():
                self._set_status("aborted", "Playback startup cancelled")
                return False, "Playback startup cancelled"
            if reason:
                self._set_status(
                    "rejected",
                    reason,
                    total_frames=trace.frame_count,
                    duration_s=trace.duration_s,
                )
                self._emit("replay_rejected", reason)
                return False, reason
            assert preparation is not None
            if not output_samples:
                reason = "Replay has no valid joint frames to send"
                self._set_status(
                    "rejected",
                    reason,
                    total_frames=trace.frame_count,
                    duration_s=trace.duration_s,
                )
                self._emit("replay_rejected", reason)
                return False, reason

            ok, token, message = (self.backend.begin_replay_motion() if expected_application_epoch is None else
                                  self.backend.begin_replay_motion(expected_application_epoch=expected_application_epoch))
            if not ok:
                self._set_status(
                    "rejected",
                    message,
                    total_frames=trace.frame_count,
                    duration_s=trace.duration_s,
                )
                return False, message

            self._stop_event = stop_event
            self._token = token
            self._thread = threading.Thread(
                target=self._run,
                args=(
                    trace,
                    output_samples,
                    token,
                    stop_event,
                    repeat_count,
                    interval_s,
                ),
                name="mmhand-replay-csv",
                daemon=False,
            )
            self._set_status(
                "running",
                f"Playing {trace.name}",
                round_index=1, repeat_count=repeat_count,
                total_frames=len(output_samples),
                duration_s=trace.duration_s,
                source_joint_mask=preparation.source_joint_mask,
                effective_joint_mask=preparation.effective_joint_mask,
                skipped_joint_mask=preparation.skipped_joint_mask,
                clamped_joint_mask=preparation.clamped_joint_mask,
                clamped_sample_count=preparation.clamped_sample_count,
                warnings=preparation.warnings,
            )
            try:
                self._thread.start()
            except Exception:
                self.backend.end_replay_motion(token)
                self._stop_event = self._token = self._thread = None
                self._set_status("rejected", "Replay worker failed to start")
                raise
        self._emit(
            "replay_start",
            (
                f"file={trace.path}; frames={trace.frame_count}; "
                f"duration_s={trace.duration_s:.3f}; repeats={repeat_count}; interval_s={interval_s}; "
                f"source_mask=0x{preparation.source_joint_mask:08X}; "
                f"effective_mask=0x{preparation.effective_joint_mask:08X}; "
                f"skipped_mask=0x{preparation.skipped_joint_mask:08X}; "
                f"clamped_samples={preparation.clamped_sample_count}"
            ),
        )
        return True, "Replay started"

    def stop(self, reason: str = "User stopped replay") -> bool:
        with self._lock:
            if self._stop_event is None or self._stop_event.is_set():
                return False
            self._stop_event.set()
            # Never enqueue an unowned hold: manual/ROS may already have taken over.
            if self._token is not None:
                self.backend.end_replay_motion(self._token, discard_pending=True)
        self._emit("replay_stop", reason)
        return True

    def shutdown(self, timeout_s: float = 3.0) -> None:
        self.stop("Replay window closed")
        with self._lock:
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=max(0.0, float(timeout_s)))

    def _prepare_replay(
        self,
        trace: ReplayTrace,
        state,
    ) -> tuple[str, Optional[ReplayPreparation], List[ReplayOutputSample]]:
        """按当前 P4 活动范围准备历史轨迹。"""
        system_state = int(getattr(state, "system_state", -1))
        if not replay_start_state_allowed(system_state):
            return "P4 must be in READY or RUN_FEEDBACK before Replay can start", None, []
        current_active = int(state.active_joint_mask) & ALL_JOINTS_MASK
        if current_active == 0:
            return "The current active joint scope is empty", None, []
        source_mask = int(trace.active_joint_mask) & ALL_JOINTS_MASK
        if source_mask == 0:
            source_mask = current_active

        mapping = active_mapping_identity()
        warnings = list(trace.warnings)
        if trace.joint_order_crc:
            if int(trace.joint_order_crc) != int(mapping.joint_order_crc):
                return "CSV J00-J20 joint order does not match the current model", None, []
            if trace.mapping_id and trace.mapping_id != mapping.mapping_id:
                warnings.append(
                    "mapping_id differs, but J00-J20 order matches; Replay will use the current workspace"
                )
            if trace.mapping_version and int(trace.mapping_version) != int(
                mapping.mapping_version
            ):
                warnings.append(
                    "mapping_version differs, but joint order matches; Replay will use the current workspace"
                )
        elif trace.mapping_id and trace.mapping_id != mapping.mapping_id:
            return (
                "Legacy CSV has no joint-order signature and mapping_id differs; J00-J20 cannot be verified safely",
                None,
                [],
            )
        elif trace.mapping_version and int(trace.mapping_version) != int(mapping.mapping_version):
            return (
                "Legacy CSV has no joint-order signature and mapping_version differs; J00-J20 cannot be verified safely",
                None,
                [],
            )
        elif trace.mapping_id or trace.mapping_version or trace.urdf_crc:
            warnings.append("CSV has no joint_order_crc; joint order can only be checked by mapping ID/version")
        if trace.urdf_crc and int(trace.urdf_crc) != int(mapping.urdf_config_crc):
            warnings.append("URDF range CRC differs; historical angles will be clamped to the current calibrated workspace")

        value_union_mask = 0
        for frame in trace.frames:
            frame_source_mask = int(frame.command_joint_mask) or source_mask
            value_union_mask |= frame_source_mask & int(frame.joint_value_mask)
        effective_mask = (
            source_mask
            & current_active
            & value_union_mask
            & ALL_JOINTS_MASK
        )
        unavailable_mask = source_mask & ~current_active
        missing_value_mask = source_mask & ~value_union_mask
        skipped_mask = source_mask & ~effective_mask
        if unavailable_mask:
            warnings.append(
                "Skipped joints outside the current P4 active scope: "
                + self._format_joint_mask(unavailable_mask)
            )
        if missing_value_mask:
            warnings.append(
                "Skipped joints without valid CSV values: "
                + self._format_joint_mask(missing_value_mask)
            )
        if effective_mask == 0:
            return "CSV contains no usable values for the current P4 active joints", None, []

        reason = self.backend.replay_feedback_issue(state, effective_mask)
        if reason:
            return reason, None, []
        baseline = list(state.angles or [])
        if len(baseline) != ENCODER_COUNT:
            baseline = [0.0] * ENCODER_COUNT
        baseline = [
            float(value)
            if isinstance(value, (int, float)) and math.isfinite(float(value))
            else 0.0
            for value in baseline
        ]
        prepared_frames = self._prepare_frames(
            trace,
            effective_mask,
            baseline,
        )
        if not prepared_frames:
            return "No frame contains a sendable value for the valid CSV joints", None, []

        preparation = ReplayPreparation(
            source_joint_mask=source_mask,
            current_active_mask=current_active,
            effective_joint_mask=effective_mask,
            skipped_joint_mask=skipped_mask,
            warnings=tuple(dict.fromkeys(warnings)),
        )
        return (
            "",
            preparation,
            self._build_output_samples(prepared_frames, effective_mask),
        )

    @staticmethod
    def _prepare_frames(
        trace: ReplayTrace,
        effective_mask: int,
        baseline: List[float],
    ) -> List[ReplayFrame]:
        """未参与本帧的槽位保持最近目标，P4 对实际发送的目标限幅。"""
        prepared: List[ReplayFrame] = []
        current_targets = list(baseline)
        source_mask = int(trace.active_joint_mask) or int(effective_mask)
        for frame in trace.frames:
            requested_mask = int(frame.command_joint_mask) or source_mask
            frame_mask = (
                requested_mask
                & int(frame.joint_value_mask)
                & int(effective_mask)
                & ALL_JOINTS_MASK
            )
            if frame_mask == 0:
                continue
            for joint in range(ENCODER_COUNT):
                if not (frame_mask & (1 << joint)):
                    continue
                current_targets[joint] = float(frame.target_urdf_deg[joint])
            prepared.append(
                ReplayFrame(
                    time_s=float(frame.time_s),
                    target_urdf_deg=list(current_targets),
                    frame_kind=frame.frame_kind,
                    source_kind=frame.source_kind,
                    stream_id=frame.stream_id,
                    command_joint_mask=frame_mask,
                    joint_value_mask=frame_mask,
                )
            )
        return prepared

    @staticmethod
    def _build_output_samples(
        frames: List[ReplayFrame],
        fallback_active_mask: int,
    ) -> List[ReplayOutputSample]:
        """把20 Hz连续关键帧插值成100 Hz，离散命令仍只生成一个样本。"""
        samples: List[ReplayOutputSample] = []
        for index, frame in enumerate(frames):
            frame_mask = int(frame.command_joint_mask) or int(fallback_active_mask)
            samples.append(
                ReplayOutputSample(
                    float(frame.time_s),
                    tuple(float(value) for value in frame.target_urdf_deg),
                    frame_mask,
                )
            )
            if frame.frame_kind != "continuous" or index + 1 >= len(frames):
                continue
            next_frame = frames[index + 1]
            next_mask = int(next_frame.command_joint_mask) or int(fallback_active_mask)
            gap_s = float(next_frame.time_s) - float(frame.time_s)
            if (
                next_frame.frame_kind != "continuous"
                or next_frame.stream_id != frame.stream_id
                or next_mask != frame_mask
                or gap_s <= REPLAY_OUTPUT_PERIOD_SECONDS
                or gap_s > REPLAY_MAX_INTERPOLATION_GAP_SECONDS
            ):
                continue
            offset_s = REPLAY_OUTPUT_PERIOD_SECONDS
            while offset_s < gap_s - 1e-9:
                alpha = offset_s / gap_s
                targets = tuple(
                    float(start) + (float(end) - float(start)) * alpha
                    for start, end in zip(
                        frame.target_urdf_deg,
                        next_frame.target_urdf_deg,
                    )
                )
                samples.append(
                    ReplayOutputSample(
                        float(frame.time_s) + offset_s,
                        targets,
                        frame_mask,
                    )
                )
                offset_s += REPLAY_OUTPUT_PERIOD_SECONDS
        samples.sort(key=lambda sample: sample.time_s)
        return samples

    @staticmethod
    def _format_joint_mask(mask: int) -> str:
        labels = [
            f"J{joint:02d}"
            for joint in range(ENCODER_COUNT)
            if int(mask) & (1 << joint)
        ]
        return ",".join(labels) if labels else "-"

    def _runtime_reject_reason(self, token: int, active_mask: int) -> str:
        if not self.backend.replay_motion_token_valid(token):
            return "Replay control ownership was revoked by another command"
        state = self.backend.get_state_snapshot()
        system_state = int(getattr(state, "system_state", -1))
        if system_state not in (SYSTEM_STATE_READY, SYSTEM_STATE_RUN_FEEDBACK):
            return f"P4 left READY/RUN_FEEDBACK, state={system_state}"
        # 碰撞 HOLD 只冻结对应关节的舵机 ABS，不是遥操/Replay暂停条件。
        # 必须继续发送后续目标，P4才能在目标反向回撤至少1°时解除 HOLD。
        current_active = int(state.active_joint_mask)
        if active_mask & ~current_active:
            return "Active scope changed during Replay"
        return self.backend.replay_feedback_issue(state, active_mask)

    @staticmethod
    def _return_samples(samples: List[ReplayOutputSample], mask: int) -> Iterator[ReplayOutputSample]:
        # Prepared slots carry the last command. A sparse joint's first real
        # value can occur much later than frame zero; never return it to padding.
        end = samples[-1].targets
        first = list(end)
        seen = changed = 0
        distance = 0.0
        for sample in samples:
            new = sample.command_joint_mask & ~seen
            seen |= new
            while new:
                bit = new & -new
                new ^= bit
                joint = bit.bit_length() - 1
                first[joint] = sample.targets[joint]
                delta = abs(first[joint] - end[joint])
                if delta:
                    changed |= bit
                    distance = max(distance, delta)
            if seen == mask:
                break
        if not changed:
            return
        duration = max(REPLAY_RETURN_MIN_S, 1.5 * distance / REPLAY_RETURN_PEAK_DEG_S)
        steps = math.ceil(duration / REPLAY_OUTPUT_PERIOD_SECONDS)
        for step in range(1, steps + 1):
            t = step / steps
            alpha = t * t * (3 - 2 * t)
            targets = tuple(a + (b - a) * alpha for a, b in zip(end, first))
            yield ReplayOutputSample(step * REPLAY_OUTPUT_PERIOD_SECONDS, targets, changed)

    def _wait_until(self, deadline, token, mask, stop_event):
        while True:
            if stop_event.is_set():
                raise _ReplayAborted("Replay stopped")
            reason = self._runtime_reject_reason(token, mask)
            if reason:
                raise _ReplayAborted(reason)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            stop_event.wait(min(REPLAY_WAIT_POLL_SECONDS, remaining))

    def _run(self, trace, output_samples, token, stop_event, repeat_count, interval_s):
        status = self.status()
        abort_reason = ""

        def update(**changes):
            nonlocal status
            status = replace(status, **changes)
            with self._lock:
                self._status = status

        def send(sample, **progress):
            result = self.backend.send_joint_targets(
                sample.targets, source=f"Replay:{trace.name}", live=True,
                command_joint_mask=sample.command_joint_mask, motion_token=token,
            )
            if not result.sent:
                raise _ReplayAborted(result.message or "Failed to send Replay target")
            update(current_targets=sample.targets, current_joint_mask=sample.command_joint_mask, **progress)

        def wait(deadline):
            self._wait_until(deadline, token, status.effective_joint_mask, stop_event)

        try:
            while True:
                start = time.monotonic()
                for index, sample in enumerate(output_samples, 1):
                    deadline = start + sample.time_s
                    wait(deadline)
                    lag = time.monotonic() - deadline
                    if lag > REPLAY_TIMELINE_REBASE_THRESHOLD_SECONDS:
                        start += lag
                        update(timeline_rebase_count=status.timeline_rebase_count + 1,
                               timeline_shift_s=status.timeline_shift_s + lag)
                        self._emit("replay_timeline_rebase",
                                   f"file={trace.path}; lag_ms={lag * 1000:.1f}; "
                                   f"count={status.timeline_rebase_count}; "
                                   f"total_shift_ms={status.timeline_shift_s * 1000:.1f}")
                    send(sample, frame_index=index, elapsed_s=sample.time_s)
                if status.round_index == repeat_count:
                    break

                # Hold the end target first. Even a zero-duration, one-pose
                # loop must yield to cancellation and cannot spin unboundedly.
                update(message="Waiting between rounds")
                wait(time.monotonic() + max(interval_s, REPLAY_OUTPUT_PERIOD_SECONDS))
                update(message="Returning to start")
                for sample in self._return_samples(output_samples, status.effective_joint_mask):
                    # Never catch up a delayed return by bursting commands.
                    wait(time.monotonic() + REPLAY_OUTPUT_PERIOD_SECONDS)
                    send(sample)
                update(round_index=status.round_index + 1, message=f"Playing {trace.name}",
                       frame_index=0, elapsed_s=0.0)
        except _ReplayAborted as exc:
            abort_reason = str(exc)
        except Exception as exc:
            abort_reason = f"Replay error: {exc}"
        finally:
            with self._lock:
                if stop_event.is_set():
                    abort_reason = "Replay stopped"
                self.backend.end_replay_motion(token, discard_pending=bool(abort_reason))
                self._stop_event = self._token = None
                if abort_reason:
                    update(state="aborted", message=abort_reason)
                else:
                    update(state="completed", message=f"Replay completed: {trace.name}", elapsed_s=trace.duration_s)
            self._emit("replay_abort" if abort_reason else "replay_complete",
                       abort_reason or f"file={trace.path}; rounds={status.round_index}")

    def _set_status(self, state, message, **fields):
        with self._lock:
            self._status = ReplayStatus(state=state, message=message, **fields)

    def _emit(self, event_type: str, detail: str) -> None:
        sink = self._event_sink
        if sink is not None:
            try:
                sink(event_type, detail)
            except Exception:
                pass
