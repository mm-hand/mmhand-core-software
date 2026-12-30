"""application_actions.py - 非阻塞应用操作和只读展示快照。

职责：在现有 HandBackend 内管理设备发现、操作、Manual 草稿和展示。
线程：耗时操作串行执行；停止立即撤权；通信回调只更新有界曲线。
输入：用户请求、P4 新鲜快照和现有工作流事件。
输出：操作编号、只读快照及明确失败原因。
状态所有权：HandBackend 实例拥有操作和草稿；P4 拥有执行状态。
禁止依赖：禁止依赖 GUI、ROS2、Replay 实现或另建整机状态机。
"""

from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import asdict, dataclass
import math
from pathlib import Path
import threading
import time
from uuid import uuid4

from desktop.paths import RUN_DATA_DIR, CALIB_ACTIVE_SNAPSHOT_PATH, hand_dir, hand_file, relative_display
from .angle_mapping import get_spec, validate_manual_pair
from .calibration_diagnostics import (
    format_calibration_diagnostic, format_calibration_warning, format_calibration_batch_summary,
)
from .data_recording.recorder import DataSessionRecorder
from .data_recording.topic_schema import DEFAULT_TOPICS, TOPIC_FIELDNAMES
from .generated_control_parameters import DEFAULT_OUTPUT_MARGINS
from .host_calibration.config import joint_motors, shorten_sign
from .session_log import close_session_log, log_session, session_log_since
from .comm_layer import find_unique_usb_port
from .communication.connection_diagnostics import describe_connection_failure
from .console_snapshot import enrich_snapshot, motor_quality
from .hand_switch import HandSwitch, switch_ready
from .id_actions import IdResetActions
from .joint_order import JOINT_ORDER
from .manual_tightening import ManualTightening
from .user_issues import operation_issue, issue_text, host_issue, IssueMessage
from .tactile_geometry import FINGER_NAMES, SEGMENT_NAMES, SENSOR_ORDER
from .control_parameters import CURRENT_PATH, ControlParameterStore
from .protocol import (
    ServoOnlineCheck,
    DIRECT_SERVO_SPEED, DIRECT_SERVO_ACC,
    ControlMode, ENCODER_COUNT, MOTOR_COUNT, DUAL_TENDON_JOINT_INDICES, SYSTEM_STATE_UNCONTROLLABLE,
    VALID_MOTOR_MASK,
    SYSTEM_STATE_IDLE, SYSTEM_STATE_READY, SYSTEM_STATE_RUN_DIRECT,
    SYSTEM_STATE_RUN_FEEDBACK, SYSTEM_STATE_PULL_JOINT_INTO_WORKSPACE_RUNNING,
    SYSTEM_STATE_JOINT_BEYOND_WORKSPACE,
    STATE_SYNC_ALL,
    CMD_RESET, CMD_CONTROL_RELEASE, CMD_PULL_JOINT_INTO_WORKSPACE, PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED,
    SERVO_TARGET_OWNER_CONTROL, SERVO_ROUTE_FAULTED,
)

# 串口枚举在 Windows 上每次约 20-100ms；0.2s 轮询会持续占用 ~12% 单核。
# 设备列表 1s 刷新一次即可满足人工连接操作，连接失败时随后快速重试。
DEVICE_DISCOVERY_INTERVAL_S = 1.0
P4_RECONNECT_INTERVAL_S = 2.0

# P4 回正超时为 10 秒，主机多留 5 秒等待状态回报。
PULL_JOINT_INTO_WORKSPACE_HOST_TIMEOUT_S = 15

# System 状态标签直接对应 P4 的 7 种状态；'Unknown' 只用于未列出的编号。
_P4_STATE_DEVICE_LABELS = {
    SYSTEM_STATE_UNCONTROLLABLE: 'Stopped',
    SYSTEM_STATE_IDLE: 'Idle',
    SYSTEM_STATE_READY: 'Ready',
    SYSTEM_STATE_RUN_DIRECT: 'Direct',
    SYSTEM_STATE_RUN_FEEDBACK: 'Running',
    SYSTEM_STATE_PULL_JOINT_INTO_WORKSPACE_RUNNING: 'Pull Joint into Workspace',
    SYSTEM_STATE_JOINT_BEYOND_WORKSPACE: 'Joint Beyond Workspace',
}


@dataclass(frozen=True)
class OperationResult:
    accepted: bool
    operation_id: str | None
    message: str


@dataclass(frozen=True)
class DeviceChoice:
    port: str
    description: str


# 电机不能动的分类：同一套口径用于点击前的拒绝和报错历史，避免两处各写一套文案。
_READINESS_RULES = (
    ('offline', 'DIR-3102', 'not responding on the servo bus'),
    ('conflict', 'DIR-3102', 'sharing a servo ID with another motor'),
    ('faulted', 'DIR-3106', 'reporting a servo fault'),
    ('overflow', 'DIR-3103', 'outside the servo position range'),
    ('unknown', 'DIR-3103', 'multi-turn position not recovered'),
)


def _motor_scope(motors):
    """M10–M14：连续区间折叠，避免 27 个名字刷屏。"""
    runs, start, previous = [], None, None
    for motor in sorted(motors):
        if start is None:
            start = previous = motor
        elif motor == previous + 1:
            previous = motor
        else:
            runs.append((start, previous))
            start = previous = motor
    if start is not None:
        runs.append((start, previous))
    return ', '.join(f'M{low:02d}' if low == high else f'M{low:02d}–M{high:02d}' for low, high in runs)


def motor_readiness(state, mask):
    """选中电机里不能动的那些：{motor, bus, reason}。空列表表示可以尝试使能。"""
    blockers = []
    for motor in range(MOTOR_COUNT):
        bit = 1 << motor
        if not mask & bit:
            continue
        reason = ('offline' if not state.servo_online_bitmap & bit
                  else 'conflict' if state.servo_route_conflict_bitmap & bit
                  else 'faulted' if state.servo_route_state[motor] == SERVO_ROUTE_FAULTED
                  else 'overflow' if state.servo_turn_overflow_bitmap & bit
                  else 'unknown' if state.multi_turn_unknown_bitmap & bit
                  else None)
        if reason:
            blockers.append({'motor': motor, 'bus': int(state.servo_route_bus[motor]), 'reason': reason})
    return blockers


def direct_enable_issue(state, mask):
    """把阻塞原因变成一条带具体电机/总线/关节的 IssueMessage；无阻塞返回 None。"""
    from .motor_mapping import MOTOR_TO_JOINT_INDEX
    blockers = motor_readiness(state, mask)
    if not blockers:
        return None
    scope = _motor_scope(b['motor'] for b in blockers)
    reasons = {reason: [] for reason, _code, _words in _READINESS_RULES}
    for blocker in blockers:
        reasons[blocker['reason']].append(blocker['motor'])
    parts, codes = [], []
    for reason, code, words in _READINESS_RULES:
        if not reasons[reason]:
            continue
        codes.append(code)
        parts.append(f"{_motor_scope(reasons[reason])} {words}")
    detail = []
    if reasons['offline'] or reasons['conflict']:
        counts = list(state.servo_bus_device_count)
        silent = [f'BUS{bus}' for bus, count in enumerate(counts) if count == 0]
        dead_buses = ', '.join(silent) + ' 0 devices' if 0 < len(silent) < len(counts) else ''
        detail.append('no response' + (f' · {dead_buses}' if dead_buses else ''))
    if reasons['faulted']:
        detail.append('servo fault')
    if reasons['overflow']:
        detail.append('position outside range')
    if reasons['unknown']:
        joints = sorted({MOTOR_TO_JOINT_INDEX[motor] for motor in reasons['unknown']})
        detail.append('position not recovered (' + ', '.join(f'J{joint:02d}' for joint in joints) + ')')
    return IssueMessage('; '.join(parts) + '.', codes[0], scope=scope, detail=f"{scope} · " + ' · '.join(detail))


class ApplicationActions(IdResetActions):
    """HandBackend 的应用能力；复用同一控制器和标定事务。"""

    def _init_application_actions(self):
        self._init_id_reset()
        self._control_parameters = ControlParameterStore(hand_file(CURRENT_PATH, self.hand_side))
        self._control_parameter_sync = 'INVALID' if self._control_parameters.error else 'PENDING'
        # P4 在 RESET/状态过渡时会短暂拒绝参数 SET（ACK status=8）。保留次数与
        # 下次重试时间，让后台轮询按 0.5/1/2s 退避重试，而不是一次失败就卡死。
        self._control_parameter_retry_count = 0
        self._control_parameter_retry_after = 0.0
        self._application_lock = threading.RLock()
        self._application_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='mmhand-operation')
        self._application_epoch = 0
        self._hand_switch = None
        self._stop_successor = None
        self._application_busy = None
        self._application_connect = None
        self._p4_reconnect_identity = None
        self._p4_reconnect_at = None
        self._application_operations = deque(maxlen=64)
        self._dismissed_p4_history = ()
        self._manual_drafts = {}
        self._manual_capture_status = {}
        self._manual_saved_pairs = {}
        self._manual_tightening = ManualTightening()
        self._tightening_reset_pending = True
        self._selected_joints = ()
        self._devices = ()
        self._discovery_error = ''
        self._application_closed = False
        self._application_stop = threading.Event()
        self._discovery_thread = None
        self._ros_available = False
        self._ros_reason = 'ROS2 is not running'
        self._replay_service = None
        self._replay_start_id = None
        self._curve_history = deque(maxlen=1800)
        self._curve_stamp = None
        self._component_history = deque(maxlen=1800)
        self._component_stamp = None
        self._recorder = DataSessionRecorder()
        self._recording_error = ''
        self._last_operation_message = 'Select a device to connect. Startup does not authorize motion.'
        self._calibration_operation_id = None
        self._calibration_prepare_thread = None
        self._estop_requested_at = 0.0
        self._direct_sequence = 0
        self._selected_motors = ()
        self._displayed_motor_abs_zero_generations = [0] * MOTOR_COUNT
        self._save_data = True
        self._recording_topics = tuple(DEFAULT_TOPICS)
        self._recording_started_at = 0.0
        self._recording_lock = threading.Lock()
        self._recording_thread = None
        self._import_previews = {}
        self._preview_generation = 0
        self._recording_path = ''
        self._import_operation_id = None
        self._motor_transactions = {}
        self._joint_transactions = {}
        self._import_scope = 0
        self.register_calibration_workflow_callback(self._application_calibration_event)

    def control_parameter_snapshot(self):
        return self._control_parameters.snapshot()

    def _update_input_filter(self):
        from .teleop_input import InputFilterConfig, TeleopInputFilter
        with self._ros2_output_lock:
            self._ros2_input_filter = TeleopInputFilter(
                count=ENCODER_COUNT,
                config=InputFilterConfig(**self._control_parameters.snapshot()['ros2_input']))

    def request_save_control_parameters(self, proposed):
        with self._application_lock:
            if self._application_closed or self._hand_switch:
                return OperationResult(False, None, 'This hand session is closed or switching.')
            if self._calibration_operation_id or self._calibration_workflow.is_host_calibration_active():
                return OperationResult(False, None, 'Wait for calibration to finish before changing control parameters')
            try:
                self._control_parameters.save(proposed)
                self._control_parameter_sync = 'PENDING'
                self._controller._applied_output_margins = None
                self._control_parameter_retry_count = 0
                self._control_parameter_retry_after = 0.0
                return OperationResult(True, None, 'Parameters saved; P4 synchronization pending until idle')
            except (OSError, ValueError, TypeError) as exc:
                return OperationResult(False, None, str(exc))

    def request_apply_control_parameters(self, proposed):
        """保存并立即尝试同步；P4 非 idle 时由设备轮询稍后应用。"""
        saved = self.request_save_control_parameters(proposed)
        if not saved.accepted:
            return saved
        self._schedule_control_parameter_sync()
        if self._control_parameter_sync.startswith('APPLIED'):
            return OperationResult(True, None, self._control_parameter_sync)
        return OperationResult(True, None, 'Parameters saved; P4 synchronization pending until idle')

    def request_restore_control_defaults(self):
        with self._application_lock:
            if self._application_closed or self._hand_switch:
                return OperationResult(False, None, 'This hand session is closed or switching.')
            if self._calibration_operation_id or self._calibration_workflow.is_host_calibration_active():
                return OperationResult(False, None, 'Wait for calibration to finish before changing control parameters')
            try:
                self._control_parameters.restore_defaults()
                self._control_parameter_sync = 'PENDING'
                self._controller._applied_output_margins = None
                self._control_parameter_retry_count = 0
                self._control_parameter_retry_after = 0.0
                return OperationResult(True, None, 'Default parameters restored; P4 synchronization pending until idle')
            except (OSError, ValueError, TypeError) as exc:
                return OperationResult(False, None, str(exc))

    def _synchronize_control_parameters(self, epoch):
        if self._control_parameters.error:
            self._control_parameter_sync = 'INVALID'
            return False, self._control_parameters.error
        self._control_parameter_sync = 'SYNCING'
        try:
            data = self.control_parameter_snapshot()
            revision, crc, ramp_revision, ramp_crc = self.comm.apply_control_parameters(
                data, cancelled=lambda: epoch != self._application_epoch)
            with self._application_lock:
                if epoch != self._application_epoch:
                    self._control_parameter_sync = 'PENDING'
                    return False, 'Parameter synchronization cancelled by STOP'
                latest = self.control_parameter_snapshot()
                if data['revision'] != latest['revision'] or data['ramp_revision'] != latest['ramp_revision']:
                    self._control_parameter_sync = 'PENDING'
                    return False, 'Parameters changed during synchronization; apply the new revision first'
                with self._controller.state_lock:
                    self._controller._applied_output_margins = (
                        int(data['output']['lut_release_margin_counts']),
                        int(data['output']['lut_tight_margin_counts']),
                        DEFAULT_OUTPUT_MARGINS[2])
                self._control_parameter_sync = (
                    f'APPLIED revision {revision} / {crc:08X} '
                    f'ramp {ramp_revision} / {ramp_crc:08X}')
                self._control_parameter_retry_count = 0
                self._control_parameter_retry_after = 0.0
                self._update_input_filter()
                return True, 'P4 control parameters applied and read back'
        except InterruptedError as exc:
            self._control_parameter_sync = 'PENDING'
            self._control_parameter_retry_after = 0.0
            return False, str(exc)
        except Exception as exc:
            self._control_parameter_retry_count += 1
            if self._control_parameter_retry_count < 3:
                delay = 0.5 * (2 ** (self._control_parameter_retry_count - 1))
                self._control_parameter_retry_after = time.monotonic() + delay
                self._control_parameter_sync = (
                    f'PENDING retry {self._control_parameter_retry_count}/3 after {delay:.1f}s: {exc}'
                )
                return False, str(exc)
            self._control_parameter_retry_after = 0.0
            self._control_parameter_sync = f'FAILED: {exc}'
            return False, str(exc)

    def _schedule_control_parameter_sync(self):
        if (self._hand_switch or not self._control_parameter_sync.startswith('PENDING') or not self.is_comm_connected()
                or not getattr(self.comm, '_protocol_compatible', False)): return
        if time.monotonic() < self._control_parameter_retry_after:
            return
        state = self.get_state_snapshot()
        if (self._application_busy or self._calibration_workflow.is_host_calibration_active() or
                not self._fresh_application_state() or
                state.control_enabled or state.servo_target_owner or
                state.system_state not in (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE, SYSTEM_STATE_READY, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)):
            return
        self._control_parameter_sync = 'SYNCING'
        result = self.submit_operation('Apply Control Parameters', self._synchronize_control_parameters)
        if not result.accepted: self._control_parameter_sync = 'PENDING'

    def open_application(self, *, discover=None, replay_service=None):
        """进程级启动；页面刷新不调用此方法。"""
        with self._application_lock:
            if self._discovery_thread or self._application_closed:
                return
            self._replay_service = replay_service
            if discover is None:
                from .comm_layer import list_ports
                discover = list_ports

            def poll():
                next_device_scan = 0.0
                while not self._application_stop.is_set():
                    if self._hand_switch:
                        self._application_stop.wait(0.2)
                        continue
                    now = time.monotonic()
                    if now >= next_device_scan:
                        next_device_scan = now + DEVICE_DISCOVERY_INTERVAL_S
                        try:
                            choices = tuple(DeviceChoice(str(port), str(description))
                                            for port, description in discover())
                            with self._application_lock:
                                self._devices = choices
                                self._discovery_error = ''
                        except Exception as exc:
                            with self._application_lock:
                                self._devices = ()
                                self._discovery_error = f'Device discovery failed: {exc}'
                            # Enumeration failure hides UI state; retry soon once,
                            # then fall back to the normal 2 s cadence.
                            next_device_scan = time.monotonic() + 0.5
                    comm = self.tactile_comm
                    if comm is not None and self.tactile_port and not self.is_tactile_serial_connected() and time.time() >= self._next_tactile_reconnect_ts:
                        self._next_tactile_reconnect_ts = time.time() + 1.0
                        try:
                            comm.connect()
                        except Exception as exc:
                            log_session('COMM', f'S3 reconnect failed: {exc}')
                    self._poll_p4_reconnect(now)
                    self._reconcile_recording()
                    self._schedule_control_parameter_sync()
                    self._application_stop.wait(0.2)

            self._discovery_thread = threading.Thread(target=poll, name='mmhand-devices', daemon=True)
            self._discovery_thread.start()

    def _poll_p4_reconnect(self, now):
        with self._application_lock:
            identity = self._p4_reconnect_identity
            if self._application_closed or self._hand_switch or identity is None or self.is_comm_connected():
                self._p4_reconnect_at = None
                return
            if self._p4_reconnect_at is None:
                self._p4_reconnect_at = now + P4_RECONNECT_INTERVAL_S
            if now < self._p4_reconnect_at or self._application_busy:
                return
            self._p4_reconnect_at = now + P4_RECONNECT_INTERVAL_S

        try:
            port = find_unique_usb_port(identity)
        except Exception as exc:
            log_session('COMM', f'P4 reconnect discovery failed: {exc}')
            return
        with self._application_lock:
            if port and identity == self._p4_reconnect_identity and not self.is_comm_connected():
                self._queue_connect(port, reconnect_identity=identity)

    @property
    def application_closed(self):
        return self._application_closed

    def link_in_use(self, name):
        # A dropped cable is not a disconnect: discovery can still reopen it.
        if name == 's3':
            return self.tactile_comm is not None or self.is_tactile_serial_connected()
        return bool(self.is_comm_connected() or self._connected_at_monotonic
                    or self._p4_reconnect_identity is not None)

    def hand_switch_blocker(self, *, connecting=False):
        with self._application_lock:
            if self._application_closed:
                return 'This hand session is closed.'
            if self.link_in_use('s3'):
                return 'Disconnect S3 before switching hands.'
            if (self._hand_switch or not connecting and (self._application_busy or self._application_connect)
                    or self._manual_transaction_active or self._calibration_operation_id or self._import_operation_id
                    or (self._calibration_prepare_thread and self._calibration_prepare_thread.is_alive())
                    or self._calibration_workflow.is_host_calibration_active()
                    or self._calibration_workflow.is_import_active()
                    or self._replay_motion_active or self.ros2_output_armed()
                    or (self._replay_service and self._replay_service.is_running())
                    or (self._recording_thread and self._recording_thread.is_alive())
                    or self._controller._servo_rebase_zero_unresolved_mask
                    or self._controller._servo_rebase_zero_capture_mask):
                return 'Wait for the current operation to finish before switching hands.'
            if not connecting and not self.link_in_use('p4'):
                return ''
            if self._estop_requested_at:
                return 'STOP is pending. Check P4 before switching hands.'
            if connecting:
                return ''
            if not self.is_comm_connected():
                return 'Disconnect the pending P4 connection before switching hands.'
            if not self.comm.hand_binding or not self.comm.usb_identity:
                return 'Disconnect P4 first. Online hand switching requires the unified firmware and USB identity.'
            state = self.get_current_state()
            if not state.protocol_compatible or not switch_ready(state):
                return 'Wait for idle P4, no faults and complete servo feedback before switching hands.'
            return ''

    def switch_to(self, target):
        with self._application_lock:
            reason = self.hand_switch_blocker()
            if reason:
                raise RuntimeError(reason)
            diagnostics = self.comm.connection_diagnostics() if self.is_comm_connected() else None
            epoch = self._application_epoch
        if diagnostics is None:
            self.close_application(for_hand_switch=True)
            return
        self._switch_p4(target, diagnostics, epoch)
        try:
            self._finish_close(for_hand_switch=True)
        except Exception as exc:
            # The new hand already owns the live port. Do not discard it on a cleanup error.
            log_session('APP', f'Previous hand session cleanup failed: {exc}')

    def _switch_p4(self, target, diagnostics, epoch):
        connecting = target is self
        with self._application_lock, self._ros2_output_lock:
            reason = self.hand_switch_blocker(connecting=connecting)
            if reason:
                raise RuntimeError(reason)
            if (not diagnostics.get('binding') or not diagnostics.get('usb_identity')
                    or diagnostics.get('device_hand') == target.hand_side
                    or not connecting and not self.is_comm_connected()):
                raise RuntimeError('P4 identity or original hand could not be confirmed.')
            switch = HandSwitch(self, epoch, diagnostics, target.hand_side)
            switch.check()
            self._hand_switch = target._hand_switch = switch
            self._p4_reconnect_identity = self._p4_reconnect_at = None
        try:
            switch.run(target)
            switch.check()
            target_epoch = target._application_epoch
            saved_pairs = target._load_manual_pairs()
            switch._verify_usb()
            with self._application_lock, target._application_lock:
                switch.check()
                if (target.application_closed or target._application_epoch != target_epoch
                        or target.comm is not switch.link or not switch.verified(target.get_state_snapshot())):
                    raise RuntimeError('P4 changed during hand switch. Check the device before reconnecting.')
                target._publish_p4_connection(saved_pairs, automatic=False)
                if not connecting:
                    self._stop_successor = target
                    self._application_closed = True
                switch.link.probing = False
        except Exception:
            switch.abort(target)
            raise
        finally:
            with self._application_lock, target._application_lock:
                self._hand_switch = target._hand_switch = None

    def close_application(self, *, for_hand_switch=False):
        with self._application_lock:
            if for_hand_switch:
                if self.link_in_use('p4'):
                    raise RuntimeError('Disconnect P4 before closing this session.')
                # Recheck under the same lock as submit_operation, even if the UI was idle.
                reason = self.hand_switch_blocker()
                if reason:
                    raise RuntimeError(reason)
            if self._application_closed:
                return
            self._application_closed = True
            self._p4_reconnect_identity = None
        self._finish_close(for_hand_switch=for_hand_switch)

    def _finish_close(self, *, for_hand_switch):
        if not for_hand_switch:
            self.stop_motion(emergency=True, source='application shutdown')
        self._application_stop.set()
        if self._discovery_thread:
            self._discovery_thread.join(timeout=2)
        if self._recording_thread:
            self._recording_thread.join(timeout=5)
        self._application_executor.shutdown(wait=True, cancel_futures=True)
        if self._replay_service:
            self._replay_service.shutdown()
        self._recorder.stop()
        self.set_recording_packet_sink(None)
        # A hand switch already closed the old transport and flushed its anchors.
        if not for_hand_switch:
            self.disconnect_tactile_serial()
            self.shutdown(stop_lower=True)
        self._calibration_workflow._executor.shutdown(wait=True, cancel_futures=True)
        if not for_hand_switch:
            close_session_log()

    def acknowledge_calibration_alert(self, operation_id):
        """Mark one calibration result dialog as shown; survives page reloads."""
        if not operation_id:
            return OperationResult(False, None, 'Missing operation id')
        with self._application_lock:
            for item in self._application_operations:
                if item.get('operation_id') == operation_id:
                    if item.get('calibration_alert'):
                        item['alert_acknowledged'] = True
                        return OperationResult(True, None, 'Calibration alert acknowledged')
                    return OperationResult(False, None, 'Operation has no calibration alert')
        return OperationResult(False, None, 'Unknown operation')

    def log_operation(self, message):
        log_session('APP', message)

    def clear_operation_errors(self):
        """Dismiss Errors history without changing live P4 state or diagnostic evidence."""
        history = self.get_state_snapshot().safety_event_history
        with self._application_lock:
            removed = sum(1 for item in self._application_operations if item.get('status') == 'FAILED')
            self._application_operations = deque(
                (item for item in self._application_operations if item.get('status') != 'FAILED'),
                maxlen=self._application_operations.maxlen)
            dismissed = sum(event not in self._dismissed_p4_history for event in history)
            self._dismissed_p4_history = tuple(history)
        log_session('APP', f'Cleared {removed} failed operation records and dismissed {dismissed} P4 events')
        return OperationResult(True, None, f'Cleared {removed + dismissed} error records')

    def record_operation_issue(self, message, *, name='Request rejected', scope='System'):
        """Persist a synchronous rejection for the same Details/history as async failures."""
        with self._application_lock:
            operation_id = uuid4().hex[:12]
            item = dict(operation_id=operation_id, name=name, time=time.strftime('%H:%M:%S'),
                        scope=scope, status='RUNNING', message=str(message), phase='rejected',
                        notification_shown=True)
            self._application_operations.append(item)
            self._finish_application_operation(operation_id, False, message, phase='rejected')
            return deepcopy(item['user_issue'])

    def log_since(self, sequence=0):
        return session_log_since(sequence)

    def set_ros_availability(self, available, reason=''):
        with self._application_lock:
            self._ros_available = bool(available)
            self._ros_reason = str(reason)

    def calibration_storage_paths(self):
        default = hand_file(CALIB_ACTIVE_SNAPSHOT_PATH, self.hand_side)
        try:
            current = self._controller.calibration_snapshot_path
        except (ValueError, RuntimeError):
            current = default
        return dict(current=str(current), default=str(default), data_dir=relative_display(default.parent))

    @property
    def run_data_dir(self):
        return hand_dir(RUN_DATA_DIR, self.hand_side)

    def request_task_diagnostics(self, enabled):
        return self.submit_operation('Task Diagnostics Subscription', lambda _: (self.set_task_diag_subscription(bool(enabled)), 'Task diagnostics subscription requested'))

    def request_replay_upload(self, name, content):
        def load(_):
            if not self._replay_service:
                return False, 'Replay service is not running'
            directory = self.run_data_dir / 'imports'
            directory.mkdir(parents=True, exist_ok=True)
            path = directory / (uuid4().hex + '_' + Path(name).name)
            path.write_bytes(content)
            trace = self._replay_service.load_csv(path)
            return True, f'Motion imported: {trace.frame_count} frames, {trace.duration_s:.2f} s'
        return self.submit_operation('Import Motion', load, requires_device=False)

    def _application_observe(self, state):
        stamp = (state.encoder_mapped_p4_time_ms, state.servo_feedback_p4_time_ms)
        with self._application_lock:
            trace_stamp = (state.control_trace_p4_time_ms, state.control_trace_sequence)
            if state.has_control_trace and trace_stamp != self._component_stamp:
                self._component_stamp = trace_stamp
                self._component_history.append(dict(host_time=time.time(), p4_time_ms=trace_stamp[0],
                    sequence=trace_stamp[1], components=deepcopy(state.control_trace_components),
                    detail=deepcopy(state.control_trace_detail), commands=list(state.control_trace_motor_command_abs),
                    mask=state.control_trace_motor_command_mask))
            if stamp != self._curve_stamp and state.has_sensor_data:
                self._curve_stamp = stamp
                now = time.time()
                telem = bool(state.servo_telem_last_rx_ts) and 0 <= now - state.servo_telem_last_rx_ts <= 0.6
                loads = [int(state.servo_load[m]) if telem and state.servo_telem_online[m] else None
                         for m in range(MOTOR_COUNT)]
                if self._curve_history and now - self._curve_history[-1]['host_time'] > 0.6:
                    self._curve_history.append({'host_time': now - 0.001, 'p4_time_ms': state.p4_time_ms,
                        'angles': [None] * ENCODER_COUNT, 'targets': [None] * ENCODER_COUNT,
                        'loads': [None] * MOTOR_COUNT})
                fresh = self._mapped_feedback_fresh(state)
                encoders = state.encoders
                self._curve_history.append({
                    'host_time': now, 'p4_time_ms': state.p4_time_ms,
                    'angles': [e.current_angle_deg if fresh and not e.angle_error else None for e in encoders],
                    'targets': [e.target_angle_deg for e in encoders],
                    'loads': loads,
                })

    def _application_observe_identity(self, device_id):
        with self._application_lock:
            connection = self._application_connect
            if connection is not None and connection['epoch'] != self._application_epoch:
                return False
            initial_identity = (connection is not None
                                and connection['operation_id'] == self._application_busy
                                and connection['epoch'] == self._application_epoch
                                and not connection['device_id'])
            if initial_identity and device_id:
                # The first identity belongs to this Connect, even on a reconnect.
                connection['device_id'] = device_id
            if device_id == self._last_reported_device_id:
                return False
            self._last_reported_device_id = device_id
            if not initial_identity:
                self._application_epoch += 1
                self._controller._applied_output_margins = None
                self._control_parameter_sync = 'PENDING'
            self._manual_drafts.clear()
            self._manual_saved_pairs.clear()
            self._import_previews.clear()
            return True

    def _finish_application_operation(self, operation_id, ok, message, *, phase=None, user_issue=None):
        with self._application_lock:
            for item in self._application_operations:
                if item['operation_id'] == operation_id:
                    item.update(status='SUCCESS' if ok else 'FAILED', message=str(message),
                                phase=phase or ('complete' if ok else 'failed'),
                                finished_at=time.time())
                    if not ok:
                        item['user_issue'] = user_issue or operation_issue(
                            message, scope=item.get('scope', 'System')).to_dict()
                        log_session('USER_ISSUE', issue_text(item['user_issue']))
                    break
            self._last_operation_message = str(message)
            log_session('APP', f'{operation_id} {"SUCCESS" if ok else "FAILED"}: {message}')
            self._recorder.event('operation_result', source='APP', detail=f'{operation_id}: {message}')
            if self._application_busy == operation_id:
                self._application_busy = None
            if (self._application_connect is not None
                    and self._application_connect['operation_id'] == operation_id):
                self._application_connect = None

    def submit_operation(self, name, action, *, requires_device=True, cleanup=False,
                         scope='Global', p4_connection=False, automatic=False):
        with self._application_lock:
            if self._application_closed or self._hand_switch:
                return OperationResult(False, None, 'Application is shutting down or switching hands')
            if not cleanup and (self._application_busy or self._calibration_workflow.is_host_calibration_active() or self._calibration_workflow.is_import_active()):
                return OperationResult(False, None, 'An operation is still finishing. Use STOP to cancel.')
            if requires_device and not self._fresh_application_state():
                return OperationResult(False, None, 'P4 is disconnected or status data is stale. Check the connection.')
            operation_id = uuid4().hex[:12]
            epoch = self._application_epoch
            stop_requested_at = self._estop_requested_at
            self._application_busy = operation_id
            connection = {'operation_id': operation_id, 'epoch': epoch,
                          'device_id': '', 'automatic': automatic} if p4_connection else None
            if connection is not None and not cleanup:
                self._application_connect = connection
            self._application_operations.append({'operation_id': operation_id, 'name': name,
                                                 'time': time.strftime('%H:%M:%S'), 'scope': scope,
                                                 'status': 'PENDING', 'message': 'Accepted', 'phase': 'queued'})

            def worker():
                try:
                    with self._application_lock:
                        if epoch != self._application_epoch or self._application_closed:
                            self._finish_application_operation(operation_id, False, 'Operation cancelled')
                            return
                        if connection is not None:
                            self._application_connect = connection
                        for item in self._application_operations:
                            if item['operation_id'] == operation_id:
                                item.update(status='RUNNING', phase='running')
                    ok, message = action(epoch)
                    with self._application_lock:
                        cancelled = epoch != self._application_epoch
                        if cancelled:
                            ok, message = False, 'Operation cancelled. A device write may have completed; check the readback.'
                        if not (cancelled and p4_connection):
                            self._finish_application_operation(operation_id, ok, message)
                            return
                        stop_lower = not automatic or self._estop_requested_at != stop_requested_at
                    # Join controller callbacks outside the application lock;
                    # cancellations during saved-state loading also close P4.
                    self.disconnect(stop_lower=stop_lower)
                    self._finish_application_operation(operation_id, ok, message)
                except Exception as exc:
                    self._finish_application_operation(operation_id, False, f'{name} failed: {exc}')

            try:
                self._application_executor.submit(worker)
            except RuntimeError:
                self._finish_application_operation(operation_id, False, 'The operation worker is closed')
                return OperationResult(False, None, 'The operation worker is closed')
            log_session('APP', f'{operation_id} {name} queued')
            return OperationResult(True, operation_id, f'{name} accepted')

    def _fresh_application_state(self):
        state = self.get_state_snapshot()
        return (self.is_comm_connected() and state.has_system_status_data and
                0 <= time.monotonic() - state.received_at('system_status_last_rx_ts') <= 0.6)

    @staticmethod
    def _mapped_feedback_fresh(state):
        # SYSTEM_STATUS can precede a newly sampled angle by one heartbeat.
        delta = ((state.p4_time_ms - state.encoder_mapped_p4_time_ms + 0x80000000) & 0xffffffff) - 0x80000000
        return (state.has_sensor_data and 0 <= time.monotonic() - state.received_at('encoder_mapped_last_rx_ts') <= 0.6
                and abs(delta) <= 600)

    def _wait_application(self, predicate, epoch, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and epoch == self._application_epoch:
            if predicate(self.get_state_snapshot()):
                return True
            self._application_stop.wait(0.01)
        return False

    def request_tactile_force_zero(self):
        def zero(epoch):
            attempted, verified = self.comm.zero_tactile_force(
                (uuid4().int & 0xFFFFFFFF) or 1,
                cancelled=lambda: epoch != self._application_epoch,
            )
            passed = verified.bit_count()
            unverified = attempted & ~verified
            offline = len(SENSOR_ORDER) - attempted.bit_count()
            summary = f'Tactile zeroing: {passed} verified, {unverified.bit_count()} unverified, {offline} offline.'
            if not attempted:
                return False, IssueMessage(f'{summary} No tactile modules are online.',
                                           'HOST_TACTILE_ZERO_OFFLINE', detail=summary)
            if unverified:
                modules = ', '.join(f'{FINGER_NAMES[finger]} {SEGMENT_NAMES[segment]}'
                                    for index, (finger, segment) in enumerate(SENSOR_ORDER)
                                    if unverified & (1 << index))
                detail = f'{summary} Unverified modules: {modules}.'
                return False, IssueMessage(f'{detail} Unload the hand before retrying.',
                                           'HOST_TACTILE_ZERO_UNVERIFIED', detail=detail)
            return True, summary

        return self.submit_operation('Tactile force zeroing', zero, scope='Tactile')

    def request_connect(self, port, *, tactile=False):
        if not str(port).strip():
            return OperationResult(False, None, 'Select a device.')
        with self._application_lock:
            if tactile:
                return self._queue_connect(port, tactile=True)
            active = self._application_connect
            replacing = bool(active and active['automatic']
                             and active['operation_id'] == self._application_busy)
            if replacing:
                self._application_epoch += 1
            result = self._queue_connect(port, replacing=replacing)
            if result.accepted:
                self._p4_reconnect_identity = None
                self._p4_reconnect_at = None
            return result

    def _queue_connect(self, port, *, tactile=False, reconnect_identity=None, replacing=False):
        automatic = reconnect_identity is not None

        def ready_or_rejected(state):
            if getattr(self.comm, 'handshake_rejected', False) is True:
                return True
            return (self._fresh_application_state() and state.protocol_compatible
                    and (not automatic or (not state.control_enabled and not state.servo_target_owner)))

        def connect(epoch):
            if automatic:
                with self._application_lock:
                    if reconnect_identity != self._p4_reconnect_identity:
                        return False, 'Connection cancelled'
                if find_unique_usb_port(reconnect_identity) != port:
                    return False, 'The P4 USB device is no longer uniquely available'
            ok = self.connect_tactile_serial(port) if tactile else self.connect(port)
            if epoch != self._application_epoch:
                if tactile:
                    self.disconnect_tactile_serial()
                return False, 'Connection cancelled'
            if ok and automatic and getattr(self.comm, 'usb_identity', None) != reconnect_identity:
                self.disconnect(stop_lower=False)
                return False, 'P4 USB identity changed during reconnect'
            if not tactile:
                diagnostics = None if ok else self._controller.last_handshake_failure
                if ok:
                    finished = self._wait_application(ready_or_rejected, epoch, 10)
                    if epoch != self._application_epoch:
                        return False, 'Connection cancelled'
                    if not finished or getattr(self.comm, 'handshake_rejected', False) is True:
                        getter = getattr(self.comm, 'connection_diagnostics', None)
                        diagnostics = getter() if callable(getter) else {'port': str(port)}
                        self.disconnect(stop_lower=False)
                if diagnostics is not None:
                    if (not automatic and diagnostics.get('binding') and diagnostics.get('usb_identity')
                            and diagnostics.get('device_hand') != self.hand_side
                            and diagnostics.get('hello_status') is None):
                        self._switch_p4(self, diagnostics, epoch)
                        return True, f'P4 connected in {self.hand_side.title()} mode; motion disabled'
                    log_session('COMM', f'P4 connection failed observations={diagnostics}')
                    message = describe_connection_failure(diagnostics)
                    if diagnostics.get('handshake_rejected'):
                        with self._application_lock:
                            self._p4_reconnect_identity = self._p4_reconnect_at = None
                        device = diagnostics.get('device_hand')
                        wrong_hand = device and device != diagnostics['selected_hand']
                        code = 'HOST_HAND_MISMATCH' if wrong_hand else 'HOST_FIRMWARE_MISMATCH'
                        return False, IssueMessage(message, code, detail=message)
                    return False, message + ' No device reset or motor enable was performed.'
                if ok:
                    saved_pairs = self._load_manual_pairs()
                    with self._application_lock:
                        if epoch != self._application_epoch or self._application_closed:
                            return False, 'Connection cancelled'
                        self._publish_p4_connection(saved_pairs, automatic=automatic)
            if ok:
                return True, 'S3 connected' if tactile else 'P4 connected; valid protocol status received'
            detail = ('Check the device and port availability.' if tactile else
                      self._controller.last_sync_status)
            return False, f'Connection failed on {port}: {detail}'

        name = 'Reconnect P4' if automatic else 'Connect S3' if tactile else 'Connect P4'
        return self.submit_operation(name, connect, requires_device=False, cleanup=replacing,
                                     p4_connection=not tactile, automatic=automatic)

    def _load_manual_pairs(self):
        try:
            from .calibration_snapshot import parse_mask
            payload = self._calibration_workflow._store.load()
            self._calibration_workflow._validate_device_identity(payload)
            valid = parse_mask(payload.get('manual_reference_valid_bitmap'))
            return {j: (payload['manual_reference_min_raw'][j], payload['manual_reference_max_raw'][j])
                    for j in range(ENCODER_COUNT) if valid & (1 << j)}
        except (OSError, ValueError, KeyError):
            return {}

    def _publish_p4_connection(self, saved_pairs, *, automatic):
        # Caller holds the application lock and has rechecked the initiating epoch.
        self._control_parameter_sync = 'INVALID' if self._control_parameters.error else 'PENDING'
        self._p4_reconnect_at = None
        if not automatic:
            self._p4_reconnect_identity = getattr(self.comm, 'usb_identity', None)
        self._selected_joints = ()
        self._selected_motors = ()
        self._curve_history.clear()
        self._component_history.clear()
        self._curve_stamp = self._component_stamp = None
        self._manual_drafts.clear()
        self._motor_transactions.clear()
        self._joint_transactions.clear()
        self._manual_saved_pairs = saved_pairs

    def request_disconnect(self, *, tactile=False):
        if not tactile:
            with self._application_lock:
                self._p4_reconnect_identity = None
                self._p4_reconnect_at = None
        self.stop_motion(source='disconnect S3' if tactile else 'disconnect P4')
        with self._application_lock:
            self._selected_joints = ()
            self._selected_motors = ()

        def disconnect(_):
            while self._calibration_workflow.is_host_calibration_active() or self._calibration_workflow.is_import_active():
                if self._application_stop.wait(0.01):
                    return False, 'Application is shutting down'
            if tactile:
                self.disconnect_tactile_serial()
            else:
                self._stop_recording()
                self.disconnect(stop_lower=True)
                with self._application_lock:
                    self._manual_drafts.clear()
                    self._motor_transactions.clear()
                    self._joint_transactions.clear()
                    self._manual_saved_pairs.clear()
            return True, 'S3 disconnected' if tactile else 'P4 disconnected; motion authorization revoked'

        return self.submit_operation('Disconnect S3' if tactile else 'Disconnect P4', disconnect, requires_device=False, cleanup=True)

    def select_joints(self, joints):
        chosen = {int(j) for j in joints}
        if any(j < 0 or j >= ENCODER_COUNT for j in chosen):
            return OperationResult(False, None, 'Joint selection is out of range')
        chosen = tuple(sorted(chosen))
        with self._application_lock:
            changed = chosen != self._selected_joints
            busy = bool(self._application_busy or self._calibration_workflow.is_host_calibration_active())
        state = self.get_state_snapshot()
        if changed and (busy or state.control_enabled or state.servo_target_owner or self.ros2_output_armed()):
            self.stop_motion(source='joint selection changed during an active operation')
        with self._application_lock:
            self._selected_joints = chosen
        return OperationResult(True, None, 'Scope updated; the active operation was cancelled' if changed and busy else 'Scope updated')

    def _release_control_owner(self, epoch, *, purpose='control switch'):
        """Release an active motion owner through the normal P4 handover path.

        This is deliberately not STOP: it does not latch E-STOP and does not
        clear faults. It is the same ownership handover used by ENABLE.
        """
        state = self.get_state_snapshot()
        if self._estop_requested_at:
            return False, 'Device is stopped (E-STOP latched); use the top-right Clear Faults button first'
        allowed = (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE, SYSTEM_STATE_READY,
                   SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)
        if not state.control_enabled and not state.servo_target_owner:
            return True, ''
        with self._application_lock:
            if epoch != self._application_epoch:
                return False, f'{purpose} cancelled'
            self.request_ros_input(False)
            self.cancel_replay_motion(purpose)
            self.invalidate_joint_commands()
            self.invalidate_direct_commands()
            sent_at = time.monotonic()
            if not self.comm.send_command('control_release'):
                return False, 'Control handover was not queued'
        ack = self.comm.wait_for_ack(
            CMD_CONTROL_RELEASE, timeout_s=1, received_after_monotonic=sent_at)
        if not ack or ack[2] not in (PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED):
            return False, 'P4 did not acknowledge control handover'
        confirmed = self._wait_application(
            lambda s: self._fresh_application_state()
            and s.received_at('system_status_last_rx_ts') >= sent_at
            and not s.control_enabled and not s.servo_target_owner
            and s.system_state in allowed,
            epoch,
        )
        if not confirmed:
            return False, 'P4 did not release the old control owner'
        return True, 'Control released'

    def _reset_if_latched(self, epoch, state):
        """Clear a latched STOP (or a stopped fault) before an action that needs the device idle."""
        if self._estop_requested_at or (not state.control_enabled and not state.servo_target_owner
                                        and (state.system_fault_bitmap
                                             or state.system_state == SYSTEM_STATE_UNCONTROLLABLE)):
            return self._reset_for_operation(epoch)
        return True, ''

    def _prepare_maintenance_switch(self, epoch):
        """Automatically leave Feedback/Direct control before a maintenance action."""
        ok, message = self._reset_if_latched(epoch, self.get_state_snapshot())
        if not ok:
            return False, message
        state = self.get_state_snapshot()
        if state.control_enabled or state.servo_target_owner:
            released, message = self._release_control_owner(epoch, purpose='maintenance switch')
            if not released:
                return False, message
        allowed = (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE, SYSTEM_STATE_READY,
                   SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)
        confirmed = self._wait_application(
            lambda s: self._fresh_application_state()
            and not s.control_enabled and not s.servo_target_owner
            and s.system_state in allowed,
            epoch, 3,
        )
        return (True, 'Ready for maintenance') if confirmed else (
            False, 'P4 did not reach a stopped maintenance state')

    def _prepare_control_switch(self, epoch):
        ok, message = self._reset_if_latched(epoch, self.get_state_snapshot())
        if not ok:
            return False, message
        state = self.get_state_snapshot()
        allowed = (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE, SYSTEM_STATE_READY,
                   SYSTEM_STATE_JOINT_BEYOND_WORKSPACE, SYSTEM_STATE_RUN_DIRECT, SYSTEM_STATE_RUN_FEEDBACK)
        if state.system_state not in allowed or state.servo_target_owner not in (0, SERVO_TARGET_OWNER_CONTROL):
            return False, 'A maintenance or recovery operation owns the device'
        if not state.control_enabled and not state.servo_target_owner:
            return self._synchronize_control_parameters(epoch)
        released, message = self._release_control_owner(epoch, purpose='control mode switch')
        if not released:
            return False, message
        return self._synchronize_control_parameters(epoch)

    def request_enable(self):
        joints = self._selected_joints
        if not joints:
            return OperationResult(False, None, 'Select joints before enabling')
        return self.submit_operation('Enable', lambda epoch: self._enable_selected_joints(joints, epoch))

    def _enable_selected_joints(self, joints, epoch):
        state = self.get_state_snapshot()
        switched, message = self._prepare_control_switch(epoch)
        if not switched:
            return False, message
        mask = sum(1 << j for j in joints)
        motors = sum(1 << m for j in joints for m in joint_motors(j))
        state = self.get_state_snapshot()
        if state.multi_turn_unknown_bitmap & motors:
            log_session('MULTITURN', f'Enable coordinate recovery mask=0x{motors:08X}')
            recovered, message = self._controller.wait_for_multiturn_recovery(
                motors, cancelled=lambda: epoch != self._application_epoch,
            )
            if not recovered:
                return False, f'Enable coordinate recovery failed: {message}'
        if not mask or not self.set_active_scope(motors, mask, True):
            return False, 'Scope setup failed. Check online devices, feedback and calibration.'
        with self._application_lock:
            if epoch != self._application_epoch:
                return False, 'Enable cancelled'
            self.invalidate_direct_commands()
            self.set_control_mode(ControlMode.JOINT_ANGLE)
            comm = self.comm
            started = time.monotonic()
            self.start()
        # START prepares a stopped P4. Motion ownership is granted only
        # when the paired joint target and RUN_FEEDBACK are submitted.
        def prepared(state, states, after):
            return (self.comm is comm and self.is_comm_connected() and state.protocol_compatible
                    and state.has_system_status_data and state.system_state in states
                    and not state.control_enabled and not state.servo_target_owner
                    and state.control_mode == ControlMode.JOINT_ANGLE.value
                    and state.has_active_scope_status and state.active_motor_mask == motors
                    and state.active_joint_mask == mask and state.require_can_feedback
                    and 0 <= time.monotonic() - state.received_at('system_status_last_rx_ts') <= 0.6
                    and state.received_at('system_status_last_rx_ts') > after)

        waiting = (SYSTEM_STATE_READY, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)
        if not self._wait_application(
                lambda state: self.comm is not comm or prepared(state, waiting, started), epoch, 5):
            return False, 'Enable preparation was not confirmed by P4'
        state = self.get_state_snapshot()
        if not prepared(state, waiting, started):
            return False, 'Enable preparation changed before it could be used'
        if state.system_state == SYSTEM_STATE_JOINT_BEYOND_WORKSPACE:
            recovered, message = self._recover_enable_workspace(mask, epoch, comm)
            if not recovered:
                return False, message
            if not self._wait_application(
                    lambda state: self.comm is not comm or prepared(state, (SYSTEM_STATE_READY,), started), epoch, 5):
                return False, 'P4 did not report READY after workspace recovery'
        with self._application_lock:
            if epoch != self._application_epoch or self.comm is not comm:
                return False, 'Enable cancelled'
            state = self.get_state_snapshot()
            if not prepared(state, (SYSTEM_STATE_READY,), started) or not self._mapped_feedback_fresh(state):
                return False, 'Enable blocked: P4 readiness or mapped feedback changed'
            values = list(state.target_angles)
            for joint in joints:
                encoder = state.encoders[joint]
                if encoder.angle_error or not math.isfinite(encoder.current_angle_deg):
                    return False, f'Enable blocked: J{joint:02d} current angle is invalid'
                values[joint] = encoder.current_angle_deg
            result = self.send_joint_targets(values, source='Enable', live=True, command_joint_mask=mask)
        if not result.sent:
            return False, result.message or 'Current-pose hold was not sent'
        confirmed = self._wait_application(
            lambda s: self.comm is comm and s.system_state == SYSTEM_STATE_RUN_FEEDBACK and s.control_enabled
            and s.servo_target_owner == SERVO_TARGET_OWNER_CONTROL
            and s.active_joint_mask == mask and s.active_motor_mask == motors
            and 0 <= time.monotonic() - s.received_at('system_status_last_rx_ts') <= 0.6,
            epoch, 3)
        if not confirmed and epoch == self._application_epoch and self.comm is comm:
            self.stop_motion(source="enable confirmation failed")

        return confirmed, 'Selected joints enabled; closed-loop holding the current pose' if confirmed else 'P4 did not enter closed-loop hold; inspect its rejection reason'

    def _recover_enable_workspace(self, mask, epoch, comm):
        with self._application_lock:
            if epoch != self._application_epoch or self.comm is not comm:
                return False, 'Enable cancelled'
            baseline = int(self.get_state_snapshot().pull_joint_into_workspace_sequence)
            sent_at = time.monotonic()
            if not self.pull_joint_into_workspace(mask):
                return False, 'Workspace recovery was not queued'
        ack = comm.wait_for_ack(CMD_PULL_JOINT_INTO_WORKSPACE, 1, received_after_monotonic=sent_at)
        if epoch != self._application_epoch or self.comm is not comm:
            return False, 'Enable cancelled'
        if ack is None:
            return False, 'P4 workspace recovery ACK timed out'
        if ack[2] not in (PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED):
            return False, f'P4 rejected workspace recovery (ACK={ack[2]})'

        def completed(state):
            return (state.pull_joint_into_workspace_sequence == ((baseline + 1) & 0xffffffff)
                    and state.pull_joint_into_workspace_joint_mask == mask
                    and state.pull_joint_into_workspace_status in (2, 3)
                    and state.received_at('system_status_last_rx_ts') >= sent_at)
        if not self._wait_application(lambda state: self.comm is not comm or completed(state),
                                      epoch, PULL_JOINT_INTO_WORKSPACE_HOST_TIMEOUT_S):
            if epoch != self._application_epoch:
                return False, 'Enable cancelled'
            return False, 'P4 workspace recovery result timed out'
        state = self.get_state_snapshot()
        if self.comm is not comm or epoch != self._application_epoch or not completed(state):
            return False, 'Enable cancelled or workspace recovery result changed'
        if state.pull_joint_into_workspace_status != 2:
            reason = int(state.pull_joint_into_workspace_reason)
            beyond = []
            if state.has_servo_angle_data:
                for joint in range(ENCODER_COUNT):
                    if not mask & (1 << joint):
                        continue
                    for motor in joint_motors(joint):
                        if not state.motor_abs_limit_valid_bitmap & (1 << motor):
                            continue
                        low = int(state.motor_abs_limit_min[motor])
                        high = int(state.motor_abs_limit_max[motor])
                        abs_value = int(state.servo_angles[motor])
                        if low > high or low <= abs_value <= high:
                            continue
                        beyond.append(f'M{motor:02d} ABS {abs_value} outside [{low},{high}]')
            detail = ('; motors outside their calibrated window: ' + ', '.join(beyond)) if beyond else ''
            return False, IssueMessage(f'P4 workspace recovery failed (reason={reason}){detail}',
                                       f'ROP-{3400 + reason}' if 1 <= reason <= 9 else 'HOST_ACTION_FAILED')
        return True, ''

    def stop_motion(self, *, emergency=False, source='global STOP'):
        # 不排在任何阻塞事务之后；新操作仍须等旧 worker 收尾。
        with self._application_lock:
            if self._stop_successor:
                return self._stop_successor.stop_motion(emergency=emergency, source=source)
            self._application_epoch += 1
            self._estop_requested_at = time.time()
            if self._hand_switch:
                self._hand_switch.cancel()
            self._last_operation_message = f'Stop requested ({source}); waiting for P4 confirmation'
            for joint, transaction in list(self._motor_transactions.items()):
                if transaction == 'CALIBRATING':
                    self._motor_transactions[joint] = 'FAILED'
        self.stop()
        self.cancel_calibration_workflow()
        if self._replay_service:
            self._replay_service.stop('E-STOP' if emergency else 'STOP')
        log_session('APP', self._last_operation_message)
        self._recorder.event('stop', source='APP', detail=self._last_operation_message)
        return OperationResult(True, None, self._last_operation_message)

    def request_clear_faults(self):
        return self.submit_operation('Clear Faults', self._reset_for_operation)

    def _reset_for_operation(self, epoch, *, guard=None):
        with self._application_lock:
            if epoch != self._application_epoch:
                log_session('RESET_DIAG', f'cancelled before send epoch={epoch} current_epoch={self._application_epoch}')
                return False, 'Fault clear cancelled'
            before = self.get_state_snapshot() if guard is not None else None
            if guard is not None and not guard(before):
                return False, 'RESET cancelled before send'
            sent_at = time.monotonic()
            if not self.reset():
                return False, 'Could not queue P4 RESET. Check the connection.'
        log_session('RESET_DIAG', f'start epoch={epoch} monotonic={sent_at:.6f}')
        ack = self.comm.wait_for_ack(CMD_RESET, timeout_s=1, received_after_monotonic=sent_at)
        log_session('RESET_DIAG', f'ack={ack!r} elapsed_ms={(time.monotonic() - sent_at) * 1000:.0f} epoch={epoch} current_epoch={self._application_epoch}')
        if not ack or ack[2] not in (PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED):
            pending = ' STOP remains pending.' if self._estop_requested_at else ''
            return False, f'P4 did not acknowledge RESET.{pending} Check the connection and Diagnostics.'
        # Live offline/unknown-position faults can immediately recur after
        # RESET. They do not mean the explicit STOP request is still latched.
        def stationary(state):
            received = state.received_at('system_status_last_rx_ts')
            # RESET ACK can change the cached state without a new status frame.
            # On Windows the pre-press frame and the send can share a clock tick.
            if (before is not None and received == before.received_at('system_status_last_rx_ts')
                    and state.system_status_p4_time_ms == before.system_status_p4_time_ms):
                return False
            return (self.is_comm_connected() and state.has_system_status_data and received >= sent_at
                    and 0 <= time.monotonic() - received <= 0.6
                    and not state.control_enabled and not state.servo_target_owner)

        ok = self._wait_application(stationary, epoch)
        state = self.get_state_snapshot()
        received = state.received_at('system_status_last_rx_ts')
        now = time.monotonic()
        log_session('RESET_DIAG',
                    f'confirmed={ok} elapsed_ms={(now - sent_at) * 1000:.0f} '
                    f'epoch={epoch} current_epoch={self._application_epoch} connected={self.is_comm_connected()} '
                    f'has_status={state.has_system_status_data} status_rx={received:.6f} '
                    f'status_after_send={received >= sent_at} status_age_ms={(now - received) * 1000:.0f} '
                    f'state={state.system_state} enabled={state.control_enabled} owner={state.servo_target_owner} '
                    f'fault=0x{int(state.system_fault_bitmap):08X}')
        if not ok:
            return False, 'RESET acknowledged, but a fresh stationary P4 status was not confirmed. Check Diagnostics.'
        with self._application_lock:
            if epoch != self._application_epoch:
                return False, 'Fault clear cancelled by a new STOP'
            self._estop_requested_at = 0
        state = self.get_state_snapshot()
        if state.system_fault_bitmap:
            return True, (f'RESET acknowledged; live hardware faults remain (0x{state.system_fault_bitmap:08X}). '
                          'Check Diagnostics and the selected scope. Motion remains disabled.')
        return True, 'RESET acknowledged; motion remains disabled. Enable explicitly after checking device readiness.'

    def request_pose(self, targets, *, joint_mask=None):
        values = list(targets)
        if len(values) != ENCODER_COUNT or not all(math.isfinite(float(v)) for v in values):
            return OperationResult(False, None, 'Targets must contain 21 finite angle values')
        mask = int(joint_mask) if joint_mask is not None else sum(1 << j for j in self._selected_joints)
        if not mask or mask & ~((1 << ENCODER_COUNT) - 1):
            return OperationResult(False, None, 'Select a valid joint scope')

        def send(epoch):
            with self._application_lock:
                if epoch != self._application_epoch:
                    return False, 'Target cancelled'
                result = self.send_joint_targets(values, source='GUI', live=True, command_joint_mask=mask)
            return result.sent, result.message or ('Joint targets sent. Check fresh feedback for actual movement.' if result.sent else 'Target rejected')
        return self.submit_operation('Joint Targets', send, scope=f'Joints 0x{mask:06X}')

    def request_targets(self, targets):
        if not targets or any(j not in range(ENCODER_COUNT) for j in targets):
            return OperationResult(False, None, 'Select valid joints')
        baseline = self.get_state_snapshot().target_angles
        values = [targets.get(j, baseline[j]) for j in JOINT_ORDER]
        return self.request_pose(values, joint_mask=sum(1 << j for j in targets))

    def request_ros_input(self, enabled):
        if enabled and not self._ros_available:
            return OperationResult(False, None, self._ros_reason)
        if enabled and (self._application_busy or self._calibration_workflow.is_host_calibration_active()):
            return OperationResult(False, None, 'An operation is running. Wait for it to finish before authorizing ROS Input.')
        ok, message = self.set_ros2_output_enabled(bool(enabled))
        return OperationResult(ok, None, message or ('ROS input authorized' if enabled else 'ROS input revoked'))

    def request_manual_tightening(self, motor, *, held, reset_only=None):
        from .tightening_session import TighteningSession
        if motor not in range(MOTOR_COUNT) or not held():
            return OperationResult(False, None, 'Invalid motor or button already released')
        session = TighteningSession(self, motor, held)
        with self._application_lock:
            # A delayed press on a RESET button must never become a motion request.
            if reset_only is not None and reset_only != self._tightening_reset_pending:
                return OperationResult(False, None, 'Button state changed. Release and press again.')
            if self._manual_tightening.is_locked(session.joint):
                return OperationResult(False, None, 'Inspect both tendons before unlocking this joint')
            name = 'Manual tightening RESET' if self._tightening_reset_pending else 'Manual tightening'
            return self.submit_operation(name, session.run, scope=f'J{session.joint:02d} M{motor:02d}')

    def confirm_tendon_inspection(self, joint):
        if joint not in range(ENCODER_COUNT):
            return OperationResult(False, None, 'Joint selection is out of range')
        with self._application_lock:
            if self._application_busy or not self._manual_tightening.is_locked(joint):
                return OperationResult(False, None, 'Wait for tightening to finish and check the joint lock')
            self._manual_tightening.reset_after_inspection(joint)
            message = f'J{joint:02d} tendon inspection confirmed; press again to tighten'
            log_session('MANUAL', message)
            return OperationResult(True, None, message)

    def request_manual_capture(self, joint, endpoint):
        joint = int(joint)
        if joint not in range(ENCODER_COUNT) or endpoint not in ('min', 'max'):
            return OperationResult(False, None, 'Invalid Manual capture arguments')

        label = f'J{joint:02d}'
        clicked_state = self.get_state_snapshot()
        capture_connection = self._controller.get_servo_abs_zero_generation_state()[-1]

        def valid_raw(state):
            encoder = state.encoders[joint]
            return (state.has_encoder_raw_data and not encoder.raw_error
                    and not state.encoder_fault_bitmap & (1 << joint)
                    and state.encoder_online_bitmap & (1 << joint)
                    and 0 <= time.monotonic() - state.received_at('encoder_raw_last_rx_ts') <= 0.3
                    and ((state.p4_time_ms - state.encoder_raw_p4_time_ms) & 0xFFFFFFFF) <= 300
                    and 0 <= encoder.raw_sensor < 16384)

        def status(message):
            with self._application_lock:
                self._manual_capture_status[joint] = message
            log_session('MANUAL', f'J{joint:02d} {endpoint}: {message}')

        valid_at_click = valid_raw(clicked_state)

        def capture(epoch):
            state = clicked_state
            status('Capturing…')
            switched, message = self._prepare_maintenance_switch(epoch)
            if not switched:
                status(message)
                return False, message
            if capture_connection != self._controller.get_servo_abs_zero_generation_state()[-1]:
                return False, 'P4 connection changed; capture the endpoint again.'
            if not valid_at_click:
                status('Waiting for fresh feedback…')
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline and epoch == self._application_epoch:
                    state = self.get_state_snapshot()
                    if (valid_raw(state) or state.encoder_fault_bitmap & (1 << joint)
                            or not state.encoder_online_bitmap & (1 << joint)
                            or state.has_encoder_raw_data and state.encoders[joint].raw_error):
                        break
                    time.sleep(0.01)
            encoder = state.encoders[joint]
            p4_age = (state.p4_time_ms - state.encoder_raw_p4_time_ms) & 0xFFFFFFFF
            if (not state.has_encoder_raw_data or encoder.raw_error or state.encoder_fault_bitmap & (1 << joint)
                    or not state.encoder_online_bitmap & (1 << joint)
                    or (not valid_at_click and not 0 <= time.monotonic() - state.received_at('encoder_raw_last_rx_ts') <= 0.3)
                    or p4_age > 300 or not 0 <= encoder.raw_sensor < 16384):
                return False, f'{label} raw feedback is invalid or stale. Check the encoder before capturing.'
            current = self.get_state_snapshot()
            if (state.control_enabled or state.servo_target_owner or state.system_state == SYSTEM_STATE_PULL_JOINT_INTO_WORKSPACE_RUNNING
                    or current.control_enabled or current.servo_target_owner or current.system_state == SYSTEM_STATE_PULL_JOINT_INTO_WORKSPACE_RUNNING):
                return False, 'Press STOP and wait until P4 is stationary before capturing Manual endpoints.'
            with self._application_lock:
                if epoch != self._application_epoch:
                    return False, 'Capture cancelled'
                self._joint_transactions.pop(joint, None)
                self._motor_transactions[joint] = 'PENDING'
                draft = self._manual_drafts.setdefault(joint, {})
                draft.update({endpoint: int(encoder.raw_sensor), 'status': 'DRAFT'})
                pair = deepcopy(draft)
            if 'min' not in pair or 'max' not in pair:
                status(f'{endpoint.title()} captured; other endpoint required')
                return True, f'{label} {endpoint} draft captured. The other endpoint is missing; nothing has been saved.'
            status('Saving / verifying…')
            return self._save_manual_draft(joint, epoch)

        def reported_capture(epoch):
            try:
                ok, message = capture(epoch)
            except Exception as exc:
                status(f'Failed: {exc}')
                raise
            status(message)
            return ok, message
        return self.submit_operation(f'{label} Set {endpoint}', reported_capture, scope=label)

    def _save_manual_draft(self, joint, epoch):
        with self._application_lock:
            pair = deepcopy(self._manual_drafts[joint])
        try:
            validate_manual_pair(pair['min'], pair['max'])
        except (ValueError, KeyError) as exc:
            with self._application_lock:
                self._manual_drafts[joint]['status'] = 'VALIDATION_FAILED'
            return False, f'J{joint:02d} not saved: {exc}'
        if epoch != self._application_epoch:
            return False, 'Manual save cancelled'
        ok = self.set_manual_encoder_reference(joint, pair['min'], pair['max'],
                                               cancelled=lambda: epoch != self._application_epoch)
        stage = getattr(self._controller, 'last_manual_write_phase', 'INSTALL_FAILED')
        with self._application_lock:
            self._manual_drafts[joint]['status'] = 'CANCELLED' if epoch != self._application_epoch else 'SAVED' if ok else stage
            if ok and epoch == self._application_epoch:
                self._manual_saved_pairs[joint] = (pair['min'], pair['max'])
        return ok, ('' if ok else
                    f'J{joint:02d} Manual was not fully saved ({stage}); draft retained. Retry explicitly.')


    def request_clear_manual(self):
        joints = self._selected_joints
        def clear(epoch):
            if not joints:
                return False, 'Select joints'
            switched, message = self._prepare_maintenance_switch(epoch)
            if not switched:
                return False, message
            if not self.query_manual_encoder_references():
                return False, 'Manual readback failed'
            state = self.get_state_snapshot()
            mins, maxs = list(state.manual_reference_min_raw), list(state.manual_reference_max_raw)
            for j in joints:
                mins[j] = maxs[j] = 0
            if epoch != self._application_epoch:
                return False, 'Clear cancelled'
            ok = self.set_manual_encoder_references(
                mins, maxs, updated_joint_mask=sum(1 << j for j in joints))
            if ok:
                with self._application_lock:
                    for j in joints:
                        self._manual_drafts.pop(j, None)
                        self._joint_transactions.pop(j, None)
                        self._motor_transactions[j] = 'PENDING'
                        self._manual_saved_pairs.pop(j, None)
            return ok, 'Selected Manual references cleared; other joints preserved' if ok else 'Clear or save failed. Check the device readback.'
        return self.submit_operation('Clear Manual selected', clear)

    def request_calibration(self, origin='Motor Calibration'):
        with self._application_lock:
            if self._application_closed or self._hand_switch or self._application_busy or self._calibration_workflow.is_host_calibration_active():
                return OperationResult(False, None, 'The current operation is still finishing')
            state = self.get_state_snapshot()
            joints = self._selected_joints
            mask = sum(1 << j for j in joints)
            if not mask or not self._fresh_application_state():
                return OperationResult(False, None, 'Select joints and connect P4 with fresh status')
            if self._controller._applied_output_margins is None:
                return OperationResult(False, None, 'Control parameters are not applied. Wait for parameter synchronization before calibrating.')
            for j in joints:
                if not state.manual_reference_valid_bitmap & (1 << j):
                    return OperationResult(False, None, f'J{j:02d} is missing Manual Min / Max')
                try:
                    validate_manual_pair(state.manual_reference_min_raw[j], state.manual_reference_max_raw[j])
                except ValueError as exc:
                    return OperationResult(False, None, f'J{j:02d}: {exc}')
            motors = sum(1 << m for j in joints for m in joint_motors(j))
            operation_id = uuid4().hex[:12]
            self._calibration_operation_id = operation_id
            self._application_busy = operation_id
            for j in joints:
                self._motor_transactions[j] = 'PENDING'
            self._application_operations.append({
                'operation_id': operation_id, 'name': 'Selected-joint Calibration',
                'time': time.strftime('%H:%M:%S'), 'scope': f'Joints 0x{mask:06X}',
                'status': 'PENDING', 'message': 'Preparing', 'phase': 'prepare',
                'origin': origin, 'finished_at': None, 'alert_acknowledged': False,
            })

            def start_calibration():
                epoch = self._application_epoch
                switched, message = self._prepare_maintenance_switch(epoch)
                if not switched:
                    self._finish_application_operation(operation_id, False, message)
                    with self._application_lock:
                        self._calibration_operation_id = None
                    return
                if epoch != self._application_epoch:
                    self._finish_application_operation(operation_id, False, 'Calibration cancelled')
                    with self._application_lock:
                        self._calibration_operation_id = None
                    return
                ok = self.begin_calibration_workflow(
                    joint_mask=mask, motor_mask=motors)
                if not ok:
                    self._finish_application_operation(
                        operation_id, False, 'Calibration transaction rejected')
                    with self._application_lock:
                        self._calibration_operation_id = None

            self._calibration_prepare_thread = threading.Thread(
                target=start_calibration, name='mmhand-calibration-prepare', daemon=True)
            self._calibration_prepare_thread.start()
            return OperationResult(True, operation_id, 'Selected-joint calibration accepted')

    def _application_calibration_event(self, event):
        log_session('CALIB', f'{event.phase}: {event.message}')
        self._recorder.event('calibration_phase', source='CALIB', detail=f'{event.phase}: {event.message}')
        message = event.message
        with self._application_lock:
            if self._import_operation_id and event.phase == 'import':
                # 导入是整包操作。数据已安装但坐标恢复失败时，只报告恢复问题，
                # 不能把文件范围内所有关节标成校准失败（它们的数据没有被逐个尝试）。
                installed = bool(event.ok or event.details.get('activated'))
                for j in range(ENCODER_COUNT):
                    if installed and self._import_scope & (1 << j):
                        self._manual_drafts.pop(j, None)
                        self._joint_transactions.pop(j, None)
                        self._motor_transactions.pop(j, None)
                        pair = self._import_manual_pairs.get(j)
                        if pair is not None:
                            self._manual_saved_pairs[j] = pair
                        else:
                            self._manual_saved_pairs.pop(j, None)
                self._finish_application_operation(self._import_operation_id, event.ok, message, phase='import')
                self._import_operation_id = None
                return
            operation_id = self._calibration_operation_id
            if not operation_id:
                return
            if event.phase == 'joint_started':
                for j in range(ENCODER_COUNT):
                    if event.joint_mask & (1 << j):
                        self._motor_transactions[j] = 'CALIBRATING'
            if event.phase == 'phase_complete':
                state = self.get_state_snapshot()
                for j in range(ENCODER_COUNT):
                    if event.joint_mask & (1 << j):
                        self._motor_transactions[j] = 'SAVED' if event.ok else 'FAILED'
                        result = state.joint_calib_results[j] or {}
                        labels = motor_quality(bool(state.auto_calibration_valid_bitmap & (1 << j)), result, joint=j) if event.ok else ['FAILED']
                        causes = ('tendon friction, preload or mechanical resistance' if j in DUAL_TENDON_JOINT_INDICES
                                  else 'weak spring return, tendon friction, preload or mechanical resistance')
                        log_session('CALIB', f"J{j:02d} completed: {' / '.join(labels)}; return offset={result.get('autoMinOffsetCounts', 'unknown')} (≥350); travel shortfall={result.get('autoMaxShortfallCounts', 'unknown')} (≥300) counts. Possible causes: {causes}; force is not measured.")
            if event.phase == 'calibration_complete' and not event.ok:
                failed = event.details.get('failed_joint_mask', 0) or (event.joint_mask & ~event.details.get('completed_joint_mask', 0))
                for j in range(ENCODER_COUNT):
                    if failed & (1 << j):
                        self._motor_transactions[j] = 'FAILED'
            if event.phase == 'calibration_complete':
                for j, value in list(self._motor_transactions.items()):
                    if value == 'CALIBRATING':
                        self._motor_transactions[j] = 'FAILED' if not event.ok else 'PENDING'
                records = [record for record in (event.details.get('records') or [])
                           if isinstance(record, dict)]
                terminal = event.details.get('terminal_status', event.phase)
                summary = format_calibration_batch_summary(records)
                failed_mask = int(event.details.get('failed_joint_mask', 0) or 0)
                for record in records:
                    if record.get('status') == 'FAILED':
                        failed_mask |= int(record.get('joint_mask', 0) or 0)
                failed = (not event.ok or bool(failed_mask)
                          or terminal in ('FAILED', 'HOST_FAILED', 'HOST_ERROR'))
                warned = (terminal == 'WARN' or summary['active']
                          or any(record.get('status') == 'WARN' for record in records))
                if failed or warned:
                    # 只列真正失败过的关节；准备阶段失败时没有关节开始，不能再把整批列成 FAILED。
                    messages = [message]
                    joints = [f'J{j:02d}' for j in JOINT_ORDER if failed_mask & (1 << j)]
                    if joints:
                        messages.append('Failed joints: ' + ', '.join(joints))
                    if summary['active']:
                        messages.append(summary['message'])
                    elif warned:
                        messages.append('Calibration ended with warnings. Check Motor Calibration and Diagnostics for details.')
                    scope = ', '.join(joints) or 'Selected calibration'
                    if failed:
                        explanation = (host_issue('HOST_CANCELLED', scope=scope, details={
                            **event.details, 'original_message': str(event.message)}) if event.details.get('cancelled') else
                            operation_issue(message, scope=scope, diagnostic_reason=event.details.get('diagnostic_reason'),
                                            details=event.details)).to_dict()
                    else:
                        explanation = host_issue('HOST_CALIB_WARNING', scope=scope,
                            status='Last action completed with warnings', details=event.details).to_dict()
                    alert = dict(
                        title=('Selected-joint Calibration failed' if failed else
                               'Selected-joint Calibration completed with warnings'),
                        message='\n\n'.join(message for message in messages if message),
                        severity='negative' if failed else 'warning', user_issue=explanation)
                    for item in self._application_operations:
                        if item['operation_id'] == operation_id:
                            item['calibration_alert'] = alert
                            item['alert_acknowledged'] = False
                self._finish_application_operation(operation_id, not failed, message,
                    phase=terminal, user_issue=explanation if failed else None)
                self._calibration_operation_id = None
            else:
                for item in self._application_operations:
                    if item['operation_id'] == operation_id:
                        item.update(status='RUNNING', message=message, phase=event.phase)
                self._last_operation_message = message


    def select_motors(self, motors):
        chosen = tuple(sorted(set(int(m) for m in motors)))
        if any(m not in range(MOTOR_COUNT) for m in chosen):
            return OperationResult(False, None, 'Motor selection is out of range')
        state = self.get_state_snapshot()
        if chosen != self._selected_motors and (state.control_enabled or state.servo_target_owner or self._application_busy):
            self.stop_motion(source='motor selection changed during an active operation')
        self._selected_motors = chosen
        return OperationResult(True, None, 'Motor scope updated')

    def request_motors(self, targets):
        try:
            if not targets or any(int(m) != m or int(m) not in range(MOTOR_COUNT) or not math.isfinite(float(v)) or int(v) != float(v) for m, v in targets.items()):
                raise ValueError('Select valid integer motor IDs and integer logical ABS targets')
            values = {int(m): int(v) for m, v in targets.items()}
        except (ValueError, TypeError, OverflowError) as exc:
            return OperationResult(False, None, str(exc))
        return self.submit_operation('Motor Targets', lambda epoch: self._application_direct(values, epoch), scope=' / '.join(f'M{m:02d}' for m in values))

    def _direct_enable_blocked(self, mask):
        """点击时先判一次：命中就同步拒绝，不排队、不发 STOP。"""
        if not self._fresh_application_state():
            return None
        state = self.get_state_snapshot()
        scope = _motor_scope([m for m in range(MOTOR_COUNT) if mask & (1 << m)])
        if state.servo_route_scan_state == 1:
            return IssueMessage('P4 is still scanning the servo buses; wait for the scan to finish.',
                                'DIR-3101', scope=scope,
                                detail=f"{scope} · bus scan {int(state.servo_route_scan_progress)}%")
        if not state.has_servo_angle_data or not state.has_servo_route_status:
            return IssueMessage('Servo feedback is not available yet; wait for the next feedback frame.',
                                'DIR-3101', scope=scope, detail=f'{scope} · waiting for servo feedback')
        issue = direct_enable_issue(state, mask)
        if issue is not None:
            return issue
        if not self._controller.direct_abs_feedback_ready(state, mask):
            return IssueMessage('Motor position feedback is not fresh; wait for the next feedback frame.',
                                'DIR-3101', scope=scope, detail=f'{scope} · waiting for fresh position feedback')
        return None

    def request_direct_enable(self):
        if not self._selected_motors:
            return OperationResult(False, None, 'Select motors before enabling')
        mask = sum(1 << m for m in self._selected_motors)
        blocked = self._direct_enable_blocked(mask)
        if blocked is not None:
            return OperationResult(False, None, blocked)
        def enable(epoch):
            switched, message = self._prepare_control_switch(epoch)
            if not switched:
                return False, message
            from .motor_mapping import MOTOR_TO_JOINT_INDEX
            joints = sum(1 << j for j in {MOTOR_TO_JOINT_INDEX[m] for m in self._selected_motors})
            if not self.set_active_scope(mask, joints, False):
                return False, 'Motor scope setup failed'
            with self._application_lock:
                if not mask or epoch != self._application_epoch:
                    return False, 'Select motors; enable was not submitted'
            ok, message, _ = self.enable_direct_hold(mask)
            if not ok and epoch == self._application_epoch:
                self.stop_motion(source='direct enable confirmation failed')
            return ok, message
        return self.submit_operation('Enable Direct Control', enable)

    def request_direct_zero(self, motors=None):
        """以点击时的电机范围归零；只有真实反馈和 JSON 保存后刷新草稿。"""
        try:
            with self._application_lock:
                chosen = tuple(sorted(set(self._selected_motors if motors is None else motors)))
            if not chosen or any(type(m) is not int or m not in range(MOTOR_COUNT) for m in chosen):
                raise ValueError('Select valid motors to initialize coordinates')
        except (TypeError, ValueError) as exc:
            return OperationResult(False, None, str(exc))
        mask = sum(1 << m for m in chosen)

        def zero(epoch):
            def transaction(manual_cancelled):
                comm = self.comm
                cancelled = lambda: (manual_cancelled() or epoch != self._application_epoch
                                     or self.comm is not comm)

                def submit(callback):
                    # 只锁入队过程；ACK、反馈和文件等待不阻塞 STOP。
                    with self._application_lock:
                        if cancelled():
                            return False
                        return self._submit_manual_motion(callback)

                switched, message = self._reset_if_latched(epoch, self.get_state_snapshot())
                if not switched:
                    return False, message
                state = self.get_state_snapshot()
                operation_device_id = self._controller.servo_abs_zero_device_id(state)
                # The P4 runs each motor's online configuration check only while the
                # device is stopped and no STOP latch is held.  RESET above releases
                # the latch, so give the check a moment before the rebase needs it.
                if (state.has_servo_online_status and not self._wait_application(
                        lambda s: all(s.servo_online_check[m] == ServoOnlineCheck.READY
                                      for m in chosen), epoch, 2.0)):
                    return False, IssueMessage(
                        'Motors are online but their configuration check has not finished. '
                        'Check the motor bus and retry.', 'HOST_MOTORS_NOT_READY')
                if cancelled() or not self._fresh_application_state() or not operation_device_id:
                    return False, 'ABS zero requires the original connected P4 device'

                stopped_states = (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE,
                                  SYSTEM_STATE_READY, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)

                def stop_outputs():
                    self._controller.invalidate_direct_commands()
                    state = self.get_state_snapshot()
                    # ABS 归零只要求 P4 无 owner 的静止态；空闲时再发 STOP 会锁存
                    # E-STOP，随后首次 Enable 必被拒并只能 Clear Faults（Direct
                    # 无标定自动归零后的表现）。只在真有输出或非静止态时才停机。
                    if (state.control_enabled or state.servo_target_owner
                            or state.system_state not in stopped_states):
                        self._controller.stop()
                    return True

                stopped_at = time.monotonic()
                if not submit(stop_outputs):
                    return False, 'ABS zero cancelled before stopping'
                stopped = self._wait_application(
                    lambda s: self.is_comm_connected() and not cancelled()
                    and 0 <= time.monotonic() - s.received_at('system_status_last_rx_ts') <= 0.6
                    and s.received_at('system_status_last_rx_ts') >= stopped_at
                    and not s.control_enabled and not s.servo_target_owner
                    and s.system_state in (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE,
                                           SYSTEM_STATE_READY, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE),
                    epoch,
                )
                if not stopped or cancelled():
                    return False, 'P4 stop/owner release was not confirmed; ABS zero was not sent'
                if self._controller.servo_abs_zero_device_id(self.get_state_snapshot()) != operation_device_id:
                    return False, 'P4 device identity changed; ABS zero was not sent'

                result = self._controller.zero_direct_motor_abs(
                    mask, cancelled=cancelled, send_gate=submit
                )
                if result.result_token or self._controller._servo_rebase_zero_unresolved_mask:
                    from .motor_mapping import MOTOR_TO_JOINT_INDEX
                    with self._application_lock:
                        for m in chosen:
                            self._motor_transactions[MOTOR_TO_JOINT_INDEX[m]] = 'PENDING'
                success = result.success_motor_mask & mask
                if not success:
                    return False, result.message
                self.request_state_sync(STATE_SYNC_ALL)
                confirmed = 0

                def saved_feedback(state):
                    nonlocal confirmed
                    delta = (state.servo_feedback_p4_time_ms
                             - state.servo_rebase_zero_result_p4_time_ms) & 0xffffffff
                    if (cancelled() or not self._fresh_application_state()
                            or self._controller.servo_abs_zero_device_id(state) != operation_device_id
                            or not state.has_servo_angle_data
                            or state.servo_rebase_zero_result_token != result.result_token
                            or not 0 < delta < 0x80000000
                            or not 0 <= time.monotonic() - state.received_at('servo_abs_last_rx_ts') <= 0.6
                            or not state.has_servo_route_status):
                        return False
                    for motor in chosen:
                        bit = 1 << motor
                        if (not success & bit or confirmed & bit
                                or not state.servo_online_bitmap & bit
                                or not state.servo_route_controllable_bitmap & bit
                                or state.multi_turn_unknown_bitmap & bit
                                or not self._controller.servo_abs_zero_anchor_saved(bit)):
                            continue
                        if cancelled():
                            return False
                        confirmed |= bit
                    return confirmed == success

                saved = self._wait_application(saved_feedback, epoch, 3.0)
                if not saved:
                    return False, 'ABS zero may have completed; new trusted feedback/JSON save is unconfirmed. No automatic retry.'
                if not result.ok:
                    return False, f'ABS zero partly completed (saved mask=0x{confirmed:08X}); {result.message}'
                return True, 'Selected motor coordinates confirmed in P4, servo feedback and saved desktop coordinates'

            return self._run_manual_transaction(
                transaction, (False, 'Another device transaction is active')
            )

        return self.submit_operation('Initialize Motor Coordinates', zero,
                                     scope=' / '.join(f'M{m:02d}' for m in chosen))


    def request_direct_zero_all(self):
        """Direct 页无标定入口：初始化所有在线可路由电机的坐标。"""
        state = self.get_state_snapshot()
        mask = (state.servo_online_bitmap & state.servo_route_controllable_bitmap
                & VALID_MOTOR_MASK & ~state.servo_route_conflict_bitmap)
        if not state.has_servo_online_status:
            return OperationResult(False, None, 'Waiting for motor firmware and configuration checks')
        motors = tuple(m for m in range(MOTOR_COUNT) if mask & (1 << m))
        if not motors:
            return OperationResult(False, None, IssueMessage(
                'No online, routable motors to initialize. Check the motor buses.',
                'HOST_MOTORS_NOT_READY'))
        result = self.request_direct_zero(motors=motors)
        if result.accepted:
            with self._application_lock:
                self._selected_motors = ()
        return result

    def request_tendon_step(self, tighten):
        delta = 2048 if tighten else -2048
        targets = {motor: delta for motor in self._selected_motors}
        if not targets:
            return OperationResult(False, None, 'Select motors')
        return self.submit_operation(
            'Tighten Half Turn' if tighten else 'Release Half Turn',
            lambda epoch: self._application_direct(targets, epoch, relative=True),
        )

    def request_release_rope(self):
        joints = self._selected_joints
        motor_mask = sum(1 << m for j in joints for m in joint_motors(j))
        if not motor_mask:
            return OperationResult(False, None, 'Select joints before releasing their tendons')
        def release(epoch):
            switched, message = self._prepare_maintenance_switch(epoch)
            if not switched:
                return False, message
            result = self.manual_prepare_all_motors(
                motor_mask=motor_mask,
                cancelled=lambda: epoch != self._application_epoch,
            )
            with self._application_lock:
                for j in range(ENCODER_COUNT):
                    if result.invalidated_joint_mask & (1 << j):
                        self._motor_transactions[j] = 'PENDING'
            return bool(result.ok), result.message
        return self.submit_operation('Release Selected Tendons', release,
                                     scope=' / '.join(f'J{j:02d}' for j in joints))

    def clear_calibration_preview(self):
        with self._application_lock:
            self._import_previews.clear()
            self._preview_generation += 1

    def request_calibration_preview(self, name, content):
        self.clear_calibration_preview()
        generation = self._preview_generation
        def preview(_):
            if len(content) > 10_000_000:
                return False, 'Calibration file exceeds 10 MB'
            directory = self.run_data_dir / 'imports'
            directory.mkdir(parents=True, exist_ok=True)
            path = directory / (uuid4().hex + '.mmcal.json')
            path.write_bytes(content)
            try:
                payload = self.inspect_calibration_snapshot(path)
            finally:
                path.unlink(missing_ok=True)
            token = uuid4().hex
            with self._application_lock:
                if generation != self._preview_generation:
                    return False, 'Calibration preview cancelled'
                self._import_previews.clear()
                self._import_previews[token] = {'payload': payload, 'name': Path(name).name}
            return True, 'Calibration validated; confirm Load to P4 to apply'
        return self.submit_operation('Inspect Calibration', preview, requires_device=False)

    def request_calibration_import(self, token):
        with self._application_lock:
            preview = self._import_previews.get(token)
            state = self.get_state_snapshot()
            if self._application_closed or self._hand_switch or not preview or self._application_busy or not self._fresh_application_state():
                return OperationResult(False, None, 'Import requires a validated file and fresh, idle P4 connection')
            if self._controller._applied_output_margins is None:
                return OperationResult(False, None, IssueMessage('Control parameters are not applied. Wait for parameter synchronization before loading calibration.', 'HOST_PARAMETERS_PENDING'))
            operation_id = uuid4().hex[:12]
            from .calibration_snapshot import parse_mask
            payload = preview['payload']
            valid = parse_mask(payload.get('manual_reference_valid_bitmap'))
            self._import_scope = valid | state.manual_reference_valid_bitmap | parse_mask(payload.get('active_joint_mask'))
            self._import_manual_pairs = {j: (payload['manual_reference_min_raw'][j], payload['manual_reference_max_raw'][j])
                for j in range(ENCODER_COUNT) if valid & (1 << j)}
            self._import_operation_id = self._application_busy = operation_id
            self._application_operations.append({'operation_id': operation_id, 'name': 'Load Calibration',
                'time': time.strftime('%H:%M:%S'), 'scope': f"File joints 0x{self._import_scope:06X}",
                'status': 'RUNNING', 'phase': 'import', 'message': 'Restoring device calibration',
                'origin': 'Joint Calibration', 'finished_at': None, 'alert_acknowledged': False})

            def start_import():
                epoch = self._application_epoch
                switched, message = self._prepare_maintenance_switch(epoch)
                if not switched:
                    self._finish_application_operation(operation_id, False, message)
                    with self._application_lock:
                        self._import_operation_id = None
                    return
                if epoch != self._application_epoch:
                    self._finish_application_operation(operation_id, False, 'Import cancelled')
                    with self._application_lock:
                        self._import_operation_id = None
                    return
                if not self.begin_calibration_import(deepcopy(preview['payload']), preview['name']):
                    self._finish_application_operation(operation_id, False, 'Import transaction is busy')
                    with self._application_lock:
                        self._import_operation_id = None

            threading.Thread(target=start_import, name='mmhand-import-prepare', daemon=True).start()
            return OperationResult(True, operation_id, 'Calibration import started')

    def _application_direct(self, targets, epoch, *, relative=False):
        mask = sum(1 << m for m in targets)
        from .motor_mapping import MOTOR_TO_JOINT_INDEX
        joints = sum(1 << j for j in {MOTOR_TO_JOINT_INDEX[m] for m in targets})
        if not self.set_active_scope(mask, joints, False):
            return False, 'Motor scope setup failed'
        with self._application_lock:
            if epoch != self._application_epoch:
                return False, 'Direct control cancelled'
        ok, message, _ = self.enable_direct_hold(mask)
        if not ok:
            return False, message
        with self._application_lock:
            if epoch != self._application_epoch:
                return False, 'Direct control cancelled'
            state = self.get_state_snapshot()
            values = list(state.servo_angles)
            if relative:
                if not self._controller.direct_abs_feedback_ready(state, mask):
                    return False, 'Current ABS is stale or untrusted'
                from .motor_mapping import motor_abs_after_tendon_action
                for motor, delta in targets.items():
                    values[motor] = motor_abs_after_tendon_action(values[motor], motor, delta)
            else:
                for motor, target in targets.items():
                    values[motor] = target
            self._direct_sequence = (max(self._direct_sequence, state.direct_target_token) + 1) & 0xffffffff or 1
            token = self._direct_sequence
            sent_at = time.monotonic()
            if not self.comm.send_command(
                    ('motor_pos_abs', token, mask, values, DIRECT_SERVO_SPEED, DIRECT_SERVO_ACC)):
                return False, 'Motor target send failed'
        ok = self._wait_application(lambda s: s.direct_target_token == token
                                    and s.received_at('direct_target_result_rx_ts') >= sent_at, epoch, 1)
        result = self.get_state_snapshot()
        ok = bool(ok and result.direct_target_status == 2 and result.direct_target_applied_mask == mask
                  and not result.direct_target_rejected_mask)
        if not ok:
            if result.direct_target_token == token and result.received_at('direct_target_result_rx_ts') >= sent_at:
                return False, (f'P4 rejected motor target (reason={result.direct_reject_reason}, '
                               f'mask=0x{result.direct_target_rejected_mask:08X})')
            return False, 'Motor execution confirmation timed out'
        return True, 'Motor target accepted by the execution layer. Check feedback for physical completion.'



    def replay_feedback_issue(self, state, mask):
        # Play has already confirmed the closed-loop hold. Do not restart it
        # if P4 drops back to READY or stops reporting fresh feedback.
        if not self.is_comm_connected() or not state.protocol_compatible:
            return 'Replay lost the P4 connection or protocol handshake'
        if (not state.has_system_status_data
                or not 0 <= time.monotonic() - state.received_at('system_status_last_rx_ts') <= 0.6
                or not self._mapped_feedback_fresh(state)):
            return 'Replay stopped: P4 status or joint feedback is stale'
        if state.system_fault_bitmap or state.encoder_fault_bitmap & mask:
            return 'Replay stopped: P4 or encoder fault'
        if (state.system_state != SYSTEM_STATE_RUN_FEEDBACK or not state.control_enabled
                or state.servo_target_owner != SERVO_TARGET_OWNER_CONTROL):
            return 'Replay lost P4 feedback control'
        for joint, encoder in enumerate(state.encoders):
            if mask & (1 << joint) and (encoder.angle_error or not math.isfinite(encoder.current_angle_deg)):
                return f'Replay stopped: J{joint:02d} feedback is invalid'
        return ''

    def request_replay_start(self, *, repeat_count=1, interval_s=0.0):
        joints = self._selected_joints
        if not joints:
            return OperationResult(False, None, 'Select joints explicitly before playing a motion')
        service = self._replay_service
        if not service:
            return OperationResult(False, None, 'Replay is not running')

        def start(epoch):
            if epoch != self._application_epoch:
                return False, 'Playback cancelled'
            enabled, message = self._enable_selected_joints(joints, epoch)
            if not enabled:
                return False, message
            if epoch != self._application_epoch:
                return False, 'Playback startup cancelled'
            result = service.send(expected_application_epoch=epoch, repeat_count=repeat_count, interval_s=interval_s)
            if epoch != self._application_epoch:
                service.stop('Playback startup cancelled')
                return False, 'Playback startup cancelled'
            return result

        with self._application_lock:
            error = service.start_error(repeat_count, interval_s)
            if error:
                return OperationResult(False, None, error)
            result = self.submit_operation('Play Motion', start)
            if result.accepted:
                self._replay_start_id = result.operation_id
            return result

    def request_replay_stop(self):
        # Bypass the operation queue, including a pending Play's enable phase.
        # Do not cancel unrelated work or latch the global torque-off STOP.
        with self._application_lock:
            starting = bool(self._application_busy and self._application_busy == self._replay_start_id)
            if starting:
                self._application_epoch += 1
            stopped = self._replay_service and self._replay_service.stop('Replay UI Stop')
        if not starting and not stopped:
            return OperationResult(False, None, 'No replay is active')
        return OperationResult(True, None, 'Replay stopped; torque-off was not requested')

    def request_recording(self, enabled, topics=None):
        if enabled and topics is not None:
            if self._recorder.is_running():
                return OperationResult(False, None, 'Stop Save Data before changing the recording scope')
            selected = tuple(dict.fromkeys(topics))
            if not selected or any(topic not in TOPIC_FIELDNAMES for topic in selected):
                return OperationResult(False, None, 'Select at least one CSV table to save')
            self._recording_topics = selected
        self._save_data = bool(enabled)
        log_session('RECORD', 'Save Data ON' if enabled else 'Save Data OFF; finalizing')
        if enabled:
            self._recording_error = ''
        self._reconcile_recording()
        return OperationResult(True, None, 'Save Data ON' if enabled else 'Save Data OFF; recording is finalizing')

    def _stop_recording(self):
        with self._recording_lock:
            self.set_recording_packet_sink(None)
            path = self._recorder.path
            if self._recorder.is_running() or self._recorder.path:
                self.set_control_trace_subscription(False)
            self._recorder.stop()
            if path:
                log_session('RECORD', f'Recording finalized: {path}')

    def _reconcile_recording(self):
        if self._application_closed or self._hand_switch or self._recording_thread and self._recording_thread.is_alive():
            return
        error = self._recorder.consume_error()
        if error:
            self._recording_error = error
            self._save_data = False
            log_session('RECORD', f'Recording failed: {error}')
        should_run = self._save_data and self._fresh_application_state()
        # An open but stale port retains the session; never create many files during a brief gap.
        should_stop = not self._save_data or not self.is_comm_connected()
        if not (should_run and not self._recorder.is_running() or should_stop and self._recorder.is_running() or error):
            return
        def reconcile():
            try:
                if should_stop or error:
                    self._stop_recording()
                elif should_run:
                    with self._recording_lock:
                        if self._application_closed or self._hand_switch or not self._save_data or not self._fresh_application_state():
                            return
                        self._recorder.start(str(self.run_data_dir), topics=self._recording_topics,
                            meta={'fingerprint': self.get_state_snapshot().product_fingerprint})
                        self.set_recording_packet_sink(self._recorder.record_packets)
                        if not self.set_control_trace_subscription(True):
                            raise RuntimeError('P4 control-trace subscription failed')
                        self._recording_started_at = time.time()
                        self._recording_path = self._recorder.path
                        log_session('RECORD', f'Recording started: {self._recorder.path}')
            except Exception as exc:
                self._recording_error = str(exc)
                self._save_data = False
                self._stop_recording()
                log_session('RECORD', f'Recording failed: {exc}')
        self._recording_thread = threading.Thread(target=reconcile, name='mmhand-recording', daemon=True)
        self._recording_thread.start()

    def application_snapshot(self, *, include_curves=True):
        # io 锁只能在应用锁外取得；代次可能先于 current_state 新帧发布。
        (zero_generations, zero_feedback_ms, zero_device_ids,
         zero_connections, connection_generation) = self._controller.get_servo_abs_zero_generation_state()
        state = self.get_state_snapshot()
        control_parameters = self.control_parameter_snapshot()
        storage_paths = self.calibration_storage_paths()
        connection_unchanged = (self._controller.get_servo_abs_zero_generation_state()[-1]
                                == connection_generation)
        device_id = self._controller.servo_abs_zero_device_id(state)
        p4_received_at = state.host_rx_time
        self.consume_tactile_state_into(state)
        now = time.time()
        fresh = (self.is_comm_connected() and state.has_system_status_data and
                 0 <= now - state.system_status_last_rx_ts <= 0.6)
        communication = 'Online' if fresh else 'Stale data' if self.is_comm_connected() else 'Disconnected'
        host_active = self._calibration_workflow.is_host_calibration_active()
        if not fresh:
            device = 'Unknown'
        elif (self._estop_requested_at
                and state.system_status_last_rx_ts >= self._estop_requested_at
                and not state.control_enabled and not state.servo_target_owner):
            device = 'Stopped'
        elif host_active:
            device = 'Calibrating'
        elif state.system_fault_bitmap:
            device = 'Fault'
        elif state.control_enabled and state.servo_target_owner and state.system_state in (SYSTEM_STATE_RUN_DIRECT, SYSTEM_STATE_RUN_FEEDBACK):
            device = 'Controlling'
        else:
            # P4 的状态直说，不再把 Stopped/Idle/Pull Joint into Workspace/Recovery 压成同一个
            # 'Disabled'——那会让"急停锁死"看起来像正常待机。
            device = _P4_STATE_DEVICE_LABELS.get(int(state.system_state), 'Unknown')
        problems = []
        if self._recording_error:
            problems.append(f'Recording: {self._recording_error}. This session may be incomplete. Check the disk and recording directory.')
        if not fresh:
            problems.append('P4: disconnected or stale status. Check the connection and wait for valid status.')
        elif state.system_fault_bitmap:
            problems.append(f'P4: protection fault 0x{state.system_fault_bitmap:08X}. Check Diagnostics, resolve the cause, then clear faults.')
        if state.servo_route_conflict_bitmap:
            problems.append(f'Servo: route conflict 0x{state.servo_route_conflict_bitmap:08X}. Check motor IDs and bus connections.')
        if state.multi_turn_unknown_bitmap:
            problems.append(f'Motor: multi-turn position unknown 0x{state.multi_turn_unknown_bitmap:08X}. Use the controlled recovery or calibration procedure.')
        if fresh and state.has_servo_online_status:
            for motor, status in enumerate(state.servo_online_check):
                if not state.servo_online_bitmap & (1 << motor):
                    continue
                if status == ServoOnlineCheck.UNSUPPORTED_FIRMWARE:
                    problems.append(f'M{motor:02d}: firmware {state.servo_firmware_major[motor]}.{state.servo_firmware_minor[motor]} is outside the supported STS3215 range (3.10–3.39).')
                elif status == ServoOnlineCheck.VERSION_READ_FAILED:
                    problems.append(f'M{motor:02d}: motor firmware version read failed.')
                elif status == ServoOnlineCheck.CONFIGURATION_FAILED:
                    problems.append(f'M{motor:02d}: motor online configuration check failed.')
        if self.tactile_port and not self.is_tactile_serial_connected():
            problems.append('S3: tactile serial offline. Check its independent connection; P4 status is evaluated separately.')
        warning = (format_calibration_warning(state, state.calibration_warning_bitmap)
                   if state.calibration_warning_bitmap else {'ready': False})
        if warning.get('ready'):
            problems.append(warning.get('body', warning.get('message', 'Assembly warning detected. Check calibration details.')))
        with self._application_lock:
            for motor in range(MOTOR_COUNT):
                bit = 1 << motor
                delta = (state.servo_feedback_p4_time_ms - zero_feedback_ms[motor]) & 0xffffffff
                if (zero_generations[motor] > self._displayed_motor_abs_zero_generations[motor]
                        and connection_unchanged
                        and device_id and zero_device_ids[motor] == device_id
                        and zero_connections[motor] == connection_generation
                        and fresh and state.has_servo_angle_data
                        and delta < 0x80000000
                        and 0 <= now - state.servo_abs_last_rx_ts <= 0.6
                        and state.servo_online_bitmap & bit
                        and state.servo_route_controllable_bitmap & bit
                        and not state.multi_turn_unknown_bitmap & bit):
                    self._displayed_motor_abs_zero_generations[motor] = zero_generations[motor]
            busy = bool(self._hand_switch or self._application_busy or host_active)
            ros_reason = self._ros_reason if not self._ros_available else ('P4 is not ready' if not fresh or not self.is_started() else
                         'Device protection fault is active' if state.system_fault_bitmap else
                         'Calibration or another operation is running' if busy else 'Replay owns the input' if self._replay_motion_active else '')
            joints = []
            for j in JOINT_ORDER:
                encoder = state.encoders[j]
                spec = get_spec(j)
                draft = deepcopy(self._manual_drafts.get(j, {}))
                joints.append({'joint': j, 'channel': j, 'name': spec.joint_name,
                               'angle': encoder.current_angle_deg if fresh and self._mapped_feedback_fresh(state) and not encoder.angle_error else None,
                               'raw': encoder.raw_sensor if fresh and state.has_encoder_raw_data and 0 <= now - state.encoder_raw_last_rx_ts <= 0.3 and not encoder.raw_error else None,
                               'target': encoder.target_angle_deg, 'min': spec.urdf_range_deg[0], 'max': spec.urdf_range_deg[1],
                               'manual_min': state.manual_reference_min_raw[j],
                               'manual_max': state.manual_reference_max_raw[j], 'manual_valid': bool(state.manual_reference_valid_bitmap & (1 << j)),
                               'tightening_locked': self._manual_tightening.is_locked(j),
                               'auto_valid': bool(state.auto_calibration_valid_bitmap & (1 << j)), 'draft': draft})
            # 被取消的标定 worker 先收尾，然后释放应用操作门。
            # 准备线程存活期间 host worker 还没激活，这是合法空档，不是 worker 消失。
            prepare_thread = self._calibration_prepare_thread
            if (self._calibration_operation_id and not (prepare_thread and prepare_thread.is_alive())
                    and not host_active and self._application_epoch and state.calib_status not in ('PENDING', 'RUNNING')):
                self._finish_application_operation(self._calibration_operation_id, False, 'Calibration cancelled; completed joints preserved')
                self._calibration_operation_id = None
            snapshot = {
                'calibration_storage': storage_paths,
                'communication': communication, 'device': device, 'problems': problems,
                'control_parameters': control_parameters,
                'control_parameter_sync': self._control_parameter_sync,
                'adaptive_kp': {
                    'enabled': bool(state.adaptive_kp_enabled),
                    'valid': bool(state.has_adaptive_kp_data and state.adaptive_kp_last_rx_ts
                                  and 0 <= now - state.adaptive_kp_last_rx_ts <= 2.0),
                    'scale': list(state.adaptive_kp_scale),
                    'effective': list(state.adaptive_kp_effective),
                    'age_ms': (int((now - state.adaptive_kp_last_rx_ts) * 1000)
                               if state.adaptive_kp_last_rx_ts else None),
                },
                'message': self._last_operation_message, 'busy': busy, 'switching_hand': bool(self._hand_switch),
                'selected_joints': list(self._selected_joints),
                'devices': [asdict(d) for d in self._devices], 'discovery_error': self._discovery_error,
                'operations': deepcopy(list(self._application_operations)), 'joints': joints,
                'tightening_reset_pending': self._tightening_reset_pending,
                'motors': [{'motor': m, 'abs_zero_generation': self._displayed_motor_abs_zero_generations[m],
                            'abs': state.servo_angles[m] if fresh and state.has_servo_angle_data and state.servo_online[m] and 0 <= now - state.servo_abs_last_rx_ts <= 0.6 else None,
                            'online': state.servo_online[m] if fresh else None,
                            'fault': state.servo_status[m] if fresh and state.has_fault_status_data else None,
                            'current': state.servo_current[m] if fresh and state.servo_telem_online[m] and 0 <= now - state.servo_telem_last_rx_ts <= 0.6 else None,
                            'load': state.servo_load[m] if fresh and state.servo_telem_online[m] and 0 <= now - state.servo_telem_last_rx_ts <= 0.6 else None,
                            'telem_age_ms': max(0, int((now - state.servo_telem_last_rx_ts) * 1000)) if state.servo_telem_last_rx_ts else None}
                           for m in range(MOTOR_COUNT)],
                'ros': {'available': self._ros_available, 'enabled': self.ros2_output_armed(), 'reason': ros_reason},
                'recording': {'running': self._recorder.is_running(), 'path': self._recorder.path or self._recording_path},
                'curves': deepcopy(list(self._curve_history)) if include_curves else [],
                'control_components': deepcopy(list(self._component_history)) if include_curves else [],
                'replay': dict(asdict(self._replay_service.status()), starting=bool(
                    self._application_busy and self._application_busy == self._replay_start_id)) if self._replay_service else {},
                # ponytail: 'results' 目前无界面读取；确认没有外部使用者后再整键删除。
                'calibration': {'status': state.calib_status, 'results': deepcopy(state.joint_calib_results),
                                'warning': warning,
                                'diagnostic': format_calibration_diagnostic(self._calibration_workflow.last_diagnostic())},
                'diagnostics': {'state': state.system_state, 'owner': state.servo_target_owner, 'faults': state.system_fault_bitmap,
                                'receive_age_ms': int((now - p4_received_at) * 1000) if p4_received_at and now >= p4_received_at else None,
                                'status_age_ms': int((now - state.system_status_last_rx_ts) * 1000) if state.system_status_last_rx_ts else None,
                                'tasks': deepcopy(state.task_runtime), 'safety_events': deepcopy(state.safety_event_history),
                                'fingerprint': deepcopy(state.product_fingerprint)},
                'tactile': {'source': state.tactile_source, 'online': state.tactile_online,
                            'age_ms': int((now - state.tactile_last_rx_ts) * 1000) if state.tactile_last_rx_ts else None,
                            'forces': [[s.resultant.tolist() for s in finger.sensors] for finger in state.tactile_data]},
            }
            snapshot['id_reset'] = self.id_reset_snapshot(fresh=fresh and connection_unchanged,
                                                         connection_generation=connection_generation)
            if self._dismissed_p4_history:
                state.safety_event_history = [event for event in state.safety_event_history
                                              if event not in self._dismissed_p4_history]
            return enrich_snapshot(self, state, snapshot, now, fresh)
