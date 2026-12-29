"""职责：将一次按压的收绳、卸力和回读绑定到同一设备、会话和电机。
禁止依赖：UI 和底层串口；通过后端提交命令并读取快照。
"""
from secrets import randbits
import time

from .application_actions import motor_readiness
from .host_calibration import config
from .host_calibration.runtime import HostCalibrationIO
from .manual_tightening import Sample
from .motor_mapping import MOTOR_TO_JOINT_INDEX
from .protocol import (
    CMD_START, ControlMode, PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED,
    SERVO_TARGET_OWNER_CONTROL, SYSTEM_STATE_IDLE, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE,
    SYSTEM_STATE_READY, SYSTEM_STATE_RUN_DIRECT, SYSTEM_STATE_UNCONTROLLABLE,
)


def _idle(state, *, before_scope=False):
    # RESET 后 P4 仍可能是 UNCONTROLLABLE。仅允许 D7 请求重新评估，不能直接运动。
    return (not state.control_enabled and not state.servo_target_owner
            and (state.system_state in (SYSTEM_STATE_IDLE, SYSTEM_STATE_READY, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)
                 or before_scope and state.system_state == SYSTEM_STATE_UNCONTROLLABLE))


class TighteningSession:
    def __init__(self, hand, motor, held):
        self.hand, self.motor, self.held = hand, motor, held
        self.controller, self.comm = hand._controller, hand.comm
        self.policy = hand._manual_tightening
        self.joint = MOTOR_TO_JOINT_INDEX[motor]
        self.motors = config.joint_motors(self.joint)
        self.mask, self.joint_mask = 1 << motor, 1 << self.joint
        self.feedback_mask = sum(1 << m for m in self.motors)
        self.params = config.default_auto_calibration_params(self.joint)
        # 固定按下时的设备、连接、STOP 和 ABS 坐标代次，不能跨重连续拉。
        self.context = self.controller._persistence_context()
        self.device = self.controller.servo_abs_zero_device_id(hand.get_state_snapshot())
        self.session = self.token = None
        self.control_tokens = ()

    def run(self, epoch):
        self.epoch = epoch
        return self.hand._run_manual_transaction(
            self._execute, (False, 'Another operation or control source is active'), require_idle=True)

    def _current(self):
        return (not self.cancelled() and self.epoch == self.hand._application_epoch
                and not self.hand._estop_requested_at and not self.hand._application_stop.is_set()
                and self.context == self.controller._persistence_context() and self.hand.is_comm_connected())

    def _scope_matches(self, state):
        return (state.has_active_scope_status and state.active_motor_mask == self.mask
                and state.active_joint_mask == self.joint_mask and not state.require_can_feedback)

    def _owns(self, state):
        return (state.system_state == SYSTEM_STATE_RUN_DIRECT and state.control_enabled
                and state.servo_target_owner == SERVO_TARGET_OWNER_CONTROL
                and state.control_mode == ControlMode.DIRECT_MOTOR.value and self._scope_matches(state))

    def _same_device(self, state):
        return (self._current() and self.device and self.controller.servo_abs_zero_device_id(state) == self.device)

    def _read(self, *, before_scope=False, winding=False):
        state = self.hand.get_state_snapshot()
        if (not self._same_device(state)
                or not state.protocol_compatible or not state.has_system_status_data or state.system_fault_bitmap
                or not state.has_active_scope_status
                or not 0 <= time.monotonic() - state.received_at('system_status_last_rx_ts') <= .6):
            raise RuntimeError('Check P4 identity, status, STOP and faults before tightening')
        if not winding and not _idle(state, before_scope=before_scope):
            raise RuntimeError('Manual tightening requires an idle controller')

        j, mask = self.joint, self.feedback_mask
        pair = (state.manual_reference_min_raw[j], state.manual_reference_max_raw[j])
        if (not state.has_manual_reference_status or not state.manual_reference_committed
                or not state.manual_reference_valid_bitmap & self.joint_mask
                or self.hand._manual_saved_pairs.get(j) != pair
                or self.hand._manual_drafts.get(j, {}).get('status', 'SAVED') != 'SAVED'
                or self.hand._joint_transactions.get(j, 'SAVED') != 'SAVED'):
            raise RuntimeError('Save and verify both Manual endpoints before tightening')
        if (not state.has_encoder_raw_data or not state.can_link_online or state.encoders[j].raw_error
                or not state.encoder_online_bitmap & self.joint_mask or state.encoder_fault_bitmap & self.joint_mask
                or motor_readiness(state, mask) or not self.controller.direct_abs_feedback_ready(state, mask)
                or state.has_servo_route_status and mask & ~state.servo_route_controllable_bitmap):
            raise RuntimeError('Encoder or motor feedback is unavailable or untrusted')
        age = HostCalibrationIO._age
        # Windows 的 monotonic() 可能每 15.6 ms 才更新，不能给 10 ms 轮询计时。
        sample = Sample(
            time.perf_counter_ns() // 1_000_000, j, pair, state.encoders[j].raw_sensor,
            {m: state.servo_load[m] if state.servo_telem_online[m] else None for m in self.motors}, True,
            age(state, state.encoder_raw_p4_time_ms, state.received_at('encoder_raw_last_rx_ts')),
            max(age(state, state.servo_feedback_p4_time_ms, state.received_at('servo_abs_last_rx_ts')),
                age(state, state.servo_telem_p4_time_ms, state.received_at('servo_telem_last_rx_ts'))))
        if not sample.valid(self.motor):
            raise RuntimeError('Check Manual endpoints and fresh encoder, ABS and load feedback')
        if not self._in_range(state, state.servo_angles[self.motor]):
            raise RuntimeError('Current ABS is outside trusted motor limits')
        return state, sample

    def _in_range(self, state, target):
        m = self.motor
        return (abs(target) < config.kAbsRebaseTriggerCounts and state.servo_logical_range_valid_bitmap & self.mask
                and state.servo_logical_range_min[m] <= target <= state.servo_logical_range_max[m]
                and (not state.motor_abs_limit_valid_bitmap & self.mask
                     or state.motor_abs_limit_min[m] <= target <= state.motor_abs_limit_max[m]))

    def _send(self, command, *, require_press):
        # 只在入队时与 STOP 互斥，所有 ACK 和执行回读都在锁外等。
        with self.hand._application_lock:
            if not self._current():
                raise RuntimeError('Manual tightening cancelled')
            if require_press and not self.held():
                return None
            sent = time.monotonic()
            if not self.hand._submit_manual_motion(lambda: self.comm.send_command(command)):
                raise RuntimeError('Manual tightening command not queued')
            return sent

    def _start(self):
        sent = self._send('start', require_press=True)
        if sent is None:
            return False
        ack = self.comm.wait_for_ack(CMD_START, 1, received_after_monotonic=sent)
        if not ack or ack[2] not in (PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED):
            raise RuntimeError('P4 did not acknowledge START')
        return True

    def _publish(self, state, target):
        session = self.session
        if session is None:
            session = randbits(32) or 1
            while session in (state.direct_target_token, state.manual_cut_session):
                session = (session + 1) & 0xffffffff or 1
        token = session if self.token is None else (self.token + 1) & 0xffffffff or 1
        sent = self._send(('manual_tighten', session, token, self.motor, target,
                           self.params.servoSpeed, self.params.servoAcc), require_press=True)
        if sent is None:
            return False
        # 仅已入队的本会话令牌可用于 STOP 兜底；首帧前的直控令牌不属于我们。
        if self.session is None:
            self.session, self.started = session, sent
            self.control_tokens = (token,)
        else:
            self.control_tokens = (self.token, token)
        self.token, self.sent = token, sent
        return True

    def _cut_status(self, state):
        if (state.manual_cut_session == self.session and state.manual_cut_motor == self.motor
                and state.received_at('manual_cut_result_rx_ts') >= self.started):
            return state.manual_cut_status
        return None

    def _release(self):
        # P4 可能早已因负载自动卸力；D5 幂等。单有 ACK 或空闲状态都不证明卸力成功。
        if not self._same_device(self.hand.get_state_snapshot()):
            raise RuntimeError('Tightening cancelled or device changed')
        self._send(('manual_torque_off', self.session, self.motor), require_press=False)
        status = None

        def finished(state):
            nonlocal status
            if not self._same_device(state):
                raise RuntimeError('Tightening cancelled or device changed')
            status = self._cut_status(state)
            if status == 4:
                raise RuntimeError('P4 failed to switch off motor torque')
            return status is not None and _idle(state) and state.received_at('system_status_last_rx_ts') >= self.sent

        if not self.hand._wait_application(finished, self.epoch, config.kHostTargetResultTimeoutMs / 1000):
            raise RuntimeError('P4 did not confirm torque off and idle')
        self.control_tokens = ()
        if status not in (1, 2):
            raise RuntimeError('P4 switched off torque after a fault or interrupted tightening stream')
        return status

    def _observe_stall(self, status):
        state, sample = self._read()
        # P4 自动卸力的 0x22 可能先于负载遥测。只取真实新样本，不把终态当作持续张紧。
        await_load = (status == 2 and len(self.motors) == 2 and sample.mid_travel() is not None
                      and not self.policy.watching)
        cut_at = state.received_at('manual_cut_result_rx_ts')
        deadline = sample.time_ms + self.params.windowMs
        while await_load or self.policy.watching:
            self.hand._application_stop.wait(self.params.loopMs / 1000)
            state, sample = self._read()
            if await_load and state.received_at('servo_telem_last_rx_ts') <= cut_at:
                if sample.time_ms >= deadline:
                    break
                continue
            await_load = False
            self.policy.feedback(sample)

    def _startup_reset(self):
        def still_ready(state):
            return (self._same_device(state) and _idle(state, before_scope=True)
                    and not state.system_fault_bitmap and self.held())

        ok, message = self.hand._reset_for_operation(self.epoch, guard=still_ready)
        if not ok:
            return False, message
        with self.hand._application_lock:
            state = self.hand.get_state_snapshot()
            if state.system_fault_bitmap:
                return False, f'RESET acknowledged but faults remain (0x{state.system_fault_bitmap:08X}).'
            if not self._same_device(state) or not _idle(state, before_scope=True):
                return False, 'RESET cancelled or P4 changed. Check the device before tightening.'
            self.hand._tightening_reset_pending = False
        return True, 'P4 RESET acknowledged. Release and hold again to tighten.'

    def _execute(self, cancelled):
        self.cancelled = cancelled
        try:
            if not self.held():
                return True, 'Button released before tightening'
            _, before = self._read(before_scope=True)
            if before.taut(self.motor) or self.policy.is_locked(self.joint):
                return False, 'Motor is taut or joint is locked for inspection'
            self.controller.invalidate_direct_commands()
            if self.hand._tightening_reset_pending:
                return self._startup_reset()
            scope = (self.mask, self.joint_mask, False)
            sent = time.monotonic()
            if not self.controller.set_active_scope(*scope):
                return False, 'Tightening scope setup failed'
            if not self.hand._wait_application(
                    lambda s: s.received_at('system_status_last_rx_ts') >= sent and _idle(s) and self._scope_matches(s),
                    self.epoch, 1):
                return False, 'P4 did not confirm an idle tightening scope; check STOP and faults'
            _, ready = self._read()
            if ready.saved_manual != before.saved_manual or ready.taut(self.motor):
                return False, 'Manual endpoints or motor load changed during setup'
            self.hand._requested_active_joint_mask = self.joint_mask
            self.hand._requested_active_scope = scope
            self.controller.set_control_mode(ControlMode.DIRECT_MOTOR)
            if not self._start():
                return True, 'Button released before tightening'
            state, sample = self._read()
            intent = self.policy.press(self.motor, sample)
            if not self._scope_matches(state) or not intent or sample.saved_manual != before.saved_manual:
                return False, 'Manual tightening blocked by scope, load or changed endpoints'
            if not self._publish(state, state.servo_angles[self.motor]):
                return True, 'Button released before tightening'
            try:
                ok, reason = self._wind(intent, state, sample)
            finally:
                status = self._release()
            # 负载保护可能早于同一帧的 0x1A 拒绝或空闲回读。
            if status == 2:
                ok, reason = True, 'load reached'
            self._observe_stall(status)
            if self.policy.is_locked(self.joint):
                return False, f'J{self.hand._joint_order[self.joint]:02d} stalled. Inspect both tendons before unlocking.'
            return ok, f'M{self.motor:02d} torque off: {reason}'
        finally:
            self.policy.stop()
            if self.control_tokens:
                state = self.hand.get_state_snapshot()
                if (self._same_device(state) and self._owns(state) and state.has_direct_target_result
                        and state.direct_target_token in self.control_tokens
                        and state.received_at('direct_target_result_rx_ts') >= self.started):
                    self.hand.stop_motion(emergency=True, source='Tightening torque off unconfirmed')

    def _wind(self, intent, state, initial):
        last, remainder = initial.time_ms, 0
        target, previous = state.servo_angles[self.motor], state.direct_target_token
        while True:
            # 等待 0x1A 也要持续监测按钮、负载和 0x22，不能排队再收一步。
            self.hand._application_stop.wait(.01)
            state, sample = self._read(winding=True)
            stopped = self.policy.feedback(sample)
            if self._cut_status(state) is not None:
                return True, 'P4 cut torque'
            owns = self._owns(state)
            if not self._scope_matches(state) or state.direct_target_token not in (previous, self.token):
                raise RuntimeError('Manual tightening lost direct control')
            if not owns and not (_idle(state) and self.token == self.session and previous != self.token):
                return False, 'manual tightening lost direct control'
            applied = (state.has_direct_target_result and state.direct_target_token == self.token
                       and state.received_at('direct_target_result_rx_ts') >= self.sent)
            if applied and (state.direct_target_status != 2 or state.direct_target_requested_mask != self.mask
                            or state.direct_target_applied_mask != self.mask or state.direct_target_rejected_mask):
                return False, 'P4 rejected tightening target'
            if stopped:
                return (True, 'load reached') if sample.taut(self.motor) else (False, 'feedback interrupted')
            if not self.held():
                return True, 'released'
            if sample.time_ms - initial.time_ms >= config.kPreloadTimeoutMs:
                return False, 'tightening timed out'
            elapsed = sample.time_ms - last
            if not applied or not owns or (self.token == self.session and state.received_at('system_status_last_rx_ts') < self.sent):
                if elapsed >= config.kHostTargetResultTimeoutMs:
                    return False, 'tightening execution not confirmed'
                continue
            self.control_tokens = (self.token,)
            previous = self.token
            if elapsed < self.params.loopMs:
                continue
            target, remainder = intent.advance(target, state.servo_angles[self.motor], elapsed, remainder)
            if not self._in_range(state, target):
                return False, 'motor position limit reached'
            if not self._publish(state, target):
                return True, 'released'
            last = sample.time_ms
