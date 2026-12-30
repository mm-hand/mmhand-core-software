"""P4 换手事务。

职责：只在原设备空闲且身份可验证时请求卸力重启，并验证新启动和目标拓扑。
线程：连接或换手工作线程；STOP 由应用线程直接抢占。
输入：原连接的 USB、设备、固件与启动身份，目标手别。
输出：可直接接管的同一条已验证串口；失败关闭探测串口。
状态所有权：仅持有换手期间的临时连接，不加载或恢复任何运动状态。
禁止依赖：UI、ROS2、标定和控制器实现。
"""
import threading
import time

from .comm_layer import LowerComputerComm, find_unique_usb_port
from .protocol import (
    CMD_HAND_RESTART, CMD_STOP, PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED,
    STATE_SYNC_ALL, SYSTEM_FAULT_MULTITURN_UNKNOWN,
    SYSTEM_STATE_IDLE, SYSTEM_STATE_JOINT_BEYOND_WORKSPACE, SYSTEM_STATE_READY,
    SYSTEM_STATE_UNCONTROLLABLE, VALID_MOTOR_MASK, protocol_contract,
)
from .session_log import log_session


IDLE_STATES = (SYSTEM_STATE_UNCONTROLLABLE, SYSTEM_STATE_IDLE, SYSTEM_STATE_READY,
               SYSTEM_STATE_JOINT_BEYOND_WORKSPACE)
HAND_RESTART_GRACE_S = 1.0


def switch_ready(state, *, since=0.0):
    """已连接时路由是静态快照；重新探测时三类数据都必须是本次收到的。"""
    if not state or not (state.has_system_status_data and state.has_servo_angle_data
                         and state.has_servo_route_status):
        return False
    now = time.monotonic()
    return (not state.control_enabled and not state.servo_target_owner
            and state.system_state in IDLE_STATES
            and not state.system_fault_bitmap & ~SYSTEM_FAULT_MULTITURN_UNKNOWN
            and not (state.servo_route_conflict_bitmap or state.servo_bus_overload_mask)
            and state.servo_route_scan_state == 0 and state.servo_route_scan_progress == 100
            and (state.servo_online_bitmap & state.servo_route_valid_bitmap
                 & state.servo_route_controllable_bitmap & VALID_MOTOR_MASK) == VALID_MOTOR_MASK
            and since <= state.received_at('servo_route') <= now
            and all(max(since, now - 0.6) <= state.received_at(field) <= now
                    for field in ('system_status_last_rx_ts', 'servo_abs_last_rx_ts')))


class HandSwitch:
    """One explicit user request. Never retry the restart or reopen by COM number alone."""

    def __init__(self, owner, epoch, diagnostics, side):
        self.owner = owner
        self.epoch = epoch
        self.side = side
        self.identity = diagnostics['usb_identity']
        self.old = diagnostics['binding']
        self.source = diagnostics['device_hand']
        self.port = diagnostics['port']
        self.fingerprint = diagnostics['fingerprint']
        self.link = None
        self.boot = None
        self.cancelled = threading.Event()

    def cancel(self):
        self.cancelled.set()
        link = self.link
        if link and link is not self.owner.comm:
            link.send_command('stop')

    def check(self):
        if self.cancelled.is_set() or self.owner.application_closed or self.owner._application_epoch != self.epoch:
            raise RuntimeError('Hand switch cancelled. Check the P4 before reconnecting.')

    def _verify_usb(self):
        self.check()
        if (not self.identity or find_unique_usb_port(self.identity) != self.port
                or self.link and self.link.usb_identity != self.identity):
            raise RuntimeError('P4 USB identity changed or is not unique. Check the device.')

    def _wait(self, ready, seconds, message):
        deadline = time.monotonic() + seconds
        next_sync = 0.0
        while time.monotonic() < deadline:
            self.check()
            if not self.link.is_connected():
                raise RuntimeError('P4 disconnected during hand switch.')
            if ready():
                return
            if time.monotonic() >= next_sync:
                self.link.send_command(('state_sync', STATE_SYNC_ALL))
                next_sync = time.monotonic() + 0.3
            time.sleep(0.01)
        raise RuntimeError(message)

    def _restart(self):
        self._verify_usb()
        since = time.monotonic()
        self.link = LowerComputerComm(self.port, hand_side=self.side, probing=True, probe_stop=self.cancelled)
        self._wait(lambda: self.link.verified_binding(self.source) == self.old
                   and switch_ready(self.link.latest_state, since=since), 3.0,
                   'P4 identity, idle status or complete servo feedback not verified. No restart requested.')
        self._verify_usb()
        with self.owner._application_lock:
            self.check()
            if (self.link.verified_binding(self.source) != self.old
                    or self.link.connection_diagnostics()['fingerprint'] != self.fingerprint
                    or not switch_ready(self.link.latest_state, since=since)):
                raise RuntimeError('P4 hand switch preflight failed. No restart requested.')
            # E3 itself does not refresh the P4's one-second host lease.
            queued_at = time.monotonic()
            if (not self.link.send_command(('state_sync', STATE_SYNC_ALL))
                    or not self.link.send_command(('hand_restart', self.old, self.side))):
                raise RuntimeError('P4 hand switch preflight failed. No restart requested.')
        log_session('COMM', f'Hand restart requested: {self.old} -> {self.side}')
        ack = None
        while self.link.is_connected() and time.monotonic() < queued_at + 2.0:
            self.check()
            ack = self.link.wait_for_ack(CMD_HAND_RESTART, timeout_s=0.05, received_after_monotonic=queued_at)
            if ack:
                break
        self.check()
        if not ack or ack[2] != PROTO_ACK_STATUS_OK:
            status = f'rejected (status={ack[2]})' if ack else 'not confirmed'
            raise RuntimeError(f'P4 torque-off and restart {status}. Check the device before reconnecting.')
        # The board may restart any time after ACK drain and before lease expiry.
        deadline = time.monotonic() + HAND_RESTART_GRACE_S
        while self.link.is_connected() and time.monotonic() < deadline:
            self.check()
            time.sleep(0.02)
        self.check()
        self.link.disconnect()
        self.link = None

    def _reopen(self):
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            self.check()
            self.port = find_unique_usb_port(self.identity)
            if self.port:
                try:
                    self.link = LowerComputerComm(self.port, hand_side=self.side, probing=True, probe_stop=self.cancelled)
                    break
                except (OSError, ValueError, RuntimeError):
                    pass  # Windows can list the device before the port can be opened.
            time.sleep(0.15)
        if not self.link:
            raise RuntimeError('P4 did not return with a unique USB identity after restart.')
        self._wait(lambda: self.link.hand_binding, 5.0, 'Missing P4 boot identity after restart.')
        self._verify_usb()
        boot = self.link.hand_binding
        if not boot or boot.device_id != self.old.device_id or boot.boot_id == self.old.boot_id or boot.topology:
            raise RuntimeError('Expected the same P4, a new boot and an unbound hand. HELLO withheld.')
        with self.owner._application_lock:
            self.check()
            self.boot = boot
            self.link.authorize_new_boot(boot)
        self._wait(lambda: self.link.handshake_rejected or self.link.verified_binding(self.side)
                   and self.link.latest_state and self.link.latest_state.protocol_compatible,
                   3.0, 'P4 did not confirm the target hand.')
        if self.link.handshake_rejected:
            raise RuntimeError('P4 rejected the target hand.')
        self.since = time.monotonic()
        self._wait(lambda: self.verified(self.link.latest_state), 6.0,
                   'P4 did not confirm the new hand, firmware, idle status and all servo routes.')
        self._verify_usb()

    def verified(self, state):
        binding = self.link.verified_binding(self.side)
        return (self.link.is_connected() and binding and binding.boot_id == self.boot.boot_id
                and binding.device_id == self.old.device_id and switch_ready(state, since=self.since)
                and state.protocol_compatible and state.has_product_fingerprint
                and state.product_fingerprint == dict(self.fingerprint, hardware_map_crc=protocol_contract(self.side)[2]))

    def run(self, target):
        self._verify_usb()
        if self.owner is not target:
            self.owner._stop_recording()
            self.check()
            self.owner.disconnect(stop_lower=False)
        self._restart()
        self._reopen()
        self.check()
        if not target.connect(self.port, verified_comm=self.link) or not self.verified(target.get_state_snapshot()):
            raise RuntimeError('P4 connection changed during hand switch. Check the device before reconnecting.')
        self._verify_usb()

    def abort(self, target):
        link = self.link
        try:
            if link and self.cancelled.is_set() and link.is_connected():
                # Never cut off a pending STOP just because the UI cancelled the switch.
                ack = link.wait_for_ack(CMD_STOP, timeout_s=HAND_RESTART_GRACE_S)
                if not ack or ack[2] not in (PROTO_ACK_STATUS_OK, PROTO_ACK_STATUS_QUEUED):
                    raise RuntimeError('Hand switch cancelled. STOP unconfirmed; check the P4 before reconnecting.')
        finally:
            self.cancelled.set()
            try:
                target.disconnect(stop_lower=False)
            finally:
                if link and link.is_connected():
                    link.disconnect()
