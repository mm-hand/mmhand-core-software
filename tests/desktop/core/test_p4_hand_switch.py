"""Drive the real desktop RX/TX, controller and session through a byte-only fake P4."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from struct import pack, pack_into
from threading import Event
from types import SimpleNamespace

import pytest

from _conftest_support import wait_operation
from desktop.app.ui_runner import _HandSession
from desktop.core import application_actions, comm_layer, hand_switch, protocol as p, session_log
from desktop.core.hand_backend import HandBackend


def frame(kind, data):
    payload = data + pack('>I', 100)
    return bytes([p.PROTOCOL_HEADER, len(payload) + 2, kind]) + payload + bytes([p.PROTOCOL_TAIL])


class Board:
    def __init__(self):
        self.usb = SimpleNamespace(device='COM8', description='Test P4', vid=0x303A, pid=0x1001,
                                   serial_number='test', location='test')
        self.device, self.boot, self.side, self.firmware = 42, 7, 'right', 123
        self.restart_status = p.PROTO_ACK_STATUS_OK
        self.stop_status = p.PROTO_ACK_STATUS_QUEUED
        self.restart, self.stop = Event(), Event()
        self.ports, self.writes = [], []

    def open_port(self, *args, **kwargs):
        chunks = deque()
        port = SimpleNamespace(is_open=False, restart=False)
        self.ports.append(port)

        def open_():
            assert not port.dtr and not port.rts
            port.is_open = True

        def write(data):
            self.writes.append(data)
            if data[2] == p.CMD_HAND_RESTART:
                port.restart = self.restart_status == p.PROTO_ACK_STATUS_OK
            reply = self.respond(data)
            if reply:
                chunks.append(reply)
            return len(data)

        def close():
            port.is_open = False
            if port.restart and not self.stop.is_set():
                self.reboot()

        port.open, port.close, port.write = open_, close, write
        port.read = lambda: chunks.popleft() if chunks else b''
        return port

    def reboot(self):
        self.boot += 1
        self.side = None
        self.usb.device = 'COM9'

    def respond(self, data):
        cmd = data[2]

        def ack(status):
            return frame(p.PACKET_TYPE_PROTO_ACK, bytes([cmd, p.SYSTEM_STATE_IDLE, status]))

        if cmd == p.CMD_HAND_RESTART:
            self.restart.set()
            return ack(self.restart_status) if self.restart_status is not None else b''
        if cmd == p.CMD_STOP:
            self.stop.set()
            return ack(self.stop_status) if self.stop_status is not None else b''
        if cmd == p.CMD_HOST_HEARTBEAT:
            return b''
        if cmd == p.CMD_PROTOCOL_HELLO:
            side = next(s for s in ('left', 'right') if data == p.build_protocol_hello_cmd(s))
            if self.side not in (None, side):
                return ack(p.PROTO_ACK_STATUS_CONTRACT_MISMATCH)
            self.side = side
        else:
            assert cmd == p.CMD_STATE_SYNC_REQUEST
        version, control, topology = p.protocol_contract(self.side or 'left')
        reply = ack(0) + frame(p.PACKET_TYPE_HAND_BINDING,
                               pack('>QII', self.device, topology if self.side else 0, self.boot))
        if self.side:
            reply += frame(p.PACKET_TYPE_PRODUCT_FINGERPRINT, pack(
                '>BBBBIIIIIIQ', 2, 3, 5, version, control, 0, topology, 0, self.firmware, 0, self.device))
        if data == p.build_state_sync_request_cmd(p.STATE_SYNC_ALL):
            status = bytearray(152)
            status[0] = p.SYSTEM_STATE_IDLE
            pack_into('>I', status, 26, p.VALID_MOTOR_MASK)
            route = pack('>IIIIBBB', 1, p.VALID_MOTOR_MASK, p.VALID_MOTOR_MASK, 0, 0, 0, 100) + bytes(58)
            reply += frame(p.PACKET_TYPE_SYSTEM_STATUS, status) + frame(p.PACKET_TYPE_SERVO_ROUTE_STATUS, route)
            reply += frame(p.PACKET_TYPE_SERVO_POSITION, bytes(4 * p.MOTOR_COUNT))
        return reply


@pytest.fixture
def board(monkeypatch, tmp_path):
    board = Board()
    monkeypatch.setattr(comm_layer.serial.tools.list_ports, 'comports', lambda: [board.usb])
    monkeypatch.setattr(comm_layer.serial, 'Serial', board.open_port)
    monkeypatch.setattr(comm_layer.SerialTransport, 'read_available', lambda self: self.serial.read() if self.serial else b'')
    monkeypatch.setattr(application_actions, 'CURRENT_PATH', tmp_path / 'control.json')
    monkeypatch.setattr(application_actions, 'RUN_DATA_DIR', tmp_path / 'logs')
    monkeypatch.setattr(session_log, '_SESSION_LOG', session_log.SessionLog())
    monkeypatch.setattr(HandBackend, '_schedule_control_parameter_sync', lambda self: None)
    monkeypatch.setattr(hand_switch, 'HAND_RESTART_GRACE_S', 0.15)
    yield board
    assert all(not port.is_open for port in board.ports)
    assert {packet[2] for packet in board.writes} <= {p.CMD_STATE_SYNC_REQUEST, p.CMD_HAND_RESTART,
                                                     p.CMD_PROTOCOL_HELLO, p.CMD_HOST_HEARTBEAT, p.CMD_STOP}


@pytest.fixture
def session(board):
    active = _HandSession(HandBackend(), ros2_enabled=False)
    try:
        yield active
    finally:
        active.close()


def connected(hand):
    result = wait_operation(hand, hand.request_connect('COM8'))
    assert result['status'] == 'SUCCESS', result


@pytest.mark.parametrize('shutdown', [True, False])
def test_offline_notification_only_invalidates_a_running_controller(session, shutdown):
    hand = session.hand
    controller = hand._controller
    controller.comm = comm_layer.LowerComputerComm('')
    controller.running = True
    hand._last_reported_device_id = '000000000000002A'
    epoch = hand._application_epoch

    def receive(timeout):
        # disconnect() wakes a get() already blocked before shutdown set running=False.
        controller.running = not shutdown
        return controller.comm._build_offline_model()

    controller.comm.rx_queue.get = receive
    hand.register_update_callback(lambda _: setattr(controller, 'running', False))
    controller._update_loop()
    assert hand._application_epoch == epoch + int(not shutdown)


@pytest.mark.parametrize('source,target', [('left', 'right'), ('right', 'left')])
@pytest.mark.parametrize('selector', [False, True])
def test_switch_by_connect_or_online_selector(session, board, source, target, selector):
    board.side = source
    if session.hand.hand_side != (source if selector else target):
        session.switch(session.hand, 'right')
    old = session.hand
    connected(old)
    if selector:
        assert not board.restart.is_set()
        old._manual_drafts[0] = (1, 2)
        board.writes.clear()
        session.switch(old, target)
        assert old.application_closed and not old.is_comm_connected()
    hand = session.hand
    assert hand.hand_side == board.side == target and not hand._manual_drafts
    assert hand.comm.port == 'COM9' and hand.comm.verified_binding(target).boot_id == 8
    assert not hand.comm.probing and not hand.ros2_output_armed()
    assert hand._p4_reconnect_identity == comm_layer._usb_identity(board.usb)
    assert not board.stop.is_set() and len(board.ports) == 3
    restart, = [i for i, packet in enumerate(board.writes) if packet[2] == p.CMD_HAND_RESTART]
    binding = p.HandBinding('000000000000002A', p.protocol_contract(source)[2], 7)
    assert board.writes[restart] == p.build_hand_restart_cmd(binding, target)
    assert board.writes[restart - 1] == p.build_state_sync_request_cmd(p.STATE_SYNC_ALL)
    assert all(packet[2] == p.CMD_STATE_SYNC_REQUEST for packet in board.writes[:restart])
    assert [packet for packet in board.writes if packet[2] == p.CMD_PROTOCOL_HELLO] == [p.build_protocol_hello_cmd(target)]
    old.stop_motion()
    assert board.stop.wait(1)


def assert_offline(hand, board):
    assert not hand._hand_switch and not hand.is_comm_connected()
    assert not hand._p4_reconnect_identity and not hand._manual_saved_pairs
    assert not hand.get_current_state().has_product_fingerprint
    assert all(not port.is_open for port in board.ports)


@pytest.mark.parametrize('status', [None, p.PROTO_ACK_STATUS_QUEUED, 4])
def test_no_retry_or_hello_without_terminal_restart_success(session, board, status):
    hand = session.hand
    board.restart_status = status
    result = wait_operation(hand, hand.request_connect('COM8'))
    assert result['status'] == 'FAILED'
    assert ('not confirmed' if status is None else f'status={status}') in result['message']
    assert [packet[2] for packet in board.writes if packet[2] != p.CMD_STATE_SYNC_REQUEST] == [p.CMD_HAND_RESTART]
    assert_offline(hand, board)


def test_wrong_hand_automatic_reconnect_only_probes(session, board):
    hand = session.hand
    identity = hand._p4_reconnect_identity = comm_layer._usb_identity(board.usb)
    result = wait_operation(hand, hand._queue_connect('COM8', reconnect_identity=identity))
    assert result['status'] == 'FAILED' and result['user_issue']['code'] == 'HOST_HAND_MISMATCH'
    assert board.writes and all(packet[2] == p.CMD_STATE_SYNC_REQUEST for packet in board.writes)
    assert_offline(hand, board)


@pytest.mark.parametrize('when', ['await_ack', 'after_ack', 'lost_stop_ack', 'shutdown'])
def test_stop_preempts_restart_and_never_accepts_an_old_ack(session, board, when):
    board.side = 'left'
    hand = session.hand
    connected(hand)
    if when != 'after_ack':
        board.restart_status = None
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(session.switch, hand, 'right')
        assert board.restart.wait(3)
        if when == 'lost_stop_ack':
            board.stop_status = None
            hand._hand_switch.link._ack_tracker.publish(p.CMD_STOP, 0, 0, 1)
        if when == 'shutdown':
            session.close()
        else:
            hand.stop_motion()
        with pytest.raises(RuntimeError, match='STOP unconfirmed' if when == 'lost_stop_ack' else 'cancelled'):
            future.result(timeout=3)
    assert board.stop.is_set() and board.boot == 7 and len(board.ports) == 2
    assert session.hand is hand and hand.application_closed == (when == 'shutdown')
    assert_offline(hand, board)


@pytest.mark.parametrize('change', ['device', 'boot', 'side', 'firmware'])
def test_reject_changed_board_or_firmware(session, board, monkeypatch, change):
    hand = session.hand
    reboot = board.reboot

    def changed_boot():
        reboot()
        setattr(board, change, dict(device=43, boot=7, side='left', firmware=124)[change])

    monkeypatch.setattr(board, 'reboot', changed_boot)
    result = wait_operation(hand, hand.request_connect('COM8'))
    assert result['status'] == 'FAILED' and board.restart.is_set()
    hellos = [packet for packet in board.writes if packet[2] == p.CMD_PROTOCOL_HELLO]
    # Firmware identity is only reported after the new boot is bound.
    assert hellos == ([p.build_protocol_hello_cmd('left')] if change == 'firmware' else [])
    assert_offline(hand, board)


@pytest.mark.parametrize('change', ['stop', 'epoch', 'usb'])
def test_recheck_identity_and_cancellation_after_loading_saved_pairs(session, board, monkeypatch, change):
    board.side = 'left'
    hand = session.hand
    connected(hand)
    targets = []

    def load(target):
        targets.append(target)
        if change == 'stop':
            hand.stop_motion()
        elif change == 'epoch':
            target._application_observe_identity('000000000000002B')
        else:
            board.usb.serial_number = 'other'
        return {1: (100, 200)}

    monkeypatch.setattr(HandBackend, '_load_manual_pairs', load)
    with pytest.raises(RuntimeError, match='cancelled|changed'):
        session.switch(hand, 'right')
    target, = targets
    assert session.hand is hand and not hand.application_closed
    assert target.application_closed and not target._discovery_thread.is_alive()
    assert board.stop.is_set() == (change == 'stop')
    assert_offline(target, board)
    assert_offline(hand, board)


def test_switch_requires_complete_fresh_idle_feedback(session, board):
    board.side = 'left'
    connected(session.hand)
    state = session.hand.get_state_snapshot()
    since = min(state.received_at(key) for key in ('system_status_last_rx_ts', 'servo_abs_last_rx_ts', 'servo_route'))
    assert hand_switch.switch_ready(state, since=since)
    for field, value in dict(control_enabled=True, servo_target_owner=1, system_fault_bitmap=0xffffffff,
                             servo_route_conflict_bitmap=1, servo_bus_overload_mask=1,
                             servo_route_scan_state=2, servo_route_scan_progress=99,
                             servo_route_valid_bitmap=p.VALID_MOTOR_MASK ^ 1,
                             servo_online_bitmap=1, servo_route_controllable_bitmap=1).items():
        old = getattr(state, field)
        setattr(state, field, value)
        assert not hand_switch.switch_ready(state, since=since), field
        setattr(state, field, old)
    for key in ('system_status_last_rx_ts', 'servo_abs_last_rx_ts', 'servo_route'):
        previous = state.monotonic_received[key]
        state.monotonic_received[key] = since - 1
        assert not hand_switch.switch_ready(state, since=since), key
        state.monotonic_received[key] = previous
    assert not board.restart.is_set()
