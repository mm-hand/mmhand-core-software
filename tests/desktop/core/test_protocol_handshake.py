"""Handshake confirmation gates motion, without ever gating STOP or status reads."""

import struct
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from _conftest_support import wait_operation
from desktop.core import comm_layer, protocol
from desktop.core.user_issues import issue_text


def _comm(side="left"):
    comm = comm_layer.LowerComputerComm("", hand_side=side)
    comm.is_connected = lambda: True
    return comm


def _ack(comm, status):
    return comm._process_packets([(
        protocol.PACKET_TYPE_PROTO_ACK,
        bytes([protocol.CMD_PROTOCOL_HELLO, 1, status]) + struct.pack(">I", 100),
    )])


def test_unconfirmed_or_rejected_contract_blocks_all_motion_forms():
    comm = _comm()
    for cmd in ("start", "run_feedback",
                ("angle_live", [0.0] * 21),
                ("joint_target_run_masked", [0.0] * 21, 1),
                ("motor_pos_abs", [0] * 27)):
        assert not comm.send_command(cmd)
    assert comm.tx_queue.empty()
    _ack(comm, protocol.PROTO_ACK_STATUS_CONTRACT_MISMATCH)
    assert not comm._protocol_compatible
    assert comm.send_command("stop")
    assert list(comm.tx_queue.queue) == ["stop"]


def test_only_positive_hello_confirmation_opens_contract_gate():
    comm = _comm()
    model = _ack(comm, protocol.PROTO_ACK_STATUS_OK)
    assert comm._protocol_compatible and model.protocol_compatible
    # The P4 host lease is 1 s, so an idle app must keep heartbeating after the
    # contract is confirmed; otherwise the next maintenance/direct command is
    # rejected with CONTRACT_MISMATCH before the app notices.
    assert comm._heartbeat_enabled
    assert comm.send_command("start")
    _ack(comm, protocol.PROTO_ACK_STATUS_CONTRACT_MISMATCH)
    assert not comm._heartbeat_enabled
    assert not comm.send_command("start")


def test_hello_retry_is_two_hz_even_when_motion_heartbeat_is_disabled(monkeypatch):
    comm = _comm()
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    monkeypatch.setattr(comm_layer.time, "monotonic", lambda: 100.0)
    comm._maybe_send_host_heartbeat()
    comm._maybe_send_host_heartbeat()
    assert len(sent) == 1
    assert sent[0][2] == protocol.CMD_PROTOCOL_HELLO
    assert sent[0][3] == 11
    monkeypatch.setattr(comm_layer.time, "monotonic", lambda: 100.5)
    comm._maybe_send_host_heartbeat()
    assert len(sent) == 2


def _fingerprint_payload(side):
    version, control, topology = protocol.protocol_contract(side)
    return struct.pack(">BBBBIIIIIIQI", 2, 3, 5, version, control, 0, topology, 0, 0, 0, 42, 100)


def _fingerprint(comm, side):
    return comm._process_packets([(protocol.PACKET_TYPE_PRODUCT_FINGERPRINT, _fingerprint_payload(side))])


@pytest.mark.parametrize('automatic', [False, True])
def test_wrong_hand_exits_connect_with_visible_guidance_and_no_hello(hand, monkeypatch, automatic):
    device = SimpleNamespace(device='COM8', description='P4', vid=0x303A, pid=0x1001,
                             serial_number='test', location='test')
    monkeypatch.setattr(comm_layer.serial.tools.list_ports, 'comports', lambda: [device])
    port = Mock(is_open=True)
    port.write.return_value = None
    monkeypatch.setattr(comm_layer.serial, 'Serial', lambda *args, **kwargs: port)
    payload = _fingerprint_payload('right')
    frame = bytes([protocol.PROTOCOL_HEADER, len(payload) + 2, protocol.PACKET_TYPE_PRODUCT_FINGERPRINT])
    chunks = iter([frame + payload + bytes([protocol.PROTOCOL_TAIL])])
    monkeypatch.setattr(comm_layer.SerialTransport, 'read_available', lambda self: next(chunks, b''))
    monkeypatch.setattr(hand, 'is_comm_connected', lambda: bool(hand.comm and hand.comm.is_connected()))
    if automatic:
        hand._p4_reconnect_identity = comm_layer._usb_identity(device)
        result = hand._queue_connect('COM8', reconnect_identity=hand._p4_reconnect_identity)
    else:
        result = hand.request_connect('COM8')
    operation = wait_operation(hand, result, timeout_s=2)
    assert operation['status'] == 'FAILED'
    assert operation['user_issue']['code'] == 'HOST_HAND_MISMATCH'
    assert 'COM8: selected Left, but P4 is bound to Right' in issue_text(operation['user_issue'])
    writes = [call.args[0] for call in port.write.call_args_list]
    assert writes[0] == protocol.build_state_sync_request_cmd(protocol.STATE_SYNC_PRODUCT_FINGERPRINT)
    assert all(packet[2] == protocol.CMD_STATE_SYNC_REQUEST for packet in writes)
    port.close.assert_called_once()
    assert not hand.hand_switch_blocker()
    assert not hand.get_state_snapshot().has_product_fingerprint


@pytest.mark.parametrize('bound', [False, True])
def test_preflight_waits_for_matching_fingerprint_or_deadline(monkeypatch, bound):
    comm = _comm('right')
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm._fingerprint_deadline = 100.5
    monkeypatch.setattr(comm_layer.time, 'monotonic', lambda: 100.0)
    comm._maybe_send_host_heartbeat()
    assert not sent
    if bound:
        _fingerprint(comm, 'right')
    else:
        monkeypatch.setattr(comm_layer.time, 'monotonic', lambda: 100.5)
    comm._maybe_send_host_heartbeat()
    comm._maybe_send_host_heartbeat()
    assert sent == [protocol.build_protocol_hello_cmd('right')]


def test_hello_refusal_survives_state_sync_ack_but_lease_expiry_allows_retry():
    for command in (protocol.CMD_PROTOCOL_HELLO, protocol.CMD_START):
        comm = _comm()
        _ack(comm, protocol.PROTO_ACK_STATUS_OK)
        comm._process_packets([
            (protocol.PACKET_TYPE_PROTO_ACK, struct.pack('>BBBI', command, 0, protocol.PROTO_ACK_STATUS_CONTRACT_MISMATCH, 101)),
            (protocol.PACKET_TYPE_PROTO_ACK, struct.pack('>BBBI', protocol.CMD_STATE_SYNC_REQUEST, 0, 0, 102)),
        ])
        assert not comm.send_command('start')
        sent = []
        comm._transport = SimpleNamespace(is_open=True, write=sent.append)
        comm._maybe_send_host_heartbeat()
        if command == protocol.CMD_PROTOCOL_HELLO:
            assert comm.handshake_rejected and not sent
            assert comm.connection_diagnostics()['hello_status'] == 8
        else:
            assert not comm.handshake_rejected and sent == [protocol.build_protocol_hello_cmd('left')]


@pytest.mark.parametrize('fingerprint_first', [False, True])
def test_right_requires_matching_ack_and_topology_in_either_order(fingerprint_first):
    comm = _comm('right')
    hello = comm._hello_frame
    assert not comm.send_command('protocol_hello')
    assert struct.unpack_from('>BII', hello, 3) == protocol.protocol_contract('right')
    assert hello != protocol.build_protocol_hello_cmd('left')
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm._maybe_send_host_heartbeat()
    assert sent == [hello]
    if fingerprint_first:
        _fingerprint(comm, 'right')
    else:
        _ack(comm, protocol.PROTO_ACK_STATUS_OK)
    assert not comm.send_command('start')
    assert comm.send_command(('state_sync', protocol.STATE_SYNC_ALL))
    if fingerprint_first:
        _ack(comm, protocol.PROTO_ACK_STATUS_OK)
    else:
        _fingerprint(comm, 'right')
    assert comm._protocol_compatible and comm._heartbeat_enabled
    assert comm.send_command('start')
    _fingerprint(comm, 'left')
    assert not comm._protocol_compatible and not comm._heartbeat_enabled
    _ack(comm, protocol.PROTO_ACK_STATUS_OK)
    assert not comm.send_command('start')
    assert comm.send_command('stop')


@pytest.mark.parametrize('event', ['offline', 'reboot'])
def test_right_requires_fresh_handshake_after_link_or_device_reset(event):
    comm = _comm('right')
    _ack(comm, protocol.PROTO_ACK_STATUS_OK)
    before = _fingerprint(comm, 'right')
    assert before.protocol_compatible and before.has_product_fingerprint
    if event == 'offline':
        comm.disconnect()
        state = comm._state_reducer.last_model
    else:
        state = comm._process_packets([
            (protocol.PACKET_TYPE_SYSTEM_STATUS, bytes(152) + struct.pack('>I', t)) for t in (100, 1)
        ])
    assert not state.protocol_compatible and not state.has_product_fingerprint
    assert not state.product_fingerprint and before.product_fingerprint
    assert not comm._heartbeat_enabled and not comm.send_command('start')
    _ack(comm, protocol.PROTO_ACK_STATUS_OK)
    assert not comm.send_command('start')
    _fingerprint(comm, 'right')
    assert comm.send_command('start')


def _binding(comm, topology, boot=7, device=42):
    return comm._process_packets([(protocol.PACKET_TYPE_HAND_BINDING,
                                   struct.pack('>QIII', device, topology, boot, 100))])


@pytest.mark.parametrize('source,target', [('left', 'right'), ('right', 'left')])
def test_restart_requires_opposite_topology_and_verified_fingerprint(source, target):
    comm = _comm(target)
    old, new = (protocol.protocol_contract(side)[2] for side in (source, target))
    _binding(comm, old)
    assert not comm.verified_binding(source)
    _fingerprint(comm, source)
    binding = protocol.HandBinding('000000000000002A', old, 7)
    assert comm.connection_diagnostics()['binding'] == binding
    restart = ('hand_restart', binding, target)
    assert comm._encode_command(restart) == bytes([0xFE, 22, 0xE3]) + struct.pack('>QIII', 42, old, new, 7) + b'\xff'
    assert not comm.send_command(restart)
    comm.probing = True
    assert comm.send_command(restart)
    with pytest.raises(ValueError):
        protocol.build_hand_restart_cmd(binding, source)
    _binding(comm, old, device=43)
    assert not comm.verified_binding(source)
    _fingerprint(comm, source)
    assert not comm.verified_binding(source)


def test_probe_never_falls_back_or_keeps_authorization_across_boots():
    comm = _comm('right')
    comm.probing = True
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm._maybe_send_host_heartbeat()
    _binding(comm, protocol.protocol_contract('left')[2])
    old = comm.hand_binding
    comm._maybe_send_host_heartbeat()
    assert not sent
    with pytest.raises(RuntimeError):
        comm.authorize_new_boot(old)
    _binding(comm, 0, boot=8)
    comm.authorize_new_boot(comm.hand_binding)
    comm._maybe_send_host_heartbeat()
    assert sent == [protocol.build_protocol_hello_cmd('right')]
    _ack(comm, 0)
    _fingerprint(comm, 'right')
    assert not comm._protocol_compatible
    _binding(comm, protocol.protocol_contract('right')[2], boot=8)
    assert comm._protocol_compatible
    assert not comm.send_command('start')
    assert not comm.send_command('reset')
    assert not comm.send_command(('hand_restart', old, 'right'))
    assert comm.send_command(('state_sync', protocol.STATE_SYNC_ALL))
    assert comm.send_command('stop') and list(comm.tx_queue.queue) == ['stop']
    assert not comm.send_command(('state_sync', protocol.STATE_SYNC_ALL))
    comm._last_heartbeat_tx = float('-inf')
    comm._maybe_send_host_heartbeat()
    assert len(sent) == 1
    _binding(comm, 0, boot=9)
    with pytest.raises(RuntimeError):
        comm.authorize_new_boot(comm.hand_binding)
    assert not comm._protocol_compatible and not comm.latest_state.has_product_fingerprint
    comm._last_heartbeat_tx = float('-inf')
    comm._maybe_send_host_heartbeat()
    assert len(sent) == 1


@pytest.mark.parametrize('payload', [b'', bytes(16), struct.pack('>QII', 42, 123, 0), struct.pack('>QII', 0, 123, 1)])
def test_invalid_binding_cannot_authorize_restart(payload):
    assert protocol.parse_hand_binding_packet(payload) is None


def test_right_never_retries_with_left_contract():
    comm = _comm('right')
    _ack(comm, protocol.PROTO_ACK_STATUS_CONTRACT_MISMATCH)
    _fingerprint(comm, 'left')
    assert not comm.send_command('start')
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm._maybe_send_host_heartbeat()
    assert not sent
    with pytest.raises(ValueError):
        _comm('unknown')


def test_removed_and_unknown_commands_are_not_queued():
    comm = _comm()
    for confirmed in (False, True):
        comm._protocol_compatible = confirmed
        assert not comm.send_command("unknown-command")
        assert comm.tx_queue.empty()
