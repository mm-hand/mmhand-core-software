"""Handshake confirmation gates motion, without ever gating STOP or status reads."""

import struct
from types import SimpleNamespace

import pytest

from desktop.core import comm_layer, protocol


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
    monkeypatch.setattr(comm_layer.time, "time", lambda: 100.0)
    comm._maybe_send_host_heartbeat()
    comm._maybe_send_host_heartbeat()
    assert len(sent) == 1
    assert sent[0][2] == protocol.CMD_PROTOCOL_HELLO
    assert sent[0][3] == 11
    monkeypatch.setattr(comm_layer.time, "time", lambda: 100.5)
    comm._maybe_send_host_heartbeat()
    assert len(sent) == 2


def _fingerprint(comm, side):
    version, control, topology = protocol.protocol_contract(side)
    payload = struct.pack(">BBBBIIIIIIQI", 2, 3, 5, version, control, 0, topology, 0, 0, 0, 42, 100)
    return comm._process_packets([(protocol.PACKET_TYPE_PRODUCT_FINGERPRINT, payload)])


@pytest.mark.parametrize('fingerprint_first', [False, True])
def test_right_requires_matching_ack_and_topology_in_either_order(fingerprint_first):
    comm = _comm('right')
    hello = comm._encode_command('protocol_hello')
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


def test_right_never_retries_with_left_contract():
    comm = _comm('right')
    _ack(comm, protocol.PROTO_ACK_STATUS_CONTRACT_MISMATCH)
    _fingerprint(comm, 'left')
    assert not comm.send_command('start')
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm._maybe_send_host_heartbeat()
    assert sent == [protocol.build_protocol_hello_cmd('right')]
    with pytest.raises(ValueError):
        _comm('unknown')


def test_removed_and_unknown_commands_are_not_queued():
    comm = _comm()
    for confirmed in (False, True):
        comm._protocol_compatible = confirmed
        assert not comm.send_command("unknown-command")
        assert comm.tx_queue.empty()
