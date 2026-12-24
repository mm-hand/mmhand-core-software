"""Offline wire, queue and receipt checks for manual single-motor tightening."""

import struct

import pytest

from desktop.core import protocol
from desktop.core.comm_layer import LowerComputerComm
from desktop.core.data_models import HandModel


TARGET = ("manual_tighten", 7, 7, 25, -4200, 400, 20)
CUT = ("manual_torque_off", 7, 25)


def _comm():
    comm = LowerComputerComm("")
    comm.is_connected = lambda: True
    comm._protocol_compatible = True
    return comm


def test_manual_frames_use_generated_lengths_and_big_endian_fields():
    comm = _comm()
    fields = (0x10203040, 0x10203041, 26, -0x10203, 400, 20)
    assert protocol.CMD_MANUAL_TIGHTEN == 0xD4
    assert protocol.CMD_MANUAL_TORQUE_OFF == 0xD5
    assert comm._encode_command(("manual_tighten", *fields)) == (
        bytes.fromhex("FE 12 D4 10 20 30 40 10 20 30 41 1A FF FE FD FD 01 90 14 FF"))
    assert comm._encode_command(("manual_torque_off", fields[0], 26)) == (
        bytes.fromhex("FE 07 D5 10 20 30 40 1A FF"))
    assert not comm.send_command(TARGET[:-1])
    assert not comm.send_command(CUT + (1,))


def test_manual_frames_reject_invalid_identifiers_and_out_of_range_fields():
    for session, motor in ((0, 25), (-1, 0), (1 << 32, 0), (1, -1), (1, 27)):
        with pytest.raises(ValueError):
            protocol.build_manual_torque_off_cmd(session, motor)
        with pytest.raises(ValueError):
            protocol.build_manual_tighten_cmd(session, 7, motor, 100, 400, 20)
    for index, value in ((2, 0), (2, 1 << 32), (4, -(1 << 31) - 1), (4, 1 << 31),
                         (5, -1), (5, 65536), (6, -1), (6, 256)):
        fields = list(TARGET)
        fields[index] = value
        with pytest.raises(ValueError):
            protocol.build_manual_tighten_cmd(*fields[1:])


def test_cut_does_not_require_a_live_handshake_but_does_require_a_connection():
    comm = LowerComputerComm("")
    assert not comm.send_command(CUT)
    comm.is_connected = lambda: True
    assert not comm.send_command(TARGET)
    assert comm.send_command(CUT)
    assert list(comm.tx_queue.queue) == [CUT]


def test_cut_supersedes_unsent_first_frame_and_bypasses_pacing_and_backlog():
    comm = _comm()
    comm._last_motion_tx = float("inf")
    assert comm.send_command(("state_sync", 1))
    assert comm.send_command(TARGET)
    assert comm.send_command(CUT)
    assert comm.send_command(CUT)
    assert not comm.send_command(TARGET)
    assert comm._get_paced_tx_command() == CUT
    assert list(comm.tx_queue.queue) == [("state_sync", 1)]


def test_cut_gets_one_safety_slot_even_at_capacity_and_never_preempts_stop():
    comm = _comm()
    for _ in range(comm.tx_queue.maxsize):
        comm.tx_queue.put_nowait(("state_sync", 1))
    assert comm.send_command(CUT)
    assert comm._get_paced_tx_command() == CUT
    assert comm.send_command(CUT)
    assert comm.send_command("stop")
    assert list(comm.tx_queue.queue) == ["stop"]
    assert comm.send_command(CUT)
    assert not comm.send_command(TARGET)
    assert comm._get_paced_tx_command() == "stop"


def test_direct_invalidation_drops_stale_targets_not_safety_cuts():
    comm = _comm()
    previous_cut = ("manual_torque_off", 6, 25)
    assert comm.send_command(TARGET)
    assert comm.send_command(previous_cut)
    assert comm.invalidate_pending_direct_commands() == 1
    assert list(comm.tx_queue.queue) == [previous_cut]


@pytest.mark.parametrize("status", [1, 2, 3, 4])
def test_cut_is_immediate_and_independent_of_direct_write_result(status):
    comm = _comm()
    direct = struct.pack(">IIIIBI", 8, 1 << 25, 1 << 25, 0, 2, 500)
    before = comm._process_packets([(0x1A, direct)])
    assert before.manual_cut_session == 0
    assert protocol.PACKET_TYPE_MANUAL_CUT_RESULT == 0x22
    payload = struct.pack(">IBBI", 7, 25, status, 501)
    after = comm._process_packets([(0x22, payload)])
    assert after.p4_time_ms == 501
    assert after.direct_target_token == 8 and after.direct_target_status == 2
    assert after.direct_target_result_rx_ts == before.direct_target_result_rx_ts
    copied = HandModel()
    copied.copy_state_from(after)
    assert (copied.manual_cut_session, copied.manual_cut_motor, copied.manual_cut_status) == (7, 25, status)
    assert copied.manual_cut_result_rx_ts > 0
    assert copied.received_at("manual_cut_result_rx_ts") > 0
    assert before.received_at("manual_cut_result_rx_ts") == 0


def test_bad_cut_result_does_not_refresh_a_prior_receipt():
    comm = _comm()
    valid = struct.pack(">IBB", 7, 25, 2)
    timestamp = struct.pack(">I", 501)
    prior = comm._process_packets([(0x22, valid + timestamp)])
    for bad in (valid[:-1], valid + b"\0", struct.pack(">IBB", 0, 25, 2),
                struct.pack(">IBB", 7, 27, 1), valid[:-1] + b"\0", valid[:-1] + b"\x05"):
        assert comm._process_packets([(0x22, bad + timestamp)]) is None
    assert comm._process_packets([(0x22, valid)]) is None  # missing P4 timestamp
    assert comm._state_reducer.last_model is prior


@pytest.mark.parametrize("offline", [False, True])
def test_disconnect_discards_pending_commands_and_cut_receipt(offline):
    comm = _comm()
    before = comm._process_packets([(0x22, struct.pack(">IBBI", 6, 25, 2, 501))])
    assert comm.send_command(TARGET)
    if offline:
        comm._mark_comm_offline("test")
    else:
        comm.disconnect()
    assert comm.tx_queue.empty()
    model = comm.rx_queue.get_nowait()
    assert (model.manual_cut_session, model.manual_cut_motor, model.manual_cut_status) == (0, -1, 0)
    assert model.manual_cut_result_rx_ts == model.received_at("manual_cut_result_rx_ts") == 0
    assert before.manual_cut_session == 6 and before.received_at("manual_cut_result_rx_ts") > 0
