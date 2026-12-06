"""触觉摘要有效位图、来源和在线状态测试。"""

from _clock_helpers import stamp

import struct
import time
from unittest.mock import Mock

import pytest

from desktop.core import comm_layer
from desktop.core.comm_layer import (
    LowerComputerComm,
    TACTILE_SERIAL_DIAG_MODULE_COUNT,
    TACTILE_SERIAL_DIAG_PACKET_TYPE,
    TactileSerialComm,
    _parse_tactile_diagnostic_packet,
)
from desktop.core.data_models import (
    HandModel,
    TACTILE_DATA_LEVEL_FULL,
    TACTILE_DATA_LEVEL_SUMMARY,
    TACTILE_SOURCE_P4_CAN_RELAY,
    TACTILE_SOURCE_S3_SERIAL,
)
from desktop.core.hand_backend import HandBackend
from desktop.core.protocol import (
    CMD_TACTILE_FORCE_ZERO,
    PACKET_TYPE_TACTILE,
    PACKET_TYPE_TACTILE_ZERO_RESULT,
    PROTO_ACK_STATUS_QUEUED,
    build_tactile_force_zero,
    parse_tactile_zero_result,
    TACTILE_FULL_BYTES,
    TACTILE_SUMMARY_BYTES,
    crc16_ccitt,
    parse_tactile_packet,
)


def _summary_payload(mask: int) -> bytes:
    values = bytearray(TACTILE_SUMMARY_BYTES)
    values[0] = 0xFF  # G0S0 Fx=-1，验证有符号解析。
    values[1] = 2
    values[2] = 3
    return bytes([7]) + bytes(values) + struct.pack(">H", mask & 0x7FFF)


def _full_packets(packet_type, *, summary_seq=7, bad_crc=False):
    raw = b'\0\0\x09' * (TACTILE_FULL_BYTES // 3)
    crc = crc16_ccitt(raw) ^ int(bad_crc)
    chunks = [raw[i:i + 240] for i in range(0, len(raw), 240)]
    return [(packet_type, b'T2' + bytes([7, summary_seq, i, len(chunks), len(chunk)])
             + struct.pack('<H', crc) + chunk) for i, chunk in enumerate(chunks)]


def _diag_payload() -> bytes:
    payload = bytearray([1])
    payload.extend(struct.pack("<I", 123))
    for value in (0x7FFF, 0x6FC4, 0x7FC4, 0x0001, 0x0002, 0x0004, 0x0008, 0x0200):
        payload.extend(struct.pack("<H", value))
    for base in (100, 10, 90, 20):
        for module in range(TACTILE_SERIAL_DIAG_MODULE_COUNT):
            payload.extend(struct.pack("<H", base + module))
    payload.extend(bytes(range(TACTILE_SERIAL_DIAG_MODULE_COUNT)))
    payload.extend(bytes(range(20, 20 + TACTILE_SERIAL_DIAG_MODULE_COUNT)))
    payload.extend(bytes(range(40, 40 + TACTILE_SERIAL_DIAG_MODULE_COUNT)))
    return bytes(payload)


def test_tactile_summary_parser_requires_and_returns_module_valid_mask():
    parsed = parse_tactile_packet(_summary_payload(0x4001))

    assert parsed is not None
    seq, groups, valid_mask = parsed
    assert seq == 7
    assert groups[0][0] == [-1, 2, 3]
    assert valid_mask == 0x4001
    assert parse_tactile_packet(_summary_payload(0x4001)[:-2]) is None


def test_s3_direct_summary_uses_mask_instead_of_nonzero_force_for_online_state():
    comm = TactileSerialComm("")
    model = comm._process_tactile_packets([(PACKET_TYPE_TACTILE, _summary_payload(0x0001))])

    assert model is not None
    assert model.tactile_source == TACTILE_SOURCE_S3_SERIAL
    assert model.tactile_data_level == TACTILE_DATA_LEVEL_SUMMARY
    assert model.tactile_online is True
    assert model.tactile_module_online[0] is True
    assert model.tactile_module_online[1:] == [False] * 14


def test_s3_tactile_diagnostic_packet_preserves_per_module_counters():
    parsed = _parse_tactile_diagnostic_packet(_diag_payload())

    assert parsed is not None
    assert parsed["frame_count"] == 123
    assert parsed["summary_ok_mask"] == 0x6FC4
    assert parsed["full_ok_mask"] == 0x7FC4
    assert parsed["summary_retry_recovered_mask"] == 0x0200
    assert parsed["summary_success_count"][9] == 109
    assert parsed["full_failure_count"][14] == 34
    assert parsed["summary_last_fail_reason"][5] == 5

    comm = TactileSerialComm("")
    model = comm._process_tactile_packets([
        (TACTILE_SERIAL_DIAG_PACKET_TYPE, _diag_payload())
    ])
    assert model is not None
    assert model.tactile_diag_version == 1
    assert model.tactile_diag_summary_ok_mask == 0x6FC4
    assert model.tactile_diag_full_ok_mask == 0x7FC4
    assert model.tactile_diag_summary_failure_count[9] == 19


def test_p4_relay_summary_sets_source_timestamp_and_exact_module_mask():
    comm = LowerComputerComm("")
    # P4包由路由器先剥离末尾4字节设备时间戳，再交给摘要解析器。
    packet = _summary_payload(0x0005) + struct.pack(">I", 1234)
    model = comm._process_packets([(PACKET_TYPE_TACTILE, packet)])

    assert model is not None
    assert model.tactile_source == TACTILE_SOURCE_P4_CAN_RELAY
    assert model.tactile_data_level == TACTILE_DATA_LEVEL_SUMMARY
    assert model.tactile_online is True
    assert model.tactile_module_valid_mask == 0x0005
    assert model.tactile_module_online[:3] == [True, False, True]
    assert model.tactile_last_rx_ts > 0.0


def test_p4_ignores_retired_full_frames_but_records_raw_payload():
    comm = LowerComputerComm('')
    comm.recording_packet_sink = Mock()
    stamp = struct.pack('>I', 1234)
    packets = [(PACKET_TYPE_TACTILE, _summary_payload(1) + stamp)]
    packets.extend((kind, payload + stamp) for kind, payload in _full_packets(0x0F))
    model = comm._process_packets(packets)
    assert model.tactile_data_level == TACTILE_DATA_LEVEL_SUMMARY
    assert model.tactile_full_seq is None
    comm.recording_packet_sink.assert_called_once_with('p4', packets)


@pytest.mark.parametrize('packet_type', [0x0E, 0x0F])
def test_s3_usb_full_frames_keep_sequence_and_pressure(packet_type):
    comm = TactileSerialComm('')
    cursor = comm.feedback_history.mark()
    model = comm._process_tactile_packets(
        [(PACKET_TYPE_TACTILE, _summary_payload(1)), *_full_packets(packet_type)])
    assert model.tactile_source == TACTILE_SOURCE_S3_SERIAL
    assert model.tactile_data_level == TACTILE_DATA_LEVEL_FULL
    assert model.tactile_full_summary_seq == 7
    pressure, = comm.feedback_history.read(cursor)
    assert (pressure.kind, pressure.batch, pressure.values[45]) == ('tactile_pressure', 7, 9)


@pytest.mark.parametrize('summary_seq,bad_crc', [(7, True), (8, False)])
def test_s3_usb_rejects_bad_crc_or_wrong_summary_batch(summary_seq, bad_crc):
    comm = TactileSerialComm('')
    cursor = comm.feedback_history.mark()
    model = comm._process_tactile_packets(
        [(PACKET_TYPE_TACTILE, _summary_payload(1)),
         *_full_packets(0x0E, summary_seq=summary_seq, bad_crc=bad_crc)])
    assert model.tactile_data_level == TACTILE_DATA_LEVEL_SUMMARY
    next_summary = comm._process_tactile_packets([(PACKET_TYPE_TACTILE, _summary_payload(1))])
    assert next_summary.tactile_full_crc_errors == int(bad_crc)
    assert next_summary.tactile_full_seq_mismatches == int(not bad_crc)
    assert not comm.feedback_history.read(cursor)


def test_contact_history_records_unfiltered_resultants_and_current_validity():
    comm = LowerComputerComm("")
    cursor = comm.feedback_history.mark()
    raw = bytearray(_summary_payload(1))
    raw[3] = 30
    comm._process_packets([(PACKET_TYPE_TACTILE, bytes(raw) + struct.pack(">I", 100))])
    zero = bytes([8]) + bytes(TACTILE_SUMMARY_BYTES) + struct.pack(">HI", 0, 133)
    comm._process_packets([(PACKET_TYPE_TACTILE, zero)])
    first, last = comm.feedback_history.read(cursor)
    assert (first.p4_time_ms, first.values[:3], first.valid_mask) == (100, (-1, 2, 30), 1)
    assert (last.p4_time_ms, last.values[:3], last.valid_mask) == (133, (0, 0, 0), 0)


def test_tactile_zero_request_round_trip_and_rejects_impossible_masks():
    token = 0x12345678
    assert build_tactile_force_zero(token).hex() == 'fe06e212345678ff'
    assert parse_tactile_zero_result(struct.pack(">IHH", token, 1, 2)) is None
    comm = LowerComputerComm("")
    comm.is_connected = Mock(return_value=True)
    comm.wait_for_ack = Mock(return_value=(CMD_TACTILE_FORCE_ZERO, 0, PROTO_ACK_STATUS_QUEUED))
    def send(_):
        comm._process_packets([(PACKET_TYPE_TACTILE_ZERO_RESULT, struct.pack(">IHH", token, 3, 1))])
        return True
    comm.send_command = send
    assert comm.zero_tactile_force(token, cancelled=lambda: False) == (3, 1)


@pytest.mark.parametrize('ack,message', [
    (None, 'P4 did not acknowledge tactile zeroing'),
    ((CMD_TACTILE_FORCE_ZERO, 0, PROTO_ACK_STATUS_QUEUED), 'No tactile zeroing result from S3'),
])
def test_tactile_zero_distinguishes_ack_and_result_timeouts(monkeypatch, ack, message):
    comm = LowerComputerComm("")
    comm.is_connected = Mock(return_value=True)
    comm.send_command = Mock(return_value=True)
    comm.wait_for_ack = Mock(return_value=ack)
    # One CAN result polling iteration before the host deadline expires.
    clock = Mock(monotonic=Mock(side_effect=[100.0, 100.5, 101.0]))
    monkeypatch.setattr(comm_layer, 'time', clock)
    with pytest.raises(TimeoutError, match=message):
        comm.zero_tactile_force(1, cancelled=lambda: False)
    comm.send_command.assert_called_once()
    if ack is not None:
        clock.sleep.assert_called_once()


def test_p4_relay_timeout_does_not_confuse_link_online_with_module_mask():
    model = HandModel()
    model.tactile_source = TACTILE_SOURCE_P4_CAN_RELAY
    model.tactile_online = True
    model.tactile_module_valid_mask = 0x7FFF
    model.tactile_module_online = [True] * 15
    model.tactile_last_rx_ts = time.time() - 1.0
    stamp(model, 'tactile_last_rx_ts')

    LowerComputerComm._apply_connectivity_visibility(model)

    assert model.tactile_online is False
    assert model.tactile_module_valid_mask == 0
    assert model.tactile_module_online == [False] * 15


def test_fresh_s3_overlay_is_reused_and_stale_s3_falls_back_to_p4():
    class _TactileComm:
        def is_connected(self) -> bool:
            return True

        def get_latest_model(self):
            return None

    backend = HandBackend()
    backend.tactile_comm = _TactileComm()
    p4_state = HandModel()
    p4_state.tactile_source = TACTILE_SOURCE_P4_CAN_RELAY
    p4_state.tactile_online = True
    s3_state = HandModel()
    s3_state.tactile_source = TACTILE_SOURCE_S3_SERIAL
    s3_state.tactile_online = True
    backend._tactile_state = s3_state

    has_new, merged = backend.consume_tactile_state_into(p4_state)
    assert has_new is False
    assert merged is p4_state
    assert merged.tactile_source == TACTILE_SOURCE_S3_SERIAL

    backend._tactile_state.tactile_online = False
    with backend._controller.state_lock:
        backend._controller.current_state.tactile_source = TACTILE_SOURCE_P4_CAN_RELAY
        backend._controller.current_state.tactile_online = True
    has_new, fallback = backend.consume_tactile_state_into(p4_state)
    assert has_new is False
    assert fallback is not None
    assert fallback.tactile_source == TACTILE_SOURCE_P4_CAN_RELAY
