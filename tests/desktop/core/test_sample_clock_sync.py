"""P4/S3 acquisition clocks, PC round trips and calibration boundaries."""

import struct
import time
from types import SimpleNamespace

from desktop.core import protocol as p
from desktop.core.comm_layer import LowerComputerComm
from desktop.core.communication.clock_sync import ClockMapping, ClockSync
from desktop.core.data_models import HandModel
from desktop.core.host_calibration.time_alignment import align_feedback


def status(stamp):
    payload = bytearray(152)
    struct.pack_into(">IIB", payload, 26, 3, 1, 1)
    return p.PACKET_TYPE_SYSTEM_STATUS, bytes(payload) + struct.pack(">I", stamp)


def encoder(p4_us, value=123, *, s3_us=200_000, kind=p.PACKET_TYPE_ENCODER_RAW):
    payload = struct.pack(">21hQQII", *([value] * 21), s3_us, p4_us, 350 if p4_us else 0, 111)
    return kind, payload


def servo(p4_us, value=456, *, cycle=7, kind=p.PACKET_TYPE_SERVO_POSITION):
    body = struct.pack(">27i", *([value] * 27)) if kind == p.PACKET_TYPE_SERVO_POSITION else bytes(216)
    return kind, body + struct.pack(">IQQ4HBBBI", cycle, p4_us - 300, p4_us,
                                    83, 0xFFFF, 0xFFFF, 0xFFFF, 3, 1, 2, 115)


def test_round_trip_filters_stale_and_unmatched_tokens_and_expires():
    clock = ClockSync()
    token = clock.probe(1_000_000)
    assert not clock.accept(token + 1, 50_000, 50_500, 1_001_500, 9_001_500)
    assert clock.accept(token, 50_000, 50_500, 1_001_500, 9_001_500)
    assert not clock.accept(token, 50_000, 50_500, 1_001_500, 9_001_500)
    first = clock.mapping(1_001_500)
    assert first == ClockMapping(50_250, 1_000_750, 9_000_750, 1000)
    assert first.monotonic_us(49_500) == 1_000_000
    assert first.unix_us(49_500) == 9_000_000
    assert clock.accept(clock.probe(1_500_000), 550_000, 550_500, 1_508_500, 9_508_500)
    assert clock.mapping(1_508_500) == first
    assert not clock.accept(clock.probe(1_600_000), 650_000, 650_500, 1_600_100, 9_600_100)
    assert not clock.accept(clock.probe(1_700_000), 750_000, 750_500, 1_800_000, 9_800_000)
    assert clock.mapping(4_100_000).rtt_us == 8000
    assert clock.mapping(4_600_000) is None
    old = clock.probe(5_000_000)
    clock.reset()
    assert not clock.accept(old, 9, 10, 5_000_002, 9_000_010)


def test_wall_clock_step_and_device_restart_discard_previous_minimum():
    clock = ClockSync()
    assert clock.accept(clock.probe(100), 1_000_000, 1_000_020, 200, 60_000_000)
    assert clock.accept(clock.probe(500_100), 1_500_000, 1_500_020, 500_400, 100_000_000)
    assert clock.mapping(500_400).host_unix_us == 99_999_850
    assert clock.accept(clock.probe(1_000_100), 10_000, 10_020, 1_000_500, 100_500_100)
    assert clock.mapping(1_000_500).p4_us == 10_010
    wrapped = ClockMapping(0x100000001 * 1000 + 25, 200, 100_025, 40)
    assert wrapped.unix_ms32(0xFFFFFFFF) == 98_000


def test_same_read_uses_one_mapping_and_distinct_samples(monkeypatch):
    comm = LowerComputerComm("")
    sent, recorded = [], []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm.recording_packet_sink = lambda source, packets, **meta: recorded.append(meta)
    comm._heartbeat_enabled = comm._protocol_compatible = True
    monkeypatch.setattr(time, "perf_counter_ns", lambda: 1_000_000_000)
    comm._maybe_send_host_heartbeat()
    assert sent[0] == p.build_host_heartbeat_cmd()
    token, = struct.unpack(">I", sent[1][3:-1])
    assert sent[1] == bytes([0xFE, 6, 0xE3]) + struct.pack(">I", token) + b"\xff"
    assert p.parse_clock_sync_packet(bytes(19)) is None
    state = HandModel(has_servo_route_status=True)
    state.servo_route_bus[:2] = [0, 1]
    comm._state_reducer.last_model = state
    mark = comm.feedback_history.mark()
    model = comm._process_packets([
        status(110), encoder(100_190), encoder(100_190, kind=p.PACKET_TYPE_SENSOR),
        servo(101_450), servo(101_450, kind=p.PACKET_TYPE_SERVO_TELEM),
        (p.PACKET_TYPE_CLOCK_SYNC, struct.pack(">IQQ", token, 105_000, 105_100)),
    ], received_us=1_001_100, received_at=100.0011)
    mapping = recorded[0]["clock"]
    assert mapping == comm.clock_mapping
    assert model.clock_rtt_us == mapping.rtt_us == 1000
    assert recorded[0]["received_at"] == model.host_rx_time == 100.0011
    assert model.encoder_raw_last_rx_ts == model.servo_abs_last_rx_ts == model.host_rx_time
    assert model.encoder_mapped_timing == model.encoder_raw_timing
    assert model.encoder_raw_timing.packet_p4_ms == 111
    assert model.encoder_raw_p4_time_ms == model.encoder_mapped_p4_time_ms == 100
    assert model.encoder_raw_timing.s3_us == 200_000
    assert model.encoder_raw_timing.can_rtt_us == 350
    assert model.encoder_raw_timing.host_monotonic_us == 995_690
    assert model.servo_feedback_p4_time_ms == model.servo_telem_p4_time_ms == 101
    assert model.servo_feedback_timing == model.servo_telem_timing
    assert model.servo_feedback_timing.host_unix_us == 99_996_950
    assert model.servo_feedback_timing.bus_delta_us == (83, None, None, None)
    assert model.servo_feedback_timing.cycle == 7
    raw, absolute = comm.feedback_history.read(mark)
    assert raw.timing == model.encoder_raw_timing
    assert absolute.timing == model.servo_feedback_timing
    assert absolute.motor_times_us[:2] == (101_367, None)
    assert absolute.valid_mask == 1 and model.servo_online_bitmap == 3
    rebooted = comm._process_packets([status(2), encoder(1200)], received_us=1_010_000)
    assert comm.clock_mapping is None and rebooted.clock_rtt_us is None
    assert rebooted.encoder_raw_timing.host_unix_us is None
    assert recorded[-1]["clock"] is None


def test_unsynchronised_frames_are_barriers_and_legacy_frames_remain_usable():
    comm = LowerComputerComm("")
    mark = comm.feedback_history.mark()
    packets = [status(100), encoder(0),
               (p.PACKET_TYPE_ENCODER_RAW, bytes(42) + struct.pack(">I", 114))]
    model = comm._process_packets(packets)
    failed, legacy = comm.feedback_history.read(mark)
    assert failed.valid_mask == 0 and failed.timing.s3_us == 200_000
    assert failed.timing.p4_us is None and failed.timing.host_unix_us is None
    assert legacy.timing is None and legacy.p4_time_ms == 114 and legacy.valid_mask == 1
    assert model.encoder_raw_timing is None and model.encoder_raw_p4_time_ms == 114


def test_handshake_failure_cancels_the_pending_probe_even_if_telemetry_continues(monkeypatch):
    comm = LowerComputerComm("")
    sent = []
    comm._transport = SimpleNamespace(is_open=True, write=sent.append)
    comm._protocol_compatible = comm._heartbeat_enabled = True
    monkeypatch.setattr(time, "monotonic", lambda: 10.0)
    comm._maybe_send_host_heartbeat()
    token, = struct.unpack(">I", sent[-1][3:-1])
    failed = bytes((p.CMD_PROTOCOL_HELLO, 0, p.PROTO_ACK_STATUS_CONTRACT_MISMATCH))
    comm._process_packets([(p.PACKET_TYPE_PROTO_ACK, failed + bytes(4))])
    comm._process_packets([status(40), (p.PACKET_TYPE_CLOCK_SYNC, struct.pack(">IQQ", token, 1, 2))])
    assert comm.clock_mapping is None
    sent.clear()
    monkeypatch.setattr(time, "monotonic", lambda: 10.5)
    comm._maybe_send_host_heartbeat()
    assert sent == [p.build_protocol_hello_cmd()]


def test_v12_control_trace_has_its_own_sampling_times():
    comm = LowerComputerComm("")
    trace = bytes(220) + struct.pack(">QQIQI", 543_210, 105_000, 500, 102_050, 110)
    model = comm._process_packets([(p.PACKET_TYPE_CONTROL_TRACE, trace)])
    assert model.control_trace_sample_times == {
        "encoder_s3_us": 543_210, "encoder_p4_us": 105_000,
        "can_rtt_us": 500, "servo_p4_us": 102_050}
    assert model.control_trace_p4_time_ms == 110
    assert model.encoder_raw_timing is None


def test_calibration_interpolates_in_microseconds_without_collapsing_submillisecond_data():
    comm = LowerComputerComm("")
    state = HandModel(has_servo_route_status=True)
    state.servo_route_bus[0] = 0
    comm._state_reducer.last_model = state
    mark = comm.feedback_history.mark()
    comm._process_packets([
        status(110), encoder(100_100, 10), encoder(100_900, 90),
        servo(100_383, 500), servo(100_783, 600, cycle=8),
    ])
    fit = align_feedback(comm.feedback_history.read(mark), 0, [0])
    assert [(s.timestamp_us, s.encoder, s.primary_abs) for s in fit.samples] == [
        (100_300, 30, 500), (100_700, 70, 600)]


def test_unknown_route_or_missing_sample_cannot_mark_cached_abs_fresh():
    comm = LowerComputerComm("")
    mark = comm.feedback_history.mark()
    comm._process_packets([status(110), servo(100_383)])
    frame, = comm.feedback_history.read(mark)
    assert frame.valid_mask == 0
    assert frame.timing.fresh_bus_us(0) == 100_300
    assert frame.timing.fresh_bus_us(1) is None
    assert frame.timing.fresh_bus_us(0xff) is None
