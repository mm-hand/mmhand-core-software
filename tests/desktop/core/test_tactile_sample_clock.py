"""Tactile source time survives both USB paths, reassembly and recording."""

from dataclasses import replace
import struct
import time

import pytest

from desktop.core import contact_calibration, dual_contact_calibration
from desktop.core import protocol as p
from desktop.core.comm_layer import LowerComputerComm, TactileSerialComm
from desktop.core.communication.clock_sync import ClockMapping
from desktop.core.communication.feedback_history import FeedbackFrame
from desktop.core.console_snapshot import sample_clocks
from desktop.core.data_models import HandModel
from desktop.core.hand_backend import merge_tactile_state
from desktop.core.host_calibration.time_alignment import align_feedback


TIME = struct.pack(">QQI", 1_001_125, 2_005_875, 520)
RAW = bytes(i % 121 for i in range(p.TACTILE_FULL_BYTES))
CRC = p.crc16_ccitt(RAW)


def summary(seq=9, timing=TIME):
    return p.PACKET_TYPE_TACTILE, bytes([seq]) + bytes(45) + b"\x00\x03" + timing


def fragments(timing=TIME, crc=CRC):
    chunks = [RAW[i:i+219] for i in range(0, len(RAW), 219)]
    return [(0x0E, b"T2" + bytes([9, 9, i, len(chunks), len(chunk)]) +
             struct.pack("<H", crc) + chunk + timing) for i, chunk in enumerate(chunks)]


def relay(packets):
    return [(p.PACKET_TYPE_TACTILE_FULL if kind == 0x0E else kind,
             body + struct.pack(">I", 2011)) for kind, body in packets]


@pytest.mark.parametrize("direct", [True, False])
def test_summary_and_validated_pressure_keep_one_acquisition_time_across_fragments(direct):
    comm = TactileSerialComm("") if direct else LowerComputerComm("")
    batches = []
    comm.recording_packet_sink = lambda source, packets, **meta: batches.append(meta)
    cursor = comm.feedback_history.mark()
    packets = [summary(), *fragments()]
    if direct:
        model = comm._process_tactile_packets(packets)
    else:
        model = comm._process_packets(relay(packets))
    first, full = comm.feedback_history.read(cursor)
    assert first.kind == "tactile_summary" and first.p4_time_ms == 2005
    assert full.kind == "tactile_pressure" and full.p4_time_ms == 2005
    assert model.tactile_full_timing == model.tactile_summary_timing == first.timing == full.timing
    assert full.timing.s3_us == 1_001_125 and full.timing.p4_us == 2_005_875
    assert full.timing.packet_p4_ms == (None if direct else 2011)
    assert full.timing.host_unix_us is None and full.values[45:] == tuple(RAW[2::3])
    assert batches[0]["tactile_full"] == [(9, full.timing, RAW, 3, CRC)]
    assert batches[0]["received_at"] == full.received_at
    assert p.split_sample_timing(0x0E, packets[1][1])[1] is None  # P4 0x0E is calibration
    if direct:
        merged = HandModel()
        merge_tactile_state(merged, model)
        assert sample_clocks(merged, fresh=False)["samples"]["tactile_full"]["s3_us"] == 1_001_125


@pytest.mark.parametrize("failure", ["crc", "missing", "different_clock", "different_summary"])
def test_partial_mixed_or_unverified_full_frames_never_reach_capture_or_csv(failure):
    comm = TactileSerialComm("")
    recorded = []
    comm.recording_packet_sink = lambda source, packets, **meta: recorded.extend(meta["tactile_full"])
    packets = fragments(crc=CRC ^ 1 if failure == "crc" else CRC)
    if failure == "missing":
        packets.pop(1)
    if failure == "different_clock":
        packets[1] = fragments(timing=struct.pack(">QQI", 1_001_126, 2_005_875, 520))[1]
    model = comm._process_tactile_packets([summary(10 if failure == "different_summary" else 9),
                                          *packets])
    assert not recorded and model.tactile_full_timing is None
    assert [f.kind for f in comm.feedback_history.mark().seeds] == ["tactile_summary"]


def test_direct_host_time_requires_recent_matching_relay_and_expires(monkeypatch):
    now = [10.]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    p4, s3 = LowerComputerComm(""), TactileSerialComm("")
    mapping = ClockMapping(2_000_000, 9_990_000, 5_000_000, 700)
    monkeypatch.setattr(p4, "is_connected", lambda: True)
    monkeypatch.setattr(LowerComputerComm, "clock_mapping", property(lambda self: mapping))
    s3.paired_clock = p4.paired_tactile_clock
    s3_recordings = []
    s3.recording_packet_sink = lambda source, packets, **meta: s3_recordings.append(meta)
    first = s3._process_tactile_packets([summary()])
    assert first.tactile_summary_timing.host_unix_us is None
    p4._process_packets(relay([summary()]))
    full = s3._process_tactile_packets(fragments())
    assert full.tactile_full_timing.host_unix_us == 5_005_875
    assert s3_recordings[-1]["clock"] == mapping
    now[0] += .3
    expired = s3._process_tactile_packets([summary(10)])
    assert expired.tactile_summary_timing.host_unix_us is None
    p4._process_packets(relay([summary(10)]))
    rebooted = s3._process_tactile_packets([summary(10, struct.pack(">QQI", 1000, 2000, 200))])
    assert rebooted.tactile_summary_timing.host_unix_us is None
    assert rebooted.tactile_summary_timing.p4_us == 2000


def test_contact_uses_aligned_sample_microseconds_and_checks_same_s3_round():
    timing = p.SampleTiming(100_920, s3_us=99_500, can_rtt_us=20)
    touch = FeedbackFrame("tactile_summary", 100, (0,) * 45, 1, 2., 1, batch=2, timing=timing)
    before = replace(touch, kind="encoder_raw", timing=p.SampleTiming(100_010))
    after = replace(before, p4_time_ms=101, timing=p.SampleTiming(101_010))
    assert contact_calibration._closest_encoder([before, after], touch) is after
    full = replace(touch, kind="tactile_pressure", received_at=2.5)
    assert dual_contact_calibration._same_batch(touch, full)
    assert not dual_contact_calibration._same_batch(touch, replace(full, timing=replace(timing, s3_us=7)))
    unsynced = replace(touch, timing=replace(timing, p4_us=None))
    capture = contact_calibration.ContactCapture()
    capture.observe([unsynced], 2.0)
    assert capture.latest is None


def test_unsynced_relay_retains_receive_time_without_seeding_motion_alignment():
    comm = LowerComputerComm("")
    timing = struct.pack(">QQI", 1_000_001, 0, 0)
    comm._process_packets(relay([summary(timing=timing), *fragments(timing=timing)]))
    summary_frame, pressure = comm.feedback_history.mark().seeds
    for frame in (summary_frame, pressure):
        assert frame.p4_time_ms is None and frame.timing.p4_us is None
        assert frame.timing.packet_p4_ms == 2011
    legacy = [FeedbackFrame(kind, stamp, (10,), 1, 1., i)
              for i, (kind, stamp) in enumerate((("encoder_raw", 10), ("servo_abs", 10),
                                                ("encoder_raw", 20), ("servo_abs", 20)))]
    assert align_feedback([summary_frame, pressure, *legacy], 0, [0]) == align_feedback(legacy, 0, [0])


def test_direct_session_reset_and_legacy_transition_discard_old_timestamps():
    comm = TactileSerialComm("")
    comm._process_tactile_packets([summary(), *fragments()])
    legacy = comm._process_tactile_packets([summary(10, b"")])
    assert legacy.tactile_summary_timing is legacy.tactile_full_timing is None
    assert not legacy.received_at("tactile_full_last_rx_ts")
    comm._process_tactile_packets([summary(), fragments()[0]])
    comm.disconnect()
    assert not comm._summary_window.samples and not comm.feedback_history.mark().seeds
    assert not comm._tactile_full_fragments
