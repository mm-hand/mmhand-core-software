import csv
import struct
import time

from desktop.core.data_recording.packet_recorder import PacketRecorder
from desktop.core.data_recording.recorder import DataSessionRecorder
from desktop.core.data_recording.topic_schema import CSV_TOPIC_FILENAMES
from desktop.core.communication.clock_sync import ClockMapping
from desktop.core import protocol as p
from desktop.core.protocol import PACKET_TYPE_CONTROL_TRACE, PACKET_TYPE_CONTROL_COMPONENTS


def frames(sequence, stamp, divisor=1):
    base = (struct.pack(">7I", sequence, 2, stamp - 2, stamp - 1, 1, 1, 1)
            + struct.pack(">21h", *range(21)) * 2 + struct.pack(">27i", *range(27)))
    detail = (struct.pack(">6I", sequence, stamp - 3, 10000, 1, 1, 0)
              + struct.pack(">27i", *range(100, 127))
              + struct.pack(">27h", *range(27)) * 2)
    assert len(base) == 220 and len(detail) == 240
    components = bytes([1]) + struct.pack('>IB', sequence, divisor) + struct.pack('>27h', *range(27)) * 3 + struct.pack('>21h', *range(21))
    return [(PACKET_TYPE_CONTROL_COMPONENTS, components + struct.pack('>I', stamp)),
            *[(PACKET_TYPE_CONTROL_TRACE, p + struct.pack(">I", stamp)) for p in (detail, base)]]


def test_starting_new_recording_preserves_all_existing_sessions(tmp_path):
    existing = []
    for i in range(25):
        folder = tmp_path / f'数据记录_20260101_{i:06d}'
        folder.mkdir()
        path = folder / 'evidence.txt'
        path.write_text(str(i))
        existing.append(path)
    recorder = DataSessionRecorder()
    try:
        recorder.start(str(tmp_path))
    finally:
        recorder.stop()
    assert all(path.exists() and path.read_text() == str(i) for i, path in enumerate(existing))


def test_five_frames_in_one_batch_have_five_original_timestamps():
    rows = []
    recorder = PacketRecorder(lambda topic, row: rows.append((topic, row)))
    packets = sum((frames(i + 1, 1000 + i * 10) for i in range(5)), [])
    recorder.consume("p4", packets, 1.0)
    joints = [r for t, r in rows if t == "joint_wide"]
    assert [r["p4_time_ms"] for r in joints] == [1000, 1010, 1020, 1030, 1040]
    assert len([r for t, r in rows if t == "packet_frames"]) == 15
    assert all(r["trace_detail_valid"] == 1 for r in joints)
    assert all(r["M00_actual_abs"] == 100 for r in joints)
    assert joints[-1]["trace_sequence_gap"] == 0


def test_recording_keeps_source_and_aligned_times_of_the_exact_frame(tmp_path):
    recorder = DataSessionRecorder()
    recorder.start(str(tmp_path), session_name="aligned")
    clock = ClockMapping(1_000_000, 2_000_000, 1_790_000_000_000_000, 300)
    encoder = bytes(42) + struct.pack(">QQII", 11_111, 986_401, 540, 993)
    unsynced = bytes(42) + struct.pack(">QQII", 12_222, 0, 0, 994)
    cycle = struct.pack(">IQQ4HBBBI", 73, 987_100, 990_200, 800, 0, 0xffff, 0xffff, 3, 1, 2, 995)
    trace = frames(3, 1000)
    kind, base = trace[-1]
    trace[-1] = kind, base[:-4] + struct.pack(">QQIQ", 11_111, 986_401, 540, 990_200) + base[-4:]
    recorder.record_packets("p4", [
        (p.PACKET_TYPE_ENCODER_RAW, encoder), (p.PACKET_TYPE_SENSOR, unsynced),
        (p.PACKET_TYPE_SERVO_POSITION, struct.pack(">27i", *range(27)) + cycle),
        (p.PACKET_TYPE_SERVO_TELEM, struct.pack(">hhhBB", 1, -2, 3, 4, 5) * 27 + cycle),
        *trace], clock=clock, received_at=1_790_000_000.100)
    recorder.stop()
    assert not recorder.consume_error()

    def rows(topic):
        path = tmp_path / "aligned" / CSV_TOPIC_FILENAMES[topic]
        with path.open(encoding="utf-8-sig") as handle:
            return list(csv.DictReader(handle))

    raw, mapped, *rest = rows("packet_frames")
    assert raw["payload_hex"] == encoder.hex()
    assert raw["host_time"] == mapped["host_time"] == rest[0]["host_time"]
    assert raw["p4_time_ms"] == "993" and raw["sample_s3_us"] == "11111"
    assert raw["sample_p4_us"] == "986401" and raw["sample_host_monotonic_us"] == "1986401"
    assert raw["sample_host_unix_us"] == str(clock.unix_us(986_401))
    assert raw["usb_rtt_us"] == "300" and raw["can_rtt_us"] == "540"
    assert mapped["sample_s3_us"] == "12222"
    assert mapped["sample_host_unix_us"] == mapped["sample_p4_us"] == ""
    position, telem = rows("servo_wide")
    assert position["servo_cycle"] == telem["servo_cycle"] == "73"
    assert position["bus0_p4_us"] == "989400" and telem["bus1_p4_us"] == "990200"
    assert position["bus2_p4_us"] == "" and position["bus_timeout_mask"] == "2"
    assert position["M26_abs"] == "26" and telem["M26_abs"] == ""
    assert telem["M00_load"] == "-2" and position["M00_load"] == ""
    joint, = rows("joint_wide")
    assert joint["encoder_host_unix_us"] == raw["sample_host_unix_us"]
    assert joint["servo_host_unix_us"] == position["sample_host_unix_us"]
    assert joint["encoder_s3_us"] == "11111" and joint["p4_time_ms"] == "1000"


def test_tactile_recording_preserves_both_sources_and_verified_scan_time(tmp_path):
    rec = DataSessionRecorder()
    rec.start(str(tmp_path), session_name="scan",
              topics=["tactile_summary_wide", "tactile_full", "packet_frames"])
    clock = ClockMapping(1_000_000, 2_000_000, 3_000_000, 125)
    extension = struct.pack(">QQI", 300_123, 900_123, 700)
    summary = bytes([11, 255, 2, 220]) + bytes(42) + b"\x00\x01" + extension
    stamp = p.split_sample_timing(p.PACKET_TYPE_TACTILE, summary, clock=clock)[1]
    raw = bytes([255, 2, 220]) * 510
    crc = p.crc16_ccitt(raw)
    chunk = b"T2" + bytes([11, 11, 0, 7, 219]) + struct.pack("<H", crc) + raw[:219] + extension
    rec.record_packets("p4", [(p.PACKET_TYPE_TACTILE, summary + struct.pack(">I", 905))], clock=clock)
    rec.record_packets("s3", [(p.PACKET_TYPE_TACTILE, summary), (0x0e, chunk)], clock=clock,
                       tactile_full=[(11, stamp, raw, 1, crc)])
    rec.stop()
    assert not rec.consume_error()

    def rows(topic):
        with (tmp_path / "scan" / CSV_TOPIC_FILENAMES[topic]).open(encoding="utf-8-sig") as file:
            return list(csv.DictReader(file))

    relay, direct = rows("tactile_summary_wide")
    assert relay["source"] == "p4" and direct["source"] == "s3"
    assert relay["p4_time_ms"] == "905" and direct["p4_time_ms"] == ""
    assert direct["pinky_s0_fx"] == "-1" and relay["pinky_s0_fz"] == "220"
    assert relay["pinky_sensor_count"] == "1" and relay["thumb_sensor_count"] == "0"
    full = rows("tactile_full")
    assert len(full) == 510 and full[0]["fx"] == "-1" and full[-1]["fz"] == "220"
    assert full[-1]["finger_name"] == "thumb" and full[51]["col"] == "12"
    assert full[0]["tactile_full_crc"] == str(crc)
    for row in [relay, direct, *full, *rows("packet_frames")]:
        assert row["sample_s3_us"] == "300123" and row["sample_p4_us"] == "900123"
        assert row["sample_host_unix_us"] == "2900123" and row["usb_rtt_us"] == "125"


def test_dropped_components_and_detail_are_not_reused_from_previous_cycle():
    rows = []
    recorder = PacketRecorder(lambda topic, row: rows.append((topic, row)))
    recorder.consume("p4", frames(1,1000) + [frames(3, 1020)[2], frames(3, 1020)[2]], 1)
    joints = [r for t, r in rows if t == "joint_wide"]
    assert len(joints) == 2
    assert joints[1]["trace_sequence_gap"] == ''
    assert joints[1]['trace_components_valid'] == 0
    assert joints[1]['M00_integral_counts'] == ''
    assert joints[1]["trace_detail_valid"] == 0
    assert "M00_actual_abs" not in joints[1]


def test_expected_subsampling_is_not_reported_as_lost_cycles():
    rows=[]
    recorder=PacketRecorder(lambda topic,row: rows.append((topic,row)))
    recorder.consume('p4', frames(5,1000,5)+frames(10,1050,5)+frames(20,1150,5), 1)
    joints=[r for t,r in rows if t=='joint_wide']
    assert [row['trace_sequence_gap'] for row in joints] == [0,0,5]
    assert joints[-1]['M01_proportional_counts']==1


def test_stop_drains_batch_and_keeps_s3_payload(tmp_path):
    recorder = DataSessionRecorder()
    recorder.start(str(tmp_path), session_name="batch")
    recorder.record_packets("p4", sum((frames(i + 1, 1000 + i * 10) for i in range(5)), []))
    recorder.record_packets("s3", [(99, b"\x01\x02")])
    recorder.stop()
    with (tmp_path / "batch" / CSV_TOPIC_FILENAMES["joint_wide"]).open(encoding="utf-8-sig") as file:
        assert len(list(csv.DictReader(file))) == 5
    with (tmp_path / "batch" / CSV_TOPIC_FILENAMES["packet_frames"]).open(encoding="utf-8-sig") as file:
        rows = list(csv.DictReader(file))
        assert rows[-1]["source"] == "s3" and rows[-1]["payload_hex"] == "0102"


def test_periodic_flush_without_ten_rows(tmp_path):
    recorder = DataSessionRecorder()
    recorder.start(str(tmp_path), session_name="flush")
    try:
        recorder.record_packets("p4", frames(1, 1000))
        path = tmp_path / "flush" / CSV_TOPIC_FILENAMES["joint_wide"]
        deadline = time.monotonic() + 2
        found = False
        while time.monotonic() < deadline:
            with path.open(encoding="utf-8-sig") as file:
                found = len(list(csv.DictReader(file))) == 1
            if found:
                break
            time.sleep(0.02)
        assert found
    finally:
        recorder.stop()


def test_overflow_reports_incomplete_instead_of_discarding_oldest():
    recorder = DataSessionRecorder(max_queue=100)
    recorder._running = True
    recorder._selected_topics = {"event_log"}
    for i in range(101):
        recorder.write("event_log", {"detail": str(i)})
    assert not recorder.is_running()
    assert "overflow" in recorder.consume_error()
    assert recorder._queue.qsize() == 100
    assert recorder._queue.get_nowait()[1]["detail"] == "0"


def test_starting_recording_preserves_all_existing_sessions(tmp_path):
    from desktop.core.data_recording.recorder import DataSessionRecorder
    old = []
    for index in range(25):
        directory = tmp_path / f'session_{index:02d}'
        directory.mkdir()
        marker = directory / 'record.csv'
        marker.write_bytes(b'preserved historical data')
        old.append(marker)
    recorder = DataSessionRecorder()
    try:
        recorder.start(str(tmp_path), session_name='new-session')
    finally:
        recorder.stop()
    assert all(marker.read_bytes() == b'preserved historical data' for marker in old)
