"""Observe P4 sampling clocks over USB. The only outgoing frame is CMD_CLOCK_SYNC."""
import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from desktop.core import protocol as p
from desktop.core.communication import FrameDecoder
from desktop.core.communication.clock_sync import unix_ns
from desktop.core.comm_layer import LowerComputerComm, TactileSerialComm
from desktop.core.data_recording.recorder import DataSessionRecorder


STREAMS = {p.PACKET_TYPE_ENCODER_RAW: "raw", p.PACKET_TYPE_SENSOR: "mapped",
           p.PACKET_TYPE_SERVO_POSITION: "abs", p.PACKET_TYPE_SERVO_TELEM: "telem",
           p.PACKET_TYPE_TACTILE: "tactile_relay"}


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)
    return {label: ordered[round((len(ordered) - 1) * q)]
            for label, q in (("min", 0), ("p50", .5), ("p95", .95), ("max", 1))}


def probe(port, seconds, s3_port, recorder):
    decoder = FrameDecoder(p.PROTOCOL_HEADER, p.PROTOCOL_TAIL)
    discarded = bytearray()
    tactile_decoder = FrameDecoder(p.PROTOCOL_HEADER, p.PROTOCOL_TAIL, log_byte_callback=discarded.append)
    # Reuse production decode, clock and CRC paths without connect(), handshake or TX workers.
    p4, direct = LowerComputerComm(""), TactileSerialComm("")
    clock = p4._state_reducer.clock
    direct.paired_clock = lambda window: (p4.clock_mapping
        if p4._state_reducer.tactile_window.matches(window) else None)
    stats = {name: dict(frames=0, with_p4_us=0, with_host_us=0, checks=Counter())
             for name in STREAMS.values()}
    paired = {"p4": {}, "s3": {}}
    tactile = {"s3_summary": Counter(), "s3_full": Counter(), "p4_full": Counter()}

    def observe(source, packets, *, clock, received_at, tactile_full):
        if recorder:
            recorder.record_packets(source, packets, clock=clock, received_at=received_at,
                                    tactile_full=tactile_full)
        for kind, raw in packets:
            if kind != p.PACKET_TYPE_TACTILE:
                continue
            body = p.split_p4_timestamp(kind, raw)[0] if source == "p4" else raw
            summary, stamp = p.split_sample_timing(kind, body, clock=clock)
            if source == "s3":
                count(tactile["s3_summary"], stamp)
            if stamp and stamp.s3_us and stamp.p4_us:
                paired[source][stamp.s3_us] = (stamp.p4_us, summary)
        for _, stamp, *_ in tactile_full:
            count(tactile[source + "_full"], stamp)

    def count(row, stamp):
        row["frames"] += 1
        if stamp:
            for key in ("s3_us", "p4_us", "host_unix_us"):
                row["with_" + key] += int(getattr(stamp, key) is not None)

    p4.recording_packet_sink = direct.recording_packet_sink = observe
    previous, masks, usb, can = {}, Counter(), [], []
    status = {}
    sent = requests = packets = 0
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        now = time.perf_counter_ns() // 1000
        if not sent or now - sent >= 500_000:
            sent = now
            token = clock.probe(sent)
            port.write(p.build_clock_sync_cmd(token))
            requests += 1
        chunk = port.read(port.in_waiting or 1)
        received = time.perf_counter_ns() // 1000
        unix = unix_ns() // 1000
        frames = decoder.feed(chunk)
        packets += len(frames)
        if frames:
            p4._process_packets(frames, received_us=received, received_at=unix / 1e6)
        if s3_port and (available := s3_port.in_waiting):
            direct._process_tactile_packets(tactile_decoder.feed(s3_port.read(available)))
        for kind, raw in frames:
            if kind == p.PACKET_TYPE_CLOCK_SYNC:
                reply = p.parse_clock_sync_packet(raw)
                if reply and reply[0] == token:
                    usb.append(received - sent - (reply[2] - reply[1]))
        mapping = clock.mapping(received)
        for kind, raw in frames:
            if kind == p.PACKET_TYPE_SYSTEM_STATUS:
                info = p.parse_system_status_packet(p.split_p4_timestamp(kind, raw)[0])
                if info:
                    status = dict(control_enabled=bool(info[1]), servos_online=info[12].bit_count(),
                                  encoders_online=info[13].bit_count(), can_online=bool(info[14]),
                                  manual_valid=info[19].bit_count(), auto_valid=info[24].bit_count())
                continue
            if kind not in STREAMS:
                continue
            name = STREAMS[kind]
            row = stats[name]
            row["frames"] += 1
            payload, ms = p.split_p4_timestamp(kind, raw)
            data, timing = p.split_sample_timing(kind, payload, clock=mapping, packet_p4_ms=ms)
            if name == "tactile_relay":
                row["valid_modules"] = p.parse_tactile_packet(data)[2].bit_count()
            if name in ("raw", "mapped"):
                _, errors, _ = p.parse_sensor_packet(data)
                row["valid_channels"] = errors.count(False)
                row["max_valid_channels"] = max(row.get("max_valid_channels", 0), row["valid_channels"])
            if timing is None:
                row["checks"]["no_extension"] += 1
                continue
            if name == "raw" and timing.can_rtt_us is not None:
                can.append(timing.can_rtt_us)
            if name == "abs":
                masks[f"{timing.requested_mask:X}/{timing.fresh_mask:X}/{timing.timeout_mask:X}"] += 1
            if timing.cycle is not None:
                if timing.p4_us is None or not timing.start_us:
                    row["checks"]["invalid_cycle"] += 1
                elif any(d is not None and d > timing.p4_us - timing.start_us for d in timing.bus_delta_us):
                    row["checks"]["bus_outside_cycle"] += 1
            if timing.cycle is None:
                row["with_s3_us"] = row.get("with_s3_us", 0) + int(timing.s3_us is not None)
            if timing.p4_us is not None:
                row["with_p4_us"] += 1
                if timing.p4_us < previous.get(name, 0):
                    row["checks"]["p4_regression"] += 1
                previous[name] = timing.p4_us
                age = ((ms - timing.p4_us // 1000 + 2**31) % 2**32) - 2**31
                if age < -1 or age > 1000:
                    row["checks"]["packet_age_outside_minus1_to_1000_ms"] += 1
            if timing.host_monotonic_us is not None:
                row["with_host_us"] += 1
                if timing.host_monotonic_us > received + mapping.rtt_us:
                    row["checks"]["host_future_over_rtt"] += 1
            if timing.p4_us is not None or "example" not in row:
                row["example"] = {k: v for k, v in asdict(timing).items() if v is not None}
    common = paired["p4"].keys() & paired["s3"].keys()
    tactile["nonframe_bytes"] = len(discarded)
    tactile["nonframe_prefix"] = discarded[:32].hex()
    tactile.update(common_scans=len(common),
                   different_payloads=sum(paired["p4"][k][1] != paired["s3"][k][1] for k in common),
                   absolute_p4_delta_us=distribution(
                       [abs(paired["p4"][k][0] - paired["s3"][k][0]) for k in common]),
                   crc_errors=direct._tactile_full_crc_errors, dropped=direct._tactile_full_dropped,
                   mismatched=direct._tactile_full_seq_mismatches)
    return dict(packets=packets, requests=requests, replies=len(usb), usb_rtt_us=distribution(usb),
                raw_can_best_rtt_us=distribution(can), abs_requested_fresh_timeout_hex=masks,
                status=status, streams=stats, tactile=tactile, recording=recorder.path if recorder else None)


def serial_port(name):
    port = serial.Serial(None, p.BAUDRATE, timeout=.001, write_timeout=.5)
    port.dtr = port.rts = False
    port.port = name
    return port


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--s3-port")
    parser.add_argument("--record", help="Root for a new timestamped recording directory")
    parser.add_argument("--seconds", type=float, default=12)
    args = parser.parse_args()
    recorder = DataSessionRecorder() if args.record else None
    with ExitStack() as stack:
        port = stack.enter_context(serial_port(args.port))
        s3_port = stack.enter_context(serial_port(args.s3_port)) if args.s3_port else None
        if s3_port and hasattr(s3_port, "set_buffer_size"):
            s3_port.set_buffer_size(rx_size=65536)
        if recorder:
            recorder.start(args.record, topics=["packet_frames", "angle_samples", "servo_wide",
                                                "tactile_summary_wide", "tactile_full"])
            stack.callback(recorder.stop)
        report = probe(port, args.seconds, s3_port, recorder)
    if recorder and (error := recorder.consume_error()):
        raise RuntimeError(error)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
