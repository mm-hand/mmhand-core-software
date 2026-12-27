"""逐帧记录 P4/S3 原始载荷，并生成控制总表。

职责：解析待记录报文并生成记录行。
线程：记录 writer 线程执行。
输入：P4/S3 报文及主机接收时间。
输出：原始报文和控制跟踪记录。
状态所有权：拥有记录序列缓存，不拥有设备状态。
禁止依赖：禁止依赖 GUI、串口对象或上层应用。
"""
from __future__ import annotations

import math
import struct
from ..data_models import RAW_TO_DEG, tactile_segment_shape
from ..tactile_geometry import FINGER_NAMES
from ..protocol import (
    PACKET_TYPE_CONTROL_TRACE, PACKET_TYPE_CONTROL_COMPONENTS,
    PACKET_TYPE_SERVO_POSITION, PACKET_TYPE_SERVO_TELEM,
    PACKET_TYPE_TACTILE, PACKET_TYPE_TACTILE_FULL, TACTILE_SENSOR_TAXEL_COUNTS,
    PACKET_TYPE_SENSOR, PACKET_TYPE_ENCODER_RAW, parse_sensor_packet, parse_tactile_packet,
    parse_control_trace_packet, parse_control_components_packet, parse_servo_position_packet,
    parse_servo_telem_packet, split_p4_timestamp, split_sample_timing,
)


def _sample_fields(timing):
    if timing is None:
        return {}
    fields = dict(sample_s3_us=timing.s3_us, can_rtt_us=timing.can_rtt_us,
                  sample_p4_us=timing.p4_us, sample_host_unix_us=timing.host_unix_us,
                  sample_host_monotonic_us=timing.host_monotonic_us)
    if timing.cycle is not None:
        fields.update(servo_cycle=timing.cycle, cycle_start_p4_us=timing.start_us,
                      bus_requested_mask=timing.requested_mask, bus_fresh_mask=timing.fresh_mask,
                      bus_timeout_mask=timing.timeout_mask)
        for bus, delta in enumerate(timing.bus_delta_us):
            if timing.p4_us is not None and delta is not None:
                fields[f"bus{bus}_p4_us"] = timing.p4_us - delta
    return fields


def signed_age_ms(cycle_start, sample):
    # A mailbox producer can publish 1 ms after cycle_start was captured.
    # Preserve that ordering instead of exporting a false 49-day feedback age.
    return ((cycle_start-sample+0x80000000)&0xFFFFFFFF)-0x80000000


class PacketRecorder:
    def __init__(self, write):
        self.write = write
        self.details = {}
        self.components = {}
        self.previous = None

    def _servo(self, kind, data, row):
        # ABS 与遥测可能不同频。同轮可按 servo_cycle 关联，掉帧时不沿用上一轮值。
        if kind == PACKET_TYPE_SERVO_POSITION:
            values = parse_servo_position_packet(data)
            if values is None:
                return
            row.update({f"M{i:02d}_abs": value for i, value in enumerate(values)})
        else:
            groups = parse_servo_telem_packet(data)
            if groups is None:
                return
            for field, values in zip(("speed", "load", "current_raw", "voltage", "temperature"), groups):
                row.update({f"M{i:02d}_{field}": value for i, value in enumerate(values)})
        self.write("servo_wide", row)

    def _summary(self, payload, row):
        summary = parse_tactile_packet(payload)
        if summary is None:
            return
        seq, groups, mask = summary
        row.update(tactile_summary_seq=seq, summary_valid_mask=mask, tactile_online=int(bool(mask)))
        for finger, group in enumerate(groups):
            name = FINGER_NAMES[finger].lower()
            forces = []
            for sensor, axes in enumerate(group):
                row.update({f"{name}_s{sensor}_{axis}": v for axis, v in zip(("fx", "fy", "fz"), axes)})
                if mask & (1 << (finger * 3 + sensor)):
                    forces.append(math.hypot(*axes))
            row[f"{name}_sensor_count"] = len(forces)
            if forces:
                row[f"{name}_max_force"] = max(forces)
                row[f"{name}_mean_force"] = sum(forces) / len(forces)
        self.write("tactile_summary_wide", row)

    def _full(self, source, received_at, clock, record):
        # 仅展开接收器已核对过摘要、采样时刻和 CRC 的完整批次。
        seq, timing, raw, mask, crc = record
        fields = dict(source=source, host_time=received_at, tactile_summary_seq=seq,
                      tactile_full_seq=seq, tactile_full_crc=crc, summary_valid_mask=mask,
                      usb_rtt_us=clock.rtt_us if clock else None, **_sample_fields(timing))
        axes = struct.iter_unpack(">bbB", raw)
        for finger, name in enumerate(FINGER_NAMES):
            for sensor, count in enumerate(TACTILE_SENSOR_TAXEL_COUNTS):
                _, cols = tactile_segment_shape(0 if sensor == 0 else 2)
                for index in range(count):
                    fx, fy, fz = next(axes)
                    row, col = divmod(index, cols)
                    self.write("tactile_full", dict(fields, finger_index=finger, finger_name=name.lower(),
                               sensor_index=sensor, row=row, col=col, fx=fx, fy=fy, fz=fz,
                               force_mag=math.hypot(fx, fy, fz)))

    def consume(self, source, packets, received_at, clock=None, tactile_full=()):
        for packet_type, raw in packets:
            payload, stamp = split_p4_timestamp(packet_type, raw) if source == "p4" else (raw, None)
            fields = dict(host_time=received_at, p4_time_ms=stamp, packet_type=packet_type)
            if source == "p4" or packet_type in (PACKET_TYPE_TACTILE, 0x0E, PACKET_TYPE_TACTILE_FULL):
                kind = PACKET_TYPE_TACTILE_FULL if source == "s3" and packet_type == 0x0E else packet_type
                payload, timing = split_sample_timing(kind, payload, clock=clock)
                fields.update(_sample_fields(timing))
                if clock is not None:
                    fields["usb_rtt_us"] = clock.rtt_us
            self.write("packet_frames", dict(fields, source=source, payload_hex=raw.hex()))
            if source == "p4" and packet_type in (PACKET_TYPE_SENSOR, PACKET_TYPE_ENCODER_RAW):
                values, errors, _ = parse_sensor_packet(payload)
                if values:
                    fields["valid_mask"] = sum(1 << i for i, error in enumerate(errors) if not error)
                    for i, value in enumerate(values):
                        if not errors[i]:
                            if packet_type == PACKET_TYPE_SENSOR:
                                fields[f"J{i:02d}_deg"] = value * RAW_TO_DEG
                            else:
                                fields[f"J{i:02d}_raw"] = value
                    self.write("angle_samples", fields)
                continue
            if packet_type == PACKET_TYPE_TACTILE:
                self._summary(payload, dict(fields, source=source))
                continue
            if source == "p4" and packet_type in (PACKET_TYPE_SERVO_POSITION, PACKET_TYPE_SERVO_TELEM):
                self._servo(packet_type, payload, fields)
                continue
            if source == 'p4' and packet_type == PACKET_TYPE_CONTROL_COMPONENTS:
                part = parse_control_components_packet(payload)
                if part is not None:
                    self.components[(stamp, part['sequence'])] = part
                    while len(self.components) > 32:
                        self.components.pop(next(iter(self.components)))
                continue
            if source != "p4" or packet_type != PACKET_TYPE_CONTROL_TRACE:
                continue
            if len(payload) == 240:
                header = struct.unpack_from(">6I", payload)
                detail = dict(zip(("sequence", "servo_timestamp", "control_dt_us", "servo_valid_mask",
                                   "recovery_applied_mask", "p4_trace_dropped"), header))
                detail["actual_abs"] = struct.unpack_from(">27i", payload, 24)
                detail["pid_counts"] = struct.unpack_from(">27h", payload, 132)
                detail["recovery_counts"] = struct.unpack_from(">27h", payload, 186)
                self.details[(stamp, header[0])] = detail
                while len(self.details) > 32:
                    self.details.pop(next(iter(self.details)))
                continue
            trace = parse_control_trace_packet(payload)
            if trace is None or stamp is None:
                continue
            key = (stamp, trace["sequence"])
            detail = self.details.pop(key, None)
            components = self.components.pop(key, None)
            if key == self.previous:
                continue
            delta = (trace["sequence"] - self.previous[1]) & 0xFFFFFFFF if self.previous else 0
            row = {
                "host_time": received_at, "p4_time_ms": stamp,
                "control_trace_sequence": trace["sequence"], "target_token": trace["target_token"],
                "command_age_ms": (stamp - trace["target_accepted_ms"]) & 0xFFFFFFFF,
                "feedback_age_ms": signed_age_ms(stamp,trace["encoder_timestamp_ms"]),
                "trace_period_ms": (stamp - self.previous[0]) & 0xFFFFFFFF if self.previous else "",
                "trace_sequence_gap": max(0, delta - components['divisor']) if components and delta < 0x80000000 else '',
                "trace_sample_divisor": components['divisor'] if components else '',
                "trace_components_valid": int(components is not None),
                "motor_command_mask": f'0x{trace["motor_command_mask"]:08X}',
                "trace_detail_valid": int(detail is not None),
            }
            for name in ("encoder_s3_us", "encoder_p4_us", "can_rtt_us", "servo_p4_us"):
                row[name] = trace.get(name)
            if clock is not None:
                row["usb_rtt_us"] = clock.rtt_us
                for name in ("encoder", "servo"):
                    sample = row[f"{name}_p4_us"]
                    if sample is not None:
                        row[f"{name}_host_unix_us"] = clock.unix_us(sample)
            if detail:
                row.update({k: detail[k] for k in ("control_dt_us", "servo_valid_mask", "recovery_applied_mask", "p4_trace_dropped")})
                row["servo_feedback_age_ms"] = signed_age_ms(stamp,detail["servo_timestamp"])
            for i in range(21):
                row[f"J{i:02d}_slow_deg"] = components['slow_deg'][i] if components else ''
                valid = bool(trace["valid_joint_mask"] & (1 << i))
                row.update({f"J{i:02d}_target_deg": trace["target_deg"][i],
                            f"J{i:02d}_current_deg": trace["actual_deg"][i] if valid else "",
                            f"J{i:02d}_current_valid": int(valid),
                            f"J{i:02d}_active": int(bool(trace["active_joint_mask"] & (1 << i)))})
            for i in range(27):
                for field in ('proportional_counts', 'integral_counts', 'reversal_counts'):
                    row[f"M{i:02d}_{field}"] = components[field][i] if components else ''
                row[f"M{i:02d}_cmd_abs"] = trace["motor_command_abs"][i] if trace["motor_command_mask"] & (1 << i) else ""
                if detail:
                    for field in ("actual_abs", "pid_counts", "recovery_counts"):
                        row[f"M{i:02d}_{field}"] = detail[field][i] if detail["servo_valid_mask"] & (1 << i) else ""
            self.write("joint_wide", row)
            self.previous = key
        for record in tactile_full:
            self._full(source, received_at, clock, record)
