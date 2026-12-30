"""comm_layer.py - MMHand Desktop 模块契约。

职责：保留历史通信 API，并编排已拆分的串口、解帧、路由、状态归并和 ACK 组件。
线程：RX/TX 线程由兼容门面创建；各通信组件不自行创建线程。
输入：P4 字节流、上层类型化命令、配置和持久化数据。
输出：线程安全的 HandModel 快照、协议帧、ACK 和后端操作结果。
状态所有权：SerialTransport 持有串口，FrameDecoder 持有半帧，StateReducer 持有 HandModel，AckTracker 持有 ACK。
禁止依赖：禁止依赖 NiceGUI/UI、app、ROS2 或 Replay 页面，禁止把控件和展示规则带入核心层。
"""
from __future__ import annotations

import queue
import re
import threading
import time
import struct
from typing import Dict, List, Optional, Union

import numpy as np
try:
    import serial
    import serial.tools.list_ports
except ModuleNotFoundError:  # pragma: no cover - depends on local environment
    serial = None

from . import protocol as protocol_codec
from .communication import (
    AckTracker,
    EventChannel,
    FrameDecoder,
    P4PacketRouter,
    SerialTransport,
    StateReducer,
)
from .communication.feedback_history import TimestampedFeedbackHistory
from .data_models import (
    FingerTactile,
    HandModel,
    MotorState,
    TACTILE_DATA_LEVEL_FULL,
    TACTILE_DATA_LEVEL_NONE,
    TACTILE_DATA_LEVEL_SUMMARY,
    TACTILE_SOURCE_P4_CAN_RELAY,
    TACTILE_SOURCE_S3_SERIAL,
    TactileSensor,
    tactile_segment_shape,
)
from .protocol import (
    BAUDRATE,
    ENCODER_COUNT,
    MOTOR_COUNT,
    PACKET_TYPE_ADAPTIVE_KP,
    PACKET_TYPE_CONTROL_TRACE,
    PACKET_TYPE_CONTROL_COMPONENTS,
    PACKET_TYPE_FAULT_STATUS,
    PACKET_TYPE_ENCODER_RAW,
    PACKET_TYPE_JOINT_CALIB_SNAPSHOT,
    PACKET_TYPE_MANUAL_ENCODER_REFERENCE,
    PACKET_TYPE_MOTOR_ABS_LIMIT,
    PACKET_TYPE_SERVO_REBASE_ZERO_RESULT,
    PACKET_TYPE_DIRECT_TARGET_RESULT,
    PACKET_TYPE_MANUAL_CUT_RESULT,
    PACKET_TYPE_PRODUCT_FINGERPRINT,
    PACKET_TYPE_SERVO_ROUTE_STATUS,
    PACKET_TYPE_SAFETY_EVENT,
    PACKET_TYPE_SENSOR,
    PACKET_TYPE_SERVO_LOGICAL_RANGE,
    PACKET_TYPE_SERVO_POSITION,
    PACKET_TYPE_SERVO_TELEM,
    PACKET_TYPE_SERVO_ONLINE_STATUS,
    PACKET_TYPE_SYSTEM_STATUS,
    PACKET_TYPE_TASK_DIAG,
    PACKET_TYPE_TACTILE,
    PACKET_TYPE_TACTILE_ZERO_RESULT,
    PROTOCOL_HEADER,
    PROTOCOL_TAIL,
    RX_POLL_SLEEP,
    RX_QUEUE_MAXSIZE,
    SERIAL_TIMEOUT,
    TX_QUEUE_GET_TIMEOUT,
    TX_QUEUE_MAXSIZE,
    build_angle_cmd,
    build_masked_angle_cmd,
    build_active_scope_cmd,
    build_calib_load_joint_cmd,
    build_calib_load_limits_cmd,
    build_clear_calibration_cmd,
    build_clear_calibration_scope_cmd,
    build_servo_rebase_zero_cmd,
    build_motor_abs_zero_cmd,
    build_motor_direct_release_cmd,
    build_host_heartbeat_cmd,
    build_motor_pos_abs_cmd,
    build_motor_pos_abs_one_cmd,
    build_manual_encoder_reference_cmd,
    build_clear_manual_encoder_reference_cmd,
    build_manual_encoder_single_cmd,
    build_state_sync_request_cmd,
    build_diagnostics_subscribe_cmd,
    build_pull_joint_into_workspace_cmd,

    build_trust_multiturn_cmd,
    build_run_feedback_cmd,
    build_reset_cmd,
    build_start_cmd,
    build_stop_cmd,
    parse_tactile_full_fragment,
    parse_tactile_packet,
    split_p4_timestamp,
    TACTILE_GROUP_COUNT,
    TACTILE_FULL_BYTES,
    TACTILE_SENSOR_PER_GROUP,
    TACTILE_SENSOR_TAXEL_COUNTS,
    crc16_ccitt,
)
from .session_log import log_session

# String command / HandModel / tuple command.
SendCmd = Union[str, HandModel, tuple]
# 固件连续丢失心跳后会撤销上位机控制租约；桌面 JSON 仍独立保存多圈锚点。
HOST_HEARTBEAT_INTERVAL_S = 0.5
TACTILE_ZERO_NOISE_FLOOR = 3
TACTILE_ZERO_HOLD_FRAMES = 6
TACTILE_HOLD_MIN_MAGNITUDE = 12
TACTILE_FULL_STALE_AFTER_S = 1.0
TACTILE_SERIAL_OFFLINE_AFTER_S = 0.6
TACTILE_P4_RELAY_OFFLINE_AFTER_S = 0.2
TERMINAL_LOG_LEVEL_ERROR = 1
TERMINAL_LOG_LEVEL_WARN = 2
TERMINAL_LOG_LEVEL_INFO = 3
TERMINAL_LOG_LEVEL_DEBUG = 4
TERMINAL_LOG_LEVEL_TRACE = 5
TERMINAL_DIAG_ENABLE = False
TERMINAL_DIAG_INTERVAL_S = 20.0
SESSION_DIAG_INTERVAL_S = 20.0
FIRMWARE_LOG_TO_TERMINAL = False
FIRMWARE_LOG_TERMINAL_LEVEL = TERMINAL_LOG_LEVEL_WARN
FIRMWARE_LOG_FILTER_PREFIXES = ("[RX diag]", "[TX diag]")
FIRMWARE_LOG_TRACE_MARKERS = (
    " TRACE",
    "_TRACE",
    " trace ",
    "_WAIT",
    " CHECK_",
    "RawZ",
)
FIRMWARE_LOG_DEBUG_MARKERS = (
    " DBG",
    "[CAN RX DBG]",
    "[S3 CAN DBG]",
    "[Tactile]",
)
FIRMWARE_LOG_WARN_MARKERS = (
    "WARN",
    "WARNING",
    "OFFLINE",
    "HOTPLUG",
    "reject",
    "rejected",
    "timeout",
)
FIRMWARE_LOG_ERROR_MARKERS = (
    "FAIL",
    "FAILED",
    "FATAL",
    "ERROR",
    "failed",
    "error",
)

# Tactile groups already use logical finger order, independent of encoder wiring:
# G0=little, G1=ring, G2=middle, G3=index, G4=thumb (S3 kFingerChannelMap handles wiring).
TACTILE_UI_GROUP_FROM_RAW = (0, 1, 2, 3, 4)
# S3 USB 的全量编号独立于 P4；兼容旧 S3 的 0x0F。
TACTILE_SERIAL_FULL_PACKET_TYPES = (0x0E, 0x0F)
TACTILE_SERIAL_DIAG_PACKET_TYPE = 0x10
TACTILE_SERIAL_DIAG_VERSION = 1
TACTILE_SERIAL_DIAG_MODULE_COUNT = TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP
TACTILE_SERIAL_DIAG_PAYLOAD_BYTES = 1 + 4 + 8 * 2 + 4 * TACTILE_SERIAL_DIAG_MODULE_COUNT * 2 + 3 * TACTILE_SERIAL_DIAG_MODULE_COUNT
MAPPED_ANGLE_COUNTS_PER_DEG = 16384.0 / 360.0

# P4PacketRouter 只负责“包号 -> 稳定语义名”。当前状态归并仍按 packet_type
# 保持完全兼容，语义名用于诊断和后续把各分支进一步下沉到独立 reducer。
P4_PACKET_KINDS = {
    PACKET_TYPE_ADAPTIVE_KP: "adaptive_kp",
    PACKET_TYPE_SENSOR: "sensor",
    PACKET_TYPE_ENCODER_RAW: "encoder_raw",
    PACKET_TYPE_SERVO_POSITION: "servo_position",
    PACKET_TYPE_SERVO_TELEM: "servo_telemetry",
    PACKET_TYPE_SERVO_ONLINE_STATUS: "servo_online_status",
    PACKET_TYPE_FAULT_STATUS: "fault_status",
    PACKET_TYPE_SYSTEM_STATUS: "system_status",
    protocol_codec.PACKET_TYPE_HAND_BINDING: "hand_binding",
    PACKET_TYPE_PRODUCT_FINGERPRINT: "product_fingerprint",
    PACKET_TYPE_SERVO_ROUTE_STATUS: "servo_route_status",
    PACKET_TYPE_SAFETY_EVENT: "safety_event",
    PACKET_TYPE_SERVO_REBASE_ZERO_RESULT: "servo_rebase_zero_result",
    PACKET_TYPE_DIRECT_TARGET_RESULT: "direct_target_result",
    PACKET_TYPE_MANUAL_CUT_RESULT: "manual_cut_result",
    PACKET_TYPE_MOTOR_ABS_LIMIT: "motor_abs_limit",
    PACKET_TYPE_SERVO_LOGICAL_RANGE: "servo_logical_range",
    PACKET_TYPE_MANUAL_ENCODER_REFERENCE: "manual_reference",
    PACKET_TYPE_JOINT_CALIB_SNAPSHOT: "joint_calibration_snapshot",
    PACKET_TYPE_CONTROL_TRACE: "control_trace",
    PACKET_TYPE_CONTROL_COMPONENTS: "control_components",
    PACKET_TYPE_TASK_DIAG: "task_diagnostic",
    PACKET_TYPE_TACTILE: "tactile_summary",
    PACKET_TYPE_TACTILE_ZERO_RESULT: "tactile_zero_result",
    TACTILE_SERIAL_DIAG_PACKET_TYPE: "tactile_diagnostic",
    0x06: "protocol_ack",
}


def _parse_tactile_diagnostic_packet(payload: bytes) -> Optional[dict]:
    if len(payload) != TACTILE_SERIAL_DIAG_PAYLOAD_BYTES:
        return None
    cursor = 0
    version = int(payload[cursor])
    cursor += 1
    if version != TACTILE_SERIAL_DIAG_VERSION:
        return None

    def read_u16() -> int:
        nonlocal cursor
        value = int.from_bytes(payload[cursor:cursor + 2], "little")
        cursor += 2
        return value

    def read_u32() -> int:
        nonlocal cursor
        value = int.from_bytes(payload[cursor:cursor + 4], "little")
        cursor += 4
        return value

    def read_u16_array() -> List[int]:
        return [read_u16() for _ in range(TACTILE_SERIAL_DIAG_MODULE_COUNT)]

    result = {"version": version, "frame_count": read_u32()}
    for name in (
        "enabled_mask",
        "summary_ok_mask",
        "full_ok_mask",
        "command_fail_mask",
        "response_fail_mask",
        "crc_fail_mask",
        "status_nonzero_mask",
        "summary_retry_recovered_mask",
    ):
        result[name] = read_u16()
    for name in (
        "summary_success_count",
        "summary_failure_count",
        "full_success_count",
        "full_failure_count",
    ):
        result[name] = read_u16_array()
    for name in (
        "summary_last_fail_reason",
        "full_last_fail_reason",
        "module_last_status",
    ):
        result[name] = list(payload[cursor:cursor + TACTILE_SERIAL_DIAG_MODULE_COUNT])
        cursor += TACTILE_SERIAL_DIAG_MODULE_COUNT
    return result if cursor == len(payload) else None


def _build_tactile_fingers(groups: List[List[List[int]]]) -> List[FingerTactile]:
    raw_fingers: List[FingerTactile] = []
    for group in groups:
        sensors: List[TactileSensor] = []
        for sensor_idx in range(3):
            if sensor_idx < len(group):
                fx, fy, fz = group[sensor_idx]
            else:
                fx, fy, fz = 0, 0, 0

            if sensor_idx == 0:
                rows, cols = tactile_segment_shape(0)
            else:
                rows, cols = tactile_segment_shape(2)

            # A summary carries one resultant only. Never fabricate a taxel
            # distribution from it; the view renders a single SUMMARY marker.
            contact = np.zeros((rows, cols, 3), dtype=float)
            resultant = np.array([float(fx), float(fy), float(fz)], dtype=float)
            sensors.append(TactileSensor(contact_forces=contact, resultant=resultant))
        raw_fingers.append(FingerTactile(sensors=sensors))
    return [
        raw_fingers[idx] if idx < len(raw_fingers) else FingerTactile(sensors=[])
        for idx in TACTILE_UI_GROUP_FROM_RAW
    ]


def _u8_to_i8(value: int) -> int:
    value = int(value) & 0xFF
    return value - 256 if value >= 128 else value


def _summary_groups_all_zero(summary_groups: List[List[List[int]]]) -> bool:
    for group in summary_groups:
        for force in group:
            if len(force) >= 3 and (int(force[0]) != 0 or int(force[1]) != 0 or int(force[2]) != 0):
                return False
    return True


def _build_tactile_fingers_from_full(
    raw: bytes,
    summary_groups: Optional[List[List[List[int]]]] = None,
) -> List[FingerTactile]:
    raw_fingers: List[FingerTactile] = []
    cursor = 0
    for group_idx in range(5):
        sensors: List[TactileSensor] = []
        for sensor_idx, taxel_count in enumerate(TACTILE_SENSOR_TAXEL_COUNTS):
            rows, cols = tactile_segment_shape(0 if sensor_idx == 0 else 2)
            raw_contact = np.zeros((rows, cols, 3), dtype=float)
            raw_unsigned_contact = np.zeros((rows, cols, 3), dtype=float)
            flat = raw_contact.reshape((-1, 3))
            flat_unsigned = raw_unsigned_contact.reshape((-1, 3))
            for taxel_idx in range(min(taxel_count, flat.shape[0])):
                if cursor + 2 >= len(raw):
                    break
                flat_unsigned[taxel_idx, 0] = float(raw[cursor])
                flat_unsigned[taxel_idx, 1] = float(raw[cursor + 1])
                flat_unsigned[taxel_idx, 2] = float(raw[cursor + 2])
                flat[taxel_idx, 0] = float(_u8_to_i8(raw[cursor]))
                flat[taxel_idx, 1] = float(_u8_to_i8(raw[cursor + 1]))
                flat[taxel_idx, 2] = float(raw[cursor + 2])
                cursor += 3
            contact = raw_contact.copy()

            if summary_groups and group_idx < len(summary_groups) and sensor_idx < len(summary_groups[group_idx]):
                fx, fy, fz = summary_groups[group_idx][sensor_idx]
                resultant = np.array([float(fx), float(fy), float(fz)], dtype=float)
            else:
                resultant = np.array(
                    [
                        float(np.sum(contact[:, :, 0])),
                        float(np.sum(contact[:, :, 1])),
                        float(np.sum(contact[:, :, 2])),
                    ],
                    dtype=float,
                )
            sensors.append(TactileSensor(
                contact_forces=contact,
                resultant=resultant,
                raw_contact_forces=raw_contact,
                raw_unsigned_contact_forces=raw_unsigned_contact,
            ))
        raw_fingers.append(FingerTactile(sensors=sensors))
    return [
        raw_fingers[idx] if idx < len(raw_fingers) else FingerTactile(sensors=[])
        for idx in TACTILE_UI_GROUP_FROM_RAW
    ]


def _tactile_axis_magnitude(values: List[int]) -> int:
    if not values or len(values) < 3:
        return 0
    return max(abs(int(values[0])), abs(int(values[1])), max(0, int(values[2])))


def list_ports() -> List[tuple]:
    if serial is None:
        return []
    return [(p.device, p.description) for p in serial.tools.list_ports.comports()]


def _usb_identity(port):
    if port.vid is not None and port.pid is not None and port.serial_number:
        return port.vid, port.pid, port.serial_number
    return None


def find_unique_usb_port(identity):
    if serial is None or identity is None:
        return None
    matches = [port.device for port in serial.tools.list_ports.comports()
               if _usb_identity(port) == identity]
    return matches[0] if len(matches) == 1 else None


def normalize_serial_port_name(port: str) -> str:
    value = (port or "").strip()
    if value.startswith("\\\\.\\"):
        return value[4:]
    return value


def is_valid_port(port: str) -> bool:
    if not port or not port.strip():
        return False
    available = [p[0] for p in list_ports()]
    return normalize_serial_port_name(port) in available or port.strip() in available


class _SerialSessionBase:
    """P4/S3 串口会话共享的帧缓冲与连接判据。

    只依赖子类 __init__ 定义的同名字段，不封装 transport 或协议语义。
    """

    def _append_firmware_log_byte(self, value: int) -> None:
        if value in (9, 10, 13) or 32 <= value <= 126:
            self._firmware_text_buffer.append(value)
            if value in (10, 13):
                self._flush_firmware_log_text()
        elif self._firmware_text_buffer and self._firmware_text_buffer[-1] not in (10, 13, 32):
            self._firmware_text_buffer.append(32)

    @staticmethod
    def _clear_queue(q: queue.Queue) -> None:
        with q.mutex:
            q.queue.clear()
            q.unfinished_tasks = 0
            q.not_full.notify_all()

    def is_connected(self) -> bool:
        return bool(self.running and self._transport.is_open)


class TactileSerialComm(_SerialSessionBase):
    """独立 S3 触觉串口；维护请求仅走这条直连链路。"""

    def __init__(self, port: str, baudrate: int = BAUDRATE):
        self.feedback_history = TimestampedFeedbackHistory(max_frames=256)
        self._link_lock = threading.Lock()
        self._link = dict(last_valid_rx=0.0, opened_at=0.0, bytes=0, frames=0)
        self.port = (port or "").strip()
        self.baudrate = int(baudrate)
        serial_factory = serial.Serial if serial is not None else None
        self._transport = SerialTransport(
            self.port,
            self.baudrate,
            SERIAL_TIMEOUT,
            serial_factory,
        )
        self._frame_decoder = FrameDecoder(
            PROTOCOL_HEADER,
            PROTOCOL_TAIL,
            log_byte_callback=self._append_firmware_log_byte,
            flush_log_callback=self._flush_firmware_log_text,
        )
        self.rx_queue: queue.Queue = queue.Queue(maxsize=20)
        self.running = False
        self._rx_thread: Optional[threading.Thread] = None
        self._firmware_text_buffer = bytearray()
        self._last_model: Optional[HandModel] = None
        self._last_tactile_summary_groups: Optional[List[List[List[int]]]] = None
        self._last_tactile_summary_seq: Optional[int] = None
        self._tactile_full_seq: Optional[int] = None
        self._tactile_full_count = 0
        self._tactile_full_fragments: Dict[int, bytes] = {}
        self._tactile_full_summary_seq: Optional[int] = None
        self._tactile_full_crc16: Optional[int] = None
        self._tactile_full_started_ts = 0.0
        self._tactile_full_crc_errors = 0
        self._tactile_full_seq_mismatches = 0
        self._tactile_full_dropped = 0
        self._last_tactile_full_ts = 0.0
        self._last_tactile_rx_ts = 0.0
        self._last_tactile_module_valid_mask = 0
        self._tactile_module_last_rx_ts = [0.0] * (TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP)
        self._tactile_offline_emitted = False
        self._last_tactile_diag_log_at = 0.0
        self._last_tactile_diag_signature = None
        self._rx_diag_last_print = time.time()
        self._rx_diag_total_packets = 0
        self._rx_diag_bytes = 0

    def connect(self) -> bool:
        if self._transport.is_open:
            return True
        if not self.port:
            return False
        if serial is None:
            print("Missing Python dependency: pyserial. Install it with: python -m pip install pyserial")
            return False
        try:
            if not is_valid_port(self.port):
                raise ValueError(f"tactile port '{self.port}' is not available")
            if not self._transport.open():
                log_session("TACTILE", f"serial open failed port={self.port}")
                return False
            handle = self._transport.serial
            log_session(
                "TACTILE",
                f"serial opened port={self.port} baud={self.baudrate} "
                f"dtr={int(bool(getattr(handle, 'dtr', False)))} "
                f"rts={int(bool(getattr(handle, 'rts', False)))}",
            )
            self.running = True
            with self._link_lock:
                self._link = dict(last_valid_rx=0.0, opened_at=time.time(), bytes=0, frames=0)
            self._frame_decoder.reset()
            self._firmware_text_buffer = bytearray()
            self._last_model = None
            self._clear_queue(self.rx_queue)
            self.feedback_history.reset()
            self._reset_tactile_full_reassembly()
            self._last_tactile_summary_groups = None
            self._last_tactile_summary_seq = None
            self._last_tactile_full_ts = 0.0
            self._last_tactile_rx_ts = 0.0
            self._last_tactile_module_valid_mask = 0
            self._tactile_module_last_rx_ts = [0.0] * (TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP)
            self._tactile_offline_emitted = False
            self._last_tactile_diag_log_at = 0.0
            self._last_tactile_diag_signature = None
            self._rx_diag_last_print = time.time()
            self._rx_diag_total_packets = 0
            self._rx_diag_bytes = 0
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()
            return True
        except Exception as exc:
            try:
                self._transport.close()
            except Exception:
                pass
            log_session("TACTILE", f"serial open failed port={self.port}: {exc}")
            print(f"Tactile serial connect failed: {exc}")
            return False

    def disconnect(self) -> None:
        self.running = False
        try:
            self._transport.close()
        except Exception:
            pass
        thread = self._rx_thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        self._rx_thread = None

    def get_latest_model(self) -> Optional[HandModel]:
        latest = None
        while True:
            try:
                latest = self.rx_queue.get_nowait()
                self.rx_queue.task_done()
            except queue.Empty:
                break
        stale = self._offline_model_if_stale()
        if stale is not None:
            latest = stale
        return latest

    def _mark_serial_offline(self) -> None:
        self.running = False
        try:
            self._transport.close()
        except Exception:
            pass

    def _offline_model_if_stale(self) -> Optional[HandModel]:
        if self._last_tactile_rx_ts <= 0.0:
            return None
        if self._tactile_offline_emitted:
            return None
        if (time.time() - self._last_tactile_rx_ts) <= TACTILE_SERIAL_OFFLINE_AFTER_S:
            return None
        model = HandModel()
        if self._last_model is not None:
            model.copy_state_from(self._last_model)
        model.tactile_data = []
        model.tactile_source = TACTILE_SOURCE_S3_SERIAL
        model.tactile_data_level = TACTILE_DATA_LEVEL_NONE
        model.tactile_module_valid_mask = 0
        model.tactile_online = False
        model.tactile_last_rx_ts = self._last_tactile_rx_ts
        model.tactile_module_online = [False] * (TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP)
        model.tactile_module_last_rx_ts = list(self._tactile_module_last_rx_ts)
        model.host_rx_time = time.time()
        self._last_model = model
        self._tactile_offline_emitted = True
        return model

    def _mark_tactile_summary_received(self, module_valid_mask: int) -> None:
        """记录S3摘要链路和模块有效性；零受力不再被当成模块离线。"""
        now = time.time()
        self._last_tactile_rx_ts = now
        self._tactile_offline_emitted = False
        valid_mask = int(module_valid_mask) & ((1 << (TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP)) - 1)
        self._last_tactile_module_valid_mask = valid_mask
        for module_index in range(TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP):
            if valid_mask & (1 << module_index):
                self._tactile_module_last_rx_ts[module_index] = now

    def _apply_tactile_status(self, model: HandModel) -> None:
        now = time.time()
        online = self._last_tactile_rx_ts > 0.0 and (
            now - self._last_tactile_rx_ts
        ) <= TACTILE_SERIAL_OFFLINE_AFTER_S
        valid_mask = self._last_tactile_module_valid_mask if online else 0
        model.tactile_source = TACTILE_SOURCE_S3_SERIAL
        model.tactile_module_valid_mask = int(valid_mask)
        model.tactile_online = bool(online)
        model.tactile_last_rx_ts = float(self._last_tactile_rx_ts)
        model.tactile_module_online = [
            bool(valid_mask & (1 << module_index))
            for module_index in range(TACTILE_GROUP_COUNT * TACTILE_SENSOR_PER_GROUP)
        ]
        model.tactile_module_last_rx_ts = list(self._tactile_module_last_rx_ts)

    def _put_latest_model(self, model: HandModel) -> None:
        try:
            self.rx_queue.put_nowait(model)
            return
        except queue.Full:
            pass
        try:
            self.rx_queue.get_nowait()
            self.rx_queue.task_done()
        except queue.Empty:
            pass
        try:
            self.rx_queue.put_nowait(model)
        except queue.Full:
            pass

    def _rx_loop(self) -> None:
        while self.running and self._transport.is_open:
            try:
                chunk = self._transport.read_available()
                if chunk:
                    packets = self._frame_decoder.feed(chunk)
                    self._rx_diag_total_packets += len(packets)
                    self._rx_diag_bytes += len(chunk)
                    with self._link_lock:
                        self._link['bytes'] += len(chunk)
                    model = self._process_tactile_packets(packets)
                    if model:
                        self._put_latest_model(model)
                    self._maybe_print_rx_diag()
                else:
                    time.sleep(RX_POLL_SLEEP)
            except Exception as exc:
                if self.running:
                    log_session("TACTILE", f"RX error port={self.port}: {exc}")
                    print(f"Tactile RX error: {exc}")
                self._mark_serial_offline()

    def _flush_firmware_log_text(self) -> None:
        text = bytes(self._firmware_text_buffer).decode('ascii', errors='replace').strip()
        self._firmware_text_buffer.clear()
        # Retain CAN diagnostics and the tactile CRC-failure probe.
        for tag in ('S3 CAN', 'S3 CAN FAULT', 'S3 CAN RECOVERED'):
            prefix = f'[{tag}] '
            if text.startswith(prefix):
                log_session(tag, text[len(prefix):][:240])
                return
        if text.startswith('[TacRaw] '):
            log_session('TACTILE_RAW', text[len('[TacRaw] '):][:400])
        elif text.startswith('[TacOk] '):
            log_session('TACTILE_OK', text[len('[TacOk] '):][:400])

    @staticmethod
    def _stabilize_tactile_groups(groups: List[List[List[int]]]) -> List[List[List[int]]]:
        stable: List[List[List[int]]] = []
        for gi in range(5):
            group_out: List[List[int]] = []
            src_group = groups[gi] if gi < len(groups) else []
            for si in range(3):
                incoming = list(src_group[si]) if si < len(src_group) else [0, 0, 0]
                while len(incoming) < 3:
                    incoming.append(0)
                group_out.append([int(incoming[0]), int(incoming[1]), int(incoming[2])])
            stable.append(group_out)
        return stable

    def _process_tactile_packets(self, packets: List[tuple]) -> Optional[HandModel]:
        if not packets:
            return None
        sink = getattr(self, "recording_packet_sink", None)
        if sink is not None:
            sink("s3", packets)
        model = HandModel()
        if self._last_model is not None:
            model.copy_state_from(self._last_model)
        model.host_rx_time = time.time()
        emitted = False

        for pkt_type, payload in packets:
            if pkt_type == PACKET_TYPE_TACTILE:
                parsed = parse_tactile_packet(payload)
                if parsed is None:
                    continue
                seq, groups, module_valid_mask = parsed
                self._mark_valid_link_frame()
                stable_groups = self._stabilize_tactile_groups(groups)
                first_summary = self._last_tactile_rx_ts <= 0.0
                self._mark_tactile_summary_received(module_valid_mask)
                if first_summary:
                    log_session(
                        "TACTILE",
                        f"first summary port={self.port} seq={int(seq)} "
                        f"mask=0x{int(module_valid_mask) & 0x7FFF:04X}",
                    )
                self._last_tactile_summary_groups = stable_groups
                self._last_tactile_summary_seq = int(seq)
                model.tactile_summary_seq = int(seq)
                model.tactile_source = TACTILE_SOURCE_S3_SERIAL
                model.tactile_module_valid_mask = int(module_valid_mask)
                model.tactile_full_crc_errors = self._tactile_full_crc_errors
                model.tactile_full_seq_mismatches = self._tactile_full_seq_mismatches
                model.tactile_full_dropped = self._tactile_full_dropped
                if _summary_groups_all_zero(stable_groups):
                    self._last_tactile_full_ts = 0.0
                full_is_fresh = (
                    bool(model.tactile_data) and
                    (time.time() - self._last_tactile_full_ts) <= TACTILE_FULL_STALE_AFTER_S
                )
                if not full_is_fresh:
                    model.tactile_data = _build_tactile_fingers(stable_groups)
                    model.tactile_data_level = TACTILE_DATA_LEVEL_SUMMARY
                emitted = True

            elif pkt_type in TACTILE_SERIAL_FULL_PACKET_TYPES:
                parsed = parse_tactile_full_fragment(payload)
                if parsed is None:
                    continue
                self._mark_valid_link_frame()
                seq, frag_idx, frag_count, chunk, summary_seq, full_crc = parsed
                accepted = self._accept_tactile_full_fragment(
                    seq,
                    frag_idx,
                    frag_count,
                    chunk,
                    summary_seq,
                    full_crc,
                )
                if accepted is None:
                    continue
                raw, accepted_summary_seq, accepted_crc = accepted
                if (
                    accepted_summary_seq is not None and
                    self._last_tactile_summary_seq != accepted_summary_seq
                ):
                    self._tactile_full_seq_mismatches += 1
                    model.tactile_full_seq_mismatches = self._tactile_full_seq_mismatches
                    emitted = True
                    continue
                if accepted_crc is not None and accepted_summary_seq is not None:
                    forces = tuple(axis for group in self._last_tactile_summary_groups
                                   for module in group for axis in module)
                    self.feedback_history.record(
                        "tactile_pressure", None, forces + tuple(raw[2::3]),
                        self._last_tactile_module_valid_mask, time.time(), batch=accepted_summary_seq,
                    )
                model.tactile_data = _build_tactile_fingers_from_full(
                    raw,
                    self._last_tactile_summary_groups,
                )
                model.tactile_source = TACTILE_SOURCE_S3_SERIAL
                model.tactile_data_level = TACTILE_DATA_LEVEL_FULL
                model.tactile_full_seq = int(seq)
                model.tactile_full_summary_seq = (
                    int(accepted_summary_seq)
                    if accepted_summary_seq is not None
                    else None
                )
                model.tactile_full_crc = (
                    int(accepted_crc)
                    if accepted_crc is not None
                    else None
                )
                model.tactile_full_crc_errors = self._tactile_full_crc_errors
                model.tactile_full_seq_mismatches = self._tactile_full_seq_mismatches
                model.tactile_full_dropped = self._tactile_full_dropped
                self._last_tactile_full_ts = time.time()
                emitted = True

            elif pkt_type == TACTILE_SERIAL_DIAG_PACKET_TYPE:
                diag = _parse_tactile_diagnostic_packet(payload)
                if diag is None:
                    continue
                self._mark_valid_link_frame()
                now = time.time()
                model.tactile_diag_version = int(diag["version"])
                model.tactile_diag_frame_count = int(diag["frame_count"])
                for field in (
                    "enabled_mask",
                    "summary_ok_mask",
                    "full_ok_mask",
                    "command_fail_mask",
                    "response_fail_mask",
                    "crc_fail_mask",
                    "status_nonzero_mask",
                    "summary_retry_recovered_mask",
                ):
                    setattr(model, f"tactile_diag_{field}", int(diag[field]))
                for field in (
                    "summary_success_count",
                    "summary_failure_count",
                    "full_success_count",
                    "full_failure_count",
                    "summary_last_fail_reason",
                    "full_last_fail_reason",
                    "module_last_status",
                ):
                    setattr(model, f"tactile_diag_{field}", list(diag[field]))
                model.tactile_diag_last_rx_ts = now
                signature = (
                    int(diag["summary_ok_mask"]),
                    int(diag["full_ok_mask"]),
                    int(diag["command_fail_mask"]),
                    int(diag["response_fail_mask"]),
                    int(diag["crc_fail_mask"]),
                )
                if signature != self._last_tactile_diag_signature or now - self._last_tactile_diag_log_at >= 10.0:
                    log_session(
                        "TACTILE_SPI",
                        f"frame={int(diag['frame_count'])} "
                        f"summary=0x{int(diag['summary_ok_mask']) & 0x7FFF:04X} "
                        f"full=0x{int(diag['full_ok_mask']) & 0x7FFF:04X} "
                        f"cmd=0x{int(diag['command_fail_mask']) & 0x7FFF:04X} "
                        f"rsp=0x{int(diag['response_fail_mask']) & 0x7FFF:04X} "
                        f"crc=0x{int(diag['crc_fail_mask']) & 0x7FFF:04X} "
                        f"retry=0x{int(diag['summary_retry_recovered_mask']) & 0x7FFF:04X}",
                    )
                    self._last_tactile_diag_signature = signature
                    self._last_tactile_diag_log_at = now
                emitted = True

        if emitted:
            self._apply_tactile_status(model)
            self._last_model = model
            return model
        return None

    def _accept_tactile_full_fragment(
        self,
        seq: int,
        frag_idx: int,
        frag_count: int,
        chunk: bytes,
        summary_seq: Optional[int] = None,
        full_crc: Optional[int] = None,
    ) -> Optional[tuple]:
        now = time.time()
        if self._tactile_full_started_ts and (now - self._tactile_full_started_ts) > 0.5:
            self._tactile_full_dropped += 1
            self._reset_tactile_full_reassembly()

        if frag_count <= 0 or frag_count > 64 or frag_idx < 0 or frag_idx >= frag_count:
            self._tactile_full_dropped += 1
            return None

        if (
            self._tactile_full_seq != seq or
            self._tactile_full_count != frag_count or
            self._tactile_full_summary_seq != summary_seq or
            self._tactile_full_crc16 != full_crc or
            (frag_idx == 0 and self._tactile_full_fragments)
        ):
            self._tactile_full_seq = seq
            self._tactile_full_count = frag_count
            self._tactile_full_fragments = {}
            self._tactile_full_summary_seq = summary_seq
            self._tactile_full_crc16 = full_crc
            self._tactile_full_started_ts = now

        chunk_bytes = bytes(chunk)
        existing = self._tactile_full_fragments.get(int(frag_idx))
        if existing is not None and existing != chunk_bytes:
            self._tactile_full_dropped += 1
            self._reset_tactile_full_reassembly()
            return None

        self._tactile_full_fragments[int(frag_idx)] = chunk_bytes
        if len(self._tactile_full_fragments) < frag_count:
            return None
        if any(idx not in self._tactile_full_fragments for idx in range(frag_count)):
            return None

        raw = b"".join(self._tactile_full_fragments[idx] for idx in range(frag_count))
        accepted_summary_seq = self._tactile_full_summary_seq
        accepted_crc = self._tactile_full_crc16
        self._reset_tactile_full_reassembly()
        if len(raw) != TACTILE_FULL_BYTES:
            self._tactile_full_dropped += 1
            return None
        if accepted_crc is not None and crc16_ccitt(raw) != accepted_crc:
            self._tactile_full_crc_errors += 1
            return None
        return raw, accepted_summary_seq, accepted_crc

    def _reset_tactile_full_reassembly(self) -> None:
        self._tactile_full_seq = None
        self._tactile_full_count = 0
        self._tactile_full_fragments = {}
        self._tactile_full_summary_seq = None
        self._tactile_full_crc16 = None
        self._tactile_full_started_ts = 0.0

    def _mark_valid_link_frame(self):
        with self._link_lock:
            self._link['last_valid_rx'] = time.time()
            self._link['frames'] += 1

    def connection_diagnostics(self):
        with self._link_lock:
            return dict(self._link)

    def _maybe_print_rx_diag(self) -> None:
        now = time.time()
        elapsed = now - self._rx_diag_last_print
        if elapsed < TERMINAL_DIAG_INTERVAL_S:
            return
        packet_rate = self._rx_diag_total_packets / elapsed
        byte_rate = self._rx_diag_bytes / elapsed
        log_session(
            "Tactile RX diag",
            f"packets={packet_rate:.1f} pkt/s bytes={byte_rate:.0f} B/s "
            f"crc_err={self._tactile_full_crc_errors} "
            f"seq_mismatch={self._tactile_full_seq_mismatches} "
            f"dropped={self._tactile_full_dropped}",
        )
        self._rx_diag_last_print = now
        self._rx_diag_total_packets = 0
        self._rx_diag_bytes = 0



class LowerComputerComm(_SerialSessionBase):
    """P4 通信兼容门面。

    旧调用方仍通过本类连接设备、提交命令、等待 ACK 和取得 ``HandModel``。内部 RX
    链路已固定为 ``SerialTransport -> FrameDecoder -> P4PacketRouter ->
    StateReducer``，TX 链路保留原有高频命令去重和命令编码，最终统一写入
    ``SerialTransport``。本类不得重新持有串口、半帧、ACK 或最新模型的真实状态。
    """

    _build_tactile_fingers = staticmethod(_build_tactile_fingers)

    def __init__(self, port: str, baudrate: int = BAUDRATE, *, hand_side: str = 'left', probing=False, probe_stop=None):
        self.probing = probing
        self._probe_stop = probe_stop or threading.Event()
        self._authorized_boot = None
        self.port = (port or "").strip()
        self.usb_identity = None
        self._hand_side = hand_side
        self._protocol_contract = protocol_codec.protocol_contract(hand_side)
        self._hello_frame = protocol_codec.build_protocol_hello_cmd(hand_side)
        self._control_parameter_condition = threading.Condition()
        self._control_parameter_result = None
        self._control_ramp_parameter_result = None
        self.baudrate = baudrate
        serial_factory = serial.Serial if serial is not None else None
        # 五个通信组件各自拥有单一状态，LowerComputerComm 仅负责编排和旧 API 兼容。
        self._transport = SerialTransport(
            self.port,
            self.baudrate,
            SERIAL_TIMEOUT,
            serial_factory,
        )
        self._frame_decoder = FrameDecoder(
            PROTOCOL_HEADER,
            PROTOCOL_TAIL,
            log_byte_callback=self._append_firmware_log_byte,
            flush_log_callback=self._flush_firmware_log_text,
        )
        self._ack_tracker = AckTracker()
        self._safety_event_channel: EventChannel[dict] = EventChannel()
        self._packet_router = P4PacketRouter(P4_PACKET_KINDS, split_p4_timestamp)
        self._state_reducer = StateReducer(
            self._packet_router,
            self._ack_tracker,
            self._safety_event_channel,
        )
        self.rx_queue: queue.Queue = queue.Queue(maxsize=RX_QUEUE_MAXSIZE)
        self.tx_queue: queue.Queue = queue.Queue(maxsize=TX_QUEUE_MAXSIZE)
        self.running = False
        self._rx_thread: Optional[threading.Thread] = None
        self._tx_thread: Optional[threading.Thread] = None
        self._offline_lock = threading.Lock()
        self._connection_rx_bytes = 0
        self._connection_rx_packets = 0
        self._connection_last_rx = 0.0
        self._connection_error = ''
        self.servo_config_errors = {}
        self.servo_config_changes = {}
        self._firmware_text_buffer = bytearray()
        self._rx_diag_last_print = time.time()
        self._rx_diag_total_packets = 0
        self._rx_diag_sensor_packets = 0
        self._rx_diag_bytes = 0
        self._tx_diag_last_print = time.time()
        self._tx_diag_total_cmds = 0
        self._tx_diag_angle_live_cmds = 0
        self._tx_diag_bytes = 0
        self._fingerprint_deadline = 0.0
        self._last_heartbeat_tx = float('-inf')
        self._last_motion_tx = float("-inf")
        self._heartbeat_enabled = False
        self._protocol_compatible = False
        self._offline_reported = False
        self._tactile_hold_groups: Optional[List[List[List[int]]]] = None
        self._tactile_zero_counts: List[List[int]] = [
            [0 for _ in range(3)] for _ in range(5)
        ]

        if self.port:
            if not is_valid_port(self.port):
                raise ValueError(f"serial port '{self.port}' is not available")
            if not self.connect():
                raise RuntimeError(f"Unable to open port '{self.port}': {self._connection_error or 'serial open failed'}")

    def connect(self) -> bool:
        if self._transport.is_open:
            log_session("COMM", f"serial connected port={self.port} baud={self.baudrate}")
            return True
        if not self.port:
            return False
        if serial is None:
            raise RuntimeError("Missing Python dependency: pyserial. Install it with: python -m pip install pyserial")
        try:
            self._connection_rx_bytes = 0
            self._connection_rx_packets = 0
            self._connection_last_rx = 0.0
            self._connection_error = ''
            self.usb_identity = None
            try:
                for device in serial.tools.list_ports.comports():
                    if device.device == self.port:
                        self.usb_identity = _usb_identity(device)
                        log_session('COMM', f'identity port={self.port} vid={device.vid} pid={device.pid} '
                                    f'serial={device.serial_number} location={device.location}')
                        break
            except Exception as metadata_error:
                log_session('COMM', f'port identity unavailable: {metadata_error}')
            if self.probe_cancelled or not self._transport.open():
                return False
            if self.probe_cancelled:
                self._transport.close()
                return False
            self.running = True
            self._offline_reported = False
            self._frame_decoder.reset()
            self._firmware_text_buffer = bytearray()
            self._state_reducer.reset()
            self._authorized_boot = None
            self.servo_config_errors.clear()
            self.servo_config_changes.clear()
            from .id_protocol import MaintenanceChannel
            if hasattr(self, '_maintenance'):
                self._maintenance.close()
            self._maintenance = MaintenanceChannel()
            self._control_parameter_result = None
            self._control_ramp_parameter_result = None
            self._protocol_compatible = False
            self._ack_tracker.reset()
            self._safety_event_channel.reset()
            self._clear_queue(self.rx_queue)
            self._clear_queue(self.tx_queue)
            self._reset_rx_diag()
            self._reset_tx_diag()
            # 已绑定的 P4 会因错误 HELLO 急停；未绑定的 P4 要等首次 HELLO 才能回指纹。
            self._transport.write(build_state_sync_request_cmd(protocol_codec.STATE_SYNC_PRODUCT_FINGERPRINT))
            self._fingerprint_deadline = time.monotonic() + HOST_HEARTBEAT_INTERVAL_S
            self._last_heartbeat_tx = float('-inf')
            self._heartbeat_enabled = False
            self._tactile_hold_groups = None
            self._tactile_zero_counts = [[0 for _ in range(3)] for _ in range(5)]
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._tx_thread = threading.Thread(target=self._tx_loop, daemon=True)
            self._rx_thread.start()
            self._tx_thread.start()
            return True
        except Exception as exc:
            self.running = False
            self._connection_error = f'{type(exc).__name__}: {exc}'
            try:
                self._transport.close()
            except Exception:
                pass
            log_session("COMM", f"serial connect failed port={self.port}: {exc}")
            print(f"Connection failed: {exc}")
            return False

    def disconnect(self):
        self.running = False
        self._heartbeat_enabled = False
        log_session("COMM", "serial disconnect requested")
        self._transport.close()
        rx_thread = self._rx_thread
        tx_thread = self._tx_thread
        if rx_thread and rx_thread.is_alive():
            rx_thread.join(timeout=1.0)
        if tx_thread and tx_thread.is_alive():
            tx_thread.join(timeout=1.0)
        self._rx_thread = None
        self._tx_thread = None
        self._protocol_compatible = False
        self._clear_queue(self.tx_queue)
        self._push_rx_model(self._build_offline_model())
        log_session("COMM", "serial disconnected")

    @property
    def feedback_history(self) -> TimestampedFeedbackHistory:
        """逐包 P4 时间戳反馈历史；独立于可被覆盖的 UI 状态邮箱。"""
        return self._state_reducer.feedback_history

    def _build_offline_model(self) -> HandModel:
        model = HandModel()
        previous = self._state_reducer.last_model
        if previous is not None:
            model.copy_state_from(previous)
        model.host_rx_time = time.time()
        model.calib_status = "DISCONNECTED"
        model.protocol_compatible = False
        model.has_product_fingerprint = False
        model.product_fingerprint = {}
        model.has_system_status_data = False
        model.has_feedback_collision_status = False
        model.feedback_collision_armed_bitmap = 0
        model.feedback_collision_hold_bitmap = 0
        model.has_connectivity_status = False
        model.has_encoder_health_status = False
        model.has_servo_online_status = False
        model.has_servo_angle_data = False
        model.has_encoder_raw_data = False
        model.encoder_raw_p4_time_ms = 0
        model.servo_telem_p4_time_ms = 0
        model.servo_telem_last_rx_ts = 0.0
        model.has_direct_target_result = False
        model.direct_target_result_rx_ts = 0.0
        model.manual_cut_session = 0
        model.manual_cut_motor = -1
        model.manual_cut_status = 0
        model.manual_cut_result_rx_ts = 0.0
        model.monotonic_received.pop('manual_cut_result_rx_ts', None)
        model.servo_logical_range_last_rx_ts = 0.0
        model.servo_logical_range_p4_time_ms = 0
        model.has_fault_status_data = False
        model.servo_status = [0] * MOTOR_COUNT
        model.servo_online_bitmap = 0
        model.has_servo_route_status = False
        model.servo_route_valid_bitmap = 0
        model.servo_route_controllable_bitmap = 0
        model.servo_route_conflict_bitmap = 0
        model.servo_bus_overload_mask = 0
        model.servo_route_scan_state = 0
        model.servo_route_scan_progress = 0
        model.servo_bus_device_count = [0] * 4
        model.servo_route_bus = [0xFF] * MOTOR_COUNT
        model.servo_route_state = [0] * MOTOR_COUNT
        model.encoder_online_bitmap = 0
        model.encoder_warn_bitmap = 0
        model.encoder_fault_bitmap = 0
        model.can_link_online = False
        model.servo_online = [False] * MOTOR_COUNT
        model.servo_telem_online = [False] * MOTOR_COUNT
        for motor in model.motors:
            motor.error = True
            motor.state = MotorState.ERROR
        model.tactile_online = False
        model.tactile_module_online = [False] * len(model.tactile_module_online)
        self._state_reducer.reset()
        self._state_reducer.last_model = model
        return model

    def _push_rx_model(self, model: HandModel) -> None:
        """发布最新状态；邮箱已有旧状态时先丢旧再写新，禁止形成状态积压。"""
        try:
            self.rx_queue.put_nowait(model)
        except queue.Full:
            try:
                self.rx_queue.get_nowait()
                self.rx_queue.task_done()
            except queue.Empty:
                pass
            try:
                self.rx_queue.put_nowait(model)
            except queue.Full:
                pass

    def drain_ack_events(self) -> list[dict]:
        """排空 ACK 事件通道；命令等待仍由 AckTracker 的 Condition 独立完成。"""
        return self._ack_tracker.drain_events()

    def drain_safety_events(self) -> list[dict]:
        """排空安全事件通道，避免状态邮箱覆盖时遗漏规则证据。"""
        return self._safety_event_channel.drain()

    def _mark_comm_offline(self, reason: str, exc: Optional[BaseException] = None) -> None:
        self._protocol_compatible = False
        with self._offline_lock:
            if self._offline_reported:
                return
            self._offline_reported = True
            detail = f"{reason}: {exc}" if exc is not None else reason
            self._connection_error = detail
            log_session("COMM", f"serial offline {detail}")
            print(f"Serial offline: {detail}")
            self.running = False
            self._heartbeat_enabled = False
            self._clear_queue(self.tx_queue)
            self._ack_tracker.reset(notify_waiters=True)
            try:
                self._transport.close()
            except Exception as close_exc:
                log_session("COMM", f"serial close after offline failed: {close_exc}")
            self._push_rx_model(self._build_offline_model())

    def _reset_rx_diag(self) -> None:
        self._rx_diag_last_print = time.time()
        self._rx_diag_total_packets = 0
        self._rx_diag_sensor_packets = 0
        self._rx_diag_bytes = 0

    def _reset_tx_diag(self) -> None:
        self._tx_diag_last_print = time.time()
        self._tx_diag_total_cmds = 0
        self._tx_diag_angle_live_cmds = 0
        self._tx_diag_bytes = 0

    def _update_rx_diag(self, packets: List[tuple], chunk_len: int) -> None:
        self._rx_diag_bytes += int(chunk_len)
        self._rx_diag_total_packets += len(packets)
        for pkt_type, _payload in packets:
            if pkt_type == 0x01:
                self._rx_diag_sensor_packets += 1

    def _maybe_print_rx_diag(self) -> None:
        now = time.time()
        elapsed = now - self._rx_diag_last_print
        if elapsed < TERMINAL_DIAG_INTERVAL_S:
            return
        total_rate = self._rx_diag_total_packets / elapsed
        sensor_rate = self._rx_diag_sensor_packets / elapsed
        byte_rate = self._rx_diag_bytes / elapsed
        diag_msg = (
            f"total={total_rate:.1f} pkt/s "
            f"sensor={sensor_rate:.1f} pkt/s "
            f"bytes={byte_rate:.0f} B/s"
        )
        log_session("RX diag", diag_msg)
        if TERMINAL_DIAG_ENABLE:
            print(f"[RX diag] {diag_msg}")
        self._reset_rx_diag()

    def _update_tx_diag(self, cmd: SendCmd, data_len: int) -> None:
        self._tx_diag_total_cmds += 1
        self._tx_diag_bytes += int(data_len)
        if isinstance(cmd, tuple) and cmd[0] in ("angle_live", "angle_live_masked"):
            self._tx_diag_angle_live_cmds += 1

    def _maybe_print_tx_diag(self) -> None:
        now = time.time()
        elapsed = now - self._tx_diag_last_print
        if elapsed < TERMINAL_DIAG_INTERVAL_S:
            return
        total_rate = self._tx_diag_total_cmds / elapsed
        angle_live_rate = self._tx_diag_angle_live_cmds / elapsed
        byte_rate = self._tx_diag_bytes / elapsed
        diag_msg = (
            f"total={total_rate:.1f} cmd/s "
            f"angle_live={angle_live_rate:.1f} cmd/s "
            f"bytes={byte_rate:.0f} B/s"
        )
        log_session("TX diag", diag_msg)
        if TERMINAL_DIAG_ENABLE:
            print(f"[TX diag] {diag_msg}")
        self._reset_tx_diag()

    def _rx_loop(self):
        while self.running and self._transport.is_open:
            try:
                chunk = self._transport.read_available()
                if chunk:
                    packets = self._frame_decoder.feed(chunk)
                    self._connection_rx_bytes += len(chunk)
                    self._connection_rx_packets += len(packets)
                    self._connection_last_rx = time.time()
                    self._update_rx_diag(packets, len(chunk))
                    model = self._process_packets(packets)
                    if model:
                        self._push_rx_model(model)
                else:
                    time.sleep(RX_POLL_SLEEP)
                self._maybe_print_rx_diag()
            except Exception as exc:
                log_session("COMM", f"RX error: {exc}")
                print(f"RX error: {exc}")
                self._mark_comm_offline("RX error", exc)
                break

    @property
    def hand_binding(self):
        return self._state_reducer.binding

    @property
    def latest_state(self):
        return self._state_reducer.last_model

    def verified_binding(self, side):
        rx = self._state_reducer
        binding = rx.binding
        contract = protocol_codec.protocol_contract(side)
        if (binding and binding.topology == contract[2] and rx.fingerprint_contract == contract
                and binding.device_id == rx.fingerprint.get('device_id')):
            return binding
        return None

    @property
    def probe_cancelled(self):
        return self.probing and self._probe_stop.is_set()

    def authorize_new_boot(self, binding):
        if (not self.probing or self.probe_cancelled or binding != self.hand_binding or binding.topology
                or self._state_reducer.hello_status is not None or self._state_reducer.fingerprint_contract):
            raise RuntimeError('P4 binding changed before HELLO')
        self._authorized_boot = binding

    @property
    def handshake_rejected(self) -> bool:
        contract = self._state_reducer.fingerprint_contract
        return (self._state_reducer.hello_status == protocol_codec.PROTO_ACK_STATUS_CONTRACT_MISMATCH
                or contract not in (None, self._protocol_contract))

    def connection_diagnostics(self) -> dict:
        """Lifetime counters for this connection, independent of rate-log resets."""
        contract = self._state_reducer.fingerprint_contract
        device_hand = next((side for side in ('left', 'right')
                            if contract == protocol_codec.protocol_contract(side)), None)
        return dict(port=self.port, baudrate=self.baudrate, usb_identity=self.usb_identity,
                    binding=self.verified_binding(device_hand) if device_hand else None,
                    fingerprint=dict(self._state_reducer.fingerprint),
                    selected_hand=self._hand_side, device_hand=device_hand, fingerprint_contract=contract,
                    hello_status=self._state_reducer.hello_status, handshake_rejected=self.handshake_rejected,
                    rx_bytes=self._connection_rx_bytes, rx_packets=self._connection_rx_packets,
                    last_rx=self._connection_last_rx, error=self._connection_error,
                    protocol_compatible=self._protocol_compatible,
                    rx_thread_alive=bool(self._rx_thread and self._rx_thread.is_alive()),
                    tx_thread_alive=bool(self._tx_thread and self._tx_thread.is_alive()))

    def _flush_firmware_log_text(self) -> None:
        if not self._firmware_text_buffer:
            return
        text = bytes(self._firmware_text_buffer).decode("utf-8", errors="ignore")
        self._firmware_text_buffer.clear()
        if not text:
            return
        stripped = text.strip()
        if stripped:
            log_session("FW", stripped)
            match = re.search(
                r'\[SERVO CONFIG FAILED\] M(\d{2}) bus=(\d+) gen=(\d+) '
                r'(reg=\d+ actual=-?\d+ expected=-?\d+ attempts=\d+/\d+)', stripped)
            if match:
                motor, bus, generation, detail = match.groups()
                self.servo_config_errors[int(motor)] = (int(bus), int(generation), detail)
            change = re.search(r'\[SERVO CONFIG\] M(\d{2}) bus=(\d+) gen=(\d+) reg=(\d+) (\d+->\d+)', stripped)
            if change:
                motor, bus, generation, reg, values = change.groups()
                key = int(bus), int(generation)
                previous = self.servo_config_changes.get(int(motor))
                prefix = previous[2] + ', ' if previous and previous[:2] == key else ''
                self.servo_config_changes[int(motor)] = (*key, f'{prefix}{reg}:{values}')
        if not FIRMWARE_LOG_TO_TERMINAL:
            return
        if stripped.startswith(FIRMWARE_LOG_FILTER_PREFIXES):
            return
        if self._firmware_log_level(stripped) > FIRMWARE_LOG_TERMINAL_LEVEL:
            return
        print(text, end="", flush=True)

    @staticmethod
    def _firmware_log_level(stripped: str) -> int:
        if any(marker in stripped for marker in FIRMWARE_LOG_ERROR_MARKERS):
            return TERMINAL_LOG_LEVEL_ERROR
        if any(marker in stripped for marker in FIRMWARE_LOG_WARN_MARKERS):
            return TERMINAL_LOG_LEVEL_WARN
        if any(marker in stripped for marker in FIRMWARE_LOG_TRACE_MARKERS):
            return TERMINAL_LOG_LEVEL_TRACE
        if any(marker in stripped for marker in FIRMWARE_LOG_DEBUG_MARKERS):
            return TERMINAL_LOG_LEVEL_DEBUG
        return TERMINAL_LOG_LEVEL_INFO

    def _stabilize_tactile_groups(self, groups: List[List[List[int]]]) -> List[List[List[int]]]:
        stable: List[List[List[int]]] = []
        if self._tactile_hold_groups is None:
            self._tactile_hold_groups = [
                [[0, 0, 0] for _ in range(3)] for _ in range(5)
            ]

        for gi in range(5):
            group_out: List[List[int]] = []
            src_group = groups[gi] if gi < len(groups) else []
            for si in range(3):
                incoming = list(src_group[si]) if si < len(src_group) else [0, 0, 0]
                while len(incoming) < 3:
                    incoming.append(0)
                incoming = [int(incoming[0]), int(incoming[1]), int(incoming[2])]
                held = self._tactile_hold_groups[gi][si]

                incoming_active = _tactile_axis_magnitude(incoming) > TACTILE_ZERO_NOISE_FLOOR
                held_mag = _tactile_axis_magnitude(held)
                if incoming_active:
                    out = incoming
                    self._tactile_zero_counts[gi][si] = 0
                elif held_mag >= TACTILE_HOLD_MIN_MAGNITUDE and self._tactile_zero_counts[gi][si] < TACTILE_ZERO_HOLD_FRAMES:
                    out = list(held)
                    self._tactile_zero_counts[gi][si] += 1
                else:
                    out = [0, 0, 0]
                    if self._tactile_zero_counts[gi][si] < 255:
                        self._tactile_zero_counts[gi][si] += 1

                self._tactile_hold_groups[gi][si] = list(out)
                group_out.append(out)
            stable.append(group_out)
        return stable

    def _process_packets(self, packets: List[tuple]) -> Optional[HandModel]:
        """???????????????? StateReducer ???"""
        sink = getattr(self, "recording_packet_sink", None)
        if sink is not None:
            sink("p4", packets)
        normal = []
        from .id_protocol import MaintenanceChannel
        if not hasattr(self, '_maintenance'):
            self._maintenance = MaintenanceChannel()
        for kind, payload in packets:
            if kind == protocol_codec.PACKET_TYPE_SERVO_MAINTENANCE:
                self._maintenance.feed(payload)
            elif kind == protocol_codec.PACKET_TYPE_CONTROL_PARAMETERS:
                if len(payload) == 11 and payload[0] == 1:
                    block, status = payload[1], payload[2]
                    revision, crc = struct.unpack('>II', payload[3:11])
                    with self._control_parameter_condition:
                        if block == 0:
                            self._control_parameter_result = (status, revision, crc)
                        elif block == 1:
                            self._control_ramp_parameter_result = (status, revision, crc)
                        self._control_parameter_condition.notify_all()
            else:
                normal.append((kind, payload))
        return self._state_reducer.process_packets(self, normal)

    def _sync_parameter_block(self, *, block: int, frame: bytes, wanted, attribute: str,
                              label: str, cancelled, timeout):
        """SET 一个参数组并独立读回；同一 revision 重发幂等，最多 3 次。"""
        # P4 在 RESET/状态过渡时会用 status=8（协议/运动模型契约暂时不匹配）
        # 拒绝一次 SET；期间仍然检查 cancelled 和连接状态。
        last_error: Optional[Exception] = None
        for attempt in range(1, 4):
            if cancelled():
                raise InterruptedError(f'{label} synchronization cancelled')
            with self._control_parameter_condition:
                setattr(self, attribute, None)
            if not self.send_command(('maintenance_frame', frame)):
                raise ConnectionError(f'{label} transaction could not be queued')
            deadline = time.monotonic() + timeout
            with self._control_parameter_condition:
                while getattr(self, attribute) is None:
                    if cancelled() or not self.is_connected():
                        raise InterruptedError(f'{label} synchronization cancelled')
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        last_error = TimeoutError(f'{label} application result timed out')
                        break
                    self._control_parameter_condition.wait(min(remaining, 0.05))
                actual = getattr(self, attribute)
            if actual is None:
                if attempt < 3:
                    time.sleep(0.2)
                continue
            if actual == wanted:
                last_error = None
                break
            last_error = ValueError(
                f'{label} revision/CRC not applied: {actual} (status={actual[0]}, attempt {attempt}/3)')
            if attempt < 3:
                time.sleep(0.2)
        if last_error is not None:
            raise last_error
        # Query separately: a queued ACK must never stand in for a RAM readback.
        with self._control_parameter_condition:
            setattr(self, attribute, None)
        query = protocol_codec._build_command_frame(
            protocol_codec.CMD_PARAMETERS_QUERY, bytes((block,)))
        if not self.send_command(('maintenance_frame', query)):
            raise ConnectionError(f'{label} readback could not be queued')
        deadline = time.monotonic() + timeout
        with self._control_parameter_condition:
            while getattr(self, attribute) is None:
                if cancelled() or not self.is_connected():
                    raise InterruptedError(f'{label} readback cancelled')
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'{label} readback timed out')
                self._control_parameter_condition.wait(min(remaining, 0.05))
            if getattr(self, attribute) != wanted:
                raise ValueError(f'{label} readback differs from requested revision')

    def apply_control_parameters(self, data, *, cancelled=lambda: False, timeout=3.0):
        from .control_parameters import (configuration_frame, configuration_crc,
                                         ramp_configuration_frame, ramp_configuration_crc)
        wanted = (0, data['revision'], configuration_crc(data))
        self._sync_parameter_block(block=0, frame=configuration_frame(data), wanted=wanted,
                                   attribute='_control_parameter_result',
                                   label='P4 parameter', cancelled=cancelled, timeout=timeout)
        ramp_wanted = (0, data['ramp_revision'], ramp_configuration_crc(data))
        self._sync_parameter_block(block=1, frame=ramp_configuration_frame(data),
                                   wanted=ramp_wanted, attribute='_control_ramp_parameter_result',
                                   label='P4 ramp parameter', cancelled=cancelled, timeout=timeout)
        return (*wanted[1:], *ramp_wanted[1:])

    def zero_tactile_force(self, token, *, cancelled):
        sent_at = time.monotonic()
        frame = protocol_codec.build_tactile_force_zero(token)
        if not self.send_command(('maintenance_frame', frame)):
            raise ConnectionError('Could not send the tactile zeroing request to P4')
        ack = self.wait_for_ack(protocol_codec.CMD_TACTILE_FORCE_ZERO, 0.5,
                                received_after_monotonic=sent_at)
        if ack is None:
            raise TimeoutError('P4 did not acknowledge tactile zeroing')
        if ack[2] != protocol_codec.PROTO_ACK_STATUS_QUEUED:
            raise RuntimeError('P4 rejected tactile zeroing. Keep the hand idle.')
        while time.monotonic() - sent_at < 1.0 and self.is_connected() and not cancelled():
            result = self._state_reducer.tactile_zero_result
            if result is not None and result[0] == token:
                return result[1:]
            time.sleep(0.01)
        raise TimeoutError('No tactile zeroing result from S3')

    def maintenance_request(self, session, operation, bus=0, old_id=0, new_id=0, **kwargs):
        from .id_protocol import MaintenanceChannel
        if not hasattr(self, '_maintenance'):
            self._maintenance = MaintenanceChannel()
        return self._maintenance.request(lambda frame: self.send_command(('maintenance_frame', frame)),
                                         protocol_codec.CMD_SERVO_MAINTENANCE, session, operation, bus, old_id, new_id, **kwargs)

    @staticmethod
    def _mapped_angle_out_of_workspace(joint_idx: int, value: int, model: HandModel) -> bool:
        if joint_idx < 0 or joint_idx >= ENCODER_COUNT:
            return False
        results = getattr(model, "joint_calib_results", []) or []
        if joint_idx >= len(results):
            return False
        result = results[joint_idx]
        if not isinstance(result, dict) or not bool(result.get("success", False)):
            return False
        try:
            angle_min = float(result.get("angleMin", 0.0) or 0.0)
            angle_max = float(result.get("angleMax", 0.0) or 0.0)
        except (TypeError, ValueError):
            return False
        if not np.isfinite(angle_min) or not np.isfinite(angle_max) or angle_min >= angle_max:
            return False
        min_count = int(round(angle_min * MAPPED_ANGLE_COUNTS_PER_DEG))
        max_count = int(round(angle_max * MAPPED_ANGLE_COUNTS_PER_DEG))
        return int(value) < min_count or int(value) > max_count

    @staticmethod
    def _apply_connectivity_visibility(model: HandModel) -> None:
        # P4仍有其他遥测包到达时，在统一收尾阶段根据摘要时间判定触觉中继超时。
        # 链路在线与模块有效必须分开：即使15位均为0，刚收到摘要也说明CAN中继在线。
        if (
            getattr(model, "tactile_source", "") == TACTILE_SOURCE_P4_CAN_RELAY and
            bool(getattr(model, "tactile_online", False))
        ):
            last_rx = float(getattr(model, "tactile_last_rx_ts", 0.0) or 0.0)
            if last_rx <= 0.0 or (time.time() - last_rx) > TACTILE_P4_RELAY_OFFLINE_AFTER_S:
                model.tactile_online = False
                model.tactile_module_valid_mask = 0
                model.tactile_module_online = [False] * 15

        if bool(getattr(model, "has_connectivity_status", False)):
            servo_mask = int(getattr(model, "servo_online_bitmap", 0) or 0)
            for i in range(MOTOR_COUNT):
                online = (servo_mask & (1 << i)) != 0
                if i < len(model.servo_online):
                    model.servo_online[i] = online
                if i < len(model.servo_telem_online):
                    model.servo_telem_online[i] = online
                if i < len(model.motors):
                    model.motors[i].error = not online
                    model.motors[i].state = MotorState.RUNNING if online else MotorState.ERROR

        if bool(getattr(model, "has_encoder_health_status", False)):
            online_mask = int(getattr(model, "encoder_online_bitmap", 0) or 0)
            fault_mask = int(getattr(model, "encoder_fault_bitmap", 0) or 0)
            for i in range(min(ENCODER_COUNT, len(model.encoders))):
                usable = ((online_mask & (1 << i)) != 0) and ((fault_mask & (1 << i)) == 0)
                model.encoders[i].error = not usable

    def send_command(self, cmd: SendCmd) -> bool:
        if self.probing and cmd == 'stop':
            self._probe_stop.set()
            self._authorized_boot = None
        packet = self._encode_command(cmd)
        if packet is None or not self._allowed_during_probe(packet):
            return False
        if not getattr(self, "_protocol_compatible", False):
            if packet[2] in protocol_codec.COMMANDS_REQUIRING_HANDSHAKE:
                log_session("PROTOCOL", "motion/config rejected: protocol or model handshake incomplete")
                return False
        if not self.is_connected():
            log_session("COMM", f"drop TX while offline cmd={cmd!r}")
            return False
        # Clear only this command's previous ACK before it can be transmitted.
        # Adjacent replies may have identical Windows wall-clock timestamps.
        self._ack_tracker.prepare_command(packet[2])
        if cmd == "clear_calibration" or (
            isinstance(cmd, tuple) and len(cmd) == 2 and
            cmd[0] == "clear_calibration_scope"
        ):
            log_session("CALIB_TX", f"port={self.port} command={cmd}")
        elif isinstance(cmd, tuple) and len(cmd) >= 1 and cmd[0] in (
            "active_scope",
            "calib_load_limits",
            "calib_load_joint",
        ):
            log_session("CALIB_TX", f"port={self.port} command={cmd!r}")
        if cmd == "stop":
            self._enqueue_stop_immediately()
            return True
        if isinstance(cmd, tuple) and cmd[0] == "manual_torque_off":
            return self._enqueue_manual_torque_off(cmd)
        if self._is_high_rate_command(cmd):
            return self._enqueue_latest_high_rate(cmd)
        try:
            self.tx_queue.put_nowait(cmd)
            return True
        except queue.Full:
            log_session("COMM", f"drop TX queue full cmd={cmd!r}")
            return False

    def _enqueue_stop_immediately(self) -> None:
        with self.tx_queue.mutex:
            pending = self.tx_queue.queue
            pending.clear()
            pending.append("stop")
            self.tx_queue.unfinished_tasks += 1
            self.tx_queue.not_empty.notify()

    def _enqueue_manual_torque_off(self, cmd: tuple) -> bool:
        # 卸力不能越过仍在排队的同会话目标后又让目标发出，尤其是会开启会话的首帧。
        _, session, motor = cmd
        with self.tx_queue.mutex:
            pending = self.tx_queue.queue
            for item in tuple(pending):
                if (isinstance(item, tuple) and item[0] == "manual_tighten"
                        and item[1] == session and item[3] == motor):
                    pending.remove(item)
                    self.tx_queue.unfinished_tasks -= 1
            if cmd in pending:
                return True
            # 常规队列满时仍允许一条安全卸力；重复请求合并，STOP 永远在最前。
            if self.tx_queue.maxsize > 0 and len(pending) > self.tx_queue.maxsize:
                return False
            pending.insert(1 if pending and pending[0] == "stop" else 0, cmd)
            self.tx_queue.unfinished_tasks += 1
            self.tx_queue.not_empty.notify()
            return True

    @staticmethod
    def _is_high_rate_command(cmd: SendCmd) -> bool:
        return isinstance(cmd, tuple) and cmd[0] in (
            "manual_tighten",
            "motor_pos_abs",
            "motor_pos_abs_one",
            "angle_live",
            "joint_target_run",
            "angle_live_masked",
            "joint_target_run_masked",
        )

    @staticmethod
    def _is_joint_command(cmd: SendCmd) -> bool:
        if isinstance(cmd, HandModel):
            return True
        return (
            isinstance(cmd, tuple) and cmd[0] in (
                "angle_live",
                "joint_target_run",
                "angle_live_masked",
                "joint_target_run_masked",
            )
        )

    def invalidate_pending_direct_commands(self) -> int:
        """Discard old motion intentions, without touching recovery data."""
        with self.tx_queue.mutex:
            pending = self.tx_queue.queue
            kept = [item for item in pending if item != "start" and not (
                isinstance(item, tuple) and item[0] in (
                    "motor_pos_abs", "motor_pos_abs_one", "manual_tighten",
                    "motor_direct_release",
                )
            )]
            removed = len(pending) - len(kept)
            pending.clear()
            pending.extend(kept)
            self.tx_queue.not_full.notify_all()
            return removed

    def invalidate_pending_joint_commands(self) -> int:
        """Drop pending joint targets and their feedback ownership request."""
        with self.tx_queue.mutex:
            pending = self.tx_queue.queue
            kept = [
                item for item in pending
                if not self._is_joint_command(item) and item != "run_feedback"
            ]
            removed = len(pending) - len(kept)
            if removed <= 0:
                return 0
            pending.clear()
            pending.extend(kept)
            self.tx_queue.not_full.notify_all()
            return removed

    def wait_for_ack(
        self,
        cmd: int,
        timeout_s: float = 1.0,
        received_after: Optional[float] = None,
        *, received_after_monotonic: Optional[float] = None,
    ) -> Optional[tuple]:
        return self._ack_tracker.wait_for(cmd, timeout_s, received_after,
                                         received_after_monotonic=received_after_monotonic)

    def _enqueue_latest_high_rate(self, cmd: SendCmd) -> bool:
        # Keep only the latest pending high-rate command to avoid UI backlog.
        # For joint live control, the target must remain ahead of its paired
        # RUN_FEEDBACK request. Otherwise replacing an older angle_live packet
        # can move the new target behind RUN_FEEDBACK, letting P4 start and
        # finish a one-shot run against the stale target.
        with self.tx_queue.mutex:
            pending = self.tx_queue.queue
            if (isinstance(cmd, tuple) and cmd[0] == "manual_tighten"
                    and ("stop" in pending or ("manual_torque_off", cmd[1], cmd[3]) in pending)):
                return False
            paired_joint_command = (
                isinstance(cmd, tuple) and cmd[0] in (
                    "joint_target_run",
                    "joint_target_run_masked",
                )
            )
            kept = []
            for item in pending:
                drop_item = self._is_high_rate_command(item)
                if paired_joint_command:
                    drop_item = drop_item or self._is_joint_command(item) or item == "run_feedback"
                if not drop_item:
                    kept.append(item)
            pending.clear()
            pending.extend(kept)

            maxsize = self.tx_queue.maxsize
            if maxsize > 0 and len(pending) >= maxsize:
                log_session("COMM", f"drop high-rate TX queue full cmd={cmd!r}")
                return False

            if isinstance(cmd, tuple) and cmd[0] in ("angle_live", "angle_live_masked"):
                for index, pending_cmd in enumerate(pending):
                    if pending_cmd == "run_feedback":
                        pending.insert(index, cmd)
                        break
                else:
                    pending.append(cmd)
            else:
                pending.append(cmd)
            self.tx_queue.unfinished_tasks += 1
            self.tx_queue.not_empty.notify()
            return True

    def _get_paced_tx_command(self):
        """Leave targets in the replaceable mailbox until the 100 Hz slot opens."""
        deadline = time.monotonic() + TX_QUEUE_GET_TIMEOUT
        with self.tx_queue.not_empty:
            while True:
                now = time.monotonic()
                remaining = deadline - now
                if remaining <= 0:
                    raise queue.Empty
                if self.tx_queue.queue:
                    command = self.tx_queue.queue[0]
                    delay = self._last_motion_tx + 0.010 - now
                    if not self._is_high_rate_command(command) or delay <= 0:
                        command = self.tx_queue.queue.popleft()
                        self.tx_queue.not_full.notify()
                        return command
                    self.tx_queue.not_empty.wait(min(delay, remaining))
                else:
                    self.tx_queue.not_empty.wait(remaining)

    def _allowed_during_probe(self, data):
        if self.probe_cancelled:
            return data[2] == protocol_codec.CMD_STOP
        if data[2] == protocol_codec.CMD_HAND_RESTART:
            return self.probing and self._authorized_boot is None
        return not self.probing or data[2] in (protocol_codec.CMD_STOP, protocol_codec.CMD_STATE_SYNC_REQUEST)

    def _tx_loop(self):
        while self.running and self._transport.is_open:
            try:
                self._maybe_send_host_heartbeat()
                cmd = self._get_paced_tx_command()
                data = self._encode_command(cmd)
                if (data and data[2] in protocol_codec.COMMANDS_REQUIRING_HANDSHAKE
                        and not self._protocol_compatible):
                    continue
                if data and self._allowed_during_probe(data):
                    self._transport.write(data)
                    if self._is_high_rate_command(cmd):
                        self._last_motion_tx = time.monotonic()
                    self._update_tx_diag(cmd, len(data))
                self._maybe_print_tx_diag()
            except queue.Empty:
                self._maybe_print_tx_diag()
            except Exception as exc:
                log_session("COMM", f"TX error: {exc}")
                print(f"TX error: {exc}")
                self._mark_comm_offline("TX error", exc)
                break

    def _maybe_send_host_heartbeat(self) -> None:
        """Send a lightweight online heartbeat without using the normal command queue."""
        now = time.monotonic()
        if now - self._last_heartbeat_tx < HOST_HEARTBEAT_INTERVAL_S:
            return
        binding = self.hand_binding
        if self.probing:
            # No timeout fallback after a restart, even if the OS reused the old COM number.
            boot = self._authorized_boot
            if not boot or not binding or (binding.device_id, binding.boot_id) != (boot.device_id, boot.boot_id):
                return
        if binding:
            if binding.topology not in (0, self._protocol_contract[2]):
                return
        elif self._state_reducer.fingerprint_contract is None and now < self._fingerprint_deadline:
            return
        if not self._transport.is_open or self.handshake_rejected or self.probe_cancelled:
            return
        if not self._protocol_compatible:
            self._transport.write(self._hello_frame)
            self._last_heartbeat_tx = now
            return
        if not self._heartbeat_enabled:
            return
        data = build_host_heartbeat_cmd()
        self._transport.write(data)
        self._last_heartbeat_tx = now
        self._update_tx_diag("host_heartbeat", len(data))

    def _encode_command(self, cmd: SendCmd) -> Optional[bytes]:
        if isinstance(cmd, tuple) and cmd and cmd[0] == 'hand_restart':
            return protocol_codec.build_hand_restart_cmd(cmd[1], cmd[2])
        if isinstance(cmd, tuple) and cmd and cmd[0] == 'maintenance_frame':
            return cmd[1]
        if isinstance(cmd, tuple) and len(cmd) == 4 and cmd[0] == "active_scope":
            return build_active_scope_cmd(cmd[1], cmd[2], bool(cmd[3]))
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "trust_multiturn":
            return build_trust_multiturn_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 5 and cmd[0] == "calib_load_limits":
            return build_calib_load_limits_cmd(
                cmd[1], cmd[2], cmd[3], cmd[4]
            )
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "calib_load_joint":
            return build_calib_load_joint_cmd(cmd[1])
        if cmd == "clear_calibration":
            return build_clear_calibration_cmd()
        if (
            isinstance(cmd, tuple) and len(cmd) == 2
            and cmd[0] == "clear_calibration_scope"
        ):
            return build_clear_calibration_scope_cmd(cmd[1])
        if (
            isinstance(cmd, tuple) and len(cmd) == 2
            and cmd[0] == "servo_rebase_zero"
        ):
            return build_servo_rebase_zero_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "motor_abs_zero":
            return build_motor_abs_zero_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 6 and cmd[0] == "motor_pos_abs":
            return build_motor_pos_abs_cmd(
                cmd[3], token=cmd[1], motor_mask=cmd[2], speed=cmd[4], acc=cmd[5])
        if isinstance(cmd, tuple) and len(cmd) == 7 and cmd[0] == "manual_tighten":
            return protocol_codec.build_manual_tighten_cmd(*cmd[1:])
        if isinstance(cmd, tuple) and len(cmd) == 3 and cmd[0] == "manual_torque_off":
            return protocol_codec.build_manual_torque_off_cmd(*cmd[1:])
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "motor_direct_release":
            return build_motor_direct_release_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 3 and cmd[0] == "manual_encoder_reference":
            return build_manual_encoder_reference_cmd(cmd[1], cmd[2])
        if cmd == "clear_manual_encoder_reference":
            return build_clear_manual_encoder_reference_cmd()
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "state_sync":
            return build_state_sync_request_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 3 and cmd[0] == "diagnostics_subscribe":
            return build_diagnostics_subscribe_cmd(int(cmd[1]), int(cmd[2]))
        if isinstance(cmd, tuple) and len(cmd) == 4 and cmd[0] == "manual_encoder_single":
            return build_manual_encoder_single_cmd(cmd[1], cmd[2], cmd[3])
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "pull_joint_into_workspace":
            return build_pull_joint_into_workspace_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "motor_pos_abs":
            return build_motor_pos_abs_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 3 and cmd[0] == "motor_pos_abs_one":
            return build_motor_pos_abs_one_cmd(cmd[1], cmd[2])
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "angle_live":
            return build_angle_cmd(cmd[1])
        if isinstance(cmd, tuple) and len(cmd) == 3 and cmd[0] == "angle_live_masked":
            return build_masked_angle_cmd(cmd[1], cmd[2])
        if isinstance(cmd, tuple) and len(cmd) == 2 and cmd[0] == "joint_target_run":
            # 目标角与负反馈所有权请求合为一次串口写入，避免只送达其中一条。
            return build_angle_cmd(cmd[1]) + build_run_feedback_cmd()
        if isinstance(cmd, tuple) and len(cmd) == 3 and cmd[0] == "joint_target_run_masked":
            return build_masked_angle_cmd(cmd[1], cmd[2]) + build_run_feedback_cmd()
        if cmd == "start":
            return build_start_cmd()
        if cmd == "run_feedback":
            return build_run_feedback_cmd()
        if cmd == 'control_release':
            return protocol_codec._build_command_frame(protocol_codec.CMD_CONTROL_RELEASE)
        if cmd == "stop":
            return build_stop_cmd()
        if cmd == "reset":
            return build_reset_cmd()
        if isinstance(cmd, HandModel):
            angles = cmd.target_angles
            if len(angles) != ENCODER_COUNT:
                return None
            return build_angle_cmd(list(angles))
        return None
