"""dependencies.py - host 标定的 AA 依赖解析。

职责：解析单腱关节所需的 AA 结果，并判断 host 快照结果是否仍可用。
线程：标定工作线程与快照读取路径调用；不创建线程。
输入：关节掩码、host 标定快照、当前 HandModel 与 URDF 配置 CRC。
输出：缺失 AA 掩码及校验后的完整 AA 标定结果。
状态所有权：只读取输入快照与设备状态；不写入快照、硬件或控制器。
禁止依赖：禁止串口收发、运动命令、UI 控件或 P4 执行细节。

Single-tendon joints use the finger's AA as a reference. The host rebuilds
the complete result, including ``manualSpanCounts``, from Manual and Auto.
"""
from __future__ import annotations

from copy import deepcopy

from ..calibration_snapshot import auto_result, joint_calib_result_has_valid_tendon_lut
from ..protocol import ENCODER_COUNT
from .config import finger_aa_joint
from .math import forward_encoder_delta, manual_entry_crc


def _joint_mask_bits(joint_mask: int):
    mask = int(joint_mask) & ((1 << ENCODER_COUNT) - 1)
    return [joint for joint in range(ENCODER_COUNT) if mask & (1 << joint)]


def required_aa_joint_mask(joint_mask: int) -> int:
    """AA joints needed by selected single-tendon joints but not selected themselves."""
    selected = int(joint_mask) & ((1 << ENCODER_COUNT) - 1)
    required = 0
    for joint in _joint_mask_bits(selected):
        aa = finger_aa_joint(joint)
        if aa is not None and not selected & (1 << aa):
            required |= 1 << aa
    return required


def usable_snapshot_aa_result(
    snapshot, joint: int, state, urdf_config_crc: int,
) -> dict | None:
    """Return a complete, still-compatible AA result from the host snapshot.

    The result is rejected unless it belongs to the current hand/model, was not
    invalidated afterwards, and its manual-reference span/CRC still matches the
    endpoints currently loaded on the device.
    """
    if not isinstance(snapshot, dict):
        return None
    joint = int(joint)
    try:
        result = auto_result(snapshot, joint)
    except (KeyError, IndexError, TypeError, ValueError, OverflowError):
        return None
    if not joint_calib_result_has_valid_tendon_lut(result, joint):
        return None
    if result["urdfConfigCrc"] != urdf_config_crc:
        return None

    # Identity guard: never reuse a result from another hand/model generation.
    state_device = ""
    if bool(state.has_product_fingerprint):
        state_device = str((getattr(state, "product_fingerprint", {}) or {}).get("device_id", ""))
    if state_device and state_device != snapshot["identity"].get("device_id"):
        return None

    # Manual endpoints must still describe the same reference.
    if not int(state.manual_reference_valid_bitmap) & (1 << joint):
        return None
    try:
        low = int(state.manual_reference_min_raw[joint])
        high = int(state.manual_reference_max_raw[joint])
    except (AttributeError, IndexError, TypeError, ValueError):
        return None
    expected_crc = manual_entry_crc(joint, {"minRaw": low, "maxRaw": high})
    if int(result.get("manualReferenceCrc", 0) or 0) != expected_crc:
        return None
    expected_span = forward_encoder_delta(low, high)
    if not 0 < expected_span < 16384:
        return None
    if int(result.get("manualSpanCounts", 0) or 0) != expected_span:
        return None
    return deepcopy(result)


def missing_aa_joint_mask(
    joint_mask: int, snapshot, state, urdf_config_crc: int,
) -> int:
    """AA dependencies without a usable full host result (need re-calibration)."""
    missing = 0
    for aa in _joint_mask_bits(required_aa_joint_mask(joint_mask)):
        if usable_snapshot_aa_result(snapshot, aa, state, urdf_config_crc) is None:
            missing |= 1 << aa
    return missing
