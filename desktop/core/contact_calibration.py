"""Shared optional calibration helpers.

职责：共用编码器映射、运动学修正、LM 和标定包读写。
禁止依赖：UI、通信协议或设备控制。
"""

from __future__ import annotations

import math
import struct
from functools import lru_cache

import numpy as np

from desktop.paths import CALIB_ACTIVE_SNAPSHOT_PATH

from .angle_mapping import get_spec
from .calibration_snapshot import CalibrationSnapshotStore, parse_mask, snapshot_write_transaction
from .kinematics import Kinematics, decompose_origin
from .tactile_geometry import SENSOR_LINKS, module_points

# 保留活动标定包的既有字段，供接触和视觉标定共用。
CONTACT_KEY = "contact_calibration"
ENCODER_MODULO = 16384

# 接触判定旋钮：点云最近点间隙在真接触时约 0.2–1.5 mm，margin 吸收离散化偏差。
CONTACT_MARGIN_M = 0.0008
CONTACT_SLOPE_M = 0.0004
SOLVE_ITERATIONS = 12

# finger 顺序 G0..G4 = 小指/无名指/中指/食指/拇指。
FINGER_JOINTS = ((0, 1, 2, 3), (4, 5, 6, 7), (8, 9, 10, 11),
                 (12, 13, 14, 15), (16, 17, 18, 19, 20))
CONTACT_LINKS = tuple(SENSOR_LINKS.values())
# 每关节 7 个参数：t3, α, β, k, b；数值差分步长。
_PARAM_COLUMNS = np.arange(21 * 7).reshape(21, 7)
_STEP_BY_COLUMN = np.array([1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-3])


CONTACT_FORCE_ON = 5
CONTACT_FORCE_OFF = 3
CONTACT_MATCH_MS = 25
CONTACT_GAP_MS = 150
_ALL_ENCODERS = (1 << 21) - 1


def _elapsed_ms(new, old):
    return ((new - old + 0x80000000) & 0xFFFFFFFF) - 0x80000000


def _f32(value):
    return struct.unpack("=f", struct.pack("=f", float(value)))[0]


def signed_counts(raw, manual_min, manual_max):
    """与 P4 signedDirectedCoordinateFromWindowStart 完全一致。"""
    if raw is None or manual_min is None or manual_max is None:
        return None
    try:
        span = (int(manual_max) - int(manual_min)) % ENCODER_MODULO
        if span <= 0 or span >= ENCODER_MODULO:
            return None
        forward = (int(raw) - int(manual_min)) % ENCODER_MODULO
    except (TypeError, ValueError):
        return None
    if forward <= span:
        return forward
    below = ENCODER_MODULO - forward
    above = forward - span
    return -below if below < above else forward


def initial_mappings(manual_min=None, manual_max=None):
    """Joint Calibration 基值：k = URDF span / Manual span, b = URDF min。"""
    mappings = []
    for joint in range(21):
        low, high = get_spec(joint).urdf_range_deg
        span = 4000
        if manual_min is not None and manual_max is not None:
            try:
                candidate = (int(manual_max[joint]) - int(manual_min[joint])) % ENCODER_MODULO
            except (TypeError, ValueError):
                candidate = 0
            if 0 < candidate < ENCODER_MODULO:
                span = candidate
        mappings.append({"k": (high - low) / span, "b": low})
    return mappings


def model_angles(counts, k, b):
    return np.asarray(counts, float) * np.asarray(k, float) + np.asarray(b, float)


def counts_from_snapshot(snapshot):
    """返回 (21 个 signed counts, 失败原因)；只读 P4 的 raw / Manual 端点。"""
    rows = snapshot.get("joints") or []
    if len(rows) != 21:
        return None, "joint data is incomplete"
    counts = []
    for row in rows:
        raw = row.get("raw")
        if raw is None:
            return None, "encoder raw data is not fresh"
        if not row.get("manual_valid"):
            return None, "a joint is missing Manual Min/Max"
        coordinate = signed_counts(raw, row.get("manual_min"), row.get("manual_max"))
        if coordinate is None:
            return None, "a joint's Manual Min/Max is invalid"
        counts.append(float(coordinate))
    return counts, None


@lru_cache(maxsize=1)
def _clouds():
    """Fixed surface geometry in each sensor link frame."""
    return tuple(np.column_stack((points, np.ones(len(points))))
                 for points in map(module_points, range(3)))


def _geometry_from_mappings(mappings):
    geometry = np.zeros((21, 7))
    geometry[:, 5] = [float(item["k"]) for item in mappings]
    geometry[:, 6] = [float(item["b"]) for item in mappings]
    return geometry


def _transforms(model, geometry, counts, link_names=CONTACT_LINKS):
    angles = model_angles(counts, geometry[:, 5], geometry[:, 6])
    origins = {}
    for joint, name in enumerate(model.names):
        translation = geometry[joint, :3]
        alpha, beta = geometry[joint, 3], geometry[joint, 4]
        if np.any(translation) or alpha or beta:
            origins[name] = model.correction_origin(
                name, translation, alpha, beta)
    return model.link_transforms(angles, origins, link_names)


def _module_distances(transforms, clouds, a, b):
    first = np.einsum("nij,mj->nmi", transforms[:, a, :3], clouds[a % 3])
    second = np.einsum("nij,mj->nmi", transforms[:, b, :3], clouds[b % 3])
    return np.linalg.norm(first[:, :, None, :] - second[:, None, :, :], axis=-1)


def _levenberg_marquardt(residual, x, steps, iterations):
    """Minimize measured residuals with damped steps, without parameter bounds."""
    r = residual(x)
    cost = float(r @ r)
    if not np.isfinite(cost):
        raise ValueError("invalid initial residual")
    damping = 1e-3
    used = 0
    for used in range(1, iterations + 1):
        jacobian = np.empty((len(r), len(x)))
        for column in range(len(x)):
            delta = steps[column]
            up = x.copy()
            up[column] += delta
            down = x.copy()
            down[column] -= delta
            jacobian[:, column] = (residual(up) - residual(down)) / (2.0 * delta)
        scale = np.maximum(np.linalg.norm(jacobian, axis=0), 1e-9)
        if not np.isfinite(scale).all():
            break
        scaled = jacobian / scale[None, :]
        improved = False
        step = np.zeros(len(x))
        for _attempt in range(6):
            rows = np.vstack([scaled, math.sqrt(damping) * np.eye(len(x))])
            rhs = np.concatenate([-r, np.zeros(len(x))])
            step_scaled = np.linalg.lstsq(rows, rhs, rcond=None)[0]
            step = step_scaled / scale
            trial = x + step
            if not np.isfinite(trial).all():
                damping *= 10.0
                continue
            trial_r = residual(trial)
            trial_cost = float(trial_r @ trial_r)
            if trial_cost < cost:
                x, r, cost = trial, trial_r, trial_cost
                damping = max(damping / 3.0, 1e-7)
                improved = True
                break
            damping *= 10.0
        if not improved or float(np.linalg.norm(step)) < 1e-10:
            break
    return x, used


def sensor_joint_paths(model):
    parents = {joint['child']: joint for joint in model.joints}
    paths = []
    for name in CONTACT_LINKS:
        path, link = [], model.link_index[name]
        while link in parents:
            joint = parents[link]
            if joint['index'] is not None:
                path.append(joint['index'])
            link = joint['parent']
        paths.append(tuple(path))
    return paths


def _solution(model, geometry, base):
    origins = {}
    for name, row in zip(model.names, geometry):
        if np.any(row[:5]):
            xyz, rpy = decompose_origin(model.correction_origin(name, row[:3], row[3], row[4]))
            origins[name] = {"xyz": list(xyz), "rpy": list(rpy)}
    return dict(names=list(model.names), params=geometry.tolist(), origins=origins,
                k=geometry[:, 5].tolist(), b=geometry[:, 6].tolist(),
                base_k=base[:, 5].tolist(), base_b=base[:, 6].tolist())


def relabel_lut(result, old_k, old_b, new_k, new_b):
    """k/b 变化时对 LUT 角度轴做仿射重标；counts<->motor 关系不变。"""
    if old_k <= 0 or not math.isfinite(old_k):
        raise ValueError("invalid old k")
    scale = new_k / old_k
    offset = new_b - scale * old_b
    updated = dict(result)
    updated["tendonLutAngleStartDeg"] = _f32(
        scale * float(result.get("tendonLutAngleStartDeg", 0.0)) + offset)
    updated["tendonLutAngleStepDeg"] = _f32(
        scale * float(result.get("tendonLutAngleStepDeg", 0.0)))
    updated["angleK"] = float(new_k)
    updated["angleB"] = float(new_b)
    updated["angleMin"] = float(new_b)
    span = int(result.get("manualSpanCounts", 0) or 0)
    if span > 0:
        updated["angleMax"] = _f32(new_k * span + new_b)
    return updated


def save_contact(snapshot_path, solution, *, device_id=None, endpoints=None):
    """Merge fitted joints into the shared optional calibration fields."""
    store = CalibrationSnapshotStore(snapshot_path)
    names = solution["names"]
    joints = solution.get("joints", range(len(names)))
    base_k = solution.get("base_k", solution["k"])
    base_b = solution.get("base_b", solution["b"])
    entries = {}
    for index in joints:
        name = names[index]
        k, b = float(solution["k"][index]), float(solution["b"][index])
        origin = solution["origins"].get(name) or {}
        if not np.isfinite([k, b, *origin.get("xyz", ()), *origin.get("rpy", ())]).all():
            raise ValueError(f"Non-finite optional calibration for {name}")
        entries[name] = dict(k=k, b=b, base_k=float(base_k[index]), base_b=float(base_b[index]), **origin)
    with snapshot_write_transaction():
        bundle = store.load()
        if device_id is not None and bundle.get("device_id") != device_id:
            raise ValueError("Active calibration belongs to a different P4")
        if endpoints is not None:
            valid = parse_mask(bundle.get("manual_reference_valid_bitmap"))
            low = bundle["manual_reference_min_raw"]
            high = bundle["manual_reference_max_raw"]
            if any(not valid & (1 << j) or (low[j], high[j]) != (endpoints[0][j], endpoints[1][j])
                   for j in joints):
                raise ValueError("Active calibration Manual Min/Max does not match this recording")
        bundle[CONTACT_KEY] = (bundle.get(CONTACT_KEY) or {}) | entries
        store.activate(bundle)


def clear_contact(snapshot_path):
    store = CalibrationSnapshotStore(snapshot_path)
    with snapshot_write_transaction():
        if not store.exists():
            return
        bundle = store.load()
        if bundle.pop(CONTACT_KEY, None) is not None:
            store.activate(bundle)


def contact_mappings(payload):
    """Motor Calibration 用：{urdf_joint_name: (k, b)}。"""
    return {name: (float(item["k"]), float(item["b"]))
            for name, item in (payload.get(CONTACT_KEY) or {}).items()}


def active_origins():
    """Hand 页用：从活动标定包读几何修正；没有就返回空。"""
    try:
        bundle = CalibrationSnapshotStore(CALIB_ACTIVE_SNAPSHOT_PATH).load()
    except (OSError, ValueError):
        return {}
    return {name: {"xyz": item["xyz"], "rpy": item["rpy"]}
            for name, item in (bundle.get(CONTACT_KEY) or {}).items()
            if "xyz" in item and "rpy" in item}
