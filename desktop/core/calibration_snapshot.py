"""One V8 calibration file. Firmware arrays only exist at the device boundary.

职责：按手指替换、按关节保存、校验并原子更新本机标定。
禁止依赖：不导入 UI，不直接访问串口或控制器。
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import threading
from datetime import datetime
from functools import lru_cache
from pathlib import Path
from uuid import uuid4

from desktop import paths
from .host_calibration.config import joint_motors
from .motor_mapping import MOTOR_TO_JOINT_INDEX
from .protocol import (ENCODER_COUNT, HAND_PROFILE, MOTOR_COUNT, TENDON_LUT_MAX_SAMPLES,
                       build_calib_load_joint_cmd, manual_encoder_reference_entry_crc, tendon_lut_field)
from .robot_model import mapping, source

CALIBRATION_SNAPSHOT_SCHEMA_VERSION = 8
_LOCK = threading.RLock()
_FINGER = tuple(row['urdf_joint_name'].split('_', 1)[0] for row in mapping()['joints'])
_JOINTS = {f'J{j:02d}': j for j in range(ENCODER_COUNT)}
_MOTORS = {f'M{m:02d}': m for m in range(MOTOR_COUNT)}
_FP_KEYS = ('schema_version', 'feedback_mapping_version', 'manual_scaled_mapping_version',
            'control_model_crc', 'visual_model_crc', 'hardware_map_crc')


class CalibrationSnapshotError(ValueError):
    """Invalid calibration data, incompatible model or stale preview."""


def snapshot_write_transaction():
    return _LOCK


def parse_mask(value):
    return int(value, 0) if isinstance(value, str) else int(value or 0)


def motor_mask_for_joint_mask(joint_mask):
    return sum(1 << m for m, j in enumerate(MOTOR_TO_JOINT_INDEX) if joint_mask & (1 << j))


def joint_mask_for_motor_mask(motor_mask):
    return sum(1 << j for j in {j for m, j in enumerate(MOTOR_TO_JOINT_INDEX) if motor_mask & (1 << m)})


def _require(ok, message):
    if not ok:
        raise CalibrationSnapshotError(message)


@lru_cache(maxsize=1)
def _model():
    from .angle_mapping import urdf_manual_scaled_mapping_metadata
    spec = json.loads(paths.PRODUCT_FINGERPRINT_PATH.read_text(encoding='utf-8'))
    fp = {k: int(spec[k], 16) if k.endswith('_crc') else spec[k] for k in _FP_KEYS}
    return dict(hand_profile=HAND_PROFILE, urdf_repo_path=source()['source_urdf_path'],
                urdf_config_crc=urdf_manual_scaled_mapping_metadata()[1], product_fingerprint=fp)


def _identity(current):
    model = _model()
    fp = current.get('product_fingerprint', {})
    return dict(model, device_id=current.get('device_id', ''),
                urdf_repo_path=current.get('urdf_repo_path', model['urdf_repo_path']),
                product_fingerprint={k: fp.get(k, model['product_fingerprint'][k]) for k in _FP_KEYS})


def validate_identity(bundle, current_identity):
    saved = bundle['identity']
    expected = _identity(current_identity)
    _require(saved.get('device_id') == expected['device_id'] and saved.get('urdf_repo_path') == expected['urdf_repo_path'],
             'Calibration device or URDF identity mismatch')
    _require(saved == expected, 'Calibration model or feedback contract mismatch')


def empty_snapshot(identity=None):
    return dict(schema_version=CALIBRATION_SNAPSHOT_SCHEMA_VERSION,
                identity=_identity(identity or {}), fingers={}, anchors={})


def get_joint(bundle, j, create=False):
    fingers, finger, key = bundle['fingers'], _FINGER[j], f'J{j:02d}'
    if create:
        return fingers.setdefault(finger, {}).setdefault(key, {})
    return fingers.get(finger, {}).get(key, {})


def manual_fields(bundle):
    mask, mins, maxs = 0, [0] * ENCODER_COUNT, [0] * ENCODER_COUNT
    for j in range(ENCODER_COUNT):
        pair = get_joint(bundle, j).get('manual')
        if pair:
            mask |= 1 << j
            mins[j], maxs[j] = pair['min_raw'], pair['max_raw']
    return mask, mins, maxs


def auto_mask(bundle):
    return sum(1 << j for j in range(ENCODER_COUNT) if get_joint(bundle, j).get('auto'))


def multiturn_anchor_fields(bundle):
    mask, values = 0, [0] * MOTOR_COUNT
    for key, value in bundle['anchors'].items():
        motor = _MOTORS[key]
        mask |= 1 << motor
        values[motor] = value
    return mask, values, [x % 4096 for x in values]


def joint_calib_result_has_valid_tendon_lut(item, joint_idx):
    if not isinstance(item, dict) or not item.get('success') or not tendon_lut_field(item, 'tendonLutValid'):
        return False
    motors = list(joint_motors(joint_idx))
    count = tendon_lut_field(item, 'tendonLutCount')
    rows = tendon_lut_field(item, 'tendonLutMotorAbs')
    return (bool(motors) and type(count) is int and 2 <= count <= TENDON_LUT_MAX_SAMPLES
            and tendon_lut_field(item, 'tendonLutMotor') == (motors + [255])[:2]
            and isinstance(rows, list) and len(rows) >= len(motors)
            and all(isinstance(row, list) and len(row) >= count for row in rows[:len(motors)]))


def joint_calib_result_tendon_lut_abs_ranges(item, joint_idx):
    if not joint_calib_result_has_valid_tendon_lut(item, joint_idx):
        return []
    count = tendon_lut_field(item, 'tendonLutCount')
    rows = tendon_lut_field(item, 'tendonLutMotorAbs')
    return [(m, min(row[:count]), max(row[:count])) for m, row in zip(joint_motors(joint_idx), rows)]


def pack_auto(j, result):
    _require(joint_calib_result_has_valid_tendon_lut(result, j), f'J{j:02d}: invalid tendon LUT')
    count = result['tendonLutCount']
    return dict(min_raw=result['autoMinRaw'], max_raw=result['autoMaxRaw'],
                k=result['angleK'], b=result['angleB'], manual_crc=result['manualReferenceCrc'],
                step_deg=result['tendonLutAngleStepDeg'],
                lut={f'M{m:02d}': row[:count] for m, row in zip(joint_motors(j), result['tendonLutMotorAbs'])})


def auto_result(bundle, j):
    """Expand one stored joint for the existing host math and P4 packet builder."""
    from .angle_mapping import get_spec
    from .host_calibration.math import encoder_trajectory, f32
    entry = get_joint(bundle, j)
    auto = entry.get('auto')
    if not auto:
        return None
    pair = entry['manual']
    span = (pair['max_raw'] - pair['min_raw']) % 16384
    trajectory = encoder_trajectory(auto['min_raw'], auto['max_raw'])
    _require(trajectory, f'J{j:02d}: invalid Auto span')
    motors = list(joint_motors(j))
    rows = [auto['lut'][f'M{m:02d}'] for m in motors]
    k, b = auto['k'], auto['b']
    # The nominal endpoint was stored as the URDF float, not rounded twice via k.
    low, high = map(f32, get_spec(j).urdf_range_deg)
    nominal = b == low and k == f32(f32(high - low) / span)
    return dict(trajectory, joint=j, success=True, scaled=True, mappingVersion=5,
                urdfConfigCrc=bundle['identity']['urdf_config_crc'], manualReferenceCrc=auto['manual_crc'],
                manualSpanCounts=span, autoSpanCounts=trajectory['encoderSpan'],
                autoMinRaw=auto['min_raw'], autoMaxRaw=auto['max_raw'],
                angleK=k, angleB=b, angleMin=b, angleMax=high if nominal else f32(k * span + b),
                tendonLutAngleStartDeg=f32(b), tendonLutAngleStepDeg=auto['step_deg'],
                tendonLutValid=True, tendonLutCount=len(rows[0]), tendonLutMotor=(motors + [255])[:2],
                tendonLutMotorAbs=(rows + [[]])[:2])


def auto_limits(result, margins):
    from .host_calibration.math import tendon_motor_abs_limits
    motors = joint_motors(result['joint'])
    release, tight, dual = margins
    if len(motors) == 2:
        release = tight = dual
    return {m: tendon_motor_abs_limits(result, i, m, release, tight) for i, m in enumerate(motors)}


def snapshot_sha256(payload):
    body = {k: v for k, v in payload.items() if k != 'integrity'}
    encoded = json.dumps(body, sort_keys=True, separators=(',', ':'), allow_nan=False, ensure_ascii=False)
    return hashlib.sha256(encoded.encode()).hexdigest()


def seal_snapshot(payload):
    return dict(payload, integrity=snapshot_sha256(payload))


def _abs(value):
    return type(value) is int and -30715 <= value <= 30715


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def _blank(value):
    return value is None or value == '' or value == {} or value == []


def _joint_entry(key, entry, *, importing=False):
    """Missing groups mean absent, never a request to reuse the old values."""
    fields = {'manual': ('min_raw', 'max_raw'), 'kinematics': ('k', 'b', 'xyz', 'rpy'),
              'auto': ('min_raw', 'max_raw', 'k', 'b', 'manual_crc', 'step_deg', 'lut')}
    _require(isinstance(entry, dict) and entry.keys() <= fields.keys(), f'{key}: invalid joint fields')
    clean = {}
    for group, required in fields.items():
        data = entry.get(group)
        if _blank(data):
            continue
        _require(isinstance(data, dict) and data.keys() <= set(required), f'{key}: invalid {group} fields')
        if any(_blank(data.get(k)) for k in required):
            _require(importing, f'{key}: incomplete {group}')
            continue
        if group != 'kinematics':
            lo, hi = data['min_raw'], data['max_raw']
            _require(all(type(x) is int and 0 <= x < 16384 for x in (lo, hi)) and lo != hi,
                     f'{key}: invalid {group} endpoints')
        if group != 'manual':
            _require(_finite(data['k']) and _finite(data['b']) and data['k'] > 0,
                     f'{key}: invalid {group} mapping')
        if group == 'kinematics':
            _require(all(isinstance(v, list) and len(v) == 3 and all(map(_finite, v))
                         for v in (data['xyz'], data['rpy'])), f'{key}: invalid xyz/rpy')
        if group == 'auto':
            expected = {f'M{m:02d}' for m in joint_motors(_JOINTS[key])}
            lut = data['lut']
            _require(isinstance(lut, dict) and lut.keys() <= expected, f'{key}: wrong LUT motor')
            if importing and (not clean.get('manual') or any(_blank(lut.get(m)) for m in expected)):
                continue
            _require('manual' in clean and lut.keys() == expected and _finite(data['step_deg'])
                     and data['step_deg'] > 0 and type(data['manual_crc']) is int
                     and all(isinstance(row, list) and 2 <= len(row) <= TENDON_LUT_MAX_SAMPLES
                             and all(map(_abs, row)) for row in lut.values())
                     and len({len(row) for row in lut.values()}) == 1, f'{key}: invalid tendon LUT')
        clean[group] = data
    return clean


def validate_snapshot(payload, *, importing=False):
    _require(isinstance(payload, dict) and payload.get('schema_version') == CALIBRATION_SNAPSHOT_SCHEMA_VERSION,
             'Expected a V8 calibration file')
    if importing and _blank(payload.get('anchors')):
        _require(payload.get('integrity') == snapshot_sha256(payload), 'Calibration SHA-256 mismatch')
        payload = seal_snapshot(dict(payload, anchors={}))
    _require(payload.keys() == {'schema_version', 'identity', 'fingers', 'anchors', 'integrity'}
             and all(isinstance(payload.get(k), dict) for k in ('identity', 'fingers', 'anchors')),
             'Invalid V8 calibration fields')
    _require(payload['integrity'] == snapshot_sha256(payload), 'Calibration SHA-256 mismatch')
    fingers = {}
    for name, joints in payload['fingers'].items():
        _require(name in _FINGER and isinstance(joints, dict), f'Invalid finger: {name}')
        for key, entry in joints.items():
            _require(key in _JOINTS and _FINGER[_JOINTS[key]] == name, f'{key}: wrong finger')
            if importing and _blank(entry):
                continue
            clean = _joint_entry(key, entry, importing=importing)
            if clean:
                fingers.setdefault(name, {})[key] = clean
    anchors = {k: v for k, v in payload['anchors'].items() if not (importing and _blank(v))}
    _require(anchors.keys() <= _MOTORS.keys() and all(map(_abs, anchors.values())), 'Invalid multi-turn anchors')
    if importing:
        return seal_snapshot(dict(payload, fingers=fingers, anchors=anchors))
    _require(fingers == payload['fingers'], 'Empty calibration entry')
    return payload


def validate_snapshot_for_load(payload, *, mapping_metadata=None):
    """Validate every binding and packet before writing *any* device state."""
    from .angle_mapping import get_spec
    try:
        validate_snapshot(payload)
        identity = payload['identity']
        version, crc = mapping_metadata or (5, _model()['urdf_config_crc'])
        _require(version == 5 and identity['urdf_config_crc'] == crc and identity['hand_profile'] == HAND_PROFILE,
                 'Calibration model or URDF mismatch')
        mask, mins, maxs = manual_fields(payload)
        _require(mask, 'No valid Manual endpoints')
        for j in range(ENCODER_COUNT):
            if not mask & (1 << j):
                continue
            _require(0 < (maxs[j] - mins[j]) % 16384 < 8192, f'J{j:02d}: invalid Manual span')
            result = auto_result(payload, j)
            if result is None:
                continue
            _require(result['manualReferenceCrc'] == manual_encoder_reference_entry_crc(j, mins[j], maxs[j]),
                     f'J{j:02d}: Manual CRC mismatch')
            low, high = get_spec(j).urdf_range_deg
            ratio = result['angleK'] * result['manualSpanCounts'] / (high - low)
            _require(.9 <= ratio <= 1.1 and abs(result['angleMin'] - low) <= 5
                     and abs(result['angleMax'] - high) <= 5, f'J{j:02d}: angle mapping mismatch')
            build_calib_load_joint_cmd(result)
    except (KeyError, ValueError, TypeError, OverflowError) as exc:
        return str(exc)
    return None


def read_snapshot(path):
    with _LOCK:
        try:
            return validate_snapshot(json.loads(Path(path).read_bytes()))
        except (OSError, ValueError, TypeError, OverflowError) as exc:
            raise CalibrationSnapshotError(f'Cannot read calibration: {exc}') from exc


def _path(path):
    if path is None or (Path(path).parent == paths.DATA_DIR and re.fullmatch(r'calibration_\d{8}_\d{4}\.json', Path(path).name)):
        return paths.active_calibration_path()
    return Path(path)


def atomic_write_snapshot(path, payload, *, backup=True):
    with _LOCK:
        target = _path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        stamped = target.with_name(paths.calibration_filename()) if backup and _path(None) == target else target
        temp = target.with_name(f'.{target.name}.{uuid4().hex}.tmp')
        try:
            with temp.open('x', encoding='utf-8', newline='\n') as out:
                json.dump(seal_snapshot(payload), out, ensure_ascii=False, allow_nan=False, indent=2)
                out.write('\n')
                out.flush()
                os.fsync(out.fileno())
            saved = read_snapshot(temp)
            if backup and target.exists():
                folder = target.parent / 'backups'
                folder.mkdir(exist_ok=True)
                old = folder / datetime.now().strftime('calibration_%Y%m%d_%H%M%S_%f.json')
                with old.open('xb') as dst, target.open('rb') as src:
                    shutil.copyfileobj(src, dst)
                    dst.flush()
                    os.fsync(dst.fileno())
                if stamped != target:
                    target.rename(stamped)
            try:
                os.replace(temp, stamped)
            except OSError:
                if stamped != target and stamped.exists():
                    stamped.rename(target)
                raise
            return saved
        finally:
            temp.unlink(missing_ok=True)


def _drop_anchors(bundle, motor_mask):
    for m, index in _MOTORS.items():
        if motor_mask & (1 << index):
            bundle['anchors'].pop(m, None)


def _trim(bundle):
    for finger, entries in list(bundle['fingers'].items()):
        for key in list(entries):
            if not entries[key]:
                del entries[key]
        if not entries:
            del bundle['fingers'][finger]


def invalidate_calibration_snapshot_scope(path, *, motor_mask, joint_mask, reason, identity=None):
    with _LOCK:
        path = _path(path)
        if not path.exists():
            return 'No calibration snapshot'
        bundle = read_snapshot(path)
        if identity is not None:
            validate_identity(bundle, identity)
        for j in range(ENCODER_COUNT):
            if joint_mask & (1 << j):
                get_joint(bundle, j).pop('auto', None)
        _drop_anchors(bundle, motor_mask)
        _trim(bundle)
        if snapshot_sha256(bundle) == bundle['integrity']:
            return 'Scope already invalid; snapshot not rewritten'
        atomic_write_snapshot(path, bundle)
        return f'{reason}: Auto and anchors invalidated; Manual endpoints preserved'


def invalidate_snapshot_multiturn_anchors(path, *, motor_mask, reason):
    with _LOCK:
        path = _path(path)
        if not path.exists():
            return None
        bundle = read_snapshot(path)
        _drop_anchors(bundle, motor_mask)
        return atomic_write_snapshot(path, bundle) if snapshot_sha256(bundle) != bundle['integrity'] else bundle


def update_manual_snapshot(path, *, valid_mask, min_raw, max_raw, identity=None, updated_joint_mask=None):
    _require(len(min_raw) == len(max_raw) == ENCODER_COUNT, 'Expected 21 Manual pairs')
    scope = (1 << ENCODER_COUNT) - 1 if updated_joint_mask is None else updated_joint_mask
    _require(type(scope) is int and 0 < scope < 1 << ENCODER_COUNT, 'Invalid Manual update scope')
    with _LOCK:
        store = CalibrationSnapshotStore(path)
        bundle = store.current(identity)
        for j in range(ENCODER_COUNT):
            if not scope & (1 << j):
                continue
            pair = dict(min_raw=int(min_raw[j]), max_raw=int(max_raw[j])) if valid_mask & (1 << j) else None
            if pair and pair['min_raw'] == pair['max_raw'] == 0:
                pair = None
            entry = get_joint(bundle, j, create=True)
            if pair != entry.get('manual'):
                entry.clear()
                _drop_anchors(bundle, motor_mask_for_joint_mask(1 << j))
                if pair:
                    entry['manual'] = pair
        _trim(bundle)
        return atomic_write_snapshot(store.path, bundle)


def _baseline(bundle):
    return snapshot_sha256({k: bundle[k] for k in ('identity', 'fingers')})


def _range(keys):
    return keys[0] if len(keys) == 1 else f'{keys[0]}–{keys[-1][1:]}'


class CalibrationSnapshotStore:
    """One locked read-modify-write path for calibration and module replacement."""
    def __init__(self, path=None):
        self._path = path

    @property
    def path(self):
        return _path(self._path)

    def exists(self):
        return self.path.exists()

    def load(self):
        with _LOCK:
            return read_snapshot(self.path)

    def inspect(self, path):
        return read_snapshot(path)

    def current(self, identity=None):
        if not self.exists():
            return empty_snapshot(identity)
        bundle = self.load()
        if identity:
            validate_identity(bundle, identity)
        return bundle

    def merge_calibration(self, joint, result, manual, identity):
        with _LOCK:
            bundle = self.current(identity)
            entry = get_joint(bundle, joint, create=True)
            pair = dict(min_raw=int(manual[0]), max_raw=int(manual[1]))
            _require(entry.get('manual', pair) == pair, 'Manual endpoints changed during calibration')
            entry.update(manual=pair, auto=pack_auto(joint, result))
            error = validate_snapshot_for_load(seal_snapshot(bundle))
            if error:
                raise CalibrationSnapshotError(error)
            return atomic_write_snapshot(self.path, bundle)

    def preview(self, content, identity=None):
        incoming = validate_snapshot(json.loads(content), importing=True)
        src = incoming['identity']
        device = src.get('device_id', '')
        _require(isinstance(device, str) and re.fullmatch('[0-9A-F]{16}', device) and int(device, 16),
                 'Missing or invalid source device ID')
        _require(src == dict(_model(), device_id=device), 'Incompatible calibration model or mapping')
        error = validate_snapshot_for_load(incoming)
        if error:
            raise CalibrationSnapshotError(error)
        with _LOCK:
            current = self.current(identity or (src if not self.exists() else None))
        _require(dict(current['identity'], device_id=device) == src, 'Incompatible target model or mapping')
        names = incoming['fingers']
        keys = [k for k, j in _JOINTS.items() if _FINGER[j] in names]
        mask = sum(1 << _JOINTS[k] for k in keys)
        motors = [k for k, m in _MOTORS.items() if mask & (1 << MOTOR_TO_JOINT_INDEX[m])]
        if len(names) == 1:
            label = f'{next(iter(names)).title()} · {_range(keys)} · {_range(motors)}'
        elif len(keys) == ENCODER_COUNT:
            label = 'All fingers · 21 joints · 27 motors'
        else:
            label = ', '.join(f.title() for f in names) + f' · {len(keys)} joints · {len(motors)} motors'
        clear = []
        for group in ('manual', 'auto', 'kinematics'):
            removed = [k for k in keys if group in get_joint(current, _JOINTS[k])
                       and group not in get_joint(incoming, _JOINTS[k])]
            if removed:
                clear.append(group.title() + (' ' + ', '.join(removed) if removed != keys else ''))
        if any(k in current['anchors'] and k not in incoming['anchors'] for k in motors):
            clear.append('Anchors')
        return dict(payload=incoming, replace=label, clear=' · '.join(clear), joint_mask=mask,
                    baseline=_baseline(current))

    def replace_fingers(self, preview, identity=None):
        incoming = validate_snapshot(preview['payload'])
        with _LOCK:
            bundle = self.current(identity or (incoming['identity'] if not self.exists() else None))
            _require(_baseline(bundle) == preview['baseline'], 'Calibration changed. Select the file again.')
            # Replace whole fingers, never update a joint's fields from two modules.
            bundle['fingers'].update(incoming['fingers'])
            motors = motor_mask_for_joint_mask(preview['joint_mask'])
            _drop_anchors(bundle, motors)
            bundle['anchors'].update({k: v for k, v in incoming['anchors'].items() if motors & (1 << _MOTORS[k])})
            return atomic_write_snapshot(self.path, bundle)
