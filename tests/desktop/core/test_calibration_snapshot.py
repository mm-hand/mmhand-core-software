"""V8: scoped writes never mix modules, even if two encoders have identical endpoints."""
import json
import math
from types import SimpleNamespace

import pytest

from desktop import paths
from desktop.core import calibration_snapshot as cs
from desktop.core.angle_mapping import get_spec
from desktop.core.device_state_store import BundleMultiTurnStore
from desktop.core.host_calibration.config import joint_motors
from desktop.core.host_calibration.math import build_calibration_result, tendon_lut_sample_angle
from desktop.core.protocol import build_calib_load_joint_cmd

DEVICE = {'device_id': '0000123456789ABC'}
DONOR = {'device_id': '0000123456789ABD'}
FIT = dict(k=.012, b=-10., xyz=[.02, .05, .01], rpy=[0., -.1, 0.])


def result(j):
    low, high = get_spec(j).urdf_range_deg
    io = SimpleNamespace(manual_reference=lambda _: dict(valid=True, minRaw=100, maxRaw=5000),
                         urdf_limits=lambda _: (low, high),
                         urdf_config_crc=lambda: cs.empty_snapshot()['identity']['urdf_config_crc'])
    item = build_calibration_result(io, j, 150, 0, 4950, 1300, 1800, 4600)
    motors = list(joint_motors(j))
    count = math.ceil((high - low) / 5 - .0002) + 1
    item.update(tendonLutCount=count, tendonLutValid=True, tendonLutAngleStartDeg=item['angleB'],
                tendonLutAngleStepDeg=5., tendonLutMotor=(motors + [255])[:2],
                tendonLutMotorAbs=[[1000 + 37 * i for i in range(24)], [3000 - 33 * i for i in range(24)]])
    return item


def bundle(*joints, auto=(), identity=DEVICE):
    data = cs.empty_snapshot(identity)
    for j in joints:
        entry = cs.get_joint(data, j, create=True)
        entry['manual'] = dict(min_raw=100, max_raw=5000)
        if j in auto:
            entry['auto'] = cs.pack_auto(j, result(j))
            for m in joint_motors(j):
                data['anchors'][f'M{m:02d}'] = 8192 + m
    return data


def two_finger_snapshot(path):
    return cs.atomic_write_snapshot(path, bundle(*range(21), auto=(11, 15)))


def upload(data):
    return json.dumps(cs.seal_snapshot(data)).encode()


@pytest.mark.parametrize('j', [0, 3, 12, 13, 20])
def test_reload_preserves_device_mapping_and_effective_lut(j):
    data = cs.seal_snapshot(bundle(j, auto=[j]))
    assert cs.validate_snapshot_for_load(data) is None
    restored = cs.auto_result(data, j)
    original = result(j)
    # Only the three historical servo diagnostics are not restored.
    for key in ('startServoAbs', 'tightServoAbs', 'zeroServoAbs'):
        original[key] = 0
        assert key not in restored
    if len(joint_motors(j)) == 1:
        original['tendonLutMotorAbs'][1] = []
    assert build_calib_load_joint_cmd(original) == build_calib_load_joint_cmd(restored)
    assert cs.auto_limits(original, (250, 350, 150)) == cs.auto_limits(restored, (250, 350, 150))
    for i in range(original['tendonLutCount']):
        assert tendon_lut_sample_angle(restored, i) == pytest.approx(tendon_lut_sample_angle(original, i), abs=1e-5)
    assert cs.joint_calib_result_tendon_lut_abs_ranges(restored, j) == cs.joint_calib_result_tendon_lut_abs_ranges(original, j)


@pytest.mark.parametrize('action', ['unchanged', 'changed', 'clear', 'release'])
def test_manual_scope_and_release_preserve_other_fingers(tmp_path, action):
    path = tmp_path / 'hand.json'
    before = two_finger_snapshot(path)
    if action == 'release':
        cs.invalidate_calibration_snapshot_scope(path, motor_mask=1 << 19, joint_mask=1 << 15, reason='manual_prepare')
    else:
        cs.update_manual_snapshot(path, valid_mask=0 if action == 'clear' else 1 << 15,
                                  min_raw=[100] * 21, max_raw=[5100 if action == 'changed' else 5000] * 21,
                                  updated_joint_mask=1 << 15)
    after = cs.read_snapshot(path)
    assert after['fingers']['middle'] == before['fingers']['middle']
    assert after['anchors']['M14'] == before['anchors']['M14']
    assert ('auto' in cs.get_joint(after, 15)) == (action == 'unchanged')
    assert ('M19' in after['anchors']) == (action == 'unchanged')
    assert ('manual' in cs.get_joint(after, 15)) == (action != 'clear')


def test_manual_clear_all_and_partial_automatic_commit(tmp_path):
    store = cs.CalibrationSnapshotStore(tmp_path / 'test.json')
    before = two_finger_snapshot(store.path)
    saved = store.merge_calibration(12, result(12), (100, 5000), DEVICE)
    assert cs.get_joint(saved, 11) == cs.get_joint(before, 11)
    assert cs.auto_mask(saved) == sum(1 << j for j in (11, 12, 15))
    with pytest.raises(cs.CalibrationSnapshotError, match='identity mismatch'):
        store.merge_calibration(12, result(12), (100, 5000), DONOR)
    assert store.load() == saved
    cs.update_manual_snapshot(store.path, valid_mask=0, min_raw=[0] * 21, max_raw=[0] * 21)
    assert store.load()['fingers'] == {} and store.load()['anchors'] == {}


def test_import_whole_finger_removes_every_old_parameter_even_with_same_manual(tmp_path):
    store = cs.CalibrationSnapshotStore(tmp_path / 'hand.json')
    before = bundle(0, 12, 13, 14, 15, auto=[0, 12, 13, 14, 15])
    cs.get_joint(before, 12)['kinematics'] = FIT
    cs.atomic_write_snapshot(store.path, before)
    donor = bundle(12, 13, identity=DONOR)
    cs.get_joint(donor, 12).update(kinematics=dict(FIT, rpy=None), auto=None)
    cs.get_joint(donor, 13)['manual'] = dict(min_raw=0, max_raw=900)
    donor['anchors'] = {'M00': 77, 'M17': 0}
    preview = store.preview(upload(donor), DEVICE)
    assert preview['replace'] == 'Index · J12–15 · M15–19'
    assert preview['joint_mask'] == 0xF000
    assert all(label in preview['clear'] for label in ('Auto', 'Kinematics', 'Anchors', 'J14', 'J15'))
    saved = store.replace_fingers(preview, DEVICE)
    assert saved == store.load()
    assert saved['identity'] == before['identity']
    assert saved['fingers']['little'] == before['fingers']['little']
    assert saved['fingers']['index'] == {'J12': {'manual': {'min_raw': 100, 'max_raw': 5000}},
                                         'J13': {'manual': {'min_raw': 0, 'max_raw': 900}}}
    assert saved['anchors'] == {'M00': 8192, 'M01': 8193, 'M17': 0}
    assert cs.auto_mask(saved) == 1
    assert cs.validate_snapshot_for_load(saved) is None


@pytest.mark.parametrize('joints', [(20,), (8, 12), (0, 4, 8, 12, 16)])
def test_sparse_fingers_replace_full_scope(tmp_path, joints):
    store = cs.CalibrationSnapshotStore(tmp_path / 'hand.json')
    before = cs.atomic_write_snapshot(store.path, bundle(*range(21), auto=range(21)))
    new = bundle(*joints, auto=joints, identity=DONOR)
    preview = store.preview(upload(new))
    saved = store.replace_fingers(preview)
    assert saved['identity'] == before['identity']
    assert saved['fingers'] == before['fingers'] | new['fingers']
    assert ('All fingers' in preview['replace']) == (len(joints) == 5)
    for motor, joint in enumerate(cs.MOTOR_TO_JOINT_INDEX):
        if preview['joint_mask'] & (1 << joint):
            assert (f'M{motor:02d}' in saved['anchors']) == (joint in joints)


def test_missing_lut_column_drops_auto_and_does_not_borrow_it(tmp_path):
    store = cs.CalibrationSnapshotStore(tmp_path / 'hand.json')
    data = bundle(12, auto=[12])
    cs.atomic_write_snapshot(store.path, data)
    del cs.get_joint(data, 12)['auto']['lut']['M16']
    saved = store.replace_fingers(store.preview(upload(data)))
    assert cs.auto_mask(saved) == 0
    assert cs.manual_fields(saved)[0] == 1 << 12


def test_manual_only_import_can_omit_anchors_without_reusing_old_values(tmp_path):
    store = cs.CalibrationSnapshotStore(tmp_path / 'hand.json')
    two_finger_snapshot(store.path)
    donor = bundle(13)
    del donor['anchors']
    saved = store.replace_fingers(store.preview(upload(donor)))
    assert saved['anchors'] == {'M14': 8206}


def test_foreign_coordinate_reset_leaves_file_untouched(tmp_path):
    path = tmp_path / 'hand.json'
    original = two_finger_snapshot(path)
    with pytest.raises(ValueError, match='identity mismatch'):
        cs.invalidate_calibration_snapshot_scope(path, motor_mask=1 << 14, joint_mask=1 << 11,
                                                 reason='servo_id_reset', identity=DONOR)
    assert cs.read_snapshot(path) == original


@pytest.mark.parametrize('fault', ['empty', 'v7', 'motor', 'finger', 'anchor', 'mapping', 'crc', 'sha', 'geometry'])
def test_reject_invalid_file_before_backup_or_write(tmp_path, fault):
    store = cs.CalibrationSnapshotStore(tmp_path / 'hand.json')
    before = two_finger_snapshot(store.path)
    data = bundle(12, auto=[12])
    entry = cs.get_joint(data, 12)
    if fault == 'empty': data['fingers'] = {}
    if fault == 'v7': data['schema_version'] = 7
    if fault == 'motor': entry['auto']['lut']['M03'] = [2, 3]
    if fault == 'finger': data['fingers']['ring'] = data['fingers'].pop('index')
    if fault == 'anchor': data['anchors']['M15'] = 30716
    if fault == 'mapping': data['identity']['product_fingerprint']['hardware_map_crc'] += 1
    if fault == 'crc': entry['auto']['manual_crc'] ^= 1
    if fault == 'geometry': entry['kinematics'] = dict(FIT, xyz=[1, 2])
    content = upload(data)
    if fault == 'sha': content = content.replace(b'5000', b'4999')
    with pytest.raises(ValueError):
        store.preview(content, DEVICE)
    assert store.load() == before and not (tmp_path / 'backups').exists()


def test_reject_stale_preview_except_for_trusted_position_refresh(tmp_path):
    store = cs.CalibrationSnapshotStore(tmp_path / 'hand.json')
    first = two_finger_snapshot(store.path)
    preview = store.preview(upload(bundle(12)))
    coords = BundleMultiTurnStore(store.path)
    coords.save(identity=first['identity'], valid_motor_mask=1 << 14, logical_abs=[1234] * 27)
    assert not (tmp_path / 'backups').exists()
    saved = store.replace_fingers(preview)
    assert saved['anchors'] == {'M14': 1234}
    with pytest.raises(ValueError, match='changed'):
        store.replace_fingers(preview)
    assert saved == store.load()


def test_one_active_filename_and_distinct_backups_even_within_minute(tmp_path, monkeypatch):
    monkeypatch.setattr(paths, 'calibration_filename', lambda: 'calibration_20261219_0824.json')
    store = cs.CalibrationSnapshotStore()
    old_path = store.path
    first = two_finger_snapshot(old_path)
    monkeypatch.setattr(paths, 'calibration_filename', lambda: 'calibration_20261219_0825.json')
    second = store.replace_fingers(store.preview(upload(bundle(0))))
    third = store.replace_fingers(store.preview(upload(bundle(1))))
    assert not old_path.exists()
    assert list(tmp_path.glob('calibration_*.json')) == [tmp_path / 'calibration_20261219_0825.json']
    assert cs.CalibrationSnapshotStore().load() == third
    assert {p['integrity'] for p in map(cs.read_snapshot, (tmp_path / 'backups').glob('*.json'))} == {
        first['integrity'], second['integrity']}
    old_path.write_bytes(upload(first))
    with pytest.raises(ValueError, match='Multiple'):
        store.load()


@pytest.mark.parametrize('fail', ['backup', 'replace'])
def test_failed_install_preserves_current_data(tmp_path, monkeypatch, fail):
    store = cs.CalibrationSnapshotStore()
    old = two_finger_snapshot(store.path)
    preview = store.preview(upload(bundle(12)))
    if fail == 'backup':
        (tmp_path / 'backups').write_text('not a directory')
    else:
        monkeypatch.setattr(paths, 'calibration_filename', lambda: 'calibration_20261219_0825.json')
        def fail_replace(*args):
            raise OSError('disk full')
        monkeypatch.setattr(cs.os, 'replace', fail_replace)
    with pytest.raises(OSError):
        store.replace_fingers(preview)
    assert store.load() == old
    assert not list(tmp_path.glob('*.tmp'))
