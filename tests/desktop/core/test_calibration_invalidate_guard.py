"""Only real coordinate changes warrant a snapshot rewrite and a backup."""
from desktop.core.calibration_snapshot import (
    atomic_write_snapshot,
    auto_mask,
    empty_snapshot,
    invalidate_calibration_snapshot_scope,
    manual_fields,
    read_snapshot,
)
from test_calibration_snapshot import two_finger_snapshot


def test_second_invalidate_of_same_scope_is_a_noop(tmp_path):
    path = tmp_path / 'hand.json'
    two_finger_snapshot(path)
    before = read_snapshot(path)
    backups = tmp_path / 'backups'
    existing = set(backups.glob('*.json'))
    scope = dict(motor_mask=1 << 19, joint_mask=1 << 15, reason='manual_prepare')

    invalidate_calibration_snapshot_scope(path, **scope)
    after = read_snapshot(path)
    assert auto_mask(after) == 1 << 11
    assert manual_fields(after) == manual_fields(before)
    assert 'M19' not in after['anchors']
    assert after['anchors']['M14'] == before['anchors']['M14']
    saved = set(backups.glob('*.json'))
    backup, = saved - existing
    assert read_snapshot(backup) == before
    mtime = path.stat().st_mtime_ns

    invalidate_calibration_snapshot_scope(path, **scope)
    assert read_snapshot(path) == after
    assert path.stat().st_mtime_ns == mtime
    assert set(backups.glob('*.json')) == saved


def test_invalidate_still_writes_when_only_anchors_remain(tmp_path):
    path = tmp_path / 'hand.json'
    bundle = empty_snapshot()
    bundle['anchors'] = {'M14': 0, 'M19': 9000}
    atomic_write_snapshot(path, bundle)
    for motor, joint, remaining in [(19, 15, {'M14': 0}), (14, 11, {})]:
        invalidate_calibration_snapshot_scope(
            path, motor_mask=1 << motor, joint_mask=1 << joint, reason='manual_prepare'
        )
        assert read_snapshot(path)['anchors'] == remaining
    assert len(list((tmp_path / 'backups').glob('*.json'))) == 2
