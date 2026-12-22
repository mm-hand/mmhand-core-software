"""Imports and automatic recovery use the same V8 model and device contract."""
from types import SimpleNamespace

import pytest
from desktop.core.calibration_workflow import CalibrationWorkflowService
from desktop.core.calibration_snapshot import (
    CalibrationSnapshotError, atomic_write_snapshot, empty_snapshot, get_joint,
)


@pytest.fixture
def service(tmp_path):
    identity = {'device_id': '0000123456789ABC'}
    workflow = CalibrationWorkflowService(SimpleNamespace(calibration_data_identity=identity), tmp_path / 'active.json')
    payload = empty_snapshot(identity)
    get_joint(payload, 0, create=True)['manual'] = dict(min_raw=100, max_raw=5000)
    yield workflow, payload
    workflow._executor.shutdown(wait=True)


@pytest.mark.parametrize('key,value', [('device_id', '0000123456789ABD'), ('urdf_repo_path', 'other.urdf')])
def test_foreign_device_or_model_is_rejected_before_restore(service, key, value):
    workflow, payload = service
    payload['identity'][key] = value
    atomic_write_snapshot(workflow.snapshot_path, payload)
    with pytest.raises(CalibrationSnapshotError, match='identity mismatch'):
        workflow.restore_calibration(replace_mask=0, cancelled=lambda: False)


@pytest.mark.parametrize('field', ['schema_version', 'manual_scaled_mapping_version', 'control_model_crc', 'hardware_map_crc'])
def test_missing_fingerprint_rejected_before_restore(service, field):
    workflow, payload = service
    payload['identity']['product_fingerprint'].pop(field)
    atomic_write_snapshot(workflow.snapshot_path, payload)
    with pytest.raises(CalibrationSnapshotError, match='contract mismatch'):
        workflow.inspect_snapshot(workflow.snapshot_path)


def test_store_resolves_the_active_file_dynamically_and_accepts_matching_identity(service, tmp_path, monkeypatch):
    workflow, payload = service
    path = tmp_path / 'calibration_20261201_1224.json'
    active = CalibrationWorkflowService(workflow._controller)
    try:
        assert not active.snapshot_path.exists()
        with monkeypatch.context() as clock:
            clock.setattr('desktop.paths.calibration_filename', lambda: path.name)
            saved = atomic_write_snapshot(path, payload)
        assert active.snapshot_path == path
        assert active.inspect_snapshot(path) == saved
        assert workflow.snapshot_path == tmp_path / 'active.json'
    finally:
        active._executor.shutdown(wait=True)
