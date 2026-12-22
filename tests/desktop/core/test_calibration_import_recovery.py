"""Device restore must complete readback and multi-turn recovery in that order."""
from unittest.mock import Mock

import pytest

from desktop.core.calibration_snapshot import empty_snapshot, get_joint, motor_mask_for_joint_mask
from desktop.core.calibration_workflow import CalibrationWorkflowService


@pytest.fixture
def restore(tmp_path):
    identity = {'device_id': '0000123456789ABC'}
    controller = Mock(calibration_data_identity=identity)
    service = CalibrationWorkflowService(controller, tmp_path / 'active.json')
    payload = empty_snapshot(identity)
    get_joint(payload, 7, create=True).update(manual=dict(min_raw=100, max_raw=5000), auto={'k': 1})
    service._store = Mock(exists=Mock(return_value=True), load=Mock(return_value=payload))
    yield service, controller, payload
    service._executor.shutdown(wait=True)


@pytest.mark.parametrize('recovered', [True, False])
def test_restore_waits_for_recovery_after_verified_write(restore, recovered):
    service, controller, payload = restore
    controller.load_calibration_snapshot.return_value = True, 'verified'
    controller.wait_for_multiturn_recovery.return_value = recovered, 'recovered' if recovered else 'M07'
    cancelled = Mock(return_value=False)
    ok, message = service.restore_calibration(replace_mask=0x80, cancelled=cancelled)
    assert ok == recovered
    assert ('recovered' if recovered else 'M07') in message
    assert [call[0] for call in controller.method_calls] == [
        'load_calibration_snapshot', 'finish_calibration_sync', 'wait_for_multiturn_recovery']
    controller.load_calibration_snapshot.assert_called_once_with(payload, cancelled=cancelled, replace_mask=0x80)
    controller.wait_for_multiturn_recovery.assert_called_once_with(
        motor_mask_for_joint_mask(0x80), cancelled=cancelled)


@pytest.mark.parametrize('cancel', [True, False])
def test_unconfirmed_write_never_releases_coordinate_protection(restore, cancel):
    service, controller, _ = restore
    controller.load_calibration_snapshot.return_value = cancel, 'write error'
    ok, message = service.restore_calibration(replace_mask=0, cancelled=Mock(side_effect=[False, cancel]))
    assert not ok
    assert ('cancelled' if cancel else 'write error') in message
    controller.finish_calibration_sync.assert_not_called()
    controller.wait_for_multiturn_recovery.assert_not_called()
