"""Anchor recovery requires the device that owns the active calibration."""

from desktop import paths
from desktop.core import core_logic
from desktop.core.data_models import HandModel
from desktop.core.protocol import HOST_PROTOCOL_VERSION, MOTOR_COUNT


def test_device_switch_cannot_reuse_cached_anchors_or_replace_active_bundle(tmp_path, monkeypatch):
    monkeypatch.setattr(paths, "DATA_DIR", tmp_path)
    monkeypatch.setattr(core_logic, "_active_urdf_repo_path", lambda: "model/hand.urdf")
    controller = core_logic.HandController()
    state = HandModel()
    state.has_product_fingerprint = True
    state.product_fingerprint = {"protocol_version": HOST_PROTOCOL_VERSION, "schema_version": 2}
    assert controller._multiturn_identity(state) is None
    state.product_fingerprint["device_id"] = "0000123456789ABC"
    identity = controller._multiturn_identity(state)
    assert identity["device_id"] == "0000123456789ABC"
    controller._multiturn_store.save(identity=identity, valid_motor_mask=1, logical_abs=[8192] * MOTOR_COUNT)
    bundle = paths.active_calibration_path()
    original = bundle.read_bytes()
    assert controller._multiturn_recovery_anchors(state)[0] == 1

    state.product_fingerprint["device_id"] = "0000123456789ABD"
    assert controller._multiturn_recovery_anchors(state)[0] == 0
    assert controller._multiturn_store.path == bundle
    assert bundle.read_bytes() == original
    assert list(tmp_path.glob('calibration_*.json')) == [bundle]


def test_bad_device_id_or_protocol_cannot_choose_storage():
    controller = core_logic.HandController()
    state = HandModel()
    state.has_product_fingerprint = True
    for device_id in ("", "0000000000000000", "../other/device!", "FFFFFFFFFFFFFFFZ"):
        state.product_fingerprint = {"protocol_version": HOST_PROTOCOL_VERSION, "device_id": device_id}
        assert controller._multiturn_identity(state) is None
    state.product_fingerprint = {"protocol_version": HOST_PROTOCOL_VERSION + 1, "device_id": "0000123456789ABC"}
    assert controller._multiturn_identity(state) is None
