"""上位机多圈运行锚点的原子存储、身份和环形 raw 校验测试。"""

from __future__ import annotations

import json

import pytest

from desktop.core.device_state_store import (
    BundleMultiTurnStore,
    DeviceStateStoreError,
    multiturn_identity_compatible,
)
from desktop.core.protocol import MOTOR_COUNT
from desktop.core.calibration_snapshot import CalibrationSnapshotError, read_snapshot


def _identity() -> dict:
    return {
        "device_id": "0000123456789ABC",
        "urdf_repo_path": "models/hand.urdf",
        "product_fingerprint": {"schema_version": 2, "feedback_mapping_version": 3, "hardware_map_crc": 7},
    }


def test_runtime_store_round_trip_and_partial_update(tmp_path) -> None:
    store = BundleMultiTurnStore(tmp_path / "hand.json")
    first = store.save(
        identity=_identity(),
        valid_motor_mask=0x5,
        logical_abs=range(MOTOR_COUNT),
    )
    assert store.load(identity=_identity())["logical_abs"][2] == 2
    assert store.load(identity=_identity())["logical_abs"][1] == 0
    assert first["valid_motor_mask"] == "0x00000005"

    store.save(
        identity=_identity(),
        valid_motor_mask=0x1,
        logical_abs=[4105] * MOTOR_COUNT,
    )
    assert read_snapshot(store.path)["anchors"] == {"M00": 4105, "M02": 2}
    assert store.load(identity=_identity())["raw"][0] == 9
    assert store.load(identity=_identity())["logical_abs"][2] == 2


def test_runtime_store_rejects_identity_or_integrity_mismatch(tmp_path) -> None:
    path = tmp_path / "hand.json"
    store = BundleMultiTurnStore(path)
    store.save(
        identity=_identity(),
        valid_motor_mask=1,
        logical_abs=[0] * MOTOR_COUNT,
    )
    other = {**_identity(), "device_id": "0000123456789ABD"}
    original = path.read_bytes()
    with pytest.raises(DeviceStateStoreError):
        store.load(identity=other)
    with pytest.raises(DeviceStateStoreError):
        store.save(identity=other, valid_motor_mask=1, logical_abs=[99] * MOTOR_COUNT)
    assert path.read_bytes() == original

    payload = json.loads(path.read_text(encoding="utf-8"))
    payload["anchors"]["M00"] = 99
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(CalibrationSnapshotError):
        store.load(identity=_identity())


def test_anchor_identity_rejects_unknown_or_other_device_even_with_same_crc():
    current = _identity()
    assert multiturn_identity_compatible(current, current)
    for saved in (
        {**current, "device_id": ""},
        {**current, "device_id": "0000123456789ABD"},
        {**current, "urdf_repo_path": "other/hand.urdf"},
        {**current, "product_fingerprint": {"schema_version": 1, "hardware_map_crc": 7}},
    ):
        assert not multiturn_identity_compatible(saved, current)
