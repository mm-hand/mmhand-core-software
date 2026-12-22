"""M26 首次保存时未就绪；之后可信时应能独立补写，不得伪造其他锚点。"""

from desktop.core.calibration_snapshot import multiturn_anchor_fields, read_snapshot
from desktop.core.device_state_store import BundleMultiTurnStore
from desktop.core.protocol import MOTOR_COUNT, VALID_MOTOR_MASK

IDENTITY = {
    "device_id": "0000123456789ABC",
    "urdf_repo_path": "tests://repo/model.urdf",
    "product_fingerprint": {"schema_version": 2, "feedback_mapping_version": 3, "hardware_map_crc": 0x1234},
}


def test_new_bundle_permits_an_anchor_motor_that_was_not_trusted_yet(tmp_path):
    store = BundleMultiTurnStore(tmp_path / "bundle.json")
    values = [100 + 37 * motor for motor in range(MOTOR_COUNT)]
    store.save(identity=IDENTITY, valid_motor_mask=VALID_MOTOR_MASK & ~(1 << 26), logical_abs=values)
    assert read_snapshot(store.path)["anchors"] == {f"M{m:02d}": values[m] for m in range(26)}

    # 只补写 M26；这次反馈里的其他值不可信，不得覆盖先前保存的锚点。
    store.save(identity=IDENTITY, valid_motor_mask=1 << 26, logical_abs=[-4097] * MOTOR_COUNT)
    mask, logical_abs, raw = multiturn_anchor_fields(read_snapshot(store.path))
    assert mask == VALID_MOTOR_MASK
    assert logical_abs == values[:26] + [-4097]
    assert raw[26] == 4095


def test_zero_is_a_valid_anchor_but_missing_motors_are_not(tmp_path):
    store = BundleMultiTurnStore(tmp_path / "bundle.json")
    store.save(identity=IDENTITY, valid_motor_mask=1 << 3, logical_abs=[0] * MOTOR_COUNT)
    assert read_snapshot(store.path)["anchors"] == {"M03": 0}
    assert int(store.load(identity=IDENTITY)["valid_motor_mask"], 0) == 1 << 3
