import json
import math
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from _bundle_helpers import add_auto
from desktop.core import angle_mapping
from desktop.core.calibration_snapshot import empty_snapshot, get_joint, seal_snapshot
from desktop.paths import DEFAULT_URDF_PATH, ROBOT_MODEL_PATH
from tools.generate_robot_model import normalize_limit_deg


def _active_urdf_limits_deg() -> dict[str, tuple[float, float]]:
    """独立读 URDF，再套生成器的归一规则，避免复制「折回 (-180,180]」这段逻辑。"""
    root = ET.parse(DEFAULT_URDF_PATH).getroot()
    limits: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        if joint.get("type") != "revolute":
            continue
        limit = joint.find("limit")
        if limit is None:
            continue
        limits[str(joint.get("name"))] = (
            normalize_limit_deg(math.degrees(float(limit.attrib["lower"]))),
            normalize_limit_deg(math.degrees(float(limit.attrib["upper"]))),
        )
    return limits


def test_all_21_mapping_limits_match_active_urdf():
    urdf_limits = _active_urdf_limits_deg()
    assert len(angle_mapping.JOINT_SPECS) == 21
    for idx, spec in angle_mapping.JOINT_SPECS.items():
        assert spec.mapping_status == "unverified"
        assert spec.urdf_joint_name in urdf_limits
        actual = urdf_limits[spec.urdf_joint_name]
        assert spec.urdf_range_deg == pytest.approx(actual, abs=1e-4)


def test_feedback_mapping_declares_current_v5_manual_contract():
    data = json.loads(ROBOT_MODEL_PATH.read_text(encoding="utf-8"))["mapping"]
    assert data["schema_version"] == 4
    assert data["feedback_mapping_version"] == 3
    assert data["manual_scaled_mapping_version"] == 5
    assert data["p4_sync_required"] is False
    assert data["p4_generated_header_required"] is True

    entries = data["joints"]
    assert len(entries) == 21
    for entry in entries:
        lower, upper = entry["urdf_limit_deg"]
        assert math.isfinite(float(lower))
        assert math.isfinite(float(upper))
        assert float(lower) < float(upper)


def test_generated_p4_urdf_limits_are_current_and_crc_matches():
    root = Path(__file__).resolve().parents[3]
    from tools.generate_robot_model import check_outputs
    assert check_outputs() == []
    version = json.loads(Path(ROBOT_MODEL_PATH).read_text(encoding="utf-8"))["feedback_mapping_version"]
    header = (
        root
        / "ESP32-P4"
        / "src"
        / "generated"
        / "UrdfJointLimits.generated.h"
    ).read_text(encoding="utf-8")
    assert f"kUrdfFeedbackMappingVersion = {version}" in header

    manual_version, manual_crc = angle_mapping.urdf_manual_scaled_mapping_metadata()
    assert f"kManualScaledUrdfFeedbackMappingVersion = {manual_version}" in header
    manual_match = re.search(r"kManualScaledUrdfConfigCrc = 0x([0-9A-F]{8})UL", header)
    assert manual_match is not None
    assert int(manual_match.group(1), 16) == manual_crc


def test_endpoint_mapping_round_trip_without_calib_snapshot(monkeypatch, tmp_path):
    for idx, spec in angle_mapping.JOINT_SPECS.items():
        calib_min, calib_max = spec.default_calib_range_deg
        urdf_min, urdf_max = spec.calibrated_urdf_endpoints_deg

        assert angle_mapping.urdf_to_calibrated(idx, math.radians(urdf_min)) == pytest.approx(calib_min)
        assert angle_mapping.urdf_to_calibrated(idx, math.radians(urdf_max)) == pytest.approx(calib_max)
        assert math.degrees(angle_mapping.calibrated_to_urdf(idx, calib_min)) == pytest.approx(urdf_min)
        assert math.degrees(angle_mapping.calibrated_to_urdf(idx, calib_max)) == pytest.approx(urdf_max)


def test_valid_auto_selects_static_urdf_range_not_the_measured_span(tmp_path):
    path = tmp_path / 'hand.json'
    data = empty_snapshot()
    get_joint(data, 13, create=True)['manual'] = dict(min_raw=100, max_raw=5000)
    auto = add_auto(data, 14, M18=[100, 300, 600])['auto']
    auto['b'] += .5
    path.write_text(json.dumps(seal_snapshot(data)), encoding='utf-8')
    assert angle_mapping.load_calibrated_ranges(path) == {14: angle_mapping.get_spec(14).urdf_range_deg}

    auto['manual_crc'] ^= 1
    path.write_text(json.dumps(seal_snapshot(data)), encoding='utf-8')
    assert angle_mapping.load_calibrated_ranges(path) == {}


def test_identity_free_mapping_does_not_read_calibration(monkeypatch):
    def reject_read(*args, **kwargs):
        raise AssertionError("calibration must not be read without device identity")
    monkeypatch.setattr(angle_mapping, "read_snapshot", reject_read)
    assert angle_mapping.load_calibrated_ranges() == {}
