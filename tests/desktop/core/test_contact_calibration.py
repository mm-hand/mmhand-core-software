"""Shared optional calibration geometry, encoder mapping and storage."""

import math

import numpy as np
import pytest

from desktop.core import contact_calibration as contact_module
from desktop.core.angle_mapping import get_spec
from desktop.core.calibration_snapshot import (
    _empty_v7_snapshot,
    atomic_write_snapshot,
    read_snapshot,
    update_manual_snapshot,
)
from desktop.core.contact_calibration import (
    CONTACT_LINKS,
    clear_contact,
    contact_mappings,
    counts_from_snapshot,
    initial_mappings,
    model_angles,
    relabel_lut,
    save_contact,
    signed_counts,
)
from desktop.core.kinematics import Kinematics
from desktop.core.tactile_geometry import SENSOR_LINKS, module_points
from desktop.paths import DEFAULT_URDF_PATH


def _snapshot(with_manual=True):
    return {'control_mode': 'IDLE', 'communication': 'Online', 'joints': [
        {'raw': (1000 + joint * 7) % 16384, 'manual_min': 1000,
         'manual_max': 5000, 'manual_valid': with_manual}
        for joint in range(21)]}


def test_signed_counts_matches_the_p4_window_and_rejects_bad_manual():
    assert signed_counts(1000, 1000, 5000) == 0
    assert signed_counts(3000, 1000, 5000) == 2000
    assert signed_counts(5000, 5000, 1000) == 0
    assert signed_counts(4000, 5000, 1000) == -1000
    assert signed_counts(1000, 5000, 1000) == 16384 - 4000
    assert signed_counts(3000, 1000, 1000) is None
    assert signed_counts(None, 1000, 5000) is None
    assert signed_counts(3000, None, 5000) is None


def test_counts_from_snapshot_names_the_missing_field():
    counts, reason = counts_from_snapshot(_snapshot())
    assert reason is None and len(counts) == 21
    snapshot = _snapshot()
    snapshot['joints'][0]['raw'] = None
    assert counts_from_snapshot(snapshot) == (None, 'encoder raw data is not fresh')
    snapshot = _snapshot()
    snapshot['joints'][0]['manual_valid'] = False
    assert counts_from_snapshot(snapshot) == (None, 'a joint is missing Manual Min/Max')
    snapshot = _snapshot()
    snapshot['joints'][0]['manual_max'] = snapshot['joints'][0]['manual_min']
    assert counts_from_snapshot(snapshot) == (None, "a joint's Manual Min/Max is invalid")
    assert counts_from_snapshot({'joints': []})[1] == 'joint data is incomplete'


def test_initial_mappings_use_manual_span():
    mappings = initial_mappings([1000] * 21, [9000] * 21)
    assert mappings[1] == pytest.approx({'k': 104 / 8000, 'b': -14})
    assert mappings[20] == pytest.approx({'k': 75 / 8000, 'b': -55})
    assert mappings[12] == pytest.approx({'k': -90 / 8000, 'b': 45})
    assert model_angles([0, 100], [2.0], [-10.0]).tolist() == [-10.0, 190.0]


def test_control_angles_round_trip_across_desktop_model_limits():
    from desktop.core.kinematics import model_angles_from_control, control_mapping
    mappings = initial_mappings()
    for end in (0, 1):
        control = [get_spec(i).urdf_range_deg[end] for i in range(21)]
        expected = [m['b'] + 4000 * end * m['k'] for m in mappings]
        np.testing.assert_allclose(model_angles_from_control(control), expected, atol=1e-8)
        for j, m in enumerate(mappings):
            k, b = control_mapping(j, m['k'], m['b'])
            assert b + 4000 * end * k == pytest.approx(control[j], abs=1e-8)
    assert model_angles_from_control([None, 'bad', float('nan')]) == [None] * 3


def test_motor_calibration_uses_only_current_model_and_converts_reversed_aa(tmp_path):
    from types import SimpleNamespace
    from desktop.core.host_calibration.runtime import HostCalibrationIO
    from desktop.core.calibration_snapshot import CalibrationSnapshotStore

    path = tmp_path / "bundle.mmcal.json"
    atomic_write_snapshot(path, _empty_v7_snapshot())
    io = SimpleNamespace(_load_snapshot=CalibrationSnapshotStore(path).load, _contact_kb=None)
    save_contact(path, dict(names=[get_spec(0).urdf_joint_name], k=[.01], b=[.5], origins={}))
    assert HostCalibrationIO.contact_kb(io, 0) is None
    mapping = initial_mappings()[0]
    save_contact(path, dict(names=['f4_aa'], k=[mapping['k']], b=[mapping['b']], origins={}))
    io._contact_kb = None
    low, high = get_spec(0).urdf_range_deg
    assert HostCalibrationIO.contact_kb(io, 0) == pytest.approx(((high - low) / 4000, low))


def test_contact_links_are_the_sensor_links_in_hardware_order():
    assert CONTACT_LINKS == tuple(SENSOR_LINKS.values())
    assert CONTACT_LINKS[0] == 'f4_fingertip_sensor_ft'
    assert CONTACT_LINKS[12] == 'thumb_fingertip_sensor_ft'


def test_contact_clouds_are_in_sensor_local_coordinates():
    model = Kinematics(DEFAULT_URDF_PATH)
    mappings = initial_mappings()
    counts = np.linspace(200.0, 3800.0, 21)
    angles = model_angles(counts, [item['k'] for item in mappings],
                          [item['b'] for item in mappings])
    link_frames = model.link_transforms(angles, None, CONTACT_LINKS)
    sensor_frames = model.sensor_transforms(angles)
    clouds = contact_module._clouds()
    for index in range(15):
        segment = index % 3
        sensor_points = np.column_stack([module_points(segment),
                                         np.ones(len(module_points(segment)))])
        assert np.allclose(clouds[segment] @ link_frames[0, index].T,
                           sensor_points @ sensor_frames[0, index].T,
                           atol=1e-12)


def test_relabel_lut_keeps_motor_values_and_tracks_same_counts():
    rows = [[1000 + 37 * index for index in range(8)],
            [5000 - 41 * index for index in range(8)]]
    result = {
        "success": True, "scaled": True, "mappingVersion": 5,
        "manualSpanCounts": 4000, "angleK": 0.014, "angleB": -45.0,
        "angleMin": -45.0, "angleMax": 11.0,
        "tendonLutValid": True, "tendonLutCount": 8,
        "tendonLutMotor": [0, 1],
        "tendonLutAngleStartDeg": -45.0, "tendonLutAngleStepDeg": 5.0,
        "tendonLutMotorAbs": rows,
    }
    updated = relabel_lut(result, 0.014, -45.0, 0.01407, -44.8)
    assert updated["tendonLutMotorAbs"] == rows
    assert updated["angleK"] == 0.01407 and updated["angleB"] == -44.8
    scale = 0.01407 / 0.014
    offset = -44.8 - scale * -45.0
    for index in range(8):
        assert math.isclose(updated["tendonLutAngleStartDeg"]
                            + updated["tendonLutAngleStepDeg"] * index,
                            scale * (-45.0 + 5.0 * index) + offset,
                            abs_tol=1e-4)


def test_contact_solution_lives_in_the_calibration_bundle(tmp_path, monkeypatch):
    path = tmp_path / "bundle.mmcal.json"
    atomic_write_snapshot(path, _empty_v7_snapshot())
    names = list(Kinematics(DEFAULT_URDF_PATH).names)
    solution = {"names": names, "k": [0.01] * 21, "b": [0.5] * 21,
                "base_k": [0.02] * 21, "base_b": [0.4] * 21,
                "origins": {names[3]: {"xyz": [0.001, 0.0, 0.0],
                                       "rpy": [0.0, 0.0, 0.0]}}}
    save_contact(path, solution)
    payload = read_snapshot(path)
    stored = contact_mappings(payload)
    assert len(stored) == 21 and stored[names[3]] == (0.01, 0.5)
    assert payload["contact_calibration"][names[3]]["base_k"] == 0.02
    assert payload["contact_calibration"][names[3]]["base_b"] == 0.4
    assert "xyz" not in payload["contact_calibration"][names[0]]
    assert "rpy" not in payload["contact_calibration"][names[0]]
    # contact 结果只写自己的字段，不动 Joint Calibration 结果。
    assert payload["joint_calib_results"] == [None] * 21

    monkeypatch.setattr(contact_module, "CALIB_ACTIVE_SNAPSHOT_PATH", path)
    origins = contact_module.active_origins()
    assert set(origins) == {names[3]}
    assert origins[names[3]]["xyz"] == [0.001, 0.0, 0.0]

    # 其它标定写入必须保留 contact 字段。
    update_manual_snapshot(path, valid_mask=1 << 3, min_raw=[0] * 21,
                           max_raw=[5000] * 21, updated_joint_mask=1 << 3)
    assert contact_mappings(read_snapshot(path))[names[3]] == (0.01, 0.5)

    fitted = solution | {"joints": [3], "k": [0.04] * 21, "b": [-12.] * 21, "origins": {}}
    save_contact(path, fitted, endpoints=((0,) * 21, (5000,) * 21))
    stored = contact_mappings(read_snapshot(path))
    assert stored[names[3]] == (0.04, -12.) and stored[names[4]] == (0.01, 0.5)
    assert names[3] not in contact_module.active_origins()  # Last save replaces the whole joint entry.
    with pytest.raises(ValueError, match='Manual Min/Max'):
        save_contact(path, fitted, endpoints=((0,) * 21, (4000,) * 21))
    with pytest.raises(ValueError, match='different P4'):
        save_contact(path, fitted, device_id='not the recorded device')

    clear_contact(path)
    payload = read_snapshot(path)
    assert contact_mappings(payload) == {}
    assert payload["joint_calib_results"] == [None] * 21


def test_joint_fit_averages_cost_and_preserves_fit_when_samples_repeat(monkeypatch):
    base = contact_module._geometry_from_mappings(initial_mappings())
    lm = contact_module._levenberg_marquardt
    costs = []

    def inspect_cost(residual, x, *args, **kwargs):
        probe = x.copy()
        probe[0] += .002
        r = residual(probe)
        costs.append(r @ r)
        return lm(residual, x, *args, **kwargs)

    monkeypatch.setattr(contact_module, '_levenberg_marquardt', inspect_cost)

    def fit(n):
        def errors(params):
            return np.tile([(params[0, 0] - .003) / .010, .2], n)
        return contact_module.fit_joints(base, [0, 1], n, errors)[0]

    np.testing.assert_allclose(fit(1), fit(10), atol=1e-10)
    expected = .1**2 + .2**2 + .3 / 2 * .2**2
    assert costs == pytest.approx([expected, expected])


def test_projected_joint_fit_limits_all_evaluations_and_regularizes_only_geometry():
    base = contact_module._geometry_from_mappings(initial_mappings())
    base[2, :5] = (.001, .002, 0., .01, .02)

    def errors(params):
        delta = params[2] - base[2]
        assert np.linalg.norm(delta[:3]) <= .005000001
        assert np.linalg.norm(delta[3:5]) <= np.deg2rad(8.000001)
        return np.r_[(delta[:3] - .1) / .010, (delta[3:5] - 1.) / np.deg2rad(5),
                     delta[5] - .1, delta[6] - 15.]

    fitted, _ = contact_module.fit_joints(base, [2], 1, errors)
    delta = fitted[2] - base[2]
    assert np.linalg.norm(delta[:3]) == pytest.approx(.005)
    assert np.linalg.norm(delta[3:5]) == pytest.approx(np.deg2rad(8))
    np.testing.assert_allclose(delta[5:], [.1, 15.], atol=1e-6)
    np.testing.assert_array_equal(fitted[0], base[0])

    def near(params):
        return np.array([(params[2, 0] - base[2, 0] - .003) / .010])

    fitted, _ = contact_module.fit_joints(base, [2], 1, near)
    assert fitted[2, 0] - base[2, 0] == pytest.approx(.003 / 1.3)
