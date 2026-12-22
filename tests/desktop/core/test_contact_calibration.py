"""Shared optional calibration geometry, encoder mapping and storage."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from _bundle_helpers import add_auto
from desktop import paths
from desktop.core import contact_calibration as contact_module
from desktop.core.angle_mapping import get_spec
from desktop.core.calibration_snapshot import (
    atomic_write_snapshot,
    empty_snapshot,
    get_joint,
    read_snapshot,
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
    low, high = get_spec(1).urdf_range_deg
    assert mappings[1] == {'k': (high - low) / 8000.0, 'b': low}
    assert model_angles([0, 100], [2.0], [-10.0]).tolist() == [-10.0, 190.0]


def test_contact_links_are_the_sensor_links_in_hardware_order():
    assert CONTACT_LINKS == tuple(SENSOR_LINKS.values())
    assert CONTACT_LINKS[0] == 'link_finger_tip_5_skeleton_sensor'
    assert CONTACT_LINKS[12] == 'link_finger_tip_1_skeleton_sensor'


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


def test_contact_solution_lives_in_the_calibration_bundle():
    path = paths.active_calibration_path()
    device = '0000123456789ABC'
    before = empty_snapshot({'device_id': device})
    add_auto(before, 3, M04=[10, 20, 30])
    before['anchors']['M04'] = 1200
    atomic_write_snapshot(path, before)
    names = [get_spec(joint).urdf_joint_name for joint in range(21)]
    solution = {"names": names, "joints": [3, 16], "k": [0.01] * 21, "b": [0.5] * 21,
                "base_k": [0.02] * 21, "base_b": [0.4] * 21,
                "origins": {names[3]: {"xyz": [0.001, 0.0, 0.0],
                                       "rpy": [0.0, 0.0, 0.0]}}}
    save_contact(path, solution, device_id=device)
    payload = read_snapshot(paths.active_calibration_path())
    stored = contact_mappings(payload)
    assert stored == {names[j]: (0.01, 0.5) for j in (3, 16)}
    assert get_joint(payload, 3)['kinematics'] == dict(k=.01, b=.5, **solution['origins'][names[3]])
    assert get_joint(payload, 3)['auto'] == get_joint(before, 3)['auto']
    assert payload['anchors'] == before['anchors']
    origins = contact_module.active_origins()
    assert set(origins) == {names[3], names[16]}
    assert origins[names[3]]["xyz"] == [0.001, 0.0, 0.0]
    node = ET.parse(DEFAULT_URDF_PATH).find(f"joint[@name='{names[16]}']/origin")
    for key in ('xyz', 'rpy'):
        assert origins[names[16]][key] == [float(v) for v in node.get(key).split()]

    fitted = solution | {"joints": [3], "k": [0.04] * 21, "b": [-12.] * 21, "origins": {}}
    save_contact(path, fitted, endpoints=((100,) * 21, (5000,) * 21))
    stored = contact_mappings(read_snapshot(paths.active_calibration_path()))
    assert stored[names[3]] == (0.04, -12.) and stored[names[16]] == (0.01, 0.5)
    assert contact_module.active_origins()[names[3]]['xyz'] == [0., .029, .000005]
    with pytest.raises(ValueError, match='Manual Min/Max'):
        save_contact(path, fitted, endpoints=((0,) * 21, (4000,) * 21))
    with pytest.raises(ValueError, match='different P4'):
        save_contact(path, fitted, device_id='not the recorded device')

    clear_contact(path)
    assert contact_module.active_origins() == {}
    payload = read_snapshot(paths.active_calibration_path())
    assert payload['fingers'] == before['fingers'] and payload['anchors'] == before['anchors']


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
