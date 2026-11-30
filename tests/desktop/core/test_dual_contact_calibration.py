from types import SimpleNamespace

import numpy as np
import pytest

from desktop.core import contact_calibration as contact, dual_contact_calibration as dual


def sample(trajectory, touching, j20=0):
    counts = np.full(21, 1600.)
    counts[20] = j20
    return dict(c=counts, traj=trajectory, y=int(touching), pair=(9, 12),
                centers=np.array([[0., .008, .005]] * 2) if touching else None)


@pytest.mark.parametrize('moving', [False, True])
def test_dual_keeps_short_contacts_and_samples_related_encoder_motion(moving):
    capture = dual.DualContactCapture(((16300,) * 21, (3916,) * 21))
    size = sum(map(len, capture.points))
    capture.baseline = np.zeros(size), np.ones(15)
    pair = (11, 12)  # Index proximal and thumb tip, so index DIP (J15) is unrelated.
    initial = (16300,) * 21
    raw = list(initial)
    batch = 0

    def frame(touching=True, *, shift=False):
        nonlocal batch
        batch += 1
        force, pressure = np.zeros((15, 3)), np.zeros(size)
        if touching:
            force[list(pair), 2] = 8
            pressure[capture.cuts[10]] = pressure[capture.cuts[11]] = 12
            if shift:
                pressure[capture.cuts[11] + 1] = 10  # Thumb center shifts 1.25 mm.
        summary = SimpleNamespace(p4_time_ms=batch * 30, batch=batch, valid_mask=0x7fff,
                                  values=force.ravel())
        return capture._observe_frame(summary, pressure, tuple(raw))

    assert frame() is None and not capture.samples
    assert frame() is None and len(capture.samples) == 1
    if moving:
        raw[15] = 600
        assert frame() is None and len(capture.samples) == 1
        raw[13] = 15  # 99 counts and 2.57 degrees across encoder wrap.
        assert frame() is None and len(capture.samples) == 1
        raw[13] = 36  # 120 counts and 3.12 degrees with both pressure centers fixed.
        assert frame() is None and len(capture.samples) == 2
        np.testing.assert_array_equal(capture.samples[0][1], capture.samples[1][1])
        assert frame(shift=True) is None and len(capture.samples) == 3
    for _ in range(10):
        assert frame(shift=moving) is None
    assert frame(False) is None
    release = tuple(raw)
    raw[13] = 100
    saved_pair, rows = frame(False)
    assert saved_pair == pair and len(rows) == (4 if moving else 2)
    assert rows[0][0] == initial and rows[-1] == (release, None)
    assert not capture.samples and capture.touching is None


def test_joint_coverage_needs_separated_angles_and_uses_only_feasible_link_contacts():
    mappings = contact.initial_mappings()

    def event(angle, *, touching=True, invalid=False):
        row = sample(0, touching, j20=-40 / mappings[20]['k'] if invalid else 1600.)
        row['pair'] = (11, 12)
        row['c'][13] = angle / mappings[13]['k']
        return row

    same = event(40)
    repeated = [same] * 100
    one = dual.joint_coverage([same], mappings)
    assert dual.joint_coverage(repeated, mappings) == one
    assert one[13].span == 0 and 0 < one[13].progress < .25
    assert one[15].progress == 0
    assert dual.joint_coverage([*repeated, event(72, touching=False), event(6, invalid=True)], mappings) == one

    close = dual.joint_coverage([same, event(43), event(48)], mappings)[13]
    wide = dual.joint_coverage([same, event(43), event(70)], mappings)[13]
    complete = dual.joint_coverage([same, event(49), event(70)], mappings)[13]
    assert close.span == pytest.approx(8) and one[13].progress < close.progress < wide.progress
    assert wide.progress == pytest.approx(2 / 3)
    assert complete.progress == 1 and complete.target == pytest.approx(26)


def test_dual_excludes_incompatible_samples_in_recorded_order():
    mappings = contact.initial_mappings()
    base = contact._geometry_from_mappings(mappings)
    k = base[20, 5]
    positive = sample(0, True, -16 / k)
    conflicting = sample(1, True, 4000 + 16 / k)
    impossible = sample(1, True, -40 / k)
    release = sample(1, False)
    assert dual._constrain_samples([conflicting, release], base)[1] == [1, 2]
    assert dual._constrain_samples([positive, release], base)[1] == [1, 2]
    _, kept, excluded, _ = dual._constrain_samples([positive, conflicting, impossible, release], base)
    assert kept == [1, 4]
    assert [(row['sample'], row['joints']) for row in excluded] == [(2, [20]), (3, [20])]
    with pytest.raises(ValueError, match='valid contact and release'):
        dual.solve_dual_contact([impossible, release], mappings)


@pytest.mark.parametrize('joint_fit', [False, True])
def test_every_dual_trial_respects_bounds(monkeypatch, joint_fit):
    mappings = contact.initial_mappings()
    base = contact._geometry_from_mappings(mappings)
    k = mappings[20]['k']
    events = [sample(0, True, -16 / k), sample(0, True, -15 / k), sample(0, False, 3800)]
    counts = np.array([event['c'] for event in events])
    lo, hi = np.array([contact.get_spec(i).urdf_range_deg for i in range(21)]).T
    predict = dual._predict
    minimize = contact._levenberg_marquardt
    during_fit = False
    evaluated = 0

    def fit(*args, **kwargs):
        nonlocal during_fit
        during_fit = True
        try:
            return minimize(*args, **kwargs)
        finally:
            during_fit = False

    def check(model, clouds, data, geometry):
        nonlocal evaluated
        if during_fit:
            evaluated += 1
            theta = contact.model_angles(counts, geometry[:, 5], geometry[:, 6])
            assert np.all(theta >= lo - 10 - 1e-9) and np.all(theta <= hi + 10 + 1e-9)
            assert np.all(np.linalg.norm(geometry[:, :3], axis=1) <= .003 + 1e-12)
            assert np.all(abs(geometry[:, 3:5]) <= np.deg2rad(5))
            assert np.all(abs(geometry[:, 5] / base[:, 5] - 1) <= .10)
            assert np.all(abs(geometry[:, 6] - lo) <= 5)
            assert np.all(abs(4000 * geometry[:, 5] + geometry[:, 6] - hi) <= 5)
        return predict(model, clouds, data, geometry)

    monkeypatch.setattr(contact, '_levenberg_marquardt', fit)
    monkeypatch.setattr(dual, '_predict', check)
    monkeypatch.setattr(contact, '_prior', lambda *_: pytest.fail('legacy prior used'))
    monkeypatch.setattr(contact, '_revert_out_of_range', lambda *_: pytest.fail('legacy rollback used'))
    result = dual.solve_dual_contact(events, mappings, optimize_geometry=joint_fit)
    assert evaluated > 10 and not result['excluded']
    if not joint_fit:
        assert result['origins'] == {}
