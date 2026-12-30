from types import SimpleNamespace

import numpy as np
import pytest

from desktop.core import contact_calibration as contact, dual_contact_calibration as dual
from desktop.core.communication.feedback_history import FeedbackFrame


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


@pytest.fixture
def dual_feedback():
    capture = dual.DualContactCapture(((1000,) * 21, (5000,) * 21))
    size = sum(map(len, capture.points))
    capture.baseline = np.zeros(size), np.full(15, 3.)
    batch = 250

    def frame(pressure=12, *, invalid=(), step=1, synchronized=True, jump=0, encoders=contact._ALL_ENCODERS):
        nonlocal batch
        batch += step
        timestamp, received = batch * 30, batch * .03
        mask = 0x7fff & ~sum(1 << sensor for sensor in invalid)
        axes, taxels = [0] * 45, [0] * size
        for sensor in (9, 12):
            axes[sensor * 3 + 2] = 8 if pressure else 0
            taxels[capture.cuts[sensor - 1]] = pressure
        raw = [1000 + batch - 250] * 21
        raw[20] += jump
        encoder = FeedbackFrame('encoder_raw', timestamp, tuple(raw), encoders, received, batch)
        summary = FeedbackFrame('tactile_summary', timestamp, tuple(axes), mask, received, batch, batch % 256)
        full = FeedbackFrame('tactile_pressure', None, tuple(axes + taxels), mask, received, batch, batch % 256)
        return capture.observe((encoder, summary), (full,) if synchronized else (), received)

    return capture, frame


def test_dual_partial_feedback_uses_only_complete_contact_fingers(dual_feedback):
    capture, frame = dual_feedback
    capture.baseline = None
    for pressure in [0]*70 + [12, 12, 0, 0]:
        slides = frame(pressure, encoders=0x1fff00)
    [(pair, samples)] = slides
    events = dual.dual_events(pair, samples, capture.endpoints, 0)
    assert pair == (9, 12) and capture.first_contacts[0]['accepted']
    assert capture.first_contacts[0]['pre_c'][:8] == [None]*8
    assert all(row['c'][:8] == [None]*8 for row in events)
    assert dual._valid_slide(events)
    assert np.isfinite(dual._observations(events)[0]).all()
    events[-1]['c'][12] = None
    assert not dual._valid_slide(events)


@pytest.mark.parametrize('missing', range(4))
def test_dual_invalid_participating_encoder_cannot_start_or_release_slide(dual_feedback, missing):
    capture, frame = dual_feedback
    for i, pressure in enumerate([12, 12, 0, 0]):
        mask = 0x1fff00 ^ (1 << 20) if missing == i else 0x1fff00
        assert not frame(pressure, encoders=mask)
    assert not capture.first_contacts


def test_dual_pressure_requires_more_than_the_baseline_plus_three(dual_feedback):
    capture, frame = dual_feedback
    capture.baseline = None
    for _ in range(68):
        frame(0)
    np.testing.assert_array_equal(capture.baseline[1], np.full(15, 3.))
    # Each initialized taxel has a floor of 3, so a reading of 6 scores exactly 3.
    frame(6)
    frame(6)
    assert capture.pending is None and capture.pair is None
    frame(7)
    assert capture.pending and capture.pair is None
    frame(7)
    assert capture.pair == (9, 12) and len(capture.samples) == 1


@pytest.mark.parametrize('invalid_count', [1, 2, 6])
def test_dual_keeps_valid_samples_regardless_of_invalid_rate(dual_feedback, invalid_count):
    capture, frame = dual_feedback
    for _ in range(2):
        assert not frame()
    for _ in range(invalid_count):
        assert not frame(invalid=(9, 12), jump=1000)
    assert capture.pair == (9, 12)
    assert len(capture.samples) == 1
    for _ in range(6 - invalid_count):
        assert not frame(invalid=(0,))
    assert not frame(0)
    [(pair, samples)] = frame(0)
    events = dual.dual_events(pair, samples, capture.endpoints, 0)
    assert [(event['y'], event['c'][20]) for event in events] == [(1, 1), (0, 9)]
    assert capture.pair is None


def test_dual_invalid_frame_restarts_release_confirmation(dual_feedback):
    capture, frame = dual_feedback
    for _ in range(8):
        frame()
    assert not frame(0) and capture.release is not None
    assert not frame(0, invalid=(12,)) and capture.release is None
    assert not frame(0) and capture.release is not None
    [(_, samples)] = frame(0)
    assert samples[-1] == ((1011,) * 21, None)


def test_dual_missing_frame_restarts_release_confirmation(dual_feedback):
    capture, frame = dual_feedback
    frame()
    frame()
    assert not frame(0) and capture.release is not None
    assert not frame(0, synchronized=False)
    assert not frame(0)
    [(_, samples)] = frame(0)
    assert samples[-1] == ((1005,) * 21, None)


def test_dual_long_feedback_gap_still_discards_unfinished_trajectory(dual_feedback):
    capture, frame = dual_feedback
    frame()
    frame()
    assert capture.samples
    assert not frame(0, step=6)
    assert not frame(0)
    assert capture.pair is None and not capture.samples


def test_joint_coverage_uses_contact_angles_without_nominal_ranges():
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
    assert dual.joint_coverage([*repeated, event(72, touching=False)], mappings) == one
    assert dual.joint_coverage([*repeated, event(6, invalid=True)], mappings)[13].span == pytest.approx(34)

    close = dual.joint_coverage([same, event(43), event(48)], mappings)[13]
    wide = dual.joint_coverage([same, event(43), event(70)], mappings)[13]
    complete = dual.joint_coverage([same, event(49), event(70)], mappings)[13]
    assert close.span == pytest.approx(8) and one[13].progress < close.progress < wide.progress
    assert wide.progress == pytest.approx(2 / 3)
    assert complete.progress == 1 and complete.target == pytest.approx(26)


def test_dual_fits_geometry_and_removes_invalid_slides():
    mappings = contact.initial_mappings()
    events = [sample(0, True, -40 / mappings[20]['k']), sample(0, False, 4000),
              sample(1, True, float('nan')), sample(1, False), sample(2, True)]
    result = dual.solve_dual_contact(events, mappings)
    assert result['rejected'] == 3 and not result['held_out']
    assert set(result['metrics']) == {3, 4}
    assert result['origins']
    params = np.array(result['params'])
    assert np.linalg.norm(params[:, :3], axis=1).max() <= .005000001
    assert np.rad2deg(np.linalg.norm(params[:, 3:5], axis=1)).max() <= 8.000001
    assert result['k'][20] != mappings[20]['k']
    assert result['k'][0] == mappings[0]['k']


def test_dual_rejects_nonfinite_encoder_data():
    with pytest.raises(ValueError, match='finite encoder counts'):
        dual.solve_dual_contact([sample(0, True, float('nan')), sample(0, False)], contact.initial_mappings())


def test_contact_retake_ignores_unrelated_pads():
    capture = dual.DualContactCapture(finger=1)
    capture.baseline = np.zeros(510), np.ones(15)
    for batch in range(4):
        pressure = np.zeros(510)
        pressure[0] = pressure[capture.cuts[5]] = 12
        summary = SimpleNamespace(p4_time_ms=batch * 30, batch=batch, valid_mask=0x7fff, values=np.zeros(45))
        capture._observe_frame(summary, pressure, (1400,)*21)
    assert not capture.samples and capture.pair is None
