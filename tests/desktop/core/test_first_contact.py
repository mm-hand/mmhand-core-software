"""Onset-only filtering must not suppress or rewrite legacy slides."""
import json

import numpy as np
import pytest

from desktop.core.communication.feedback_history import FeedbackFrame
from desktop.core.contact_recording import ContactRecording, read_contact_recording, read_first_contacts
from desktop.core.dual_contact_calibration import DualContactCapture, dual_events

ENDPOINTS = ((1000,) * 21, (5000,) * 21)
TIPS = (9, 12)


def _frames(i, pads=(), *, zero=False, mask=0x7fff, delta=3):
    stamp, now, batch = i * 30, i * .03, i % 256
    raw = [1000 + i] * 21
    if zero:
        raw[12:16] = [0] * 4
    force, pressure = [0] * 45, [0] * 510
    for module in pads:
        force[3 * module + 2] = 8
        pressure[module // 3 * 102 + (0, 52, 77)[module % 3]] = 10 + module
    return ([FeedbackFrame('encoder_raw', stamp + delta, tuple(raw), (1 << 21) - 1, now, i),
             FeedbackFrame('tactile_summary', stamp, tuple(force), mask, now, i, batch)],
            [FeedbackFrame('tactile_pressure', None, tuple(force + pressure), mask, now, i, batch)], now)


@pytest.mark.parametrize('legacy', [False, True])
def test_first_contact_replay_preserves_both_slides_and_ignores_partial_tail(tmp_path, legacy):
    path = tmp_path / 'raw.jsonl'
    log = ContactRecording(path, 0., 'test', ENDPOINTS, 7)
    cap = DualContactCapture(ENDPOINTS)
    sequence = [()] * 70 + [TIPS, TIPS, (), TIPS, (), (), (9,), TIPS, TIPS, (), (), TIPS, TIPS]
    p4, s3 = [], []
    for i, pads in enumerate(sequence, 185):  # First crossing at 255; confirmation wraps to 0.
        enc, full, now = _frames(i, pads)
        p4.extend(enc)
        s3.extend(full)
    slides = cap.observe(p4, s3, now)
    events = [dual_events(pair, rows, ENDPOINTS, j) for j, (pair, rows) in enumerate(slides, 7)]
    diagnostics = [dict(item, traj=j) for j, item in enumerate(cap.first_contacts, 7)]
    log.append(now, p4, s3, active=True, reset_endpoints=ENDPOINTS, trajectories=events,
               first_contacts=None if legacy else diagnostics)
    batch = json.loads(path.read_bytes().splitlines()[1])
    assert ('first_contacts' in batch) is not legacy
    with path.open('ab') as stream:
        stream.write(b'{"truncated":')
    header, endpoints, result, observed = read_first_contacts(path)
    assert observed == diagnostics and len(observed) == 2
    if not legacy:
        assert json.loads(json.dumps(observed)) == batch['first_contacts']
    first, second = observed
    assert first['accepted'] and first['traj'] == 7 and first['pair'] == TIPS
    assert [first[key] for key in ('pre_batch', 'batch', 'confirm_batch')] == [254, 255, 0]
    assert first['p4_time_ms'] == 255 * 30 and first['encoder_ms'] == 255 * 30 + 3
    assert first['c'] == [255] * 21 and first['pre_c'] == [254] * 21
    assert first['dt_ms'] == 3 and first['pre_dt_ms'] == 30 and first['speed_deg_s'] > 0
    assert first['force'] == [8, 8] and first['pressure'] == [16, 19]
    assert not second['accepted'] and second['reason'] == 'one tip triggered first'
    assert cap.first.confirmed and not cap.first.candidate['accepted']
    for replay in (False, True):
        h, ep, original = read_contact_recording(path, recapture=replay)
        assert h == header and ep == endpoints and len(original) == len(result) == 4
        for a, b in zip(result, original):
            np.testing.assert_equal(a, b)


@pytest.mark.parametrize(('fault', 'reason'), [
    ('batch', 'batch gap'), ('zero', 'zero encoder packet'), ('invalid', 'invalid sensor'),
    ('third', 'third module'), ('switch', 'pair changed'), ('pre', 'need two unloaded frames'),
    ('pad', 'tip pair required'), ('missing_encoder', 'batch gap'),
])
def test_first_contact_rejects_bad_onset_but_preserves_original_slide(fault, reason):
    cap = DualContactCapture(ENDPOINTS)
    cap.baseline = np.zeros(510), np.ones(15)
    pair = (10, 12) if fault == 'pad' else TIPS
    sequence = [(), (), pair, pair, pair, pair, pair, (), ()]
    if fault == 'third':
        sequence[4] = (*pair, 3)
    if fault == 'switch':
        sequence[4] = (6, 12)
    for i, pads in enumerate(sequence):
        if i == 0 and fault == 'pre' or i == 4 and fault == 'batch':
            continue
        p4, s3, now = _frames(i, pads, zero=fault == 'zero' and i == 4,
                              mask=0x7fff ^ (1 << 9) if fault == 'invalid' and i == 4 else 0x7fff,
                              delta=40 if fault == 'missing_encoder' and i == 4 else 3)
        slides = cap.observe(p4, s3, now)
    assert len(slides) == 1
    [item] = cap.first_contacts
    assert not item['accepted'] and item['reason'] == reason
    assert item['c'] is item['pre_c'] is item['dt_ms'] is None


def test_first_contact_drops_unreleased_on_disconnect():
    cap = DualContactCapture(ENDPOINTS)
    cap.baseline = np.zeros(510), np.ones(15)
    for i, pads in enumerate([(), (), TIPS, TIPS]):
        assert not cap.observe(*_frames(i, pads))
    assert cap.first.confirmed
    assert not cap.observe([], [], 1.)
    assert not cap.first_contacts and cap.first.candidate is None and cap.first.retry == 'feedback gap'
