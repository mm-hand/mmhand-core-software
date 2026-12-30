"""Synchronize live S3 pressure with P4 feedback and fit paired tactile slides.

职责：同步触觉与编码器反馈，采集双模组接触轨迹并拟合标定参数。
禁止依赖：不得依赖 UI 或直接操作串口。
"""
from collections import deque
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from . import contact_calibration as contact
from .first_contact import FirstContact
from .tactile_geometry import module_points
from desktop.paths import DEFAULT_URDF_PATH

BASELINE_MS = 2000
HOST_MATCH_S = 0.25
PRESSURE_MARGIN = 3
CONTACT_STEP_M = .001
JOINT_STEP_DEG = 3.0
COVERAGE_STEP_DEG = 5.0


@lru_cache(maxsize=1)
def _sensor_joint_paths():
    return contact.sensor_joint_paths(contact.Kinematics(DEFAULT_URDF_PATH))


def pair_joints(pair):
    paths = _sensor_joint_paths()
    return sorted({joint for sensor in pair for joint in paths[sensor]})


def _counts(raw, endpoints):
    return [contact.signed_counts(value, low, high) for value, low, high in zip(raw, *endpoints)]


class DualContactCapture:
    def __init__(self, endpoints=None, *, finger=None):
        self.finger = finger
        self.endpoints = endpoints
        self.slopes = (None if endpoints is None else
                       np.array([mapping['k'] for mapping in contact.initial_mappings(*endpoints)]))
        self.points = [module_points(i % 3) for i in range(15)]
        self.cuts = np.cumsum([len(points) for points in self.points[:-1]])
        self.encoders, self.summaries, self.pressure = deque(), deque(), deque()
        self.idle = []
        self.baseline = None
        self.latest = None
        self.samples = []
        self.pending = self.release = None
        self.pair = self.touching = self.last_pair = None
        self.first = FirstContact(endpoints, self.slopes)
        self.first_contacts = []

    def _reset_slide(self):
        self.samples.clear()
        self.pending = self.release = None
        self.pair = self.touching = None

    def observe(self, p4, pressure, now):
        self.first_contacts.clear()
        for frame in p4:
            if frame.kind == 'encoder_raw' and len(frame.values) == 21 and frame.valid_mask:
                self.encoders.append(frame)
            elif frame.kind == 'tactile_summary' and frame.batch is not None:
                self.summaries.append(frame)
        self.pressure.extend(pressure)
        completed = []
        for _ in range(len(self.pressure)):
            full = self.pressure.popleft()
            summaries = [frame for frame in self.summaries if frame.batch == full.batch and
                         abs(frame.received_at - full.received_at) <= HOST_MATCH_S]
            if not summaries and now - full.received_at < HOST_MATCH_S:
                self.pressure.append(full)
            if len(summaries) != 1:
                continue
            summary = summaries[0]
            axes = len(summary.values)
            if summary.valid_mask != full.valid_mask or full.values[:axes] != summary.values:
                continue
            timestamp = summary.p4_time_ms
            if (now - summary.received_at < contact.CONTACT_MATCH_MS / 1000 and
                    (not self.encoders or contact._elapsed_ms(self.encoders[-1].p4_time_ms, timestamp) < 0)):
                self.pressure.append(full)
                continue
            encoder = min(reversed(self.encoders), key=lambda frame: abs(
                contact._elapsed_ms(frame.p4_time_ms, timestamp)), default=None)
            if encoder and abs(contact._elapsed_ms(encoder.p4_time_ms, timestamp)) <= contact.CONTACT_MATCH_MS:
                # Keep the original packet for recording. A masked raw zero is not a measurement.
                raw = encoder.values
                if encoder.valid_mask != contact._ALL_ENCODERS:
                    raw = tuple(v if encoder.valid_mask & (1 << j) else None for j, v in enumerate(raw))
                slide = self._observe_frame(summary, full.values[axes:], raw, encoder.p4_time_ms)
                if slide is not None:
                    completed.append(slide)
        # Retain enough history for either stream to arrive first and for the encoder search.
        oldest = min(now, self.pressure[0].received_at if self.pressure else now) - 2 * HOST_MATCH_S
        for history in (self.encoders, self.summaries):
            while history and history[0].received_at < oldest:
                history.popleft()
        if self.latest and now - self.latest.received_at > contact.CONTACT_GAP_MS / 1000:
            self.first.interrupt('feedback gap')
            self._reset_slide()
        return completed

    def _observe_frame(self, summary, pressure, raw, encoder_ms=None):
        previous = self.latest
        if previous is not None:
            elapsed = contact._elapsed_ms(summary.p4_time_ms, previous.p4_time_ms)
            if elapsed <= 0:
                return None
            if elapsed > contact.CONTACT_GAP_MS:
                self.first.interrupt('feedback gap')
                self._reset_slide()
                self.idle.clear()
            if (summary.batch - previous.batch) % 256 != 1:
                self.pending = self.release = None
        self.latest = summary
        self.touching = None
        valid = np.array([bool(summary.valid_mask & (1 << i)) for i in range(15)])
        if self.pair is not None and not all(valid[i] for i in self.pair):
            self.first._reject('invalid sensor')
            self.first.idle.clear()
            self.pending = self.release = None
            return None

        forces = np.linalg.norm(np.asarray(summary.values).reshape(15, 3), axis=1)
        if self.baseline is None:
            self._observe_baseline(summary.p4_time_ms, valid, forces, pressure)
            return None
        offsets, thresholds = self.baseline
        weights = np.split(np.maximum(0, np.asarray(pressure) - offsets), self.cuts)
        scores = np.array([w.sum() for w in weights]) * valid
        first, second, third = np.argsort(-scores, kind='stable')[:3]
        pair = None
        if (scores[first] > thresholds[first] and scores[second] > thresholds[second]
                and scores[second] > scores[third] and first // 3 != second // 3):
            pair = tuple(sorted((int(first), int(second))))
        if pair and self.finger is not None and self.finger not in (pair[0] // 3, pair[1] // 3):
            pair = None
        # Check both the new contact and the old pair during release confirmation.
        if not contact.has_pair_encoders(raw, (self.pair or ()) + (pair or ())):
            self.first.interrupt('missing encoder')
            self._reset_slide()
            return None
        self.first.observe(summary, raw, encoder_ms, valid, scores, thresholds, forces, pair,
                           self.pair is not None)
        # Only check raw packets for the two participating fingers.
        if self.endpoints is not None and any(
                all(raw[j] == 0 for j in contact.FINGER_JOINTS[sensor // 3])
                for sensor in (self.pair or pair or ())):
            self.pending = self.release = None
            return None
        if self.pending is not None and self.pending[0] != pair:
            self.pending = None

        if self.pair is not None and pair != self.pair:
            if all(scores[i] <= thresholds[i] and forces[i] <= contact.CONTACT_FORCE_OFF
                   for i in self.pair):
                if self.release is None:
                    self.release = raw
                    return None
                finished = (self.pair, [*self.samples, (self.release, None)])
                self.first_contacts.append(self.first.finish(self.pair))
                self._reset_slide()
                return finished
            self.release = None
        if pair is None:
            return None

        centers = []
        for i in pair:
            points, w = self.points[i], weights[i]
            nearby = np.linalg.norm(points - points[w.argmax()], axis=1) <= .005
            centers.append(np.average(points[nearby], axis=0, weights=w[nearby]))
        sample = (raw, np.asarray(centers))
        if pair != self.pair:
            if self.pending is None:
                self.pending = (pair, sample)
                return None
            self.pair, self.samples = pair, [self.pending[1]]
        self.pending = self.release = None
        self.last_pair = self.touching = pair
        previous_raw, previous_centers = self.samples[-1]
        if (np.any(np.linalg.norm(sample[1] - previous_centers, axis=1) >= CONTACT_STEP_M - 1e-12)
                or self._joint_moved(pair, raw, previous_raw)):
            self.samples.append(sample)
        return None

    def _joint_moved(self, pair, raw, previous):
        if self.slopes is None:
            return False
        joints = pair_joints(pair)
        a = np.asarray(_counts(raw, self.endpoints), float)[joints]
        b = np.asarray(_counts(previous, self.endpoints), float)[joints]
        return np.any(abs(a - b) * self.slopes[joints] >= JOINT_STEP_DEG - 1e-9)

    def _observe_baseline(self, timestamp, valid, forces, pressure):
        if valid.sum() < 2 or np.any(forces[valid] >= contact.CONTACT_FORCE_ON):
            self.idle.clear()
            return
        self.idle.append((timestamp, valid, pressure))
        if contact._elapsed_ms(timestamp, self.idle[0][0]) < BASELINE_MS:
            return
        if len(self.idle) < 20:
            self.idle.clear()
            return
        masks = np.array([mask for _, mask, _ in self.idle])
        offsets, thresholds = [], []
        for i, data in enumerate(np.split(np.array([raw for _, _, raw in self.idle], float), self.cuts, axis=1)):
            good = data[masks[:, i]]
            if len(good) < 10:
                offsets.extend(np.full(data.shape[1], np.inf))
                thresholds.append(np.inf)
                continue
            median = np.median(good, axis=0)
            floor = median + 3 * np.maximum(1, 1.4826 * np.median(abs(good - median), axis=0))
            offsets.extend(floor)
            thresholds.append(np.quantile(np.maximum(0, good - floor).sum(axis=1), .99) + PRESSURE_MARGIN)
        self.baseline = np.asarray(offsets), np.asarray(thresholds)
        self.idle.clear()


def dual_events(pair, samples, endpoints, trajectory):
    return [dict(pair=pair, y=int(centers is not None), traj=trajectory, centers=centers,
                 c=_counts(raw, endpoints))
            for raw, centers in samples]


def split_trajectories(trajectories):
    def fingers(group):
        return {i // 3 for events in group for i in events[0]['pair']}

    train, holdout = list(trajectories), []
    present = fingers(train)
    for events in reversed(trajectories):
        if fingers([events]) <= fingers(holdout):
            continue
        remaining = [other for other in train if other is not events]
        if fingers(remaining) == present:
            train, holdout = remaining, [events, *holdout]
    return (train, holdout) if fingers(holdout) == present else (list(trajectories), [])


def _observations(events):
    counts = np.asarray([event['c'] for event in events], float)
    # _valid_slide has checked both fingers. Pad only unrelated FK branches in memory.
    counts[np.isnan(counts)] = 0.
    labels = np.asarray([event['y'] for event in events], bool)
    pairs = np.asarray([event['pair'] for event in events], int)
    centers = np.array([event['centers'] for event in events if event['y']])
    centers = np.concatenate((centers, np.ones((*centers.shape[:2], 1))), axis=2)
    groups = [(a, b, np.flatnonzero(np.all(pairs == (a, b), axis=1))) for a, b in np.unique(pairs, axis=0)]
    return counts, labels, pairs, centers, groups


def _predict(model, clouds, data, geometry):
    counts, labels, pairs, centers, groups = data
    frames = contact._transforms(model, geometry, counts)
    gaps = np.empty(len(counts))
    for a, b, rows in groups:
        gaps[rows] = contact._module_distances(frames[rows], clouds, a, b).min(axis=(1, 2))
    selected = frames[np.flatnonzero(labels)[:, None], pairs[labels], :3]
    a, b = np.einsum('npij,npj->pni', selected, centers)
    return gaps, a - b


@lru_cache(maxsize=1)
def _joint_limits():
    return np.asarray([contact.get_spec(i).urdf_range_deg for i in range(21)]).T


@dataclass(frozen=True)
class JointCoverage:
    low: float
    high: float
    target: float
    progress: float

    @property
    def span(self):
        return self.high - self.low


def joint_coverage(events, mappings):
    slopes, offsets = np.array([(mapping['k'], mapping['b']) for mapping in mappings]).T
    angles = [[] for _ in mappings]
    for event in events:
        if event['y']:
            for joint in pair_joints(event['pair']):
                angle = float(event['c'][joint]) * slopes[joint] + offsets[joint]
                if np.isfinite(angle):
                    angles[joint].append(angle)

    low, high = _joint_limits()
    coverage = []
    for values, target in zip(angles, np.maximum(15., .25 * (high - low))):
        if not values:
            coverage.append(JointCoverage(0., 0., target, 0.))
            continue
        values.sort()
        distinct, last = 1, values[0]
        for angle in values[1:]:
            if angle - last >= COVERAGE_STEP_DEG - 1e-9:
                distinct, last = distinct + 1, angle
                if distinct == 3:
                    break
        span = values[-1] - values[0]
        progress = min(1., distinct / 3, (span + COVERAGE_STEP_DEG) / (target + COVERAGE_STEP_DEG))
        coverage.append(JointCoverage(values[0], values[-1], target, progress))
    return coverage


def _valid_slide(rows):
    """A release belongs to its slide. Never train on a partial pair."""
    pair = rows[0]['pair']
    if len(rows) < 2 or rows[-1]['y'] or rows[-1]['centers'] is not None:
        return False
    if len(pair) != 2 or pair[0] // 3 == pair[1] // 3 or not all(0 <= i < 15 for i in pair):
        return False
    for event in rows:
        if event['pair'] != pair or np.shape(event['c']) != (21,) or not contact.has_pair_encoders(event['c'], pair):
            return False
    return all(e['y'] == 1 and np.shape(e['centers']) == (2, 3)
               and np.isfinite(e['centers']).all() for e in rows[:-1])


def solve_dual_contact(events, mappings):
    model, clouds = contact.Kinematics(DEFAULT_URDF_PATH), contact._clouds()
    base = contact._geometry_from_mappings(mappings)
    trajectories = {}
    for event in events:
        trajectories.setdefault(event['traj'], []).append(event)
    slides = [rows for rows in trajectories.values() if _valid_slide(rows)]
    if not slides:
        raise ValueError('Need a valid contact and release with finite encoder counts for both fingers.')
    train, holdout = split_trajectories(slides)
    data = _observations([event for rows in train for event in rows])
    labels = data[1]

    joints = pair_joints(np.unique(data[2]))

    def residual(geometry):
        gap, offset = _predict(model, clouds, data, geometry)
        logit = (contact.CONTACT_MARGIN_M - gap) / contact.CONTACT_SLOPE_M
        bce = np.logaddexp(0, np.where(labels, -logit, logit))
        bce[~labels] *= labels.sum() / (~labels).sum()
        u = offset / .001
        weight = np.sqrt(2 / (np.sqrt(1 + np.sum((u / 2) ** 2, axis=1)) + 1))
        return np.r_[np.sqrt(2 * bce), (u * weight[:, None]).ravel()]

    geometry, used = contact.fit_joints(base, joints, len(labels), residual)
    evaluation = _observations([event for rows in holdout for event in rows]) if holdout else data
    touching = evaluation[1]
    before, _ = _predict(model, clouds, evaluation, base)
    after, offsets = _predict(model, clouds, evaluation, geometry)
    alignment = np.linalg.norm(offsets, axis=1) * 1000
    fingers = evaluation[2][touching] // 3
    metrics = {}
    for i in np.unique(fingers):
        selected = (fingers == i).any(axis=1)
        metrics[int(i)] = dict(gap_mm=float(np.quantile(after[touching][selected], .9) * 1000),
                               alignment_mm=float(np.quantile(alignment[selected], .9)))
    return contact._solution(model, geometry, base) | dict(
        metrics=metrics, rejected=len(events) - sum(map(len, slides)),
        iterations_used=used, joints=joints, held_out=bool(holdout),
        gap_before_mm=float(np.quantile(before[touching], .9) * 1000),
        gap_after_mm=float(np.quantile(after[touching], .9) * 1000),
        alignment_mm=float(np.quantile(alignment, .9)),
        released=int((~touching).sum()),
        false_contacts=int(np.sum(after[~touching] <= contact.CONTACT_MARGIN_M)),
    )
