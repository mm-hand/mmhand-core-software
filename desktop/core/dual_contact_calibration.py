"""Synchronize live S3 pressure with P4 feedback and fit paired tactile slides.

职责：同步触觉与编码器反馈，采集双模组接触轨迹并拟合标定参数。
禁止依赖：不得依赖 UI 或直接操作串口。
"""
from collections import deque
from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np

from . import contact_calibration as contact
from .tactile_geometry import module_points
from desktop.paths import DEFAULT_URDF_PATH

BASELINE_MS = 2000
HOST_MATCH_S = 0.25
PRESSURE_MARGIN = 3
CONTACT_STEP_M = .001
JOINT_STEP_DEG = 3.0
COVERAGE_STEP_DEG = 5.0
TRANSLATION_LIMIT_M = .003
TILT_LIMIT_RAD = math.radians(5)
ANGLE_MARGIN_DEG = 10.0
# Leave room for the firmware's float32 mapping and endpoint checks.
ENDPOINT_LIMIT_DEG = contact.CLAMP_B_DEG - 1e-4
SLOPE_LIMIT = contact.CLAMP_K_REL - 1e-6


@lru_cache(maxsize=1)
def _sensor_joint_paths():
    model = contact.Kinematics(DEFAULT_URDF_PATH)
    parents = {joint['child']: joint for joint in model.joints}
    paths = []
    for name in contact.CONTACT_LINKS:
        path, link = [], model.link_index[name]
        while link in parents:
            joint = parents[link]
            if joint['index'] is not None:
                path.append(joint['index'])
            link = joint['parent']
        paths.append(tuple(path))
    return tuple(paths)


def pair_joints(pair):
    paths = _sensor_joint_paths()
    return sorted({joint for sensor in pair for joint in paths[sensor]})


def _counts(raw, endpoints):
    return [contact.signed_counts(value, low, high) for value, low, high in zip(raw, *endpoints)]


def _same_batch(summary, full):
    if summary.batch != full.batch:
        return False
    a, b = summary.timing, full.timing
    if a is None or b is None:
        return a is b and abs(summary.received_at - full.received_at) <= HOST_MATCH_S
    return (a.s3_us is not None and a.s3_us == b.s3_us and a.p4_us is not None
            and b.p4_us is not None and abs(a.p4_us - b.p4_us) <= 10_000)


class DualContactCapture:
    def __init__(self, endpoints=None):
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

    def _reset_slide(self):
        self.samples.clear()
        self.pending = self.release = None
        self.pair = self.touching = None

    def observe(self, p4, pressure, now):
        for frame in p4:
            if frame.kind == 'encoder_raw' and frame.valid_mask == contact._ALL_ENCODERS:
                self.encoders.append(frame)
            elif frame.kind == 'tactile_summary' and frame.batch is not None:
                if frame.timing is not None and frame.timing.p4_us is None:
                    self._reset_slide()
                    self.idle.clear()
                    self.summaries.clear()
                    self.pressure.clear()
                    self.latest = None
                    continue
                self.summaries.append(frame)
        self.pressure.extend(frame for frame in pressure if frame.kind == 'tactile_pressure')
        completed = []
        for _ in range(len(self.pressure)):
            full = self.pressure.popleft()
            summaries = [frame for frame in self.summaries if _same_batch(frame, full)]
            if not summaries and now - full.received_at < HOST_MATCH_S:
                self.pressure.append(full)
            if len(summaries) != 1:
                continue
            summary = summaries[0]
            axes = len(summary.values)
            if summary.valid_mask != full.valid_mask or full.values[:axes] != summary.values:
                continue
            if (now - summary.received_at < contact.CONTACT_MATCH_MS / 1000 and
                    (not self.encoders or contact._sample_delta_us(self.encoders[-1], summary) < 0)):
                self.pressure.append(full)
                continue
            encoder = contact._closest_encoder(self.encoders, summary)
            if encoder:
                slide = self._observe_frame(summary, full.values[axes:], encoder.values)
                if slide is not None:
                    completed.append(slide)
        # Retain enough history for either stream to arrive first and for the encoder search.
        oldest = min(now, self.pressure[0].received_at if self.pressure else now) - 2 * HOST_MATCH_S
        for history in (self.encoders, self.summaries):
            while history and history[0].received_at < oldest:
                history.popleft()
        if self.latest and now - self.latest.received_at > contact.CONTACT_GAP_MS / 1000:
            self._reset_slide()
        return completed

    def _observe_frame(self, summary, pressure, raw):
        previous = self.latest
        if previous is not None:
            elapsed = contact._elapsed_ms(summary.p4_time_ms, previous.p4_time_ms)
            if elapsed <= 0:
                return None
            if elapsed > contact.CONTACT_GAP_MS:
                self._reset_slide()
                self.idle.clear()
            if (summary.batch - previous.batch) % 256 != 1:
                self.pending = self.release = None
        self.latest = summary
        self.touching = None
        valid = np.array([bool(summary.valid_mask & (1 << i)) for i in range(15)])
        if self.pair is not None and not all(valid[i] for i in self.pair):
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
        if self.pending is not None and self.pending[0] != pair:
            self.pending = None

        if self.pair is not None and pair != self.pair:
            if all(scores[i] <= thresholds[i] and forces[i] <= contact.CONTACT_FORCE_OFF
                   for i in self.pair):
                if self.release is None:
                    self.release = raw
                    return None
                finished = (self.pair, [*self.samples, (self.release, None)])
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


def _encoder_region(span, minimum, maximum):
    """Return the feasible interval of relative slope changes and offset inequalities."""
    # Work with k/k0 - 1 and b - b0. Manual Min/Max map to 0 and span relative to b0.
    zero = np.zeros_like(span)
    low = np.stack((zero - ENDPOINT_LIMIT_DEG, zero - ENDPOINT_LIMIT_DEG, -ANGLE_MARGIN_DEG - minimum))
    high = np.stack((zero + ENDPOINT_LIMIT_DEG, zero + ENDPOINT_LIMIT_DEG, span + ANGLE_MARGIN_DEG - maximum))
    low_slope = np.stack((zero, -span, -minimum))
    high_slope = np.stack((zero, -span, -maximum))
    # For each lower/upper offset pair, low(s) <= high(s) bounds the same scalar s.
    slope = low_slope[:, None] - high_slope[None, :]
    rhs = high[None, :] - low[:, None]
    crossing = np.divide(rhs, slope, out=np.zeros_like(rhs), where=slope != 0)
    k_min = np.maximum(-SLOPE_LIMIT, np.where(slope < 0, crossing, -np.inf).max(axis=(0, 1)))
    k_max = np.minimum(SLOPE_LIMIT, np.where(slope > 0, crossing, np.inf).min(axis=(0, 1)))
    impossible = (k_min > k_max) | ((slope == 0) & (rhs < 0)).any(axis=(0, 1))
    return k_min, k_max, low, high, low_slope, high_slope, impossible


@lru_cache(maxsize=1)
def _joint_limits():
    return np.asarray([contact.get_spec(i).urdf_range_deg for i in range(21)]).T


def _filter_samples(events, slopes):
    low, high = _joint_limits()
    span = high - low
    minimum, maximum = np.zeros(21), span.copy()
    region = _encoder_region(span, minimum, maximum)
    if not events:
        return [], [], region
    counts = np.asarray([event['c'] for event in events], float)
    if counts.shape != (len(events), 21):
        raise ValueError('Contact samples need 21 encoder counts.')
    kept, excluded = [], []
    for number, (event, sample) in enumerate(zip(events, counts * slopes), 1):
        bad = ~np.isfinite(sample)
        reason = 'invalid encoder count'
        if not bad.any() and (np.any(sample < minimum) or np.any(sample > maximum)):
            lo, hi = np.minimum(minimum, sample), np.maximum(maximum, sample)
            candidate = _encoder_region(span, lo, hi)
            bad = candidate[-1]
            reason = 'joint angle limit conflicts with the allowed k/b range'
            if not bad.any():
                minimum, maximum, region = lo, hi, candidate
        if bad.any():
            excluded.append(dict(sample=number, trajectory=event['traj'],
                                 joints=np.flatnonzero(bad).tolist(), reason=reason))
        else:
            kept.append(number)
    return kept, excluded, region


def _constrain_samples(events, base):
    kept, excluded, region = _filter_samples(events, base[:, 5])
    trajectories = {}
    for number in kept:
        event = events[number - 1]
        trajectories.setdefault(event['traj'], []).append(event)
    if {event['y'] for rows in trajectories.values() for event in rows} != {0, 1}:
        raise ValueError(f'Need a valid contact and release. {len(excluded)} samples excluded.')
    return list(trajectories.values()), kept, excluded, region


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
    kept, _, _ = _filter_samples(events, slopes)
    angles = [[] for _ in mappings]
    for number in kept:
        event = events[number - 1]
        if event['y']:
            for joint in pair_joints(event['pair']):
                angles[joint].append(event['c'][joint] * slopes[joint] + offsets[joint])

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


def _project_geometry(geometry, base, region):
    k_min, k_max, low, high, low_slope, high_slope, _ = region
    slope = np.clip(geometry[:, 5] / base[:, 5] - 1, k_min, k_max)
    b_min = np.max(low + low_slope * slope, axis=0)
    b_max = np.min(high + high_slope * slope, axis=0)
    geometry[:, 5] = base[:, 5] * (1 + slope)
    geometry[:, 6] = base[:, 6] + np.clip(geometry[:, 6] - base[:, 6], b_min, b_max)
    translation = geometry[:, :3]
    length = np.linalg.norm(translation, axis=1)
    translation *= (TRANSLATION_LIMIT_M / np.maximum(TRANSLATION_LIMIT_M, length))[:, None]
    np.clip(geometry[:, 3:5], -TILT_LIMIT_RAD, TILT_LIMIT_RAD, out=geometry[:, 3:5])
    return geometry


def solve_dual_contact(events, mappings, *, optimize_geometry=False):
    model, clouds = contact.Kinematics(DEFAULT_URDF_PATH), contact._clouds()
    base = contact._geometry_from_mappings(mappings)
    slides, kept, excluded, region = _constrain_samples(events, base)
    train, holdout = split_trajectories(slides)
    if any({event['y'] for rows in group for event in rows} != {0, 1} for group in (train, holdout)):
        train, holdout = slides, []
    data = _observations([event for rows in train for event in rows])
    labels = data[1]

    start = _project_geometry(base.copy(), base, region)
    joints = pair_joints(np.unique(data[2]))
    columns = contact._PARAM_COLUMNS[joints]
    free = (columns if optimize_geometry else columns[:, 5:]).ravel()

    def geometry_at(values):
        geometry = start.copy()
        geometry.ravel()[free] = values
        return geometry

    def residual(values):
        geometry = geometry_at(values)
        gap, offset = _predict(model, clouds, data, geometry)
        logit = (contact.CONTACT_MARGIN_M - gap) / contact.CONTACT_SLOPE_M
        bce = np.logaddexp(0, np.where(labels, -logit, logit))
        bce[~labels] *= labels.sum() / (~labels).sum()
        u = offset / .001
        weight = np.sqrt(2 / (np.sqrt(1 + np.sum((u / 2) ** 2, axis=1)) + 1))
        return np.r_[np.sqrt(2 * bce), (u * weight[:, None]).ravel()]

    fitted, used = contact._levenberg_marquardt(residual, start.ravel()[free],
        contact._STEP_BY_COLUMN[free % 7], contact.SOLVE_ITERATIONS if optimize_geometry else 6,
        project=lambda values: _project_geometry(geometry_at(values), base, region).ravel()[free])
    geometry = geometry_at(fitted)
    evaluation = _observations([event for rows in holdout for event in rows]) if holdout else data
    touching = evaluation[1]
    before, _ = _predict(model, clouds, evaluation, base)
    after, offsets = _predict(model, clouds, evaluation, geometry)
    return contact._solution(model, geometry, base) | dict(
        iterations_used=used, kept=kept, excluded=excluded, held_out=bool(holdout),
        gap_before_mm=float(np.quantile(before[touching], .9) * 1000),
        gap_after_mm=float(np.quantile(after[touching], .9) * 1000),
        alignment_mm=float(np.quantile(np.linalg.norm(offsets, axis=1), .9) * 1000),
        released=int((~touching).sum()),
        false_contacts=int(np.sum(after[~touching] <= contact.CONTACT_MARGIN_M)),
    )
