"""Pair timestamped observations and fit the optional visual hand model.

职责：配对并记录双目位姿与磁编读数，使用接触标定的参数和 LM 拟合。
禁止依赖：不导入 UI，不发送设备指令。
"""
from bisect import bisect_right
from collections import Counter, deque
import json
from os import SEEK_END

import cv2
import numpy as np

from desktop.paths import DEFAULT_URDF_PATH
from . import contact_calibration as contact
from .kinematics import Kinematics, origin_matrix

FINGERS = ('Little', 'Ring', 'Middle', 'Index', 'Thumb')
PALM_LINK = 'link_left_palm_1'
TIP_LINKS = tuple(f'link_finger_tip_{i}' for i in (5, 4, 3, 2, 1))
# URDF_FOR_CALIBRATION_1: the print fills the recess, so its center is at CAD Y=0.
# Detector X/Y/Z = CAD -Z/-X/+Y. All five tip links share the same local mount.
_TAG = np.eye(4)
_TAG[:3, :3] = [[0., -1., 0.], [0., 0., 1.], [-1., 0., 0.]]
PALM_TAG = origin_matrix((.005526, -.059043, .053775), (3.141593, -1.570796, 0.)) @ _TAG
TIP_TAG = origin_matrix((-.000022, .064945, .009402), (1.570796, -.20944, 1.570796)) @ _TAG


def relative(palm, tip):
    return np.linalg.solve(palm, tip)


class VisualRecording:
    """Pair D435 timestamps with P4 feedback and save the exact solver inputs."""

    def __init__(self, palm, tips, endpoints, started, *, path=None):
        self.palm, self.tips = palm, dict(tips)
        self.endpoints = endpoints
        self.samples = {finger: [] for finger in tips}
        self._last_stamp = started
        self._feedback = deque(maxlen=300)
        self._pending = deque(maxlen=90)
        self.path = path
        if path is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('x', encoding='utf-8', newline='\n') as stream:
                stream.write(json.dumps(dict(
                    schema='mmhand.visual.recording.v1', started_unix_s=started,
                    timestamp_source='D435 backend_timestamp', translation_unit='m',
                    palm_tag_id=palm, tip_tag_ids={FINGERS[i]: tag for i, tag in tips.items()},
                    joint_indices={FINGERS[i]: contact.FINGER_JOINTS[i] for i in tips},
                    manual_min_raw=endpoints[0], manual_max_raw=endpoints[1],
                ), allow_nan=False) + '\n')

    def observe(self, feedback, frames):
        for frame in feedback:
            if frame.kind != 'encoder_raw':
                continue
            clock = 0.
            if self._feedback:
                previous, before = self._feedback[-1]
                delta = contact._elapsed_ms(frame.p4_time_ms, before.p4_time_ms)
                if delta < 0 or frame.received_at < before.received_at:
                    raise ValueError('Encoder clock reset. Record again.')
                if delta == 0:
                    self._feedback[-1] = previous, frame
                    continue
                clock = previous + delta * .001
            self._feedback.append((clock, frame))
        for frame in frames:
            if frame.stamp is not None and frame.stamp > self._last_stamp:
                self._last_stamp = frame.stamp
                if self.palm in frame.poses:
                    self._pending.append(frame)
        if len(self._feedback) < 2:
            return
        times, readings = zip(*self._feedback)
        # Least USB delay in the rolling window approximates the P4-to-host clock offset.
        offset = min(frame.received_at - t for t, frame in self._feedback)
        paired = []
        while self._pending:
            frame = self._pending[0]
            timestamp = frame.stamp - offset
            upper = bisect_right(times, timestamp)
            if upper == len(times):
                break  # Wait for the next encoder sample, or discard on Stop.
            self._pending.popleft()
            if not upper or times[upper] - times[upper - 1] > .030000001:
                continue
            fraction = (timestamp - times[upper - 1]) / (times[upper] - times[upper - 1])
            a, b = readings[upper - 1:upper + 1]
            for finger, tag in self.tips.items():
                if tag not in frame.poses:
                    continue
                counts = self._interpolate(a, b, fraction, contact.FINGER_JOINTS[finger])
                if counts is not None:
                    pose = relative(frame.poses[self.palm], frame.poses[tag])
                    paired.append((finger, frame.sequence, frame.stamp, counts, pose))
        if paired and self.path is not None:
            # Close each batch so a stopped or interrupted page leaves readable samples.
            lines = ''.join(json.dumps(dict(finger=FINGERS[i], frame_sequence=seq, t_s=stamp,
                                            signed_counts=c, palm_T_tip=T.tolist()), allow_nan=False) + '\n'
                            for i, seq, stamp, c, T in paired)
            with self.path.open('r+', encoding='utf-8', newline='\n') as stream:
                stream.seek(0, SEEK_END)
                stream.write(lines)
        for finger, seq, stamp, counts, pose in paired:
            self.samples[finger].append((counts, pose, stamp, seq))

    def _interpolate(self, a, b, fraction, joints):
        # A zero packet is identifiable before interpolation, not from signed counts.
        if any(all(frame.values[j] == 0 for j in joints) for frame in (a, b)):
            return None
        low, high = self.endpoints
        counts = []
        for j in joints:
            if not (a.valid_mask & b.valid_mask & (1 << j)):
                return None
            c0 = contact.signed_counts(a.values[j], low[j], high[j])
            c1 = contact.signed_counts(b.values[j], low[j], high[j])
            if c0 is None or c1 is None or abs(c1 - c0) > contact.ENCODER_MODULO / 2:
                return None
            counts.append(c0 + (c1 - c0) * fraction)
        return counts


def tag_predictions(model, geometry, counts, finger):
    palm, tip = contact._transforms(model, geometry, counts, (PALM_LINK, TIP_LINKS[finger])).transpose(1, 0, 2, 3)
    return relative(palm @ PALM_TAG, tip @ TIP_TAG)


def _rotation_vectors(rotation):
    # SO(3) log; use the skew part near zero and Rodrigues at 180 degrees.
    sine = .5 * (rotation[:, (2, 0, 1), (1, 2, 0)] - rotation[:, (1, 2, 0), (2, 0, 1)])
    magnitude = np.linalg.norm(sine, axis=1)
    cosine = (rotation.trace(axis1=1, axis2=2) - 1) / 2
    angle = np.arctan2(magnitude, cosine)
    scale = np.divide(angle, magnitude, out=np.ones_like(angle), where=magnitude > 1e-8)
    vectors = sine * scale[:, None]
    for i in np.flatnonzero(cosine < -.999999):
        vectors[i] = cv2.Rodrigues(rotation[i])[0].ravel()
    return vectors


def _bad_poses(t, q, poses):
    """Test only stationary neighbourhoods within the training take."""
    p, r = poses[:, :3, 3] * 1000, poses[:, :3, :3]

    def angle(a, b):
        return np.rad2deg(np.linalg.norm(_rotation_vectors(r[a] @ r[b].swapaxes(-1, -2)), axis=1))

    near = (np.diff(t) > 0) & (np.diff(t) <= .150) & (np.max(abs(np.diff(q, axis=0)), axis=1) <= .5)
    i = np.flatnonzero(near[:-1] & near[1:]) + 1
    stable = (np.linalg.norm(p[i-1] - p[i+1], axis=1) <= 5) & (angle(i-1, i+1) <= 3 + 1e-12)
    jump = ((np.linalg.norm(p[i] - p[i-1], axis=1) > 10) & (np.linalg.norm(p[i] - p[i+1], axis=1) > 10))
    jump |= (angle(i, i-1) > 8 + 1e-12) & (angle(i, i+1) > 8 + 1e-12)
    local = np.zeros(len(t), bool)
    for j, (a, b) in enumerate(zip(np.searchsorted(t, t-1.5), np.searchsorted(t, t+1.5, side='right'))):
        nb = np.arange(a, b)
        nb = nb[(nb != j) & (np.max(abs(q[nb] - q[j]), axis=1) <= .5)]
        if len(nb) < 4:
            continue
        score = np.linalg.norm(p[nb] - np.median(p[nb], axis=0), axis=1) / 7.5
        score += np.linalg.norm(r[nb] - np.median(r[nb], axis=0), axis=(1, 2)) / .10
        center = nb[score.argmin()]
        agree = (np.linalg.norm(p[nb] - p[center], axis=1) <= 7.5) & (angle(nb, center) <= 4)
        if agree.mean() >= .6:
            local[j] = np.linalg.norm(p[j] - p[center]) > 15 or angle([j], center)[0] > 8
    return local, i[stable & jump]


def _training_rows(samples, base, holdout_fraction=0):
    # Older replay scripts explicitly pass zero. Never split a recording.
    if holdout_fraction != 0:
        raise ValueError('Visual calibration requires holdout_fraction=0.')
    votes, groups = Counter(), {}
    for finger, rows in samples.items():
        if not rows:
            continue
        joints = list(contact.FINGER_JOINTS[finger])
        counts = np.zeros((len(rows), len(base)))
        counts[:, joints] = [row[0] for row in rows]
        target = np.asarray([row[1] for row in rows])
        if target.shape != (len(rows), 4, 4) or not np.isfinite(target).all() or not np.isfinite(counts).all():
            raise ValueError(f'Invalid {FINGERS[finger]} observations.')
        # Legacy count/pose pairs lack timestamps and cannot establish shared frames.
        frames = [tuple(row[2:]) for row in rows]
        bad = np.zeros(len(rows), bool)
        if all(frames):
            t = np.array([frame[0] for frame in frames])
            q = counts[:, joints] * base[joints, 5] + base[joints, 6]
            bad, jumps = _bad_poses(t, q, target)
            votes.update({frames[j] for j in np.flatnonzero(bad)})
            bad[jumps] = True
        groups[finger] = joints, counts, target, frames, bad
    for finger, (joints, counts, target, frames, bad) in groups.items():
        train = np.array([i for i, frame in enumerate(frames) if not bad[i] and votes[frame] < 2], int)
        yield finger, joints, counts, target, train, len(frames)


def _rms_bins(x, width, squared):
    """Bin center, position RMS (mm), rotation RMS (deg), sample count."""
    bins, index, size = np.unique(np.floor(x / width), return_inverse=True, return_counts=True)
    rms = np.sqrt([np.bincount(index, weights=e) / size for e in squared.T])
    points = []
    for i, center in enumerate((bins + .5) * width):
        if i and bins[i] > bins[i-1] + 1:
            points.append([center - width, None, None, 0])  # break the line across missing bins
        points.append([center, *rms[:, i], int(size[i])])
    return points


def solve_visual(samples, mappings, *, urdf_path=DEFAULT_URDF_PATH, holdout_fraction=0):
    model = Kinematics(urdf_path)
    base = contact._geometry_from_mappings(mappings)
    geometry, updated, metrics = base.copy(), [], {}
    for finger, joints, counts, target, train, n in _training_rows(samples, base, holdout_fraction):
        initial = geometry

        def errors(params, group):
            T = tag_predictions(model, params, counts[group], finger)
            obs = target[group]
            return T[:, :3, 3] - obs[:, :3, 3], _rotation_vectors(obs[:, :3, :3].transpose(0, 2, 1) @ T[:, :3, :3])

        def squared_errors(params, group):
            p, r = errors(params, group)
            return np.column_stack([np.sum(e * e, axis=1) for e in (p * 1000, np.rad2deg(r))])

        def fit(group):
            if not len(group):
                raise ValueError(f'No clean {FINGERS[finger]} samples. Re-record this finger.')

            def residual(params):
                p, r = errors(params, group)
                return np.r_[(p / contact.POSITION_SCALE).ravel(), (r / contact.ROTATION_SCALE).ravel()]

            params, _ = contact.fit_joints(initial, joints, len(group), residual)
            return params, squared_errors(params, group)

        def rms(squared):
            return np.sqrt(squared.mean(axis=0)).tolist()

        geometry, fitted = fit(train)
        mm, deg = np.sqrt(fitted).round(12).T  # Ignore roundoff at the cutoffs.
        bad = (mm > 10) | (deg > 6)
        if bad.any():
            train = train[~bad]
            geometry, fitted = fit(train)
        updated.extend(joints)
        angles = counts[:, joints] * geometry[joints, 5] + geometry[joints, 6]
        rows = samples[finger]
        curves = {}
        if all(len(row) > 2 for row in rows):
            t = np.array([row[2] for row in rows]) - rows[0][2]
            curves['time'] = _rms_bins(t[train], .5, fitted)
        else:
            t = np.arange(1, len(rows) + 1)
        curves['angles'] = np.column_stack((t, angles)).tolist()
        training_rms = rms(fitted)
        metrics[finger] = dict(before=rms(squared_errors(base, train)), after=training_rms, train=training_rms,
                               curves=curves, samples=n, rejected=n-len(train))
    if not updated:
        raise ValueError('No synchronized visual samples.')
    return contact._solution(model, geometry, base) | dict(joints=updated, metrics=metrics)
