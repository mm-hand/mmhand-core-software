"""Pair timestamped observations and fit the optional visual hand model.

职责：配对并记录双目位姿与磁编读数，使用接触标定的参数和 LM 拟合。
禁止依赖：不导入 UI，不发送设备指令。
"""
from bisect import bisect_right
from collections import deque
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
# Fixed mounts from the tag-plate CAD, followed by detector X/Y/Z = CAD -Z/-X/+Y.
_TAG = np.eye(4)
_TAG[:3, :3] = [[0., -1., 0.], [0., 0., 1.], [-1., 0., 0.]]
PALM_TAG = origin_matrix((.013026, -.059043, .046275), (3.141593, -1.570796, 0.)) @ _TAG
TIP_TAG = origin_matrix((-.000022, .057609, .007843), (1.570796, -.20944, 1.570796)) @ _TAG
POSITION_SCALE = .0005
ROTATION_SCALE = np.deg2rad(1.)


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
        for finger, _, _, counts, pose in paired:
            self.samples[finger].append((counts, pose))

    def _interpolate(self, a, b, fraction, joints):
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


def solve_visual(samples, mappings, *, urdf_path=DEFAULT_URDF_PATH):
    model = Kinematics(urdf_path)
    base = contact._geometry_from_mappings(mappings)
    geometry, updated, metrics = base.copy(), [], {}
    for finger, rows in samples.items():
        if not rows:
            continue
        joints = list(contact.FINGER_JOINTS[finger])
        counts = np.zeros((len(rows), len(model.names)))
        counts[:, joints] = [c for c, _ in rows]
        target = np.asarray([T for _, T in rows])
        if target.shape != (len(rows), 4, 4) or not np.isfinite(target).all() or not np.isfinite(counts).all():
            raise ValueError(f'Invalid {FINGERS[finger]} observations.')
        n_train = max(1, int(.8 * len(rows)))
        train = slice(0, n_train)
        check = slice(n_train, None) if n_train < len(rows) else train
        columns = contact._PARAM_COLUMNS[joints].ravel()

        def errors(params, group):
            T = tag_predictions(model, params, counts[group], finger)
            obs = target[group]
            return T[:, :3, 3] - obs[:, :3, 3], _rotation_vectors(obs[:, :3, :3].transpose(0, 2, 1) @ T[:, :3, :3])

        def unpack(values):
            params = geometry.copy()
            params.ravel()[columns] = values
            return params

        def residual(values):
            p, r = errors(unpack(values), train)
            return np.r_[(p / POSITION_SCALE).ravel(), (r / ROTATION_SCALE).ravel()]

        values, _ = contact._levenberg_marquardt(residual, base.ravel()[columns],
                                                 contact._STEP_BY_COLUMN[columns % 7], contact.SOLVE_ITERATIONS)
        geometry = unpack(values)
        updated.extend(joints)

        def rms(params):
            p, r = errors(params, check)
            return [float(np.sqrt(np.mean(np.sum(e * e, axis=1))) * scale)
                    for e, scale in ((p, 1000.), (r, 180. / np.pi))]

        metrics[finger] = dict(before=rms(base), after=rms(geometry), samples=len(rows), holdout=len(rows) - n_train)
    if not updated:
        raise ValueError('No synchronized visual samples.')
    return contact._solution(model, geometry, base) | dict(joints=updated, metrics=metrics)
