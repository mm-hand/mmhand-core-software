"""Versioned Contact Calibration recordings and offline replay.

职责：保存接触标定的原始反馈、采集时序和求解样本，支持离线重放。
禁止依赖：不得依赖 UI 或直接操作串口。
"""
import json

import numpy as np

from desktop.paths import atomic_write_json
from .communication.feedback_history import FeedbackFrame
from .dual_contact_calibration import DualContactCapture, dual_events
from .first_contact import rejected

SCHEMA = 'mmhand.contact.recording.v1'
SESSION_SCHEMA = 'mmhand.contact.session.v1'


def write_contact_session(path, trajectories):
    """Publish the ordered selection; a trajectory ID is local to its source recording."""
    entries = [dict(file=source.name, traj=int(traj)) for source, traj in trajectories]
    payload = dict(schema=SESSION_SCHEMA, version=1, trajectories=entries)
    atomic_write_json(path, payload)


def _frame_row(frame):
    return dict(kind=frame.kind, p4_time_ms=frame.p4_time_ms, values=frame.values,
                valid_mask=frame.valid_mask, received_at=frame.received_at,
                sequence=frame.sequence, batch=frame.batch)


def _event_row(event):
    centers = event['centers']
    return dict(event, centers=None if centers is None else centers.tolist())


def _endpoints(values):
    return tuple(tuple(side) for side in values)


class ContactRecording:
    def __init__(self, path, started, device_id, endpoints, first_trajectory, *, finger=None):
        self.path = path
        self.endpoints = endpoints
        path.parent.mkdir(parents=True, exist_ok=True)
        self._write(dict(schema=SCHEMA, started_unix_s=started, device_id=device_id,
                         endpoints=endpoints, first_trajectory=first_trajectory, finger=finger), 'xb')

    def _write(self, row, mode):
        data = (json.dumps(row, allow_nan=False, separators=(',', ':')) + '\n').encode('utf-8')
        # Close each batch so a stopped or interrupted page leaves readable data.
        with self.path.open(mode) as stream:
            stream.write(data)

    def append(self, now, p4, s3, *, active, reset_endpoints, trajectories, first_contacts=None):
        p4_rows = [_frame_row(frame) for frame in p4
                   if frame.kind in ('encoder_raw', 'tactile_summary')]
        # Keep empty and inactive batches: timers and stream resets affect replay.
        batch = dict(now=now, active=active, reset_endpoints=reset_endpoints,
                     p4=p4_rows, s3=[_frame_row(frame) for frame in s3],
                     trajectories=[[_event_row(row) for row in rows] for rows in trajectories])
        if first_contacts is not None:
            batch['first_contacts'] = first_contacts
        self._write(batch, 'ab')


def _frames(rows):
    return [FeedbackFrame(**dict(row, values=tuple(row['values']))) for row in rows]


def read_contact_recording(path, *, recapture=False):
    """Read one file as (header, fitting endpoints, events), ignoring a truncated last batch."""
    return _read(path, recapture, None)


def read_first_contacts(path):
    """Return the original v1 events plus one independent onset diagnostic per saved slide.

    Re-run the live observer from raw packets, never infer an onset from downsampled events.
    A replay disagreement disqualifies the onset, not the original contact samples.
    """
    diagnostics = []
    header, endpoints, events = _read(path, False, diagnostics)
    return header, endpoints, events, diagnostics


def _read(path, recapture, diagnostics):
    replay = recapture or diagnostics is not None
    with open(path, 'rb') as stream:
        header = json.loads(stream.readline())
        if header.get('schema') != SCHEMA:
            raise ValueError('Unsupported contact recording schema')
        endpoints = fitting_endpoints = _endpoints(header['endpoints'])
        capture, events = None, []
        next_trajectory = header['first_trajectory']
        for line in stream:
            if not line.endswith(b'\n'):
                break  # Ignore an interrupted final append, never malformed complete rows.
            row = json.loads(line)
            if not row['active']:
                capture = None
                continue
            if row['reset_endpoints'] is not None:
                endpoints = _endpoints(row['reset_endpoints'])
                if replay:
                    capture = DualContactCapture(endpoints, finger=header.get('finger'))
            slides = []
            if replay and capture is not None:
                slides = capture.observe(_frames(row['p4']), _frames(row['s3']), row['now'])
            if recapture:
                if capture is None:
                    raise ValueError('Contact recording is missing a capture reset')
                trajectories = []
                for pair, samples in slides:
                    trajectories.append(dual_events(pair, samples, endpoints, next_trajectory))
                    next_trajectory += 1
            else:
                trajectories = [[dict(event, pair=tuple(event['pair']), centers=(
                    None if event['centers'] is None else np.asarray(event['centers'], float)))
                    for event in rows] for rows in row['trajectories']]
            if trajectories and not events:
                fitting_endpoints = endpoints
            if diagnostics is not None and trajectories and endpoints != fitting_endpoints:
                raise ValueError('Manual endpoints changed within recording')
            for index, trajectory in enumerate(trajectories):
                events.extend(trajectory)
                if diagnostics is not None and trajectory:
                    head = trajectory[0]
                    item = rejected(head['pair'], 'replay mismatch')
                    if len(slides) == len(trajectories):
                        pair, samples = slides[index]
                        replayed = dual_events(pair, samples, endpoints, head['traj'])
                        if (len(trajectory) == len(replayed) and all(
                                all(a[key] == b[key] for key in ('pair', 'c', 'y', 'traj'))
                                for a, b in zip(trajectory, replayed))):
                            item = capture.first_contacts[index]
                    decision = dict(item, traj=int(head['traj']))
                    if 'first_contacts' in row:
                        saved = row['first_contacts']
                        keys = ('traj', 'accepted', 'c', 'pre_c', 'p4_time_ms', 'encoder_ms')
                        if len(saved) != len(trajectories) or any(
                                decision[k] != saved[index].get(k) for k in keys):
                            raise ValueError('Saved and replayed first contacts disagree')
                    diagnostics.append(decision)
    return header, fitting_endpoints, events
