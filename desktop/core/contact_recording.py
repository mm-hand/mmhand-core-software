"""Versioned Contact Calibration recordings and offline replay.

职责：保存接触标定的原始反馈、采集时序和求解样本，支持离线重放。
禁止依赖：不得依赖 UI 或直接操作串口。
"""
import json

import numpy as np

from .communication.feedback_history import FeedbackFrame
from .dual_contact_calibration import DualContactCapture, dual_events

SCHEMA = 'mmhand.contact.recording.v1'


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

    def append(self, now, p4, s3, *, active, reset_endpoints, trajectories):
        p4_rows = [_frame_row(frame) for frame in p4
                   if frame.kind in ('encoder_raw', 'tactile_summary')]
        # Keep empty and inactive batches: timers and stream resets affect replay.
        self._write(dict(now=now, active=active, reset_endpoints=reset_endpoints,
                         p4=p4_rows, s3=[_frame_row(frame) for frame in s3],
                         trajectories=[[_event_row(row) for row in rows] for rows in trajectories]), 'ab')


def _frames(rows):
    return [FeedbackFrame(**dict(row, values=tuple(row['values']))) for row in rows]


def read_contact_recording(path, *, recapture=False):
    """Read one file as (header, fitting endpoints, events), ignoring a truncated last batch."""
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
                if recapture:
                    capture = DualContactCapture(endpoints, finger=header.get('finger'))
            if recapture:
                if capture is None:
                    raise ValueError('Contact recording is missing a capture reset')
                slides = capture.observe(_frames(row['p4']), _frames(row['s3']), row['now'])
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
            for trajectory in trajectories:
                events.extend(trajectory)
    return header, fitting_endpoints, events
