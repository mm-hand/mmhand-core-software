"""Passive fingertip onset observer. It never drives slide capture or fitting.

职责：检测并确认首个接触事件，整理接触观测结果。
禁止依赖：UI、通信协议或设备控制。
"""
from collections import deque

import numpy as np

from . import contact_calibration as contact


def rejected(pair, reason):
    return dict(pair=tuple(pair), accepted=False, reason=reason, c=None, pre_c=None,
                pre_batch=None, batch=None, confirm_batch=None,
                pre_p4_time_ms=None, p4_time_ms=None, confirm_p4_time_ms=None,
                pre_encoder_ms=None, encoder_ms=None, confirm_encoder_ms=None,
                dt_ms=None, pressure=None, force=None, pre_dt_ms=None, speed_deg_s=None)


def _zero_packet(raw, pair):
    return any(not any(raw[j] for j in contact.FINGER_JOINTS[i // 3]) for i in pair)


class FirstContact:
    """Latch the first crossing, confirm once, commit only on the original slide release."""
    def __init__(self, endpoints, slopes):
        self.endpoints, self.slopes = endpoints, slopes
        self.idle = deque(maxlen=2)
        self.batch = None
        self.candidate = None
        self.confirmed = False
        self.retry = ''

    def interrupt(self, reason):
        if self.candidate is not None:
            self.retry = reason
        self.idle.clear()
        self.batch = self.candidate = None
        self.confirmed = False

    def _reject(self, reason):
        if self.candidate is not None and self.candidate['reason'] == 'ok':
            self.candidate = rejected(self.candidate['pair'], reason)
        self.retry = self.candidate['reason'] if self.candidate else reason

    def _onset(self, pair, summary, raw, encoder_ms, scores, forces):
        if any(i % 3 for i in pair):
            return rejected(pair, 'tip pair required')
        if len(self.idle) < 2 or any(not all(mask[i] for i in pair) for mask, _, _, _ in self.idle):
            return rejected(pair, self.retry or 'need two unloaded frames')
        if any(not contact.has_pair_encoders(values, pair) for _, values, _, _ in self.idle):
            return rejected(pair, 'missing encoder')
        if _zero_packet(raw, pair) or any(_zero_packet(values, pair) for _, values, _, _ in self.idle):
            return rejected(pair, 'zero encoder packet')
        _, previous, previous_ms, pre_frame = self.idle[-1]
        if self.endpoints is None or previous_ms is None or encoder_ms is None:
            return rejected(pair, 'missing encoder')
        dt = abs(contact._elapsed_ms(encoder_ms, summary.p4_time_ms))
        pre_dt = contact._elapsed_ms(encoder_ms, previous_ms)
        if dt > contact.CONTACT_MATCH_MS or pre_dt <= 0:
            return rejected(pair, 'invalid encoder time')
        c, pre = ([contact.signed_counts(value, lo, hi) for value, lo, hi in zip(values, *self.endpoints)]
                  for values in (raw, previous))
        if not contact.has_pair_encoders(c, pair) or not contact.has_pair_encoders(pre, pair):
            return rejected(pair, 'invalid counts')
        speed = max(abs((c[j] - pre[j]) * self.slopes[j]) for i in pair
                    for j in contact.FINGER_JOINTS[i // 3]) * 1000 / pre_dt
        return dict(pair=pair, accepted=False, reason='ok', c=c, pre_c=pre, dt_ms=dt,
                    pre_batch=pre_frame.batch, batch=summary.batch, confirm_batch=None,
                    pre_p4_time_ms=pre_frame.p4_time_ms, p4_time_ms=summary.p4_time_ms,
                    confirm_p4_time_ms=None, pre_encoder_ms=previous_ms, encoder_ms=encoder_ms,
                    confirm_encoder_ms=None,
                    pre_dt_ms=pre_dt, speed_deg_s=float(speed),
                    pressure=[float(scores[i]) for i in pair], force=[float(forces[i]) for i in pair])

    def observe(self, summary, raw, encoder_ms, valid, scores, thresholds, forces, pair, sliding):
        if self.batch is not None and (summary.batch - self.batch) % 256 != 1:
            self.idle.clear()
            self._reject('batch gap')
        self.batch = summary.batch
        loaded = tuple(map(int, np.flatnonzero(scores > thresholds)))
        if len(loaded) == 1 and self.candidate is None:
            self.retry = 'one tip triggered first'
        if self.candidate is None and pair is not None:
            self.candidate = self._onset(pair, summary, raw, encoder_ms, scores, forces)
            if self.candidate['reason'] != 'ok':
                self.retry = self.candidate['reason']
            else:
                self.retry = ''
        elif self.candidate is not None:
            expected = self.candidate['pair']
            if not all(valid[i] for i in expected):
                self._reject('invalid sensor')
            elif _zero_packet(raw, expected):
                self._reject('zero encoder packet')
            elif len(loaded) <= 2 and any(i not in expected for i in loaded):
                self._reject('pair changed')
            elif not self.confirmed and len(loaded) <= 2:
                if loaded == expected:
                    self.confirmed = True
                    if self.candidate['reason'] == 'ok':
                        self.candidate.update(confirm_batch=summary.batch, confirm_p4_time_ms=summary.p4_time_ms,
                                              confirm_encoder_ms=encoder_ms)
                else:
                    self._reject('unconfirmed onset')
        if len(loaded) > 2:
            self._reject('third module')
        if loaded:
            self.idle.clear()
        else:
            self.idle.append((valid & (forces <= contact.CONTACT_FORCE_OFF), raw, encoder_ms, summary))
            # A lone spike without a legacy slide may re-arm only after two clean frames.
            if not sliding and len(self.idle) == 2:
                self.candidate = None
                self.confirmed = False
                self.retry = ''

    def finish(self, pair):
        item = self.candidate
        if item is None or item['pair'] != pair:
            item = rejected(pair, 'pair changed')
        elif not self.confirmed and item['reason'] == 'ok':
            item = rejected(pair, 'unconfirmed onset')
        self.candidate = None
        self.confirmed = False
        self.retry = ''
        return dict(item, accepted=item['reason'] == 'ok')
