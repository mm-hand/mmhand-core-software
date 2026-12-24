"""Simulated tightening only. No transport, backend, clock, or hardware."""
from dataclasses import replace

import pytest

from desktop.core.host_calibration import config
from desktop.core.host_calibration.math import deg_to_encoder_count, wrap_encoder_count
from desktop.core.kinematics import joint_limits
from desktop.core.manual_tightening import ManualTightening, Sample, Tighten, TorqueOff


# Ring J04 crosses zero; M05 pulls toward Manual MAX (decreasing model angle).
RING = Sample(time_ms=0, joint=4, saved_manual=(14336, 2048), raw=0, loads={5: 0, 6: 0},
              maintenance_idle=True, encoder_age_ms=0, servo_age_ms=0)


@pytest.mark.parametrize('sign', [-1, 1])
def test_integrate_calibration_speed_without_backlog_or_reverse(sign):
    intent = Tighten(5, sign * 400)
    target, remainder = 1000, 0
    for expected in (8, 16, 25, 33, 40, 40):
        target, remainder = intent.advance(target, 1000, 21, remainder)
        assert (target - 1000) * sign == expected
    # A stalled motor does not accumulate catch-up steps beyond its lead limit.
    assert intent.advance(target, target, 20, remainder)[0] == target + sign * 8
    overtook = target + sign * 20
    assert intent.advance(target, overtook, 20, remainder)[0] == overtook
    with pytest.raises(RuntimeError, match='40 counts'):
        intent.advance(target, target - sign * 41, 20, remainder)


@pytest.mark.parametrize('joint', range(21))
def test_every_motor_has_one_signed_tighten_intent_and_one_local_release(joint):
    hold = ManualTightening()
    lo, hi = joint_limits()[joint]
    span = deg_to_encoder_count(hi - lo)
    motors = config.joint_motors(joint)
    sample = replace(RING, joint=joint, saved_manual=(0, span), raw=span // 2,
                     loads={m: 199 for m in motors})
    for m in motors:
        assert hold.press(m, sample) == Tighten(m, 400 * config.shorten_sign(m))
        assert hold.press(m, sample) is None
        assert hold.press(5, RING) is None
        assert hold.stop() == TorqueOff(m)
        assert hold.stop() is None
        assert hold.feedback(replace(sample, time_ms=20)) is None


@pytest.mark.parametrize('raw', [14336, 2048, 0])
@pytest.mark.parametrize('motor, other', [(5, 6), (6, 5)])
@pytest.mark.parametrize('other_load', [199, 200])
def test_position_and_opposite_load_alone_never_block_slack_take_up(raw, motor, other, other_load):
    hold = ManualTightening()
    sample = replace(RING, raw=raw, loads={motor: 199, other: other_load})
    assert hold.press(motor, sample) == Tighten(motor, 400)
    for t in range(100, 1100, 100):
        assert hold.feedback(replace(sample, time_ms=t)) is None
    assert hold.stop() == TorqueOff(motor)


@pytest.mark.parametrize('motor, other, raw', [(5, 6, 2048), (6, 5, 14336)])
@pytest.mark.parametrize('load', [200, -200, 0x400 | 200, 500])
def test_at_limit_high_load_blocks_only_its_own_motor(motor, other, raw, load):
    hold = ManualTightening()
    sample = replace(RING, raw=raw)
    high = replace(sample, time_ms=20, loads={motor: load, other: 199})
    assert hold.press(motor, high) is None
    assert hold.press(motor, sample) == Tighten(motor, 400)
    assert hold.feedback(high) == TorqueOff(motor)
    for t in range(120, 920, 100):
        assert hold.feedback(replace(high, time_ms=t)) is None
    assert hold.stop() is None
    assert hold.press(other, high) == Tighten(other, 400)


def test_both_high_block_both_without_latching_a_jam():
    hold = ManualTightening()
    hold.press(5, RING)
    high = replace(RING, time_ms=20, loads={5: 200, 6: -220})
    assert hold.feedback(high) == TorqueOff(5)
    for motor in (5, 6):
        assert hold.press(motor, high) is None
    assert hold.press(6, replace(high, loads={5: 200, 6: 0})) == Tighten(6, 400)


def test_single_tendon_stops_at_threshold_without_an_opposite_motor():
    hold = ManualTightening()
    single = replace(RING, joint=5, saved_manual=(0, 4733), raw=1600, loads={7: 199})
    assert hold.press(7, single) == Tighten(7, 400)
    assert hold.feedback(replace(single, time_ms=20, loads={7: 200})) == TorqueOff(7)
    assert hold.feedback(replace(single, time_ms=40)) is None
    assert hold.stop() is None


@pytest.mark.parametrize('bad', [
    dict(maintenance_idle=False), dict(saved_manual=None), dict(saved_manual=(0, 0)),
    dict(saved_manual=(-1, 4095)), dict(saved_manual=(12288, 16384)),
    dict(saved_manual=(2048, 14336)), dict(saved_manual=(0, 8192)),
    dict(raw=None), dict(raw=-1), dict(raw=16384), dict(encoder_age_ms=301),
    dict(servo_age_ms=501), dict(servo_age_ms=-1), dict(loads={5: 0}),
    dict(loads={5: None, 6: 0}), dict(loads={5: 0, 6: None}),
])
def test_bad_feedback_blocks_both_and_stops_active_without_resume(bad):
    hold = ManualTightening()
    invalid = replace(RING, time_ms=20, **bad)
    assert hold.press(5, invalid) is None and hold.press(6, invalid) is None
    assert hold.press(5, RING) == Tighten(5, 400)
    assert hold.feedback(invalid) == TorqueOff(5)
    assert hold.feedback(replace(RING, time_ms=40)) is None
    assert hold.stop() is None


@pytest.mark.parametrize('time_ms', [-1, 0, 301])
def test_bad_sample_time_ends_hold_without_restarting(time_ms):
    hold = ManualTightening()
    assert hold.press(5, RING) == Tighten(5, 400)
    assert hold.feedback(replace(RING, time_ms=time_ms)) == TorqueOff(5)
    assert hold.feedback(replace(RING, time_ms=400)) is None
    assert hold.stop() is None


@pytest.mark.parametrize('lag', [dict(encoder_age_ms=200), dict(servo_age_ms=200)])
def test_rereading_cached_data_does_not_complete_a_jam_window(lag):
    hold = ManualTightening()
    hold.press(5, RING)
    high = replace(RING, time_ms=20, loads={5: 200, 6: 0})
    assert hold.feedback(high) == TorqueOff(5)
    assert hold.feedback(replace(high, time_ms=220, **lag)) is None
    for t in (420, 620):
        assert hold.feedback(replace(high, time_ms=t)) is None
    assert hold.stop() is None
    assert hold.press(6, RING) == Tighten(6, 400)


@pytest.mark.parametrize('span', [4096 - 361, 4096 + 360, 4096 + 361, 2975])
def test_span_offset_allows_holding_but_changed_pair_aborts(span):
    hold = ManualTightening()
    sample = replace(RING, saved_manual=(0, span))
    assert hold.press(5, sample) == Tighten(5, 400)
    assert hold.feedback(replace(sample, time_ms=20)) is None
    assert hold.feedback(replace(RING, time_ms=40)) == TorqueOff(5)


@pytest.mark.parametrize('motor, other', [(5, 6), (6, 5)])
def test_sustained_midrange_jam_stops_immediately_then_locks_both_until_inspection(motor, other):
    hold = ManualTightening()
    assert hold.press(motor, RING) == Tighten(motor, 400)
    high = replace(RING, time_ms=20, loads={motor: 200, other: 199})
    assert hold.feedback(high) == TorqueOff(motor)
    assert hold.watching and not hold.is_locked(4)
    assert hold.press(other, RING) is None
    # Observe only after the measured-position hold. Raw jitter wraps 0.
    for t in (220, 420, 620):
        assert hold.feedback(replace(high, time_ms=t, raw=wrap_encoder_count(t // 100 - 4))) is None
    assert hold.stop() is None
    assert hold.press(5, RING) is None and hold.press(6, RING) is None
    unrelated = replace(RING, joint=0, loads={0: 0, 1: 0})
    assert hold.press(0, unrelated) == Tighten(0, 400)
    assert hold.stop() == TorqueOff(0)
    hold.reset_after_inspection(0)
    assert hold.press(other, RING) is None
    assert hold.is_locked(4) and not hold.watching
    hold.reset_after_inspection(4)
    assert not hold.is_locked(4)
    assert hold.press(other, RING) == Tighten(other, 400)


@pytest.mark.parametrize('change', [dict(raw=100), dict(loads={5: 199, 6: 0}),
                                    dict(loads={5: 200, 6: 200}), dict(raw=None), None])
def test_incomplete_jam_evidence_neither_locks_nor_resumes(change):
    hold = ManualTightening()
    hold.press(5, RING)
    high = replace(RING, time_ms=20, loads={5: 200, 6: 0})
    assert hold.feedback(high) == TorqueOff(5)
    if change is None:
        assert hold.stop() is None  # Interrupted observation cannot latch a jam.
    else:
        assert hold.feedback(replace(high, time_ms=120, **change)) is None
    for t in (220, 420, 620, 820):
        assert hold.feedback(replace(high, time_ms=t)) is None
    assert hold.stop() is None
    assert hold.press(6, RING) == Tighten(6, 400)
