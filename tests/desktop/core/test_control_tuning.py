"""Offline metrics used by the adaptive bench."""
import math

from desktop.core.control_tuning import reversal_metrics, sine_metrics


def test_sine_fit_separates_phase_and_amplitude():
    rows=[dict(t=i*.01,q=4*math.sin(2*math.pi*.2*(i*.01-.3)),
               target=5*math.sin(2*math.pi*.2*i*.01)) for i in range(4000)]
    result=sine_metrics(rows,.2,10)
    assert abs(result['amplitude_ratio']-.8)<1e-8
    assert abs(result['phase_delay_s']-.3)<1e-8
    assert result['harmonic_residual_rmse_deg']<1e-8


def test_nearly_motionless_sine_does_not_report_a_meaningful_phase_delay():
    rows=[dict(t=i*.01,q=.02*math.sin(2*math.pi*.2*i*.01),
               target=5*math.sin(2*math.pi*.2*i*.01)) for i in range(1000)]
    result=sine_metrics(rows,.2)
    assert result['valid'] and not result['phase_identifiable']
    assert result['phase_delay_s'] is None and result['amplitude_ratio']<.01


def test_reversal_count_and_latency_do_not_invent_missing_responses():
    rows=[dict(t=i*.01,q=0,target=5*math.sin(2*math.pi*.2*i*.01)) for i in range(2000)]
    result=reversal_metrics(rows,.2)
    assert not result['valid'] and result['missed']>0
    assert result['median_s'] is None
