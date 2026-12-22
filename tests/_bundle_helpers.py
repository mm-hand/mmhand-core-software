"""Minimal V8 calibration for tests that move a motor's ABS frame."""
from desktop.core.angle_mapping import get_spec
from desktop.core.calibration_snapshot import get_joint
from desktop.core.protocol import manual_encoder_reference_entry_crc


def add_auto(bundle, joint, **lut):
    low, high = get_spec(joint).urdf_range_deg
    entry = get_joint(bundle, joint, create=True)
    entry['manual'] = dict(min_raw=100, max_raw=5000)
    entry['auto'] = dict(
        min_raw=150, max_raw=4950, k=(high - low) / 4900, b=low,
        manual_crc=manual_encoder_reference_entry_crc(joint, 100, 5000),
        step_deg=5.0, lut=lut,
    )
    return entry
