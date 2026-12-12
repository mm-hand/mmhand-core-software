"""Inspect D435 dual-IR frame clocks without opening P4 or saving images."""

import argparse
from collections import Counter
from importlib.metadata import version
import math
from statistics import median
import sys
import time


PROFILES = ((848, 480, 30), (640, 480, 30), (640, 480, 15))
METADATA = ('sensor_timestamp', 'frame_timestamp', 'backend_timestamp', 'time_of_arrival')


def read_frame(rs, frame):
    fields = {}
    for name in METADATA:
        key = getattr(rs.frame_metadata_value, name, None)
        try:
            fields[name] = (frame.get_frame_metadata(key)
                            if key is not None and frame.supports_frame_metadata(key) else None)
        except RuntimeError:
            fields[name] = 'read error'
    domain = str(frame.get_frame_timestamp_domain()).rsplit('.', 1)[-1]
    return frame.get_frame_number(), domain, frame.get_timestamp(), fields


def pair_state(left, right, now_ms):
    if left is None or right is None:
        return 'missing IR eye'
    _, a_domain, a, _ = left
    _, b_domain, b, _ = right
    if not (math.isfinite(a) and math.isfinite(b)):
        return 'non-finite timestamp'
    if a_domain != b_domain:
        return 'mixed domains'
    if abs(a - b) > 12:
        return 'left/right mismatch >12 ms'
    if a_domain != 'global_time':
        return 'paired, not global_time'
    if abs(now_ms - (a + b) / 2) > 1000:
        return 'global_time >1 s from host'
    return 'passes console timestamp gate'


def spread(values):
    if not values:
        return 'n/a'
    return f'{min(values):.3f} / {median(values):.3f} / {max(values):.3f}'


def show_report(rows, timeouts):
    gates = Counter(pair_state(left, right, wall) for _, wall, left, right in rows)
    skew = [abs(left[2] - right[2]) for _, _, left, right in rows
            if left is not None and right is not None and left[1] == right[1]
            and math.isfinite(left[2]) and math.isfinite(right[2])]
    print(f'Framesets: {len(rows)}; waits with no frame: {timeouts}')
    print(f'Legacy global_time gate: {dict(gates)}')
    print(f'Same-domain left/right difference [ms] min/median/max: {spread(skew)}')
    arrivals = [row[0] for row in rows]
    print(f'Host dequeue interval [ms] min/median/max: {spread([b-a for a,b in zip(arrivals, arrivals[1:])])}')
    for i in (2, 3):
        frames = [row[i] for row in rows if row[i] is not None]
        diffs = [(b[0] - a[0], b[2] - a[2]) for a, b in zip(frames, frames[1:]) if a[1] == b[1]]
        print(f'IR{i-1}: {dict(Counter(frame[1] for frame in frames))}; '
              f'missing={len(rows)-len(frames)}, repeats={sum(n == 0 or t == 0 for n,t in diffs)}, '
              f'reversals={sum(n < 0 or t < 0 for n,t in diffs)}, skipped numbers={sum(max(0,n-1) for n,_ in diffs)}')
        print(f'  Timestamp interval [ms] min/median/max: {spread([t for _, t in diffs if math.isfinite(t)])}')
        age = [wall - frame[2] for _, wall, *eyes in rows if (frame := eyes[i - 2]) is not None
               and frame[1] in ('system_time', 'global_time') and math.isfinite(frame[2])]
        print(f'  Host wall time minus frame timestamp [ms] min/median/max: {spread(age)}')
        for name in METADATA:
            values = [frame[3][name] for frame in frames]
            samples = [value for value in values if isinstance(value, int)]
            print(f'  {name}: {len(samples)}/{len(frames)} values; '
                  f'read errors={values.count("read error")}; sample={samples[:3]}')
        for frame in frames[:3]:
            print(f'  frame={frame[0]} timestamp_ms={frame[2]:.3f} domain={frame[1]}')
    return gates['passes console timestamp gate']


def make_config(rs, device, profile):
    config = rs.config()
    config.enable_device(device.get_info(rs.camera_info.serial_number))
    width, height, fps = profile
    for eye in (1, 2):
        config.enable_stream(rs.stream.infrared, eye, width, height, rs.format.y8, fps)
    return config


def run_pass(rs, context, device, profile, enabled, warmup, seconds):
    sensor = device.first_depth_sensor()
    option = rs.option.global_time_enabled
    original = sensor.get_option(option) if sensor.supports(option) else None
    pipeline = rs.pipeline(context)
    config = make_config(rs, device, profile)
    rows, timeouts = [], 0
    try:
        if original is not None:
            sensor.set_option(option, float(enabled))
        actual = pipeline.start(config)
        try:
            streams = [actual.get_stream(rs.stream.infrared, eye).as_video_stream_profile() for eye in (1, 2)]
            print('Actual streams: ' + ', '.join(f'IR{eye} {p.width()}x{p.height()}@{p.fps()} {p.format()}'
                                                for eye, p in enumerate(streams, 1)))
            print(f'global_time_enabled: requested={enabled}; '
                  f'readback={sensor.get_option(option) if original is not None else "unsupported"}')
            begin = time.monotonic() + warmup
            while time.monotonic() < begin + seconds:
                ok, group = pipeline.try_wait_for_frames(1200)
                received, wall_ms = time.monotonic(), time.time() * 1000
                if received < begin:
                    continue
                if not ok:
                    timeouts += 1
                    continue
                left, right = (group.get_infrared_frame(eye) for eye in (1, 2))
                rows.append((received * 1000, wall_ms, read_frame(rs, left) if left else None,
                             read_frame(rs, right) if right else None))
        finally:
            pipeline.stop()
    finally:
        if original is not None and sensor.get_option(option) != original:
            sensor.set_option(option, original)
    if not rows or not any(row[2] for row in rows) or not any(row[3] for row in rows):
        show_report(rows, timeouts)
        raise RuntimeError('Missing infrared frames; cannot judge timestamp support.')
    return show_report(rows, timeouts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=10, help='seconds to inspect per pass')
    parser.add_argument('--warmup', type=float, default=3, help='seconds to discard at stream startup')
    args = parser.parse_args()
    if not (0 < args.seconds <= 60 and 0 <= args.warmup <= 15):
        parser.error('use 0 < --seconds <= 60 and 0 <= --warmup <= 15')
    try:
        import pyrealsense2 as rs

        context = rs.context()
        devices = [d for d in context.query_devices() if 'D435' in d.get_info(rs.camera_info.name)]
        if len(devices) != 1:
            raise RuntimeError(f'Expected one D435, found {len(devices)}. Leave only the intended D435 attached.')
        device, = devices
        info = lambda key: device.get_info(key) if device.supports(key) else 'unknown'
        print(f'{info(rs.camera_info.name)}; firmware={info(rs.camera_info.firmware_version)}; '
              f'USB={info(rs.camera_info.usb_type_descriptor)}; pyrealsense2={version("pyrealsense2")}')
        pipeline = rs.pipeline(context)
        for profile in PROFILES:
            if make_config(rs, device, profile).can_resolve(rs.pipeline_wrapper(pipeline)):
                break
        else:
            raise RuntimeError('No matching dual-IR profile could be resolved; check camera access and USB.')
        passed = run_pass(rs, context, device, profile, True, args.warmup, args.seconds)
        if not passed and device.first_depth_sensor().supports(rs.option.global_time_enabled):
            print('\nComparing the same stream with SDK global conversion disabled:')
            run_pass(rs, context, device, profile, False, args.warmup, args.seconds)
        return 0
    except (RuntimeError, ImportError) as exc:
        print(f'D435 probe failed: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
