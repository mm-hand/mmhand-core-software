"""Tactile slide recording, fitting and preview.

职责：消费 P4 反馈历史，渲染接触对，拟合并保存标定结果。
禁止依赖：直接操作串口、协议帧或控制器内部。
"""
from __future__ import annotations

from dataclasses import asdict
import json
import os
from tempfile import NamedTemporaryFile
import time

from nicegui import background_tasks, run, ui
from nicegui.elements.scene.scene_object3d import Object3D

from desktop.core.angle_mapping import get_spec
from desktop.core.contact_calibration import (
    CONTACT_GAP_MS,
    ContactCapture,
    build_trajectory,
    clear_contact,
    counts_from_snapshot,
    infer_pair,
    initial_mappings,
    model_angles,
    save_contact,
    solve_contact,
)
from desktop.core.dual_contact_calibration import (
    DualContactCapture, dual_events, joint_coverage, pair_joints, solve_dual_contact,
)
from desktop.core.session_log import log_session
from desktop.core.tactile_geometry import FINGER_NAMES, SEGMENT_NAMES, SENSOR_LINKS, SENSOR_ORDER, module_points

from .common import label
from .hand_scene import SCENE, HandScene, add_force_arrow, draw_force_arrow, make_camera, register_meshes

INSTRUCTIONS = (
    'With the hand unloaded, zero the tactile sensors and click Start recording. '
    'Slide one sensor along another and lift to finish the trajectory. '
    'Click Stop recording before solving.'
)
GRAY = '#808080'
BLUE = '#153BA8'
TIP_MASK = sum(1 << (finger * 3) for finger in range(5))


class CoverageDot(Object3D, component='contact_coverage_dot.js'):
    pass


def _coverage_color(progress):
    dark, pale = (185, 28, 28), (254, 202, 202)
    return '#' + bytes(round(a + (b - a) * progress) for a, b in zip(dark, pale)).hex()


def _coverage_hint(pair, coverage):
    joint = min(pair_joints(pair), key=lambda i: coverage[i].progress)
    measured = coverage[joint]
    if measured.progress >= 1:
        return 'Angle coverage target reached for this pair.'
    spec = get_spec(joint)
    low, high = spec.urdf_range_deg
    direction = 'Try a different angle'
    if measured.span >= measured.target:
        direction = 'Try an angle between the sampled positions'
    elif measured.progress and spec.urdf_joint_name.endswith(('_mcp_fe_joint', '_pip_joint', '_dip_joint')):
        direction = ('Straighten it a little' if measured.low - low >= high - measured.high
                     else 'Bend it a little')
    return (f'{spec.joint_name} (J{joint:02d}) · {measured.span:.1f}° / {measured.target:.1f}°. '
            f'{direction}, keep both sensors touching, and slide again.')


def _preconditions(snapshot):
    rows = snapshot.get('joints') or []
    return [
        ('P4 online', snapshot.get('communication') == 'Online'),
        ('IDLE', snapshot.get('control_mode') == 'IDLE' and not snapshot.get('busy')),
        ('21/21 Manual', len(rows) == 21 and all(row.get('manual_valid') for row in rows)),
    ]


def _pair_name(keys):
    return ' / '.join(f'{FINGER_NAMES[f]} {SEGMENT_NAMES[s]}' for f, s in keys)


def build(hand, _act):
    session = []
    pending = []
    solution = manual = stream = pressure_stream = latest_force = zero_id = None
    stale = processing = solving = recording = False
    trace = None
    using_dual = False
    capture = ContactCapture()
    patches, arrows, dots = {}, {}, {}
    highlighted = ()
    saved_tail = preview_tail = None
    coverage = []
    register_meshes()

    with ui.row().classes('page-toolbar'):
        zero = ui.button('Tactile sensor force zeroing', color='primary')
        zero.disable()
        start = ui.button('Start recording', color='primary')
        stop = ui.button('Stop recording')
        start.disable()
        stop.disable()
        delete = ui.button('Delete Last Contact Trajectory')
        solve_button = ui.button('Solve')
        save = ui.button('Save Contact Calibration')
        clear = ui.button('Clear Contact Calibration')
    ui.label(INSTRUCTIONS).classes('text-sm')
    with ui.row().classes('items-center gap-4'):
        encoder = ui.checkbox('Encoder correction (k/b)', value=True)
        geometry = ui.checkbox('Joint axis translation & rotation', value=False)
    ui.label('Gray: joint calibration | Light blue: fitted pose | Blue: contact pair').classes(
        'text-xs text-slate-500')
    live = label()
    status = label()
    sample_count = label().classes('text-sm')
    coverage_hint = ui.label().classes('text-sm text-slate-700')
    with ui.row().classes('items-center gap-2 text-xs text-slate-700') as coverage_legend:
        ui.label('Joint angle coverage').classes('font-medium')
        ui.label('No samples')
        ui.element('span').props('aria-hidden=true').classes('h-2.5 w-20 rounded-full').style(
            f'background: linear-gradient(90deg, {_coverage_color(0)}, {_coverage_color(1)})')
        ui.label('Target reached')
    coverage_legend.set_visibility(False)
    scene = ui.scene(grid=False, camera=make_camera(), background_color='#ffffff',
                     **SCENE).classes('w-full')
    view = HandScene(scene)
    sensor_by_link = {link: key for key, link in SENSOR_LINKS.items()}

    def add_sensor(link, parent):
        key = sensor_by_link.get(link)
        if key is None:
            return
        points = module_points(key[1])
        arrows[key] = add_force_arrow(scene, parent, points)
        with parent:
            patch = scene.point_cloud(points.tolist(), point_size=0.005).with_name(link)
            patches[link] = patch.material(BLUE).visible(False)

    def create_models():
        view.add_model('gray', GRAY, 0.85, on_link=add_sensor)
        with scene:
            for joint, _, pivot in view.models['gray']['motors']:
                with pivot:
                    dots[joint] = CoverageDot().with_name(f'J{joint:02d} coverage')
        view.add_model('fitted', '#93c5fd', 0.55)
        view.show('fitted', False)
        update_coverage()

    scene.on('init', create_models)

    def highlight(links=()):
        nonlocal highlighted
        if 'gray' not in view.models or highlighted == links:
            return
        for link in set(highlighted) - set(links):
            patches[link].visible(False)
        for link in set(links) - set(highlighted):
            patches[link].visible(True)
        highlighted = links

    def update_summary():
        counts = [0] * len(FINGER_NAMES)
        for rows in session:
            for event in rows:
                if using_dual:
                    fingers = {sensor // 3 for sensor in event['pair']}
                elif event['y']:
                    fingers = set(event['pair'][:2])
                else:
                    continue
                for finger in fingers:
                    counts[finger] += 1
        sample_count.set_text('Recorded samples · ' + ' · '.join(
            f'{name} {count}' for name, count in reversed(list(zip(FINGER_NAMES, counts)))))

    def update_coverage():
        nonlocal saved_tail, preview_tail, coverage
        coverage_legend.set_visibility(using_dual)
        saved = session[-1] if using_dual and session else None
        samples = capture.samples if using_dual and recording else ()
        preview = samples[-1] if samples else None
        if saved is not saved_tail or preview is not preview_tail:
            rows = [event for trajectory in session for event in trajectory] if saved else []
            if samples:
                rows.extend(dual_events(capture.pair, samples, capture.endpoints, len(session)))
            coverage = joint_coverage(rows, initial_mappings(*(manual or capture.endpoints))) if rows else []
            saved_tail, preview_tail = saved, preview

        visible = using_dual and (recording or saved is not None)
        for joint, dot in dots.items():
            color = _coverage_color(coverage[joint].progress if coverage else 0.)
            if dot.color != color:
                dot.material(color)
            if dot.visible_ != visible:
                dot.visible(visible)
        pair = None
        if using_dual and recording and capture.baseline is not None:
            pair = capture.last_pair or (saved[0]['pair'] if saved else None)
        coverage_hint.set_text(_coverage_hint(pair, coverage) if pair and coverage else '')

    def reset_capture(dual=None):
        nonlocal capture, latest_force, stream, pressure_stream, using_dual
        highlight()
        if dual is not None:
            using_dual = dual
        capture = DualContactCapture() if using_dual else ContactCapture()
        latest_force = stream = pressure_stream = None
        draw_forces(None)
        update_coverage()

    async def finish_slides():
        nonlocal processing, stale, manual
        try:
            while pending:
                fingertip, frames, endpoints = pending.pop(0)
                if manual is not None and endpoints != manual:
                    status.set_text('Manual Min/Max changed. Clear and capture again.')
                    continue
                status.set_text(f'Processing {len(frames)} frames...')
                try:
                    built = await run.cpu_bound(build_trajectory, frames, *endpoints,
                                                len(session), fingertip=fingertip)
                except Exception as exc:  # noqa: BLE001 - show the rejection reason
                    status.set_text(f'Trajectory rejected: {exc}')
                    continue
                if built:
                    manual = endpoints
                    session.append(built['events'])
                    stale = True
                    update_summary()
                    status.set_text(f'Trajectory {len(session)} captured.')
        finally:
            processing = False

    def busy():
        return recording or processing or solving or zero_id is not None

    def trace_event(event, **data):
        nonlocal trace
        if trace is None:
            return
        try:
            trace.write(json.dumps(dict(event=event, **data), separators=(',', ':')) + '\n')
            trace.flush()
        except OSError as exc:
            log_session('CONTACT', f'Capture trace write failed: {exc}')
            failed_trace, trace = trace, None
            try:
                failed_trace.close()
            except OSError:
                pass

    def start_recording():
        nonlocal recording, trace
        if busy() or not start.enabled:
            return
        recording = True
        reset_capture()
        trace_dir = os.environ.get('MMHAND_CONTACT_TRACE_DIR')
        if trace_dir:
            try:
                trace = NamedTemporaryFile(mode='w', encoding='utf-8', dir=trace_dir,
                                           prefix='contact-', suffix='.jsonl', delete=False)
            except OSError as exc:
                log_session('CONTACT', f'Could not open capture trace: {exc}')
            else:
                log_session('CONTACT', f'Capture trace: {trace.name}')
                trace_event('start', now=time.time(), dual=using_dual, trajectories=len(session))
        status.set_text('Recording contact trajectories…')
        refresh(hand.application_snapshot(include_curves=False))

    def end_recording():
        nonlocal recording, trace
        trace_event('stop', now=time.time(), trajectories=len(session))
        if trace is not None:
            trace.close()
            trace = None
        recording = False
        reset_capture()
        status.set_text('Recording stopped. Completed trajectories are ready to solve.' if session
                        else 'Recording stopped.')

    def stop_recording():
        if not recording:
            return
        snapshot = hand.application_snapshot(include_curves=False)
        refresh(snapshot)  # Keep any release already received before the stop click.
        end_recording()
        refresh(snapshot)

    def zero_now():
        nonlocal zero_id
        if busy() or not zero.enabled:
            return
        result = hand.request_tactile_force_zero()
        if result.accepted:
            zero_id = result.operation_id
            reset_capture()
            status.set_text('Zeroing tactile sensors...')
            zero.disable()
        else:
            status.set_text(result.message)

    def delete_last():
        nonlocal solution, stale, manual
        if busy() or not session:
            return
        session.pop()
        stale = bool(session)
        if not session:
            solution = manual = None
        update_summary()
        update_coverage()
        status.set_text(f'Deleted the last trajectory. {len(session)} remain.')

    async def solve_now():
        nonlocal solving, solution, stale
        if busy() or not session:
            return
        if not encoder.value and not geometry.value:
            status.set_text('Select at least one correction.')
            return
        events = [event for rows in session for event in rows]
        solving = True
        status.set_text(f'Solving {len(events)} samples...')
        try:
            mappings = initial_mappings(*manual)
            kb, axis = bool(encoder.value), bool(geometry.value)
            if using_dual:
                result = await run.cpu_bound(solve_dual_contact, events, mappings, optimize_geometry=axis)
            else:
                result = await run.cpu_bound(solve_contact, events, mappings,
                                             optimize_kb=kb, optimize_geometry=axis)
            if result:
                solution, stale = result, False
                excluded = result.get('excluded', ())
                for sample in excluded:
                    joints = ', '.join(f'J{joint:02}' for joint in sample['joints'])
                    log_session('CONTACT', f"Excluded sample {sample['sample']} ({joints}): {sample['reason']}")
                status.set_text(f'Fit complete. {len(excluded)} samples excluded.' if excluded else 'Fit complete.')
        except Exception as exc:  # noqa: BLE001
            status.set_text(f'Solve failed: {exc}')
        finally:
            solving = False

    def save_result():
        if solution is None or stale or busy() or not save.enabled:
            return
        try:
            save_contact(hand.calibration_snapshot_path, solution)
        except Exception as exc:  # noqa: BLE001
            status.set_text(f'Save failed: {exc}')
            return
        status.set_text('Saved. Run Motor Calibration to apply the refined values.')

    def clear_result():
        nonlocal solution, stale, manual
        if busy():
            return
        try:
            clear_contact(hand.calibration_snapshot_path)
        except Exception as exc:  # noqa: BLE001
            status.set_text(f'Clear failed: {exc}')
            return
        session.clear()
        solution = manual = None
        stale = False
        reset_capture()
        update_summary()
        status.set_text('Cleared. Motor Calibration will use the joint-calibration values.')

    def options_changed(_):
        nonlocal solution, stale
        if not busy():
            solution, stale = None, False
            update_encoder_option()
            status.set_text('Options changed. Press Solve.')

    def update_encoder_option():
        joint_fit = using_dual and geometry.value
        if joint_fit and not encoder.value:
            encoder.set_value(True)
        encoder.set_enabled(not busy() and not joint_fit)

    def draw_forces(frame):
        for (finger, segment), arrow in arrows.items():
            index = finger * 3 + segment
            force = None
            if frame is not None and frame.valid_mask & (1 << index):
                force = frame.values[index * 3 : index * 3 + 3]
            draw_force_arrow(arrow, force)

    def refresh(snapshot):
        nonlocal stream, pressure_stream, capture, latest_force, processing, zero_id, manual, stale
        if snapshot is None:
            if recording:
                end_recording()
            else:
                reset_capture()
            return
        if zero_id is not None:
            for operation in snapshot.get('operations', ()):
                if operation['operation_id'] == zero_id and operation['status'] in ('SUCCESS', 'FAILED'):
                    status.set_text(operation['message'])
                    zero_id = None
                    reset_capture()
                    break

        checks = _preconditions(snapshot)
        online, idle, _ = (ok for _, ok in checks)
        s3 = snapshot.get('connections', {}).get('s3', {}).get('connected', False)
        if not (session or busy()) and using_dual != s3:
            reset_capture(s3)
        values, reason = counts_from_snapshot(snapshot)
        endpoints = tuple(tuple(row[key] for row in snapshot.get('joints', ()))
                          for key in ('manual_min', 'manual_max'))
        ready = all(ok for _, ok in checks) and (s3 or not using_dual)
        allowed = recording and ready
        if allowed and using_dual and manual is not None and endpoints != manual:
            allowed = False
            status.set_text('Manual Min/Max changed. Delete the old trajectories and capture again.')
        now = time.time()
        previous_capture = capture
        slides = ()
        previous_stream, previous_pressure = stream, pressure_stream
        stream, frames = hand.read_contact_feedback(stream) if online else (None, ())
        pressure_stream, pressures = (hand.read_contact_feedback(pressure_stream, tactile=True)
                                      if using_dual and s3 else (None, ()))
        if stream is None or (previous_stream is not None and stream[0] is not previous_stream[0]):
            capture = DualContactCapture() if using_dual else ContactCapture()
            latest_force = None
        elif using_dual and (pressure_stream is None or
                            (previous_pressure is not None and pressure_stream[0] is not previous_pressure[0])):
            capture = DualContactCapture()
        for frame in frames:
            if frame.kind == 'tactile_summary':
                latest_force = frame
        if latest_force is not None and now - latest_force.received_at > CONTACT_GAP_MS / 1000:
            latest_force = None

        if allowed and using_dual:
            if capture.endpoints != endpoints:
                capture = DualContactCapture(endpoints)
            slides = capture.observe(frames, pressures, now)
            for pair, samples in slides:
                rows = dual_events(pair, samples, endpoints, len(session))
                manual, stale = endpoints, True
                session.append(rows)
                update_summary()
                status.set_text(f'Trajectory {len(session)} captured.')
        elif allowed:
            slides = capture.observe(frames, now)
            if slides:
                pending.extend((tip, rows, endpoints) for tip, rows in slides)
                if not processing:
                    processing = True
                    background_tasks.create(finish_slides())
        elif capture.latest is not None and not solving:
            capture = DualContactCapture() if using_dual else ContactCapture()

        if trace is not None:
            trace_event(
                'feedback', now=now, allowed=allowed, checks=dict(checks), s3=s3,
                reset=capture is not previous_capture, endpoints=endpoints,
                p4=[asdict(frame) for frame in frames if frame.kind in ('encoder_raw', 'tactile_summary')],
                s3_pressure=[asdict(frame) for frame in pressures],
                completed=[(pair, len(samples)) for pair, samples in slides],
                baseline_ready=using_dual and capture.baseline is not None,
                touching=capture.touching if using_dual else capture.fingertip,
                pending_samples=len(capture.samples) if using_dual else len(capture._samples),
            )

        locked = busy()
        zero.set_enabled(online and idle and not locked)
        start.set_enabled(ready and not locked)
        stop.set_enabled(recording)
        delete.set_enabled(bool(session) and not locked)
        solve_button.set_enabled(bool(session) and not locked)
        save.set_enabled(solution is not None and not stale and not locked and online and idle and endpoints == manual)
        clear.set_enabled(not locked)
        update_encoder_option()
        geometry.set_enabled(not locked)

        links = ()
        text = ''
        if not all(ok for _, ok in checks) and zero_id is None:
            text = 'Required: ' + ', '.join(name for name, ok in checks if not ok)
        elif using_dual:
            if not s3:
                text = 'Dual tactile · Reconnect S3 to capture another slide.'
            elif not recording:
                text = ''
            elif capture.latest is None or now - capture.latest.received_at > CONTACT_GAP_MS / 1000:
                text = 'Dual tactile · Waiting for synchronized P4 encoder and S3 pressure data.'
            elif capture.baseline is None:
                text = 'Dual tactile · Keep both sensors unloaded for about 2 seconds.'
            elif capture.touching is None:
                text = 'Dual tactile · Ready. Slide two sensors in contact, then lift.'
            else:
                keys = [SENSOR_ORDER[i] for i in capture.touching]
                links = tuple(SENSOR_LINKS[key] for key in keys)
                text = 'Dual tactile · ' + _pair_name(keys)
        elif recording:
            text = ('V7 · Slide a fingertip sensor along another finger.'
                    if latest_force is not None and latest_force.valid_mask & TIP_MASK
                    else 'Waiting for fingertip force feedback.')
        elif values is None:
            text = reason or ''
        if values is not None and view.models:
            mappings = initial_mappings(*endpoints)
            view.apply('gray', model_angles(values, [m['k'] for m in mappings],
                                            [m['b'] for m in mappings]))
            if not using_dual and capture.fingertip is not None:
                f, other, segment, gap = infer_pair(values, mappings, capture.fingertip)
                links = (SENSOR_LINKS[f, 0], SENSOR_LINKS[other, segment])
                text = (f'{FINGER_NAMES[f]} tip / {FINGER_NAMES[other]} '
                        f'{SEGMENT_NAMES[segment]} ({gap:.1f} mm)')
            if solution is not None:
                view.set_origins('fitted', solution['origins'])
                view.apply('fitted', model_angles(values, solution['k'], solution['b']))
        if 'fitted' in view.models:
            view.show('fitted', solution is not None and values is not None)
        highlight(links)
        draw_forces(latest_force)
        update_coverage()
        live.set_text(text if zero_id is None else '')

    zero.on_click(zero_now)
    start.on_click(start_recording)
    stop.on_click(stop_recording)
    delete.on_click(delete_last)
    solve_button.on_click(solve_now)
    save.on_click(save_result)
    clear.on_click(clear_result)
    encoder.on_value_change(options_changed)
    geometry.on_value_change(options_changed)
    update_summary()
    return refresh
