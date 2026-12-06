"""Tactile slide recording, fitting and preview.

职责：消费 P4 反馈历史，渲染接触对，拟合并保存标定结果。
禁止依赖：直接操作串口、协议帧或控制器内部。
"""
from __future__ import annotations

import time

from nicegui import run, ui
from nicegui.elements.scene.scene_object3d import Object3D

from desktop.core.angle_mapping import get_spec
from desktop.core.contact_calibration import (
    CONTACT_GAP_MS,
    clear_contact,
    counts_from_snapshot,
    initial_mappings,
    model_angles,
    save_contact,
)
from desktop.core.dual_contact_calibration import (
    DualContactCapture, dual_events, joint_coverage, pair_joints, solve_dual_contact,
)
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
        ('S3 connected', snapshot.get('connections', {}).get('s3', {}).get('connected', False)),
    ]


def _pair_name(keys):
    return ' / '.join(f'{FINGER_NAMES[f]} {SEGMENT_NAMES[s]}' for f, s in keys)


def build(hand, _act):
    session = []
    capture = solution = manual = stream = pressure_stream = latest_force = zero_id = None
    stale = solving = recording = False
    patches, arrows, dots = {}, {}, {}
    highlighted = ()
    saved_tail = preview_tail = device_id = None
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
        clear = ui.button('Clear Optional Calibration')
        with clear:
            ui.tooltip('Clear all saved Contact and Visual Calibration results.')
    ui.label(INSTRUCTIONS).classes('text-sm')
    geometry = ui.checkbox('Joint axis translation & rotation', value=False)
    ui.label('Gray: joint calibration | Light blue: fitted pose | Blue: contact pair').classes(
        'text-xs text-slate-500')
    live = label()
    status = label()
    sample_count = label().classes('text-sm')
    coverage_hint = ui.label().classes('text-sm text-slate-700')
    with ui.row().classes('items-center gap-2 text-xs text-slate-700'):
        ui.label('Joint angle coverage').classes('font-medium')
        ui.label('No samples')
        ui.element('span').props('aria-hidden=true').classes('h-2.5 w-20 rounded-full').style(
            f'background: linear-gradient(90deg, {_coverage_color(0)}, {_coverage_color(1)})')
        ui.label('Target reached')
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
                for finger in {sensor // 3 for sensor in event['pair']}:
                    counts[finger] += 1
        sample_count.set_text('Recorded samples · ' + ' · '.join(
            f'{name} {count}' for name, count in reversed(list(zip(FINGER_NAMES, counts)))))

    def update_coverage():
        nonlocal saved_tail, preview_tail, coverage
        saved = session[-1] if session else None
        samples = capture.samples if recording and capture is not None else ()
        preview = samples[-1] if samples else None
        if saved is not saved_tail or preview is not preview_tail:
            rows = [event for trajectory in session for event in trajectory] if saved else []
            if samples:
                rows.extend(dual_events(capture.pair, samples, capture.endpoints, len(session)))
            coverage = joint_coverage(rows, initial_mappings(*(manual or capture.endpoints))) if rows else []
            saved_tail, preview_tail = saved, preview

        visible = recording or saved is not None
        for joint, dot in dots.items():
            color = _coverage_color(coverage[joint].progress if coverage else 0.)
            if dot.color != color:
                dot.material(color)
            if dot.visible_ != visible:
                dot.visible(visible)
        pair = None
        if recording and capture is not None and capture.baseline is not None:
            pair = capture.last_pair or (saved[0]['pair'] if saved else None)
        coverage_hint.set_text(_coverage_hint(pair, coverage) if pair and coverage else '')

    def reset_capture():
        nonlocal capture, latest_force, stream, pressure_stream
        capture = latest_force = stream = pressure_stream = None
        highlight()
        draw_forces(None)
        update_coverage()

    def busy():
        return recording or solving or zero_id is not None

    def start_recording():
        nonlocal recording, device_id
        if busy():
            return
        snapshot = hand.application_snapshot(include_curves=False)
        if not all(ok for _, ok in _preconditions(snapshot)):
            refresh(snapshot)
            return
        device = snapshot.get('motor_firmware_device') or None
        if session and device != device_id:
            status.set_text('P4 changed. Delete the old trajectories before recording.')
            return
        recording, device_id = True, device
        reset_capture()
        status.set_text('Recording contact trajectories…')
        refresh(snapshot)

    def end_recording():
        nonlocal recording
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
        events = [event for rows in session for event in rows]
        solving = True
        status.set_text(f'Solving {len(events)} samples...')
        try:
            mappings = initial_mappings(*manual)
            result = await run.cpu_bound(solve_dual_contact, events, mappings,
                                         optimize_geometry=bool(geometry.value))
            if result:
                solution, stale = result, False
                status.set_text('Fit complete.')
        except Exception as exc:  # noqa: BLE001
            status.set_text(f'Solve failed: {exc}')
        finally:
            solving = False

    def save_result():
        if solution is None or stale or busy() or not save.enabled:
            return
        refresh(hand.application_snapshot(include_curves=False))
        if not save.enabled:
            return
        try:
            save_contact(hand.calibration_snapshot_path, solution,
                         device_id=device_id, endpoints=manual if device_id else None)
        except Exception as exc:  # noqa: BLE001
            status.set_text(f'Save failed: {exc}')
            return
        status.set_text('Saved on this PC. Motor Calibration applies compatible k/b only.')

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
            status.set_text('Options changed. Press Solve.')

    def draw_forces(frame):
        for (finger, segment), arrow in arrows.items():
            index = finger * 3 + segment
            force = None
            if frame is not None and frame.valid_mask & (1 << index):
                force = frame.values[index * 3 : index * 3 + 3]
            draw_force_arrow(arrow, force)

    def refresh(snapshot):
        nonlocal stream, pressure_stream, capture, latest_force, zero_id, manual, stale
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
        online, idle, _, s3 = (ok for _, ok in checks)
        missing = [name for name, ok in checks if not ok]
        values, reason = counts_from_snapshot(snapshot)
        endpoints = tuple(tuple(row[key] for row in snapshot.get('joints', ()))
                          for key in ('manual_min', 'manual_max'))
        same_device = (snapshot.get('motor_firmware_device') or None) == device_id
        if recording and not same_device:
            end_recording()
            status.set_text('P4 changed. Delete the old trajectories before recording.')
        allowed = recording and not missing
        if allowed and manual is not None and endpoints != manual:
            allowed = False
            status.set_text('Manual Min/Max changed. Delete the old trajectories and capture again.')
        now = time.time()
        previous_stream, previous_pressure = stream, pressure_stream
        stream, frames = hand.read_contact_feedback(stream) if online else (None, ())
        pressure_stream, pressures = (hand.read_contact_feedback(pressure_stream, tactile=True)
                                      if recording and s3 else (None, ()))
        if stream is None or (previous_stream is not None and stream[0] is not previous_stream[0]):
            capture = latest_force = None
        if (not allowed or pressure_stream is None or
                (previous_pressure is not None and pressure_stream[0] is not previous_pressure[0])):
            capture = None
        for frame in frames:
            if frame.kind == 'tactile_summary':
                latest_force = frame
        if latest_force is not None and now - latest_force.received_at > CONTACT_GAP_MS / 1000:
            latest_force = None

        if allowed and stream is not None and pressure_stream is not None:
            if capture is None or capture.endpoints != endpoints:
                capture = DualContactCapture(endpoints)
            for pair, samples in capture.observe(frames, pressures, now):
                rows = dual_events(pair, samples, endpoints, len(session))
                manual, stale = endpoints, True
                session.append(rows)
                update_summary()
                status.set_text(f'Trajectory {len(session)} captured.')
        locked = busy()
        zero.set_enabled(online and idle and not locked)
        start.set_enabled(not missing and not locked)
        stop.set_enabled(recording)
        delete.set_enabled(bool(session) and not locked)
        solve_button.set_enabled(bool(session) and not locked)
        save.set_enabled(solution is not None and not stale and not locked and online and idle
                         and same_device and endpoints == manual)
        clear.set_enabled(not locked)
        geometry.set_enabled(not locked)

        links = ()
        text = ''
        if missing:
            text = 'Required: ' + ', '.join(missing)
        elif recording:
            if capture is None or capture.latest is None or now - capture.latest.received_at > CONTACT_GAP_MS / 1000:
                text = 'Waiting for synchronized P4 encoder and S3 pressure data.'
            elif capture.baseline is None:
                text = 'Keep both sensors unloaded for about 2 seconds.'
            elif capture.touching is None:
                text = 'Ready. Slide two sensors in contact, then lift.'
            else:
                keys = [SENSOR_ORDER[i] for i in capture.touching]
                links = tuple(SENSOR_LINKS[key] for key in keys)
                text = _pair_name(keys)
        elif values is None:
            text = reason or ''
        if values is not None and view.models:
            mappings = initial_mappings(*endpoints)
            view.apply('gray', model_angles(values, [m['k'] for m in mappings],
                                            [m['b'] for m in mappings]))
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
    geometry.on_value_change(options_changed)
    update_summary()
    return refresh
