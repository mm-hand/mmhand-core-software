"""Tactile slide recording, fitting and preview.

职责：消费 P4 反馈历史，渲染接触对，拟合并保存标定结果。
禁止依赖：直接操作串口、协议帧或控制器内部。
"""
from __future__ import annotations

import time
from collections import Counter
from datetime import datetime
from itertools import combinations
from secrets import token_urlsafe

from nicegui import run, ui

from desktop.core.angle_mapping import get_spec
from desktop.core.contact_calibration import (
    CONTACT_GAP_MS, FINGER_JOINTS,
    clear_contact,
    counts_from_snapshot,
    initial_mappings,
    model_angles,
    save_contact,
)
from desktop.core.contact_recording import ContactRecording, write_contact_session
from desktop.core.first_contact import rejected
from desktop.core.dual_contact_calibration import (
    DualContactCapture, dual_events, joint_coverage, pair_joints, solve_dual_contact,
)
from desktop.core.tactile_geometry import FINGER_NAMES, SEGMENT_NAMES, SENSOR_LINKS, SENSOR_ORDER, module_points
from desktop.paths import LOG_DIR

from .common import calibration_table, label
from .hand_scene import SCENE, HandScene, add_force_arrow, draw_force_arrow, make_camera

INSTRUCTIONS = 'Zero unloaded sensors. Slide two pads together and lift to finish the trajectory.'
GRAY = '#808080'
BLUE = '#153BA8'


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


def _endpoints(snapshot):
    return tuple(tuple(row[key] for row in snapshot.get('joints', ()))
                 for key in ('manual_min', 'manual_max'))


def _retry_text(reason):
    if reason == 'one tip triggered first':
        return 'Strict onset skipped: one tip triggered first. Continue sliding gently, then release.'
    return f'Strict onset skipped: {reason}'


def _first_text(item, phase):
    if item['reason'] != 'ok':
        return _retry_text(item['reason'])
    a, b = (FINGER_NAMES[i // 3] for i in item['pair'])
    pressure, force = item['pressure'], item['force']
    return (f"{phase} {a}/{b} · pressure {pressure[0]:.1f}/{pressure[1]:.1f} · "
            f"force {force[0]:.1f}/{force[1]:.1f} · peak joint speed {item['speed_deg_s']:.1f}°/s · "
            f"Δt {item['dt_ms']} ms")


def build(hand, _act):
    session, pending = [], []
    sources = {}  # Only entries referenced by session or pending are retained.
    manifest = None
    selected = None
    next_id = 0
    archive = capture = solution = manual = stream = pressure_stream = latest_force = zero_id = None
    stale = solving = recording = False
    patches, arrows = {}, {}
    highlighted = ()
    displayed = device_id = generation = None
    coverage = []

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
    with ui.column().classes('w-full gap-1 text-xs'):
        with ui.row().classes('w-full items-center no-wrap gap-3 overflow-x-auto whitespace-nowrap'):
            ui.label('Gray: joint calibration | Light blue: fitted pose | Blue: contact pair').classes('text-slate-500')
            live = label().classes('shrink-0')
            sample_file = label().classes('ml-auto truncate min-w-0')
        with ui.row().classes('w-full items-center no-wrap gap-3 overflow-x-auto whitespace-nowrap'):
            status = label().classes('shrink-0')
            status.set_text(INSTRUCTIONS)
            coverage_hint = label().classes('shrink-0')
        with ui.row().classes('w-full items-center gap-2'):
            slide_counts = label().classes('font-semibold text-blue-800')
            manifest_status = label().classes('ml-auto')
        with ui.row().classes('w-full items-center gap-2'):
            ui.label('Optional strict onset:')
            first_status = label()
            first_counts = label().classes('text-slate-600')
    scene = ui.scene(grid=False, camera=make_camera(), background_color='#ffffff',
                     **SCENE).classes('w-full shrink-0').style('height:clamp(300px, 42dvh, 540px)')
    cells, actions = calibration_table(FINGER_NAMES, ('Gap P90 mm', 'Center P90 mm'), lambda i: record_one(i))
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

    def retained():
        return [rows for rows in session if all(sensor // 3 != selected for sensor in rows[0]['pair'])]

    def update_first_counts():
        def count(slides):
            return Counter(rows[0]['pair'] for rows in slides if sources[rows[0]['traj']][1]['accepted'])

        def contact_samples(slides):
            totals = Counter()
            for rows in slides:
                pair = rows[0]['pair']
                if all(i % 3 == 0 for i in pair):
                    totals[pair] += len(rows) - 1  # never count the release
            return totals

        saved, staged = count(session), count(pending)
        frames, new_frames = contact_samples(session), contact_samples(pending)
        labels, frame_labels = [], []
        for a, b in combinations(range(4, -1, -1), 2):
            key = b * 3, a * 3
            name = f'{FINGER_NAMES[a][0]}–{FINGER_NAMES[b][0]}'
            suffix = f' (+{staged[key]} staged)' if staged[key] else ''
            labels.append(f'{name} {saved[key]}{suffix}')
            extra = f' (+{new_frames[key]} staged)' if new_frames[key] else ''
            frame_labels.append(f'{name} {frames[key]}{extra}')
        slide_counts.set_text(f'Shared tip samples: {sum(frames.values())} · ' + ' · '.join(frame_labels))
        first_counts.set_text('Completed: ' + ' · '.join(labels))

    def publish_selection():
        keep = [rows[0]['traj'] for rows in session]
        for traj in sources.keys() - set(keep):
            del sources[traj]
        update_first_counts()
        try:
            write_contact_session(manifest, [(sources[traj][0], traj) for traj in keep])
        except (OSError, ValueError) as exc:
            manifest_status.set_text(f'Session list failed — not valid for formal experiments: {exc}')
        else:
            manifest_status.set_text(f'Session: {manifest.name}')

    def update_coverage():
        nonlocal displayed, coverage
        samples = capture.samples if recording and capture is not None else ()
        key = (id(session[-1]) if session else None, len(session), selected, len(pending),
               id(samples[-1]) if samples else None, id(solution), stale)
        if displayed != key:
            displayed = key
            slides = session if selected is None else retained() + pending
            rows = [event for slide in slides for event in slide]
            counts = [0] * len(FINGER_NAMES)
            for slide in slides:
                for sensor in slide[0]['pair']:
                    counts[sensor // 3] += len(slide)
            if samples:
                rows.extend(dual_events(capture.pair, samples, capture.endpoints, -1))
            coverage = joint_coverage(rows, initial_mappings(*(manual or capture.endpoints))) if rows else []
            metrics = solution['metrics'] if solution and not stale and selected is None else {}
            for i, row in cells.items():
                row[0].set_text(str(counts[i]))
                for cell, j in zip(row[1:6], (20 if i == 4 else None, *FINGER_JOINTS[i][:4])):
                    item = coverage[j] if coverage and j is not None else None
                    cell.set_text(f'{item.span:.1f}' if item and item.progress else '—')
                    cell.classes(remove='bg-amber-100 bg-green-100',
                                 add=('bg-green-100' if item.progress >= 1 else 'bg-amber-100')
                                 if item and item.progress else '')
                for cell, metric in zip(row[6:], ('gap_mm', 'alignment_mm')):
                    cell.set_text(f'{metrics[i][metric]:.2f}' if i in metrics else '—')
        pair = capture.last_pair if recording and capture else None
        coverage_hint.set_text(_coverage_hint(pair, coverage) if pair and coverage else '')

    def reset_capture():
        nonlocal capture, latest_force, stream, pressure_stream
        capture = latest_force = stream = pressure_stream = None
        highlight()
        draw_forces(None)
        update_coverage()

    def reset_session():
        nonlocal archive, selected, solution, manual, recording, stale, manifest
        session.clear()
        pending.clear()
        sources.clear()
        manifest = None
        first_status.set_text('')
        manifest_status.set_text('')
        update_first_counts()
        archive = selected = solution = manual = None
        recording = stale = False
        sample_file.set_text('')
        reset_capture()

    def sync_calibration(snapshot):
        nonlocal generation
        current = snapshot.get('calibration_generation', 0)
        if current != generation and (recording or session):
            reset_session()
            status.set_text('Calibration changed. Record new trajectories.')
        generation = current

    def busy():
        return recording or solving or zero_id is not None

    def record_one(i):
        if not recording:
            start_recording(i)
        elif selected == i:
            stop_recording()

    def start_recording(finger=None):
        nonlocal archive, recording, device_id, selected, next_id, manifest
        if busy():
            return
        snapshot = hand.application_snapshot(include_curves=False)
        sync_calibration(snapshot)
        if not all(ok for _, ok in _preconditions(snapshot)):
            refresh(snapshot)
            return
        device = snapshot.get('motor_firmware_device') or None
        if session and device != device_id:
            status.set_text('P4 changed. Delete the old trajectories before recording.')
            return
        if session and manual != _endpoints(snapshot):
            status.set_text('Manual Min/Max changed. Delete the old trajectories and capture again.')
            return
        next_id = session[-1][0]['traj'] + 1 if session else 0
        started = time.time()
        stamp = datetime.fromtimestamp(started).strftime('%Y%m%d_%H%M%S')
        path = LOG_DIR / 'contact_calibration' / f'contact_{stamp}_{token_urlsafe(6)}.jsonl'
        try:
            archive = ContactRecording(path, started, device, _endpoints(snapshot), next_id, finger=finger)
        except (OSError, ValueError) as exc:
            status.set_text(f'Cannot start raw contact recording: {exc}')
            return
        recording, device_id, selected = True, device, finger
        if not session:
            manifest = path.with_name(path.stem.replace('contact_', 'contact_session_', 1) + '.json')
            publish_selection()
        first_status.set_text('Waiting for unloaded baseline')
        reset_capture()
        sample_file.set_text(f'Raw samples: {path}')
        status.set_text('Recording contact trajectories…' if selected is None else
                        f'Re-recording {FINGER_NAMES[selected]}. Stop to replace all its pairs.')
        refresh(snapshot)

    def end_recording(message=None):
        nonlocal archive, recording, selected, manual, stale
        unfinished = capture is not None and capture.first.candidate is not None
        if selected is not None:
            if message is None and pending:
                session[:] = retained() + pending
                manual, stale = archive.endpoints, True
                message = f'{FINGER_NAMES[selected]} replaced. Press Solve.'
                first_status.set_text(_first_text(sources[pending[-1][0]['traj']][1], 'Completed'))
            else:
                message = (message or 'No completed slide.') + ' Previous data retained.'
                first_status.set_text('Retry: retake cancelled; previous data retained')
            selected = None
            pending.clear()
            publish_selection()
        if unfinished:
            first_status.set_text('Retry: release not confirmed')
        recording = False
        archive = None
        reset_capture()
        status.set_text(message or ('Recording stopped. Completed trajectories are ready to solve.' if session
                                    else 'Recording stopped.'))

    def stop_recording():
        if not recording:
            return
        snapshot = hand.application_snapshot(include_curves=False)
        refresh(snapshot)  # Keep any release already received before the stop click.
        if recording:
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
        publish_selection()
        first_status.set_text('Last trajectory deleted')
        stale = bool(session)
        if not session:
            solution = manual = None
        update_coverage()
        status.set_text(f'Deleted the last trajectory. {len(session)} remain.')

    async def solve_now():
        nonlocal solving, solution, stale
        sync_calibration(hand.application_snapshot(include_curves=False))
        if busy() or not session:
            return
        events = [event for rows in session for event in rows]
        solving = True
        status.set_text(f'Solving {len(events)} samples...')
        try:
            mappings = initial_mappings(*manual)
            result = await run.cpu_bound(solve_dual_contact, events, mappings)
            sync_calibration(hand.application_snapshot(include_curves=False))
            if not session:
                return
            if result:
                solution, stale = result, False
                source = 'Held out' if result['held_out'] else 'Training only'
                status.set_text(f"Fit complete. {source} · {result['rejected']} samples removed · "
                                f"False contacts: {result['false_contacts']}/{result['released']}")
                update_coverage()
            else:
                status.set_text('Fit interrupted. Try Solve again.')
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
        if busy():
            return
        try:
            clear_contact(hand.calibration_snapshot_path)
        except Exception as exc:  # noqa: BLE001
            status.set_text(f'Clear failed: {exc}')
            return
        reset_session()
        status.set_text('Cleared. Motor Calibration will use the joint-calibration values.')

    def draw_forces(frame):
        for (finger, segment), arrow in arrows.items():
            index = finger * 3 + segment
            force = None
            if frame is not None and frame.valid_mask & (1 << index):
                force = frame.values[index * 3 : index * 3 + 3]
            draw_force_arrow(arrow, force)

    def refresh(snapshot):
        nonlocal stream, pressure_stream, capture, latest_force, zero_id, manual, stale, next_id
        if snapshot is None:
            if recording:
                end_recording('Recording interrupted.')
            else:
                reset_capture()
            return
        sync_calibration(snapshot)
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
        values, reason = counts_from_snapshot(snapshot, partial=True)
        endpoints = _endpoints(snapshot)
        same_device = (snapshot.get('motor_firmware_device') or None) == device_id
        if recording and not same_device:
            end_recording('P4 changed. Delete the old trajectories before recording.')
        if selected is not None and (missing or endpoints != archive.endpoints):
            end_recording('Recording interrupted.')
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
            if capture is not None and capture.first.candidate:
                first_status.set_text('Retry: encoder stream interrupted')
            capture = latest_force = None
        if (not allowed or pressure_stream is None or
                (previous_pressure is not None and pressure_stream[0] is not previous_pressure[0])):
            if capture is not None and capture.first.candidate:
                first_status.set_text('Retry: tactile stream interrupted')
            capture = None
        for frame in frames:
            if frame.kind == 'tactile_summary':
                latest_force = frame
        if latest_force is not None and now - latest_force.received_at > CONTACT_GAP_MS / 1000:
            latest_force = None

        active = allowed and stream is not None and pressure_stream is not None
        if selected is not None and (not active or
                (previous_stream and stream[0] is not previous_stream[0]) or
                (previous_pressure and pressure_stream[0] is not previous_pressure[0])):
            end_recording('Feedback interrupted.')
            active = False
        reset_endpoints, trajectories, diagnostics = None, [], []
        if active:
            if capture is None or capture.endpoints != endpoints:
                capture = DualContactCapture(endpoints, finger=selected)
                reset_endpoints = endpoints
            for pair, samples in capture.observe(frames, pressures, now):
                trajectories.append(dual_events(pair, samples, endpoints, next_id))
                index = len(diagnostics)
                item = (capture.first_contacts[index] if index < len(capture.first_contacts)
                        else rejected(pair, 'missing onset'))
                diagnostics.append(dict(item, traj=next_id))
                next_id += 1
        if archive is not None:
            try:
                archive.append(now, frames, pressures, active=active,
                               reset_endpoints=reset_endpoints, trajectories=trajectories,
                               first_contacts=diagnostics)
            except (OSError, ValueError) as exc:
                end_recording(f'Raw contact recording stopped: {exc}. Earlier batches remain on disk.')
            else:
                if trajectories:
                    for item in diagnostics:
                        sources[item['traj']] = archive.path, item
                    phase = 'Completed' if selected is None else 'Staged until Stop'
                    first_status.set_text(_first_text(diagnostics[-1], phase))
                    if selected is None:
                        session.extend(trajectories)
                        publish_selection()
                        manual, stale = endpoints, True
                        status.set_text(f'Trajectory {len(session)} captured.')
                    else:
                        pending.extend(trajectories)
                        update_first_counts()
                        status.set_text(f'{FINGER_NAMES[selected]} · {len(pending)} slides. Stop to replace all its pairs.')
                if active and capture.first.candidate:
                    phase = 'Pending lift · slide gently, then release' if capture.first.confirmed else 'Confirming'
                    first_status.set_text(_first_text(capture.first.candidate, phase))
                elif active and capture.first.retry:
                    first_status.set_text(_retry_text(capture.first.retry))
                elif active and capture.baseline is not None and first_status.text == 'Waiting for unloaded baseline':
                    first_status.set_text('Ready')
        locked = busy()
        zero.set_enabled(online and idle and not locked)
        start.set_enabled(not missing and not locked)
        stop.set_enabled(recording)
        delete.set_enabled(bool(session) and not locked)
        solve_button.set_enabled(bool(session) and not locked)
        save.set_enabled(solution is not None and not stale and not locked and online and idle
                         and same_device and endpoints == manual)
        clear.set_enabled(not locked)
        for i, action in actions.items():
            active_row = selected == i
            title = 'Stop Recording' if active_row else 'Re-record'
            if action.text != title:
                action.set_text(title)
                action.props('color=negative' if active_row else 'color=primary')
            action.set_enabled(active_row or (not locked and not missing and
                               (not session or (same_device and endpoints == manual))))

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
        if online and values is not None and None in values:
            missing_fingers = [FINGER_NAMES[i] for i, joints in enumerate(FINGER_JOINTS)
                               if any(values[j] is None for j in joints)]
            note = f"Live joints: {21 - values.count(None)}/21 · Incomplete: {', '.join(missing_fingers)}"
            text = f'{text} · {note}' if text else note
        if 'gray' in view.models:
            view.show('gray', values is not None)
        if values is not None and view.models:
            mappings = initial_mappings(*endpoints)
            view.apply('gray', model_angles(values, [m['k'] for m in mappings],
                                            [m['b'] for m in mappings]))
            if solution is not None and not stale:
                view.set_origins('fitted', solution['origins'])
                view.apply('fitted', model_angles(values, solution['k'], solution['b']))
        if 'fitted' in view.models:
            view.show('fitted', solution is not None and not stale and values is not None)
        highlight(links)
        draw_forces(latest_force)
        update_coverage()
        live.set_text(text if zero_id is None else '')

    zero.on_click(zero_now)
    start.on_click(lambda: start_recording())
    stop.on_click(stop_recording)
    delete.on_click(delete_last)
    solve_button.on_click(solve_now)
    save.on_click(save_result)
    clear.on_click(clear_result)
    update_first_counts()
    update_coverage()
    return refresh
