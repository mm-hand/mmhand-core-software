"""Visual Calibration page: left IR preview and two FK models.

职责：展示相机和标定前后手姿态，组织只读采集、拟合和本地保存。
禁止依赖：不得直接操作 P4、协议或串口。
"""
from datetime import datetime
from secrets import token_urlsafe
import time
from time import monotonic

import numpy as np
from nicegui import run, ui

from desktop.paths import LOG_DIR, hand_dir, hand_urdf_path
from desktop.core.joint_order import joint_order
from desktop.core.contact_calibration import FINGER_JOINTS, initial_mappings, save_contact, signed_counts
from desktop.core.kinematics import joint_limits
from desktop.core.visual_calibration import (
    FINGERS, PALM_LINK, TIP_LINKS, VisualRecording, load_tag_mounts, solve_visual,
)
from .common import ANGLE_COLUMNS, calibration_table, label
from .hand_scene import HandScene, make_camera

PAGE = 'Visual Calibration (optional)'


class VisualPreview(ui.element, component='visual_preview.js'):
    """The browser fetches and decodes one JPEG at a time."""


def _manual(state, order):
    mask = state.manual_reference_valid_bitmap
    return tuple(tuple(values[j] if mask & (1 << j) else None for j in order)
                 for values in (state.manual_reference_min_raw, state.manual_reference_max_raw))


def _coverage(i, rows, mappings):
    # Only synchronized samples count. Ignore isolated encoder spikes.
    low, high = np.percentile([row[0] for row in rows], [1, 99], axis=0)
    result = {}
    for j, span in zip(FINGER_JOINTS[i], high - low):
        lo, hi = joint_limits()[j]
        degrees = span * abs(mappings[j]['k'])
        result[j] = degrees, degrees / (hi - lo)
    return result


def _merge_fit(previous, fitted):
    """Keep the untouched joints in the FK preview and the saved solution."""
    if not previous:
        return fitted
    for i, metrics in previous['metrics'].items():
        if i in fitted['metrics']:
            continue
        fitted['metrics'][i] = metrics
        for j in FINGER_JOINTS[i]:
            fitted['joints'].append(j)
            for field in ('params', 'k', 'b'):
                fitted[field][j] = previous[field][j]
            name = previous['names'][j]
            if name in previous['origins']:
                fitted['origins'][name] = previous['origins'][name]
    return fitted


def build(hand, camera, *, opening_from_url=False):
    hand_side = getattr(hand, 'hand_side', 'left')
    order = joint_order(hand_side)
    owner = token_urlsafe(24)
    assigned = dict.fromkeys(('Palm', *FINGERS))
    visible = solving = saved = False
    session = stream = reference = solution = None
    frame_seq = rendered = None
    samples = {}
    dirty = set()
    active_reference = None
    next_update = started_at = 0.
    fitted_mounts = {}
    next_mount_check = 0.
    mount_error = ''
    mappings = None

    with ui.row().classes('page-toolbar'):
        connect = ui.button('Connect Camera', color='primary')
        start = ui.button('Start Recording')
        stop = ui.button('Stop Recording')
        solve = ui.button('Solve')
        save = ui.button('Save Visual Calibration')
    with ui.row().classes('items-center gap-3'):
        selectors = {name: ui.select({}, label=name, clearable=True).props('dense outlined').classes('w-32')
                     for name in ('Palm', *reversed(FINGERS))}
    with ui.column().classes('w-full gap-1'):
        live = label()
        summary = ui.label().classes('text-xs whitespace-pre-wrap tabular-nums')
    message = ('Reconnect the camera to resume preview. Interrupted recordings must be started again.'
               if opening_from_url else '')
    next_jitter = 0.

    def set_status(text):
        nonlocal message
        message = text
        live.set_text(text)

    preview_height = 'height:clamp(300px, 42dvh, 540px)'
    with ui.row().classes('w-full items-start gap-3'):
        with ui.column().classes('grow basis-80 gap-1 min-w-0'):
            ui.label('Left infrared · AprilTag ID').classes('text-sm')
            with ui.element('div').classes('relative w-full bg-black').style(preview_height):
                image = VisualPreview()
        with ui.column().classes('grow basis-80 gap-1 min-w-0'):
            ui.label('Gray: Joint Calibration · Light blue: fitted pose').classes('text-sm')
            scene = ui.scene(grid=False, camera=make_camera(hand_side), background_color='#ffffff',
                             width=620, height=460).classes('w-full').style(preview_height)
            view = HandScene(scene, hand_side)

    cells, actions = calibration_table(FINGERS, ('Pos. mm', 'Rot. °'), lambda i: record_one(i))

    def closed():
        return getattr(hand, 'application_closed', False)

    def current():
        return hand.application_snapshot(include_curves=False)

    def tip_ids():
        return {i: assigned[name] for i, name in enumerate(FINGERS) if assigned[name] is not None}

    def recording_reference(snapshot, state, tips, endpoints):
        device = state.product_fingerprint.get('device_id')
        if not device or snapshot.get('communication') != 'Online' or snapshot.get('control_mode') != 'IDLE' or snapshot.get('busy'):
            return None
        if not all(signed_counts(endpoints[0][j], endpoints[0][j], endpoints[1][j]) is not None
                   for i in tips for j in FINGER_JOINTS[i]):
            return None
        return device, endpoints, hand.calibration_snapshot_path

    def update_row(i, rows, metrics=None):
        def show(col, text, red=False, yellow=False):
            cell = cells[i][col]
            cell.set_text(text)
            cell.classes(remove='bg-red-100 text-red-900 bg-amber-100 text-amber-900',
                         add='bg-red-100 text-red-900' if red else 'bg-amber-100 text-amber-900' if yellow else '')

        show(0, str(len(rows)), len(rows) < 500, len(rows) < 1500)
        coverage = _coverage(i, rows, mappings) if rows else {}
        for col, j in enumerate((20 if i == 4 else None, *FINGER_JOINTS[i][:4]), 1):
            if j in coverage:
                angle, fraction = coverage[j]
                show(col, f'{angle:.1f}', fraction < .3, fraction < .7)
            else:
                show(col, '—')
        for col, low, high in ((6, 8, 12), (7, 5, 8)):
            if metrics:
                value = metrics['after'][col - 6]
                show(col, f'{value:.2f}', value > high, value >= low)
            else:
                show(col, '—')
        return coverage

    async def choose(name, value):
        nonlocal next_jitter
        picker = selectors[name]
        if not visible or picker.is_deleted or picker.value != value or value == assigned[name]:
            return
        # set_value also queues a change event. Only roll back rejected selections.
        if stream is not None or solving:
            picker.set_value(assigned[name])
            return
        if value is not None and value in assigned.values():
            picker.set_value(assigned[name])
            set_status('Use each AprilTag ID for only one position.')
            return
        next_jitter = 0.
        assigned[name] = value
        if not any(tag is not None for tag in assigned.values()):
            camera.preview_jitter(owner, ())
        set_status('')
        refresh(current())

    def count_text():
        fields = [f"Palm ID: {assigned['Palm']}"] if stream is not None else []
        fields.extend(f'{FINGERS[i]}: {len(session.samples[i])}' for i in sorted(session.samples, reverse=True))
        return '    '.join(fields)

    def preview_text(connected):
        nonlocal next_jitter
        if not connected:
            next_jitter = 0.
            summary.set_text('Use 50 mm AprilTags · Configure URDF_L_1 mounts in visual_tag_mounts.json before fitting.')
            return 'Connect camera to preview'
        tags = [tag for tag in assigned.values() if tag is not None]
        if not tags:
            summary.set_text('Use 50 mm AprilTags · Hold the hand still to check jitter')
            return 'Select Palm and fingertip tags'
        now = monotonic()
        if now >= next_jitter:
            values = camera.preview_jitter(owner, tags)
            next_jitter = now + .2

            def value(tag):
                if tag is None:
                    return '--'
                if tag not in values:
                    return '…'
                if values[tag] is None:
                    return 'Lost'
                mm, deg = values[tag]
                return f'{mm:.2f}/{deg:.2f}'

            summary.set_text('    '.join(f'{name}: {value(assigned[name])}' for name in selectors))
        return 'Jitter (3s RMS) · Translation mm / Rotation ° · Hold still'

    def interrupt(text):
        nonlocal stream, session
        camera.end_recording(owner)
        stream = session = None
        summary.set_text('')
        restore_rows()
        set_status(text)

    def restore_rows():
        nonlocal mappings
        if reference:
            mappings = initial_mappings(*reference[1])
        for i in actions:
            update_row(i, samples.get(i, []), solution['metrics'].get(i) if solution and i not in dirty else None)

    def capture(reference_now):
        nonlocal stream, frame_seq, next_update
        if reference_now != active_reference:
            interrupt('P4 or Manual Min/Max changed. Record again.')
            return
        updated, feedback = hand.read_contact_feedback(stream)
        if updated is None or updated[0] is not stream[0]:
            interrupt('Encoder stream reset. Record again.')
            return
        frames = camera.frames(owner, frame_seq)
        try:
            session.observe(feedback, frames)
        except OSError as exc:
            interrupt(f'Cannot save raw visual samples: {exc}')
            return
        except ValueError as exc:
            interrupt(str(exc))
            return
        stream = updated
        if frames:
            frame_seq = frames[-1].sequence
        summary.set_text(count_text())
        now = monotonic()
        if now >= next_update:
            next_update = now + .2
            worst = []
            for i, rows in session.samples.items():
                for j, (angle, fraction) in update_row(i, rows).items():
                    if fraction < .7:
                        name = 'CMC' if j == 20 else ANGLE_COLUMNS[1 + j % 4]
                        worst.append((fraction, f'{FINGERS[i]} {name}: {angle:.1f}° · Please move this joint independently.'))
            hint = min(worst)[1] if worst else 'Move selected fingers slowly by hand'
            elapsed = int(now - started_at)
            set_status(f'Recording ● {elapsed//60:02}:{elapsed%60:02} · {hint}')

    def toggle():
        nonlocal owner
        if closed():
            return
        running, *_ = camera.snapshot(owner)
        if running:
            if stream is not None:
                interrupt('Recording interrupted. Previous data retained.')
            camera.stop(owner)
        else:
            candidate = token_urlsafe(24)
            if camera.start(candidate):
                owner = candidate
                set_status('')
            else:
                set_status('D435 is in use or still closing.')
        refresh(current())

    def record_one(i):
        if stream is not None:
            if i in session.samples:
                stop_recording()
        elif i in tip_ids():
            begin({i: tip_ids()[i]})

    async def start_recording():
        begin(tip_ids())

    def begin(tips):
        nonlocal session, stream, active_reference, frame_seq, mappings, next_update, started_at
        if not visible or stream is not None or solving or closed():
            return
        state = hand.get_state_snapshot()
        ready = recording_reference(current(), state, tips, _manual(state, order))
        running, synced, _, _, ids = camera.snapshot(owner)
        if not (ready and running and synced and assigned['Palm'] in ids and tips and all(tag in ids for tag in tips.values())):
            return
        cursor, _ = hand.read_contact_feedback()
        if cursor is None:
            set_status('Waiting for P4 encoder feedback.')
            return
        started = time.time()
        sequence = camera.begin_recording(owner, assigned['Palm'], tips.values())
        if sequence is None:
            refresh(current())
            return
        stamp = datetime.fromtimestamp(started).strftime('%Y%m%d_%H%M%S')
        path = hand_dir(LOG_DIR, hand_side) / 'visual_calibration' / f'visual_{stamp}_{token_urlsafe(6)}.jsonl'
        try:
            recording = VisualRecording(assigned['Palm'], tips, ready[1], started, path=path)
        except (OSError, ValueError) as exc:
            camera.end_recording(owner)
            set_status(f'Cannot start raw visual recording: {exc}')
            return
        mappings = initial_mappings(*ready[1])
        next_update = 0.
        started_at = monotonic()
        session = recording
        stream, active_reference, frame_seq = cursor, ready, sequence
        set_status('Recording ● · Move selected fingers slowly by hand')
        refresh(current())

    def stop_recording():
        nonlocal stream, session, reference, solution, saved, next_mount_check
        if stream is None:
            return
        snapshot = current()
        refresh(snapshot)
        if stream is None:
            return
        camera.end_recording(owner)
        updates = {i: rows for i, rows in session.samples.items() if rows}
        stream = None
        summary.set_text(count_text())
        session = None
        if updates:
            if active_reference != reference:
                samples.clear()
                dirty.clear()
                solution = None
            reference = active_reference
            samples.update(updates)
            dirty.update(updates)
            saved = False
            next_mount_check = 0.
            set_status('Recording stopped')
        else:
            set_status('No synchronized samples. Previous data retained.')
        restore_rows()
        refresh(snapshot)

    def check_mounts():
        nonlocal next_mount_check, mount_error
        next_mount_check = monotonic() + 1.
        try:
            mounts = load_tag_mounts(set(samples))
        except ValueError as exc:
            mount_error = str(exc)
            return None
        mount_error = ''
        # A palm edit affects every retained take; a tip edit affects just that finger.
        stale = {i for i in samples.keys() - dirty
                 if any(not np.array_equal(mounts[link], fitted_mounts[link])
                        for link in (PALM_LINK, TIP_LINKS[i]))}
        if stale:
            dirty.update(stale)
            restore_rows()
            summary.set_text('')
            set_status('Tag mounts changed. Solve again using the recorded samples.')
        return mounts

    async def solve_now():
        nonlocal solution, solving, saved, fitted_mounts, next_mount_check
        if not solve.enabled or not dirty or closed():
            return
        mounts = check_mounts()
        if mounts is None:
            refresh(current())
            return
        solving = True
        set_status('Fitting the recorded poses…')
        refresh(current())
        try:
            changed = {i: samples[i] for i in sorted(dirty)}
            model = {'urdf_path': hand_urdf_path(hand_side)} if hand_side == 'right' else {}
            fit = await run.cpu_bound(solve_visual, changed, initial_mappings(*reference[1]), mounts=mounts, **model)
            if closed():
                return
            if fit is None:
                set_status('Fit interrupted. Try Solve again.')
                return
            solution = _merge_fit(solution, fit)
            fitted_mounts = mounts
            dirty.clear()
            saved = False
            restore_rows()
            set_status('Fit complete.')
            rows = ['RMS · Before → fitted (mm / °)']
            for i in changed:
                m = solution['metrics'][i]
                holdout = f"{m['holdout']} held out" if m['holdout'] else 'no holdout'
                rows.append(f"{FINGERS[i]} ({holdout}, {m.get('rejected', 0)} removed) {m['before'][0]:.2f}/{m['before'][1]:.2f}"
                            f" → {m['after'][0]:.2f}/{m['after'][1]:.2f}")
            summary.set_text('    '.join(rows))
        except (ValueError, ArithmeticError, RuntimeError) as exc:
            set_status(f'Fit failed: {exc}')
        finally:
            solving = False
            next_mount_check = 0.
            if visible:
                refresh(None if closed() else current())

    def save_now():
        nonlocal saved
        if not save.enabled or closed():
            return
        if check_mounts() is None or dirty:
            refresh(current())
            return
        state = hand.get_state_snapshot()
        if recording_reference(current(), state, samples, _manual(state, order)) != reference:
            set_status('Reconnect the same P4 with unchanged Manual Min/Max to save.')
            return
        device, endpoints, path = reference
        try:
            save_contact(path, solution, device_id=device, endpoints=endpoints, hand_side=hand_side)
        except (OSError, ValueError) as exc:
            set_status(f'Save failed: {exc}')
            return
        saved = True
        set_status('Saved on this PC. Motor Calibration applies compatible k/b only.')

    def create_models():
        nonlocal rendered
        # NiceGUI 3.16 batches scene methods into one message instead of one per mesh.
        with scene._batch_calls():
            view.add_model('gray', '#808080', .85)
        rendered = None

    def refresh(snapshot):
        nonlocal visible, rendered
        visible = snapshot is not None and not closed()
        if not visible:
            camera.stop(owner)
            image._props['endpoint'] = ''
            if stream is not None:
                interrupt('Recording interrupted. Record again.')
            return

        running, synced, error, has_preview, ids = camera.snapshot(owner)
        image._props['endpoint'] = f'/visual-preview/{owner}.jpg' if has_preview else ''
        connect.set_text('Disconnect Camera' if running else 'Connect Camera')
        state = hand.get_state_snapshot()
        endpoints = _manual(state, order)
        tips = tip_ids()
        ready = recording_reference(snapshot, state, tips, endpoints) if tips else None
        if stream is not None:
            if running:
                capture(recording_reference(snapshot, state, session.samples, endpoints))
            else:
                interrupt('Camera disconnected. Record again.')
        can_record = running and synced and ready and assigned['Palm'] in ids and all(tag in ids for tag in tips.values())
        raw = tuple(row.get('raw') for row in snapshot.get('joints', ()))
        waiting = 'D435 disconnected'
        if running:
            waiting = 'Connecting D435…' if not has_preview else (
                'D435 connected' if synced else 'Preview only · No usable D435 backend timestamps')
        hint = preview_text(has_preview) if session is None and not samples else ''
        if running and not has_preview:
            hint = ''
        warning = ''
        if synced and not any(value is not None for value in raw):
            warning = 'No current encoder feedback'
        elif synced and assigned['Palm'] is not None and tips and not ready:
            warning = 'Have P4 idle with valid Manual Min/Max'
        if stream is not None:
            missing = [name for name in ('Palm', *(FINGERS[i] for i in session.samples)) if assigned[name] not in ids]
            if missing:
                warning = 'Recording · Tag lost: ' + ', '.join(missing)
        locked = stream is not None or solving
        if samples and not locked and monotonic() >= next_mount_check:
            check_mounts()
        status = mount_error if not locked else ''
        live.set_text(' · '.join(part for part in (error or waiting, warning or message, status,
                                                 hint if not message else '') if part))
        choices = {tag: str(tag) for tag in ids}
        for name, picker in selectors.items():
            options = choices.copy()
            if assigned[name] is not None:
                options.setdefault(assigned[name], str(assigned[name]))
            if options != picker.options:
                picker.set_options(options, value=assigned[name])
            picker.set_enabled(not locked)
        start.set_enabled(bool(can_record) and not locked)
        stop.set_enabled(stream is not None)
        for i, action in actions.items():
            active = stream is not None and i in session.samples
            title = 'Stop Recording' if active else 'Re-record'
            if action.text != title:
                action.set_text(title)
                action.props('color=negative' if active else 'color=primary')
            action.set_enabled(active or bool(not locked and running and synced and assigned['Palm'] in ids
                                               and i in tips and tips[i] in ids
                                               and recording_reference(snapshot, state, [i], endpoints)))
        solve.set_enabled(bool(dirty) and not locked and not mount_error)
        save.set_enabled(solution is not None and not saved and not dirty and not locked and not mount_error
                         and recording_reference(snapshot, state, samples, endpoints) == reference)

        if view.models:
            counts = tuple(signed_counts(*values) for values in zip(raw, *endpoints))
            same_reference = reference and reference[:2] == (state.product_fingerprint.get('device_id'), endpoints)
            fitted = solution if same_reference and not dirty and not mount_error else None
            shown = counts, endpoints, id(fitted)
            if shown != rendered:
                rendered = shown
                mappings = initial_mappings(*endpoints)
                with scene._batch_calls():
                    view.apply('gray', [None if c is None else c * m['k'] + m['b'] for c, m in zip(counts, mappings)])
                    if fitted is not None:
                        if 'fitted' not in view.models:
                            view.add_model('fitted', '#93c5fd', .55)
                        view.set_origins('fitted', fitted['origins'])
                        view.apply('fitted', [None if c is None else c * k + b for c, k, b in zip(counts, fitted['k'], fitted['b'])])
                    if 'fitted' in view.models:
                        view.show('fitted', fitted is not None)

    for name, picker in selectors.items():
        async def on_tag(event, name=name):
            await choose(name, event.value)
        picker.on_value_change(on_tag)
    connect.on_click(toggle)
    start.on_click(start_recording)
    stop.on_click(stop_recording)
    solve.on_click(solve_now)
    save.on_click(save_now)
    for button in (start, stop, solve, save, *actions.values()):
        button.disable()
    scene.on('init', create_models)
    ui.context.client.on_disconnect(lambda: refresh(None))
    return refresh
