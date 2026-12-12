"""Visual Calibration page: left IR preview and two FK models.

职责：展示相机和标定前后手姿态，组织只读采集、拟合和本地保存。
禁止依赖：不得直接操作 P4、协议或串口。
"""
from datetime import datetime
from secrets import token_urlsafe
import time

from nicegui import run, ui

from desktop.paths import LOG_DIR
from desktop.core.contact_calibration import FINGER_JOINTS, initial_mappings, save_contact, signed_counts
from desktop.core.visual_calibration import FINGERS, VisualRecording, solve_visual
from .common import label
from .hand_scene import HandScene, make_camera

PAGE = 'Visual Calibration (optional)'


class VisualPreview(ui.element, component='visual_preview.js'):
    """The browser fetches and decodes one JPEG at a time."""


def _manual(state):
    mask = state.manual_reference_valid_bitmap
    return tuple(tuple(value if mask & (1 << j) else None for j, value in enumerate(values))
                 for values in (state.manual_reference_min_raw, state.manual_reference_max_raw))


def build(hand, camera, *, opening_from_url=False):
    owner = token_urlsafe(24)
    assigned = dict.fromkeys(('Palm', *FINGERS))
    visible = solving = saved = False
    session = stream = reference = solution = None
    frame_seq = rendered = None

    with ui.row().classes('page-toolbar'):
        connect = ui.button('Connect Camera', color='primary')
        start = ui.button('Start Recording')
        stop = ui.button('Stop Recording')
        solve = ui.button('Solve')
        save = ui.button('Save Visual Calibration')
    with ui.row().classes('items-center gap-3'):
        selectors = {name: ui.select({}, label=name, clearable=True).props('dense outlined').classes('w-28')
                     for name in ('Palm', *reversed(FINGERS))}
    with ui.column().classes('w-full gap-1'):
        live, status, sample_file = label(), label(), label()
        summary = ui.label('No samples recorded.').classes('text-xs whitespace-pre-wrap')
        if opening_from_url:
            status.set_text('Reconnect the camera to resume preview. Interrupted recordings must be started again.')
        ui.label('Use 50 mm AprilTags on the original mounts. Move the selected fingers slowly by hand.').classes('text-xs')
    with ui.row().classes('w-full items-start gap-3'):
        with ui.column().classes('grow basis-80 gap-1 min-w-0'):
            ui.label('Left infrared · AprilTag ID').classes('text-sm')
            with ui.element('div').classes('relative w-full bg-black').style('aspect-ratio: 848 / 480'):
                image = VisualPreview()
        with ui.column().classes('grow basis-80 gap-1 min-w-0'):
            ui.label('Gray: Joint Calibration · Light blue: fitted pose').classes('text-sm')
            scene = ui.scene(grid=False, camera=make_camera(), background_color='#ffffff',
                             width=620, height=350).classes('w-full')
            view = HandScene(scene)

    with ui.dialog() as confirm, ui.card():
        ui.label('Replace the current recording and unsaved fit? Raw samples stay on disk.')
        with ui.row():
            ui.button('Cancel', on_click=lambda: confirm.submit(False)).props('flat')
            ui.button('Continue', on_click=lambda: confirm.submit(True))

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

    def has_samples():
        return session is not None and any(session.samples.values())

    async def replace_samples():
        return not has_samples() or saved or bool(await confirm)

    def reset():
        nonlocal session, stream, reference, solution, saved, rendered
        session = stream = reference = solution = rendered = None
        saved = False
        summary.set_text('No samples recorded.')

    async def choose(name, value):
        if value == assigned[name]:
            return
        selectors[name].set_value(assigned[name])
        if stream is not None or solving or confirm.value:
            return
        if value is not None and any(name != other and value == tag for other, tag in assigned.items()):
            status.set_text('Use each AprilTag ID for only one position.')
            return
        if await replace_samples() and visible:
            reset()
            assigned[name] = value
            selectors[name].set_value(value)
            status.set_text('')

    def count_text():
        return ' · '.join(f'{FINGERS[i]}: {len(rows)}' for i, rows in session.samples.items())

    def interrupt(text):
        camera.end_recording(owner)
        reset()
        status.set_text(text)

    def capture(reference_now):
        nonlocal stream, frame_seq
        if reference_now != reference:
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

    def toggle():
        nonlocal owner
        running, *_ = camera.snapshot(owner)
        if running:
            if stream is not None:
                stop_recording()
            camera.stop(owner)
        else:
            candidate = token_urlsafe(24)
            if camera.start(candidate):
                owner = candidate
                status.set_text('')
            else:
                status.set_text('D435 is in use or still closing.')
        refresh(current())

    async def start_recording():
        nonlocal session, stream, reference, frame_seq
        if not start.enabled or confirm.value or not await replace_samples() or not visible:
            return
        state = hand.get_state_snapshot()
        tips = tip_ids()
        ready = recording_reference(current(), state, tips, _manual(state))
        running, synced, _, _, ids = camera.snapshot(owner)
        if not (ready and running and synced and assigned['Palm'] in ids and tips and all(tag in ids for tag in tips.values())):
            return
        cursor, _ = hand.read_contact_feedback()
        if cursor is None:
            status.set_text('Waiting for P4 encoder feedback.')
            return
        started = time.time()
        sequence = camera.begin_recording(owner, assigned['Palm'], tips.values())
        if sequence is None:
            refresh(current())
            return
        stamp = datetime.fromtimestamp(started).strftime('%Y%m%d_%H%M%S')
        path = LOG_DIR / 'visual_calibration' / f'visual_{stamp}_{token_urlsafe(6)}.jsonl'
        try:
            recording = VisualRecording(assigned['Palm'], tips, ready[1], started, path=path)
        except (OSError, ValueError) as exc:
            camera.end_recording(owner)
            status.set_text(f'Cannot start raw visual recording: {exc}')
            return
        reset()
        session = recording
        stream, reference, frame_seq = cursor, ready, sequence
        sample_file.set_text(f'Raw samples: {path}')
        status.set_text('Recording. Move the hand slowly, then press Stop Recording.')
        refresh(current())

    def stop_recording():
        nonlocal stream
        if stream is None:
            return
        camera.end_recording(owner)
        snapshot = current()
        refresh(snapshot)  # Collect the frames and encoder data already received.
        if stream is not None:
            stream = None
            status.set_text('Recording stopped.' if has_samples() else 'No synchronized samples. Check tags and P4 feedback.')
        refresh(snapshot)

    async def solve_now():
        nonlocal solution, solving, saved
        if not solve.enabled:
            return
        solving = True
        status.set_text('Fitting the recorded poses…')
        refresh(current())
        try:
            solution = await run.cpu_bound(solve_visual, session.samples, initial_mappings(*session.endpoints))
            saved = False
            if solution is not None:
                status.set_text('Fit complete.')
                rows = ['Joint Calibration → Fitted']
                for i, m in solution['metrics'].items():
                    holdout = f"{m['holdout']} held out" if m['holdout'] else 'no holdout'
                    rows.append(
                        f"{FINGERS[i]} ({m['samples']} samples, {holdout}): "
                        f"Position RMS: {m['before'][0]:.2f} → {m['after'][0]:.2f} mm · "
                        f"Orientation RMS: {m['before'][1]:.2f}° → {m['after'][1]:.2f}°")
                summary.set_text('\n'.join(rows))
        except (ValueError, ArithmeticError, RuntimeError) as exc:
            status.set_text(f'Fit failed: {exc}')
        finally:
            solving = False
            if visible:
                refresh(current())

    def save_now():
        nonlocal saved
        if not save.enabled:
            return
        state = hand.get_state_snapshot()
        if recording_reference(current(), state, tip_ids(), _manual(state)) != reference:
            status.set_text('Reconnect the same P4 with unchanged Manual Min/Max to save.')
            return
        device, endpoints, path = reference
        try:
            save_contact(path, solution, device_id=device, endpoints=endpoints)
        except (OSError, ValueError) as exc:
            status.set_text(f'Save failed: {exc}')
            return
        saved = True
        status.set_text('Saved on this PC. Motor Calibration applies compatible k/b only.')

    def create_models():
        nonlocal rendered
        # NiceGUI 3.16 batches scene methods into one message instead of one per mesh.
        with scene._batch_calls():
            view.add_model('gray', '#808080', .85)
            view.add_model('fitted', '#93c5fd', .55)
            view.show('fitted', False)
        rendered = None

    def refresh(snapshot):
        nonlocal visible, rendered
        visible = snapshot is not None
        if not visible:
            camera.stop(owner)
            image._props['endpoint'] = ''
            if confirm.value:
                confirm.submit(False)
            if stream is not None:
                interrupt('Recording interrupted. Record again.')
            return

        running, synced, error, has_preview, ids = camera.snapshot(owner)
        image._props['endpoint'] = f'/visual-preview/{owner}.jpg' if running else ''
        connect.set_text('Disconnect Camera' if running else 'Connect Camera')
        state = hand.get_state_snapshot()
        endpoints = _manual(state)
        tips = tip_ids()
        ready = recording_reference(snapshot, state, tips, endpoints) if tips else None
        if stream is not None:
            if running:
                capture(ready)
            else:
                interrupt('Camera disconnected. Record again.')
        can_record = synced and ready and assigned['Palm'] in ids and all(tag in ids for tag in tips.values())
        raw = tuple(row.get('raw') for row in snapshot.get('joints', ()))
        waiting = 'D435 disconnected'
        if running:
            waiting = 'Connecting D435…' if not has_preview else (
                'D435 connected' if synced else 'Preview only · No usable D435 backend timestamps')
        if synced and not can_record:
            waiting += ' · Select tags and have P4 idle with valid Manual Min/Max'
        if not any(value is not None for value in raw):
            waiting += ' · No current encoder feedback'
        live.set_text(error or waiting)
        locked = stream is not None or solving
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
        solve.set_enabled(has_samples() and not locked)
        save.set_enabled(solution is not None and not saved and not locked and ready == reference)

        if view.models:
            counts = tuple(signed_counts(*values) for values in zip(raw, *endpoints))
            fitted = solution if reference is not None and reference[:2] == (state.product_fingerprint.get('device_id'), endpoints) else None
            shown = counts, endpoints, id(fitted)
            if shown != rendered:
                rendered = shown
                mappings = initial_mappings(*endpoints)
                with scene._batch_calls():
                    view.apply('gray', [None if c is None else c * m['k'] + m['b'] for c, m in zip(counts, mappings)])
                    if fitted is not None:
                        view.set_origins('fitted', fitted['origins'])
                        view.apply('fitted', [None if c is None else c * k + b for c, k, b in zip(counts, fitted['k'], fitted['b'])])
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
    for button in (start, stop, solve, save):
        button.disable()
    scene.on('init', create_models)
    ui.context.client.on_disconnect(lambda: refresh(None))
    return refresh
