"""Manual endpoint capture; confirmations and persistence belong to HandBackend.

职责：展示快照并提交后端操作。
线程：NiceGUI 页面事件循环。
输入：后端快照及用户交互。
输出：原生控件和操作请求。
状态所有权：仅目标草稿和显示缓存；设备真值归后端。
禁止依赖：禁止直接操作协议、串口和控制器。
"""
from time import monotonic

from nicegui import ui
from desktop.core.host_calibration.config import (
    joint_motors, kFeedbackReadyServoTimeoutMs, kTautLoadCounts, load_magnitude, primary_motor,
)
from .common import (FINGERS, finger_cards, selection, label, show, quality, joint_label, display_joints,
                     maintenance_allowed, maintenance_button, json_status, select_all_and_request, encoder_badge,
                     motor_badge, stop_latched)

HOLD_TIGHTEN = """event => {
    if (!event.isPrimary || event.button !== 0) return;
    const button = event.currentTarget, pointer = event.pointerId, id = event.timeStamp;
    button.setPointerCapture(pointer);
    const listeners = new AbortController(), options = {signal: listeners.signal};
    const stop = () => {
        clearInterval(timer);
        listeners.abort();
        if (button.hasPointerCapture(pointer)) button.releasePointerCapture(pointer);
        emit({action: 'stop', id});
    };
    const timer = setInterval(() => {
        if (!button.getClientRects().length || document.hidden || !button.hasPointerCapture(pointer)) stop();
        else emit({action: 'hold', id});
    }, 120);
    for (const name of ['pointerup', 'pointercancel', 'lostpointercapture', 'pointerleave'])
        button.addEventListener(name, e => { if (e.pointerId === pointer) stop(); }, options);
    button.addEventListener('pointermove', e => {
        const r = button.getBoundingClientRect();
        if (e.pointerId === pointer && (!(e.buttons & 1) || e.clientX < r.left || e.clientX > r.right ||
                                      e.clientY < r.top || e.clientY > r.bottom)) stop();
    }, options);
    window.addEventListener('blur', stop, options);
    window.addEventListener('pagehide', stop, options);
    document.addEventListener('visibilitychange', stop, options);
    emit({action: 'start', id, reset_only: button.dataset.tightening !== 'wind'});
}"""

BADGE_TOOLTIP = ('Manual endpoint state. Release keeps the Manual endpoints; '
                 'automatic calibration state is on Motor Calibration.')


def detail_text(row):
    """One compact line below the Raw/Dir/Manual endpoint row."""
    return (f"Manual Span: {show(row['span'])}   "
            f"URDF Span: {show(row['urdf_span'])}   "
            f"URDF Min (deg): {show(row['urdf_min'])}   "
            f"URDF Max (deg): {show(row['urdf_max'])}   JSON: {json_status(row)}")


def _tightening_block(snapshot, row, values, motor):
    if stop_latched(snapshot):
        return 'STOP'
    if snapshot['fault_active']:
        return 'Fault'
    if row['tightening_locked']:
        return 'Locked'
    if row['raw'] is None or any(values[m] is None for m in row['motors']):
        return 'No data'
    if not row['manual_valid'] or row['joint_quality'] not in (['READY'], ['OFFSET']):
        return 'Check Manual'
    if values[motor] >= kTautLoadCounts:
        return 'Taut'
    return None


def _show_tightening(button, end, held, reason, reset_only):
    # NiceGUI drops events on disabled buttons. Keep receiving stop until this press ends.
    button.set_enabled(held or not reason)
    button.props('data-tightening=reset' if reset_only else 'data-tightening=wind')
    if reason:
        button.set_text(f'{end} · {reason}' if end else reason)
        button.props('color=grey-9 outline')
    elif held:
        button.set_text('Resetting P4' if reset_only else f'Tightening {end}'.strip())
        button.props('color=deep-orange-10', remove='outline')
    else:
        if reset_only:
            button.set_text(f'RESET · {end}' if end else 'RESET P4')
        else:
            button.set_text(f'Hold {end}' if end else 'Hold to Tighten')
        button.props('color=primary outline')


def build(hand, act, load_calibration, confirm):
    refreshers = []
    with ui.row().classes('page-toolbar'):
        load_button = maintenance_button(ui.button('Load Joint & Motor Calibration', on_click=load_calibration))
        clear_button = maintenance_button(ui.button('Clear Manual Selected', on_click=lambda: confirm(
            'Clear selected Manual endpoints and their Auto/LUT results?', hand.request_clear_manual)))
        release_button = maintenance_button(ui.button('Release Selected Tendons', on_click=lambda: confirm(
            "Release only the selected joints' tendons by another 1500 counts. Their motor calibration and multi-turn anchors will be reset. Stop motion first.",
            hand.request_release_rope)))
        release_all_button = maintenance_button(ui.button('Release All Tendons', on_click=lambda: confirm(
            'Release all joints\' tendons by another 1500 counts. Their motor calibration and multi-turn anchors will be reset. Stop motion first.',
            lambda: select_all_and_request(hand, 'selected_joints', hand.request_release_rope))))
        counts = label()
    ui.label('First press after app startup: RESET P4 only. Release and hold again to tighten. '
             f'Release or load {kTautLoadCounts} switches off torque on that motor only. '
             'Requires valid, saved Manual endpoints. Span warnings do not block tightening.').classes('text-sm text-amber-800')
    loads, buttons, ends = {}, {}, {}
    blocks = {}
    idle = False
    reset_pending = True
    lease = operation_id = None
    last_press = -1

    def holding(key):
        current = lease
        return current is not None and current[0] == key and monotonic() < current[1]

    def render_buttons():
        active = lease[0][0] if lease and holding(lease[0]) else None
        for m, reason in blocks.items():
            held = m == active
            if held and operation_id is None:
                reason = reason or 'Release'
            elif not held and (not idle or active is not None):
                reason = reason or 'Busy'
            _show_tightening(buttons[m], ends[m], held, reason, lease[2] if held else reset_pending)

    def release():
        nonlocal lease, operation_id
        lease = operation_id = None
        render_buttons()

    ui.context.client.on_disconnect(release)

    def press(motor, event):
        nonlocal lease, last_press, operation_id
        action, stamp = event.args['action'], event.args['id']
        key = motor, stamp
        if action == 'start' and stamp > last_press:
            last_press = stamp
            if (not buttons[motor].enabled or not idle or blocks[motor]
                    or lease and holding(lease[0])):
                return
            reset_only = event.args.get('reset_only', True)
            lease = key, monotonic() + .4, reset_only
            operation_id = None

            def request():
                nonlocal operation_id
                result = hand.request_manual_tightening(motor, held=lambda: holding(key), reset_only=reset_only)
                if result.accepted:
                    operation_id = result.operation_id
                return result

            act(request)
            if operation_id is None:
                release()
            else:
                render_buttons()
        elif action == 'hold' and holding(key):
            lease = key, monotonic() + .4, lease[2]
        elif action == 'stop' and lease and lease[0] == key:
            release()

    with finger_cards():
        for name, indices in FINGERS:
            with ui.card().classes('w-full'):
                refreshers.append(selection(hand, 'selected_joints', indices, name))
                for j in display_joints(indices):
                    with ui.column().classes('joint-row w-full gap-1'):
                        with ui.row().classes('items-center gap-2'):
                            refreshers.append(selection(hand, 'selected_joints', [j], joint_label(j)))
                            badge = quality()
                            elec = encoder_badge()
                            loss = motor_badge()
                            motors = joint_motors(j)
                            for motor in reversed(motors):  # MIN before MAX, like the capture fields.
                                end = '' if len(motors) == 1 else ('MAX' if motor == primary_motor(j) else 'MIN')
                                ends[motor] = end
                                with ui.row().classes('items-center gap-1 flex-nowrap'):
                                    # Keep the hit area fixed as the caption and load change under the pointer.
                                    button = ui.button(f'Hold {end}' if end else 'Hold to Tighten', color='grey-9')
                                    button.props('dense outline').classes('w-32').style('touch-action: none; user-select: none')
                                    button.disable()
                                    button.on('pointerdown', lambda e, m=motor: press(m, e), js_handler=HOLD_TIGHTEN)
                                    buttons[motor] = button
                                    loads[motor] = label().classes('w-24 tabular-nums whitespace-nowrap')
                            inspect = ui.button('Locked · Inspect', on_click=lambda j=j: confirm(
                                f'J{j:02d}: one tendon loaded but the joint did not move. Have you checked both tendons '
                                'and cleared the obstruction? Continue only to unlock; this does not move the joint.',
                                lambda: hand.confirm_tendon_inspection(j))).props('dense color=negative')
                            inspect.set_visibility(False)
                        with ui.row().classes('items-center gap-2 flex-nowrap'):
                            raw = label().classes('text-base font-bold text-slate-900 whitespace-nowrap')
                            with raw:
                                ui.tooltip('Current raw encoder count.')
                            min_value = ui.input('Manual Min', value='—').props('dense outlined readonly').classes('w-24')
                            min_button = maintenance_button(
                                ui.button('Set Min', on_click=lambda j=j: act(lambda: hand.request_manual_capture(j, 'min'))).props('dense outline'))
                            max_value = ui.input('Manual Max', value='—').props('dense outlined readonly').classes('w-24')
                            max_button = maintenance_button(
                                ui.button('Set Max', on_click=lambda j=j: act(lambda: hand.request_manual_capture(j, 'max'))).props('dense outline'))
                            capture_status = label()
                        info = label().classes('text-xs leading-tight')
                    def refresh(snapshot, j=j, badge=badge, info=info, raw=raw, elec=elec, loss=loss,
                                min_value=min_value, max_value=max_value,
                                min_button=min_button, max_button=max_button,
                                capture_status=capture_status, inspect=inspect):
                        row = snapshot['joints'][j]
                        allowed = maintenance_allowed(snapshot)
                        inspect.set_visibility(row['tightening_locked'])
                        inspect.set_enabled(allowed)
                        min_button.set_enabled(allowed); max_button.set_enabled(allowed)
                        capture_status.set_text(row.get('capture_status', ''))
                        raw.set_text(f"Raw: {show(row.get('raw'))}")
                        min_value.set_value(show(row['manual_min']))
                        max_value.set_value(show(row['manual_max']))
                        if 'FAILED' in row['joint_quality']:
                            hint = 'Transaction failed. See Operation History and the session log file for details.'
                        else:
                            hint = (f"Manual span {show(row['span'])} vs URDF span {row['urdf_span']} counts; "
                                    f"difference {show(row['difference'])} counts. Installation warning threshold >360 counts. "
                                    + BADGE_TOOLTIP)
                        badge(row['joint_quality'], hint)
                        elec(row.get('encoder_state'), j)
                        loss(snapshot, joint=j)
                        info.set_text(detail_text(row))
                    refreshers.append(refresh)
    def refresh(snapshot):
        nonlocal idle, operation_id, reset_pending
        idle = maintenance_allowed(snapshot)
        reset_pending = snapshot['tightening_reset_pending']
        for button in (load_button, clear_button, release_button, release_all_button):
            button.set_enabled(idle)
        counts.set_text(f"Manual: {sum(j['manual_valid'] for j in snapshot['joints'])}/21")
        values = {}
        for m, display in loads.items():
            motor = snapshot['motors'][m]
            age, load = motor['telem_age_ms'], motor['load']
            fresh = (snapshot['communication'] == 'Online' and motor['online'] and age is not None
                     and 0 <= age <= kFeedbackReadyServoTimeoutMs)
            values[m] = load_magnitude(load) if fresh and load is not None else None
            display.set_text(f'M{m:02d} load: {show(values[m])}')
        for row in snapshot['joints']:
            for m in row['motors']:
                blocks[m] = _tightening_block(snapshot, row, values, m)
        # A press may outlive its operation. Heartbeats must never relight a finished request.
        if operation_id is not None and not any(
                op['operation_id'] == operation_id and op['status'] in ('PENDING', 'RUNNING')
                for op in snapshot['operations']):
            operation_id = None
        render_buttons()
        for update in refreshers:
            update(snapshot)
    return refresh
