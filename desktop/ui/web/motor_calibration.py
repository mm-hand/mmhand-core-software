"""Joint-scoped automatic calibration and all associated motor feedback.

职责：展示快照并提交后端操作。
线程：NiceGUI 页面事件循环。
输入：后端快照及用户交互。
输出：原生控件和操作请求。
状态所有权：仅目标草稿和显示缓存；设备真值归后端。
禁止依赖：禁止直接操作协议、串口和控制器。
"""
from time import monotonic

from nicegui import ui
from desktop.core.joint_order import joint_order
from desktop.core.host_calibration.config import (
    joint_motors, kFeedbackReadyServoTimeoutMs, kTautLoadCounts, load_magnitude, primary_motor,
)
from .common import (FINGERS, finger_cards, selection, label, show, quality, table, set_rows, joint_label, display_joints,
                     maintenance_allowed, maintenance_button, auto_span, select_all_and_request, encoder_badge,
                     motor_badge, stop_latched, ZERO_NOTICE, motor_zero_dialog)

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


def detail_text(row, limits='—'):
    """Two compact lines: Auto endpoints/angle, then limits and warning counts."""
    result = row.get('result') or {}
    offset = result.get('autoMinOffsetCounts')
    shortfall = result.get('autoMaxShortfallCounts')
    return '\n'.join([
        f"Auto Min: {show(row.get('auto_min'))}   Auto Max: {show(row.get('auto_max'))}   "
        f"Auto Span: {show(auto_span(row))}   Joint Angle: {show(row.get('angle'), '°')}",
        f"ABS Limits: {limits}   Return offset: {show(offset)}   "
        f"Travel shortfall: {show(shortfall)} counts",
    ])


def _load(snapshot, motor):
    row = snapshot['motors'][motor]
    age = row['telem_age_ms']
    if (snapshot['communication'] == 'Online' and row['online'] and row['load'] is not None
            and age is not None and 0 <= age <= kFeedbackReadyServoTimeoutMs):
        return load_magnitude(row['load'])


def _position_unknown(snapshot, motor):
    joint = snapshot['motors'][motor]['joint']
    unknown = snapshot['diagnostics']['multi_turn_unknown_bitmap']
    return any(unknown & (1 << m) for m in snapshot['joints'][joint]['motors'])


def _tightening_block(snapshot, motor):
    row = snapshot['joints'][snapshot['motors'][motor]['joint']]
    if stop_latched(snapshot):
        return 'STOP'
    if snapshot['fault_active']:
        return 'Fault'
    if row['tightening_locked']:
        return 'Locked'
    if row['raw'] is None or any(_load(snapshot, m) is None for m in row['motors']):
        return 'No data'
    if not row['manual_valid'] or row['joint_quality'] not in (['READY'], ['OFFSET']):
        return 'Check Manual'
    if _load(snapshot, motor) >= kTautLoadCounts:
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
    order = joint_order(getattr(hand, 'hand_side', 'left'))
    refreshers = []

    def calibrate_selected():
        return hand.request_calibration(origin='Motor Calibration')

    def request_all():
        return select_all_and_request(hand, 'selected_joints', calibrate_selected)

    def scope(snapshot):
        if maintenance_allowed(snapshot):
            return (snapshot['motor_firmware_device'], snapshot['stop_latched'], tuple(snapshot['selected_joints']))

    pending = None

    def confirm_calibration(action):
        nonlocal pending
        if dialog.value or zero_dialog.value:
            return
        current = scope(hand.application_snapshot(include_curves=False))
        if current is not None:
            pending = current, action
            dialog.open()

    def discard_on_close(event):
        nonlocal pending
        if not event.value:
            pending = None

    def start():
        if not dialog.value or pending is None:
            return
        expected, action = pending
        dialog.close()
        if scope(hand.application_snapshot(include_curves=False)) == expected:
            act(action)

    with ui.dialog() as dialog, ui.card().classes('max-w-lg'):
        ui.label('Confirm Automatic Calibration').classes('text-lg font-semibold')
        ui.label('Have all tendons been tightened?')
        with ui.row().classes('w-full justify-end'):
            ui.button('Cancel', color='red', on_click=dialog.close)
            ui.button('Start', color='white', on_click=start).props('text-color=black')
    dialog.on_value_change(discard_on_close)

    zero_target = None

    def zero_needed(snapshot):
        device, motor = zero_target  # Set before opening; closed dialogs ignore clicks.
        return (device == snapshot['motor_firmware_device'] and maintenance_allowed(snapshot)
                and not _tightening_block(snapshot, motor) and _position_unknown(snapshot, motor))

    def confirm_zero():
        if zero_needed(hand.application_snapshot(include_curves=False)):
            act(hand.request_direct_zero_all)

    zero_dialog = motor_zero_dialog(
        'A motor on this joint has an untrusted multi-turn position. ' + ZERO_NOTICE +
        ' This will not tighten any tendon. Wait for initialization to finish, then press again.',
        confirm_zero)

    with ui.row().classes('page-toolbar'):
        ui.button('Load Joint & Motor Calibration', on_click=load_calibration)
        calibrate = maintenance_button(ui.button(
            'Calibrate Selected', on_click=lambda: confirm_calibration(calibrate_selected)))
        calibrate_all = maintenance_button(ui.button(
            'Calibrate All', on_click=lambda: confirm_calibration(request_all)))
        selected = label()
    ui.label('First press with trusted positions after app startup: RESET P4 only. Release and hold again to tighten. '
             f'Release or load {kTautLoadCounts} switches off torque on that motor only. '
             'Requires valid, saved Manual endpoints. Span warnings do not block tightening.').classes('text-sm text-amber-800')
    buttons, ends, blocks = {}, {}, {}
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

    def disconnect():
        release()
        dialog.close()
        zero_dialog.close()

    ui.context.client.on_disconnect(disconnect)

    def press(motor, event):
        nonlocal lease, last_press, operation_id, zero_target
        action, stamp = event.args['action'], event.args['id']
        key = motor, stamp
        if action == 'start' and stamp > last_press:
            last_press = stamp
            if (not buttons[motor].enabled or dialog.value or zero_dialog.value
                    or (lease and holding(lease[0]))):
                return
            snapshot = hand.application_snapshot(include_curves=False)
            reset_only = event.args.get('reset_only', True)
            if (not maintenance_allowed(snapshot) or _tightening_block(snapshot, motor)
                    or reset_only != snapshot['tightening_reset_pending']):
                return
            if _position_unknown(snapshot, motor):
                # No lease: neither this press nor its heartbeats can start motion after zeroing.
                zero_target = snapshot['motor_firmware_device'], motor
                zero_dialog.open()
                return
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
                            motors = joint_motors(order[j])
                            for motor in reversed(motors):  # MIN before MAX, like the capture fields.
                                end = '' if len(motors) == 1 else ('MAX' if motor == primary_motor(order[j]) else 'MIN')
                                ends[motor] = end
                                with ui.row().classes('items-center gap-1 flex-nowrap'):
                                    ui.label(f'M{motor:02d}').classes('text-xs tabular-nums')
                                    # Keep the hit area fixed as the caption changes.
                                    button = ui.button(f'Hold {end}' if end else 'Hold to Tighten', color='grey-9')
                                    button.props('dense outline').classes('w-32').style('touch-action: none; user-select: none')
                                    button.disable()
                                    button.on('pointerdown', lambda e, m=motor: press(m, e), js_handler=HOLD_TIGHTEN)
                                    buttons[motor] = button
                            inspect = ui.button('Locked · Inspect', on_click=lambda j=j: confirm(
                                f'J{j:02d}: one tendon loaded but the joint did not move. Have you checked both tendons '
                                'and cleared the obstruction? Continue only to unlock; this does not move the joint.',
                                lambda: hand.confirm_tendon_inspection(j))).props('dense color=negative')
                            inspect.set_visibility(False)
                        feedback = table([('motor', 'Motor'), ('abs', 'ABS'), ('load', 'Load')], 'motor')
                        info = label().classes('text-xs leading-tight')
                    def refresh(snapshot, j=j, badge=badge, feedback=feedback, info=info,
                                elec=elec, loss=loss, inspect=inspect):
                        row = snapshot['joints'][j]
                        result = row['result']
                        inspect.set_visibility(row['tightening_locked'])
                        inspect.set_enabled(idle)
                        offset, shortfall = result.get('autoMinOffsetCounts'), result.get('autoMaxShortfallCounts')
                        causes = ('tendon friction, preload or mechanical resistance' if len(row['motors']) == 2
                                  else 'weak spring return, tendon friction, preload or mechanical resistance')
                        manual_suspect = (bool(result.get('assemblyWarningReason'))
                                          or (offset or 0) >= 350 or (shortfall or 0) >= 300)
                        if 'FAILED' in row['motor_quality']:
                            hint = 'Transaction failed. See Operation History and the session log file for details.'
                        elif manual_suspect:
                            hint = (f"Manual endpoints look wrong for J{j:02d} (offset {show(offset)}, "
                                    f"shortfall {show(shortfall)}). Re-capture this joint's Manual Min/Max, "
                                    "then run Motor Calibration again.")
                        else:
                            hint = (f"Return offset: {show(offset)} (warning ≥350); travel shortfall: "
                                    f"{show(shortfall)} (warning ≥300) counts. Possible causes: {causes}; "
                                    "forces are not measured.")
                        badge(row['motor_quality'], hint)
                        elec(row.get('encoder_state'), j)
                        loss(snapshot, joint=j)
                        motors = snapshot['motors']
                        set_rows(feedback, [dict(motor=f'M{m:02d}', abs=show(motors[m]['abs']), load=show(_load(snapshot, m)))
                                            for m in row['motors']])
                        limits = ' / '.join(f"M{m:02d}: {show(motors[m]['limits'])}" for m in row['motors'])
                        info.set_text(detail_text(row, limits))
                    refreshers.append(refresh)

    def refresh(snapshot):
        nonlocal idle, operation_id, reset_pending
        idle = maintenance_allowed(snapshot)
        reset_pending = snapshot['tightening_reset_pending']
        if dialog.value and pending and scope(snapshot) != pending[0]:
            dialog.close()
        if zero_dialog.value and not zero_needed(snapshot):
            zero_dialog.close()
        calibrate.set_enabled(idle)
        calibrate_all.set_enabled(idle)
        chosen = set(snapshot['selected_joints'])
        count = sum(m['joint'] in chosen for m in snapshot['motors'])
        selected.set_text(f"Legacy calibration · Load and travel · Selected: {len(chosen)} joints / {count} motors")
        for m in buttons:
            blocks[m] = _tightening_block(snapshot, m)
        # A press may outlive its operation. Heartbeats must never relight a finished request.
        if operation_id is not None and not any(
                op['operation_id'] == operation_id and op['status'] in ('PENDING', 'RUNNING')
                for op in snapshot['operations']):
            operation_id = None
        render_buttons()
        for update in refreshers:
            update(snapshot)
    return refresh
