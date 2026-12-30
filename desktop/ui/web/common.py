"""Small display helpers, without control state or a page framework.

职责：展示快照并提交后端操作。
线程：NiceGUI 页面事件循环。
输入：后端快照及用户交互。
输出：原生控件和操作请求。
状态所有权：仅目标草稿和显示缓存；设备真值归后端。
禁止依赖：禁止直接操作协议、串口和控制器。
"""
from __future__ import annotations

from nicegui import ui

FINGERS = [('Thumb', range(16, 21)), ('Index', range(12, 16)), ('Middle', range(8, 12)), ('Ring', range(4, 8)), ('Pinky', range(0, 4))]

def joint_label(joint):
    name = 'CMC' if joint == 20 else ('MCP-AA', 'MCP-FE', 'PIP', 'DIP')[joint % 4]
    return f'{name} (J{joint:02d})'

def display_joints(joints):
    return (20, 16, 17, 18, 19) if 20 in joints else joints

# Shown on maintenance buttons that are only safe while P4 is idle.
MAINTENANCE_TOOLTIP = 'Stop motion before maintenance.'
CONTROL_ACTIVE_MODES = ('FEEDBACK', 'DIRECT')

def show(value, suffix=''):
    return '—' if value is None else (f'{value:.2f}' if isinstance(value, float) else str(value)) + suffix

def label():
    return ui.label().classes('text-xs text-slate-600 whitespace-pre-wrap')

def quality_name(value):
    if value == 'OFFSET':
        return 'Magnetic Encoder or Joint Installation Warning'
    if value == 'PENDING':
        return 'NEED CALIBRATION'
    return value


ENCODER_BADGES = {
    'can_error': ('CAN ERROR', 'CAN link is down; no encoder data'),
    'open': ('ENCODER OPEN', 'finger chain not connected or broken'),
    'short': ('ENCODER SHORT', 'MISO shorted or held'),
    'error': ('ENCODER ERROR', 'no valid raw from this sensor while CAN works'),
}

def control_active(snapshot):
    """True while P4 owns a joint or direct control mode (new snapshot field first)."""
    mode = snapshot.get('control_mode')
    if mode is not None:
        return str(mode).upper() in CONTROL_ACTIVE_MODES
    if snapshot.get('device') in ('Controlling', 'Calibrating'):
        return True
    return (any(row.get('feedback_control_status') == 'ENABLED' for row in snapshot.get('joints', ()))
            or any(row.get('direct_control_status') == 'ENABLED' for row in snapshot.get('motors', ())))

def stop_latched(snapshot):
    """True when the last STOP is still latched; the next operation resets it."""
    value = snapshot.get('stop_latched')
    if value is not None:
        return bool(value)
    return snapshot.get('device') == 'Stopped'

def maintenance_allowed(snapshot):
    """Maintenance actions need fresh P4 status, no operation, and an idle controller."""
    if snapshot.get('communication') != 'Online' or snapshot.get('busy'):
        return False
    if control_active(snapshot):
        return False
    mode = snapshot.get('control_mode')
    if mode is None:
        # Legacy snapshot without the explicit mode field: control_active's
        # fallbacks already checked for active ownership.
        return True
    return str(mode).upper() == 'IDLE'

def maintenance_button(button):
    """Attach the shared maintenance hint and return the button."""
    with button:
        ui.tooltip(MAINTENANCE_TOOLTIP)
    return button

def control_note():
    """Explain tab versus handover semantics on both control pages."""
    return ui.label('Tabs only change the view; ENABLE Selected requests a P4 handover to this page. '
                    'ENABLE prepares the device after STOP.').classes(
                        'text-sm text-slate-600 whitespace-pre-wrap')

def json_status(row):
    """Saved|Unknown manual JSON status; falls back to the legacy persistence text."""
    value = row.get('json_status')
    if value is not None:
        return 'Saved' if str(value).strip().lower() in ('saved', 'true', '1') else 'Unknown'
    persistence = row.get('persistence') or ''
    if isinstance(persistence, str) and (persistence == 'Saved'
                                        or persistence.startswith('Saved in JSON')
                                        or persistence == 'RAM differs from saved JSON'):
        return 'Saved'
    return 'Unknown'

def auto_span(row):
    """Direction-corrected Auto span in counts; falls back to the calibration result."""
    value = row.get('auto_span')
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return int(value)
    result = row.get('result') or {}
    for key in ('autoSpanCounts', 'assemblyAutoSpanCounts'):
        value = result.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return int(value)
    return None

def quality():
    container, previous = ui.row().classes('gap-1 items-center'), [None]
    def refresh(values, tooltip=''):
        if previous[0] == (values, tooltip):
            return
        previous[0] = (list(values), tooltip)
        container.clear()
        with container:
            for value in values:
                color = 'primary' if value == 'CALIBRATING' else 'positive' if value in ('READY', 'ENABLED') else 'negative' if value in ('FAILED', 'COLLISION DETECTED', 'FAULT', 'MOTOR LIMIT: REACH') else 'warning' if value in ('OFFSET', 'WEAK RETURN', 'HIGH FRICTION', 'JOINT BEYOND WORKSPACE') else 'grey'
                with ui.badge(quality_name(value), color=color):
                    if tooltip:
                        ui.tooltip(tooltip)
    return refresh

def encoder_badge():
    """Only shows a red badge for a faulty encoder; normal joints add nothing."""
    container, previous = ui.row().classes('gap-1 items-center'), [None]
    def refresh(state, joint):
        if previous[0] == (state, joint):
            return
        previous[0] = (state, joint)
        container.clear()
        entry = ENCODER_BADGES.get(state)
        if entry is None:
            return
        with container:
            with ui.badge(entry[0], color='negative'):
                ui.tooltip(f'J{int(joint):02d} encoder: {entry[1]}')
    return refresh

MOTOR_FAULTS = ((0x02, 'ANGLE'), (0x04, 'OVERTEMP'), (0x08, 'OVERCURRENT'), (0x20, 'OVERLOAD'))

def motor_badge():
    """Offline motors show LOSS; a servo-reported fault shows its label; 0x01 voltage alone is ignored."""
    container, previous = ui.row().classes('gap-1 items-center'), [None]
    def refresh(snapshot, *, joint=None, motor=None):
        rows = [row for row in snapshot.get('motors', ())
                if (motor is not None and row['motor'] == motor)
                or (motor is None and (joint is None or row['joint'] == joint))]
        states = tuple((row['motor'], row.get('online'), row.get('fault')) for row in rows)
        if previous[0] == states:
            return
        previous[0] = states
        container.clear()
        for row in rows:
            status = int(row.get('fault') or 0) & 0x3E
            labels = [name for bit, name in MOTOR_FAULTS if status & bit]
            if row.get('online') is False:
                label, hint = 'LOSS', ("is not responding: no servo feedback on its bus. "
                                       "Check the servo 12 V supply and the bus connector.")
            elif labels:
                label = '/'.join(labels)
                hint = (f"reports servo status 0x{status:02X} ({label}). "
                        "Torque is cut until the fault clears.")
            else:
                continue
            with container:
                with ui.badge(f"M{row['motor']:02d} {label}", color='negative'):
                    ui.tooltip(f"Motor {row['motor']:02d} (J{int(row['joint']):02d}) {hint}")
    return refresh

def select_all_and_request(hand, key, request):
    snapshot = hand.application_snapshot(include_curves=False)
    if key == 'selected_motors':
        result = hand.select_motors(row['motor'] for row in snapshot['motors'])
    else:
        result = hand.select_joints(range(len(snapshot['joints'])))
    return request() if result.accepted else result


def calibration_toolbar(hand, load_calibration, confirm, *actions):
    warning = (' tendons by another 1500 counts. Their motor calibration and multi-turn anchors '
               'will be reset. Stop motion first.')
    with ui.row().classes('page-toolbar'):
        load = ui.button('Load Calibrations', on_click=load_calibration)
        buttons = [maintenance_button(ui.button(name, on_click=action)) for name, action in actions]
        buttons.append(maintenance_button(ui.button('Release Selected Tendons', on_click=lambda: confirm(
            "Release only the selected joints'" + warning, hand.request_release_rope))))
        buttons.append(maintenance_button(ui.button('Release All Tendons', on_click=lambda: confirm(
            "Release all joints'" + warning, lambda: select_all_and_request(
                hand, 'selected_joints', hand.request_release_rope)))))
        for button in buttons:
            button.disable()
    status = label()

    def refresh(snapshot, counts):
        allowed = maintenance_allowed(snapshot)
        load.set_enabled(allowed or (snapshot.get('communication') == 'Disconnected' and not snapshot.get('busy')))
        for button in buttons:
            button.set_enabled(allowed)
        code, _, detail = snapshot.get('calibration_sync', '').partition(': ')
        sync = {'PENDING': 'Sync pending', 'SYNCING': 'Syncing…', 'APPLIED': 'Synced',
                'FAILED': f'Sync failed: {detail}'}.get(code)
        status.set_text(f'{counts} · {sync}' if sync else counts)
    return refresh


def selection(hand, key, indices, text):
    syncing = [False]
    def changed(event):
        if syncing[0]:
            return
        selected = set(hand.application_snapshot(include_curves=False)[key])
        selected.update(indices) if event.value else selected.difference_update(indices)
        result = hand.select_motors(selected) if key == 'selected_motors' else hand.select_joints(selected)
        if not result.accepted:
            hand.log_operation(result.message)
            ui.notify(result.message, type='warning')
    box = ui.checkbox(text, on_change=changed).props('dense')
    def refresh(snapshot):
        syncing[0] = True
        enabled = not snapshot.get('busy')
        if box.enabled != enabled:
            box.set_enabled(enabled)
        selected = set(snapshot[key])
        box.set_value(set(indices) <= selected)
        indeterminate = bool(selected.intersection(indices) and not set(indices) <= selected)
        if box._props.get('indeterminate') is not indeterminate:
            box._props['indeterminate'] = indeterminate
        syncing[0] = False
    return refresh

def finger_cards():
    return ui.element('div').classes('finger-grid w-full')

def target_editor(initial, minimum, maximum, integer=False, on_commit=None):
    draft, syncing = {'value': initial}, [False]
    with ui.row().classes('w-full items-center gap-2'):
        number = ui.number('Target ABS' if integer else 'Target (°)', value=initial, min=minimum, max=maximum, step=1 if integer else 0.1).props('dense outlined').classes('w-32')
        slider = ui.slider(min=minimum, max=maximum, value=initial, step=1 if integer else 0.1).classes('flex-1')
    # Keep drag updates on the client; echoing each value to the slider can
    # overwrite a newer pointer position while the UI also polls feedback.
    slider.LOOPBACK = False
    slider._props['loopback'] = False
    def changed(event):
        if syncing[0]:
            return
        draft['value'] = event.value
        syncing[0] = True
        try:
            if event.sender is not number:
                number.set_value(event.value)
            if event.sender is not slider and event.value is not None:
                slider.set_value(event.value)
        finally:
            syncing[0] = False
    number.on_value_change(changed)
    slider.on_value_change(changed)
    if on_commit is not None:
        def commit(event):
            if not slider.enabled or event.args is None:
                return
            # Quasar's change event carries the final value. The throttled
            # update:modelValue event may still contain an earlier drag value.
            slider.set_value(event.args)
            on_commit(event.args)
        slider.on('change', commit, [None])
    return draft, number, slider

def table(columns, key='joint'):
    return ui.table(columns=[dict(name=name, label=title, field=name, align='left') for name, title in columns], rows=[], row_key=key).props('dense flat').classes('w-full')

def set_rows(widget, rows):
    if widget.rows != rows:
        widget.rows = rows
        widget.update()


ANGLE_COLUMNS = ('CMC', 'AA', 'MCP', 'PIP', 'DIP')


def calibration_table(names, metrics, record_one, *, view_rms=None):
    cells, actions = {}, {}
    extra = ('RMS',) if view_rms else ()
    with ui.element('div').classes('w-full overflow-x-auto shrink-0'):
        with ui.element('table').classes('w-full text-center text-xs bg-white tabular-nums'):
            with ui.element('thead').classes('bg-slate-100'):
                with ui.element('tr'):
                    for title in ('Finger', 'Samples', *(x+' °' for x in ANGLE_COLUMNS), *metrics, *extra, 'Action'):
                        with ui.element('th').classes('p-1 whitespace-nowrap'):
                            ui.label(title)
            with ui.element('tbody'):
                for i in reversed(range(len(names))):
                    with ui.element('tr').classes('border-t border-slate-200'):
                        with ui.element('td'):
                            ui.label(names[i])
                        cells[i] = []
                        for _ in range(8):
                            with ui.element('td').classes('px-1'):
                                cells[i].append(ui.label('—').classes('rounded px-1'))
                        if view_rms:
                            with ui.element('td'):
                                view = ui.button('View', on_click=lambda _, i=i: view_rms(i)).props('flat dense')
                                view.disable()
                                cells[i].append(view)
                        with ui.element('td'):
                            actions[i] = ui.button('Re-record', on_click=lambda _, i=i: record_one(i)).props('flat dense')
    return cells, actions
