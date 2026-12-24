"""Joint-scoped automatic calibration and all associated motor feedback.

职责：展示快照并提交后端操作。
线程：NiceGUI 页面事件循环。
输入：后端快照及用户交互。
输出：原生控件和操作请求。
状态所有权：仅目标草稿和显示缓存；设备真值归后端。
禁止依赖：禁止直接操作协议、串口和控制器。
"""
from nicegui import ui
from .common import (FINGERS, finger_cards, selection, label, show, quality, table, set_rows, joint_label, display_joints,
                     maintenance_allowed, maintenance_button, auto_span, select_all_and_request, encoder_badge,
                     motor_badge)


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


def build(hand, act, load_calibration):
    refreshers = []

    def request():
        return hand.request_calibration(origin='Motor Calibration')

    def request_all():
        return select_all_and_request(hand, 'selected_joints', request)

    def scope(snapshot):
        if maintenance_allowed(snapshot):
            return (snapshot['motor_firmware_device'], snapshot['stop_latched'], tuple(snapshot['selected_joints']))

    pending = None

    def confirm(action):
        nonlocal pending
        if dialog.value:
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
    ui.context.client.on_disconnect(dialog.close)

    with ui.row().classes('page-toolbar'):
        ui.button('Load Joint & Motor Calibration', on_click=load_calibration)
        calibrate = maintenance_button(ui.button(
            'Calibrate Selected', on_click=lambda: confirm(request)))
        calibrate_all = maintenance_button(ui.button(
            'Calibrate All', on_click=lambda: confirm(request_all)))
        selected = label()
    with finger_cards():
        for name, indices in FINGERS:
            with ui.card().classes('w-full'):
                refreshers.append(selection(hand, 'selected_joints', indices, name))
                for j in display_joints(indices):
                    with ui.column().classes('joint-row w-full gap-1'):
                        with ui.row().classes('items-center'):
                            refreshers.append(selection(hand, 'selected_joints', [j], joint_label(j)))
                            badge = quality()
                            elec = encoder_badge()
                            loss = motor_badge()
                        motors = table([(k, v) for k, v in [('motor', 'Motor'), ('abs', 'ABS'), ('load', 'Load')]], 'motor')
                        info = label().classes('text-xs leading-tight')
                    def refresh(snapshot, j=j, badge=badge, motors=motors, info=info, elec=elec, loss=loss):
                        row, result = snapshot['joints'][j], snapshot['joints'][j]['result']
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
                        set_rows(motors, [dict(m, motor=f"M{m['motor']:02d}") for m in snapshot['motors'] if m['joint'] == j])
                        limits = ' / '.join(f"M{m['motor']:02d}: {show(m['limits'])}" for m in snapshot['motors'] if m['joint'] == j)
                        info.set_text(detail_text(row, limits))
                    refreshers.append(refresh)
    def refresh(snapshot):
        if dialog.value and pending and scope(snapshot) != pending[0]:
            dialog.close()
        calibrate.set_enabled(maintenance_allowed(snapshot))
        calibrate_all.set_enabled(maintenance_allowed(snapshot))
        chosen = set(snapshot['selected_joints'])
        selected.set_text(f"Selected: {len(chosen)} joints / {sum(m['joint'] in chosen for m in snapshot['motors'])} motors")
        for update in refreshers:
            update(snapshot)
    return refresh
