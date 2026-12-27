"""Native component and interaction regression; no serial devices or GUI runtime."""
import asyncio
import time
from unittest.mock import Mock
import pytest
from nicegui import Client, core, ui
from nicegui.events import GenericEventArguments
from desktop.core.hand_backend import HandBackend
from desktop.core.application_actions import OperationResult
from desktop.core.communication.feedback_history import TimestampedFeedbackHistory
from desktop.core.data_recording.topic_schema import CSV_TOPIC_FILENAMES, DEFAULT_TOPICS
from desktop.core.tactile_geometry import SENSOR_LINKS
from desktop.ui.web import renumber_motors, joint_calibration, motor_calibration, feedback_control, direct_control
from desktop.ui.web import replay, plots, diagnostics, control_parameters, hand as hand_view
from desktop.ui.web import contact_calibration as contact_view
from desktop.ui.web.common import FINGERS, selection
from desktop.ui.browser_view import build_page, TABS, SUBTABS


def test_unplugged_serial_choice_is_removed_but_active_identity_is_retained():
    from desktop.ui.browser_view import device_selector_state
    stopped = dict(connected=False, pending=False, port='COM12')
    assert device_selector_state({}, 'COM12', stopped) == ({}, None)
    assert device_selector_state({'COM14': 'S3'}, 'COM12', stopped) == ({'COM14': 'S3'}, None)
    active = dict(connected=True, pending=False, port='COM12')
    assert device_selector_state({}, 'COM12', active) == ({'COM12': 'COM12'}, 'COM12')

@pytest.fixture
def page(tmp_path):
    hand = HandBackend()
    from desktop.core.control_parameters import ControlParameterStore
    hand._control_parameters = ControlParameterStore(tmp_path / 'control.json')
    client = Client(ui.page('/test-console'))
    with client:
        yield hand, client
    client.delete()
    hand.close_application()

@pytest.mark.parametrize('name', [*SUBTABS['Calibration'], *SUBTABS['Control'], *SUBTABS['Plot'], *SUBTABS['Settings']])
def test_every_native_page_builds_and_refreshes_unknown_feedback(page, name):
    hand, client = page
    act, load, confirm = Mock(), Mock(), Mock()
    builders = {
        'Renumber Motor': lambda: renumber_motors.build(hand, act),
        'Joint Calibration': lambda: joint_calibration.build(hand, act, load, confirm),
        'Contact Calibration (optional)': lambda: contact_view.build(hand, act),
        'Motor Calibration': lambda: motor_calibration.build(hand, act, load),
        'Feedback Control': lambda: feedback_control.build(hand, act),
        'Direct Control': lambda: direct_control.build(hand, act, confirm),
        'Replay': lambda: replay.build(hand, act), 'Curves': lambda: plots.build(),
        'Hand': lambda: hand_view.build(hand),
        'Diagnostics': lambda: diagnostics.build(hand, act),
        'Control Parameters': lambda: control_parameters.build(hand, act)}
    refresh = builders[name]()
    snapshot = hand.application_snapshot()
    for _ in range(3): refresh(snapshot)
    act.assert_not_called()
    confirm.assert_not_called()
    assert client.elements


def test_diagnostics_sample_clocks_keep_raw_time_and_clear_unavailable_conversions(page):
    hand, client = page
    refresh = diagnostics.build(hand, Mock())
    snapshot = hand.application_snapshot()
    clocks = snapshot['diagnostics']['sample_clocks']
    clocks['samples']['raw'] = dict(s3_us=123, p4_us=456, host_unix_us=789)
    clocks.update(can_synced=True, can_rtt_us=25, usb_synced=True, usb_rtt_us=48)
    refresh(snapshot)
    table = next(item for item in client.elements.values()
                 if isinstance(item, ui.table) and item.rows and item.rows[0].get('source') == 'Raw encoders')
    assert table.rows[0]['host_unix_us'] == '789'
    clocks.update(can_synced=False, usb_synced=False)
    clocks['samples']['raw'] = dict(s3_us=456)
    refresh(snapshot)
    assert table.rows[0]['s3_us'] == '456' and table.rows[0]['p4_us'] == '—'
    assert table.rows[0]['host_unix_us'] == '—'
    assert any(isinstance(item, ui.label) and item.text.count('Not synced') == 2
               for item in client.elements.values())


def test_renumber_scan_buttons_and_new_id_for_253(page, monkeypatch):
    hand, client = page
    request = Mock()
    monkeypatch.setattr(hand, 'request_id_scan', request)
    refresh = renumber_motors.build(hand, lambda action: action())
    snapshot = hand.application_snapshot()
    snapshot['busy'] = False
    snapshot['id_reset']['motor'].update(available=True, scanned=True, rows=[dict(bus=0, id=253)])
    refresh(snapshot)

    buttons = {element.text: element for element in client.elements.values() if isinstance(element, ui.button)}
    assert buttons['Scan (0–30)'].enabled
    assert buttons['Scan (0–253)'].enabled
    element_event(buttons['Scan (0–30)'], 'click', None)
    request.assert_called_once_with()
    request.reset_mock()
    element_event(buttons['Scan (0–253)'], 'click', None)
    request.assert_called_once_with(253)

    number = next(element for element in client.elements.values() if isinstance(element, ui.number))
    assert number.enabled and number.value is None

def test_motor_buzz_hold_stops_on_release_or_expiry(page, monkeypatch):
    hand, client = page
    request = Mock()
    now = [0.0]
    monkeypatch.setattr(hand, 'request_motor_buzz', request)
    monkeypatch.setattr(renumber_motors, 'monotonic', lambda: now[0])
    refresh = renumber_motors.build(hand, lambda action: action())
    snapshot = hand.application_snapshot()
    snapshot['id_reset']['motor'].update(available=True, scanned=True, rows=[dict(bus=0, id=1)])
    refresh(snapshot)
    button = next(element for element in client.elements.values()
                  if isinstance(element, ui.button) and element.text == 'Buzz')

    element_event(button, 'pointerdown', 'start')
    assert request.call_args.args == (0, 1)
    held = request.call_args.kwargs['held']
    assert held()
    now[0] = 0.25
    element_event(button, 'pointerdown', 'hold')
    now[0] = 0.6
    assert held()
    now[0] = 0.8
    assert not held()

    element_event(button, 'pointerdown', 'start')
    held = request.call_args.kwargs['held']
    assert held()
    element_event(button, 'pointerdown', 'stop')
    assert not held()


def _motor_list(values):
    result = [0] * 27
    for motor, value in values.items():
        result[motor] = value
    return result


def _component_row(base, index, mask, p, i, r, pid, recovery):
    return dict(host_time=base + index, p4_time_ms=(base + index) * 1000,
                components={'proportional_counts': _motor_list(p),
                            'integral_counts': _motor_list(i),
                            'reversal_counts': _motor_list(r)},
                detail={'servo_valid_mask': mask, 'pid_counts': _motor_list(pid),
                        'recovery_counts': _motor_list(recovery)})


def _curves_snapshot(hand, base=1000.0, loads=None):
    snapshot = hand.application_snapshot()
    snapshot['curves'] = [dict(host_time=base + i, p4_time_ms=(base + i) * 1000,
                               angles=[0.0] * 21, targets=[0.0] * 21,
                               loads=list(loads) if loads else [None] * 27) for i in range(20)]
    return snapshot


def test_curves_plot_window_is_last_ten_seconds(page):
    hand, client = page
    refresh = plots.build()
    snapshot = _curves_snapshot(hand)
    snapshot['control_components'] = [
        _component_row(1000.0, i, (1 << 10) | (1 << 11), {}, {}, {}, {}, {}) for i in range(20)]
    next(e for e in client.elements.values() if isinstance(e, ui.select)).set_value(8)
    refresh(snapshot)
    charts = [e for e in client.elements.values() if isinstance(e, ui.echart) and e.visible]
    assert [chart.options['title']['text'] for chart in charts] == [
        'Joint angle', 'J08 · M10', 'J08 · M11', 'J08 · M10 load', 'J08 · M11 load']
    assert (charts[0].options['xAxis']['min'], charts[0].options['xAxis']['max']) == (9.0, 19.0)
    for chart in charts[1:3]:
        assert (chart.options['xAxis']['min'], chart.options['xAxis']['max']) == (1009.0, 1019.0)
    for chart in charts[3:]:
        assert (chart.options['xAxis']['min'], chart.options['xAxis']['max']) == (9.0, 19.0)


def test_motor_values_derive_d_and_total():
    row = _component_row(1000.0, 0, 1 << 10, {10: 1}, {10: 2}, {10: 4}, {10: 7}, {10: 5})
    assert plots._motor_values(row, 10) == {
        'P': 1, 'I': 2, 'D': 0, 'Reversal': 4, 'Pair recovery': 5, 'Total': 12}
    assert plots._motor_values(row, 11) is None


def test_curves_selected_joint_plots_one_chart_per_motor(page):
    hand, client = page
    refresh = plots.build()
    snapshot = _curves_snapshot(hand)
    snapshot['control_components'] = [
        _component_row(1000.0, i, (1 << 10) | (1 << 11),
                       {10: 1, 11: 10}, {10: 2, 11: 20}, {10: 4, 11: 40},
                       {10: 7, 11: 100}, {10: 5, 11: 50}) for i in range(20)]
    next(e for e in client.elements.values() if isinstance(e, ui.select)).set_value(8)
    refresh(snapshot)
    charts = [e for e in client.elements.values() if isinstance(e, ui.echart) and e.visible]
    assert [chart.options['title']['text'] for chart in charts] == [
        'Joint angle', 'J08 · M10', 'J08 · M11', 'J08 · M10 load', 'J08 · M11 load']
    last = {chart.options['title']['text']: {series['name']: series['data'][-1][1]
                                              for series in chart.options['series']}
            for chart in charts[1:3]}
    assert [series['name'] for series in charts[1].options['series']] == list(plots.TERMS)
    assert last['J08 · M10'] == {
        'P': 1, 'I': 2, 'D': 0, 'Reversal': 4, 'Pair recovery': 5, 'Total': 12}
    assert last['J08 · M11'] == {
        'P': 10, 'I': 20, 'D': 30, 'Reversal': 40, 'Pair recovery': 50, 'Total': 150}


def test_curves_single_tendon_and_none_selection(page):
    hand, client = page
    refresh = plots.build()
    snapshot = _curves_snapshot(hand)
    selector = next(e for e in client.elements.values() if isinstance(e, ui.select))
    selector.set_value(1)
    refresh(snapshot)
    charts = [e for e in client.elements.values() if isinstance(e, ui.echart) and e.visible]
    assert [chart.options['title']['text'] for chart in charts] == [
        'Joint angle', 'J01 · M02', 'J01 · M02 load']
    selector.set_value(-1)
    refresh(snapshot)
    charts = [e for e in client.elements.values() if isinstance(e, ui.echart) and e.visible]
    assert [chart.options['title']['text'] for chart in charts] == ['Joint angle']


def test_curves_load_chart_plots_signed_motor_load(page):
    hand, client = page
    refresh = plots.build()
    snapshot = _curves_snapshot(hand)
    snapshot['curves'][10]['loads'] = [10] * 27
    snapshot['curves'][11]['loads'] = [None] * 27
    snapshot['curves'][12]['loads'] = [-200] * 27
    next(e for e in client.elements.values() if isinstance(e, ui.select)).set_value(8)
    refresh(snapshot)
    charts = {chart.options['title']['text']: chart for chart in client.elements.values()
              if isinstance(chart, ui.echart) and chart.visible}
    load = charts['J08 · M10 load']
    assert load.options['yAxis']['name'] == 'Load (counts)'
    assert [series['name'] for series in load.options['series']] == ['Load']
    assert load.options['series'][0]['data'][1:4] == [[10.0, 10], [11.0, None], [12.0, -200]]
    assert 'J08 · M11 load' in charts


def test_curves_page_has_no_motor_or_recording_controls(page):
    hand, client = page
    plots.build()
    assert len([e for e in client.elements.values() if isinstance(e, ui.select)]) == 1
    assert not any(isinstance(e, ui.switch) for e in client.elements.values())
    assert not any(isinstance(e, ui.expansion) for e in client.elements.values())
    assert not any(isinstance(e, ui.label) and isinstance(e.text, str) and 'Recording:' in e.text
                   for e in client.elements.values())


@pytest.mark.parametrize('name', ['Joint Calibration', 'Motor Calibration', 'Feedback Control', 'Replay'])
def test_finger_joint_labels_and_order(page, name):
    hand, client = page
    builders = {
        'Joint Calibration': lambda: joint_calibration.build(hand, Mock(), Mock(), Mock()),
        'Motor Calibration': lambda: motor_calibration.build(hand, Mock(), Mock()),
        'Feedback Control': lambda: feedback_control.build(hand, Mock()),
        'Replay': lambda: replay.build(hand, Mock()),
    }
    builders[name]()
    labels = [element.text for element in client.elements.values() if isinstance(element, ui.checkbox)]
    expected = ['CMC (J20)', 'MCP-AA (J16)', 'MCP-FE (J17)', 'PIP (J18)', 'DIP (J19)']
    expected += [f'{kind} (J{joint:02d})' for base in (12, 8, 4, 0)
                 for joint, kind in zip(range(base, base + 4), ('MCP-AA', 'MCP-FE', 'PIP', 'DIP'))]
    assert [label for label in labels if label in expected] == expected

def test_hand_models_follow_feedback_and_control_state(page):
    hand, client = page
    refresh = hand_view.build(hand)
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    init_handlers = [event.handler for event in scene._event_listeners.values() if event.type == 'init']
    init_handlers[-1]()
    models = [obj for obj in scene.objects.values() if obj.parent.id == 'scene']
    assert len(models) == 2
    measured, target = models
    snapshot = hand.application_snapshot()
    refresh(snapshot)
    assert measured.visible_ and not target.visible_
    assert all(obj.visible_ for obj in scene.objects.values()
               if measured in obj.ancestors and type(obj).__name__ == 'Stl')

    snapshot['communication'] = 'Online'
    snapshot['control_mode'] = 'FEEDBACK'
    before = {obj.id: obj.R for obj in scene.objects.values() if measured in obj.ancestors}
    snapshot['joints'][0]['angle'] = 30.0
    refresh(snapshot)
    assert target.visible_
    show_target = next(element for element in client.elements.values()
                       if isinstance(element, ui.checkbox))
    assert show_target.value
    show_target.set_value(False)
    refresh(snapshot)
    assert not target.visible_
    show_target.set_value(True)
    refresh(snapshot)
    assert target.visible_
    rotated = [obj for obj in scene.objects.values() if obj.id in before and obj.R != before[obj.id]]
    assert rotated
    previous = [obj.R for obj in rotated]
    snapshot['joints'][0]['angle'] = None
    snapshot['control_mode'] = 'IDLE'
    refresh(snapshot)
    assert not target.visible_ and measured.visible_
    assert [obj.R for obj in rotated] == previous

def test_hand_view_paints_full_tactile_heatmap(page):
    hand, client = page
    refresh = hand_view.build(hand)
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    init_handlers = [event.handler for event in scene._event_listeners.values() if event.type == 'init']
    init_handlers[-1]()
    surfaces = [obj for obj in scene.objects.values() if type(obj).__name__ == 'Texture']
    assert len(surfaces) == 15 and not any(obj.visible_ for obj in surfaces)
    taxels = [[0.0, 0.0, 120.0] for _ in range(52)]
    snapshot = hand.application_snapshot()
    snapshot['tactile'] = {'level': 'FULL', 'modules': [
        {'finger': 0, 'module': 0, 'valid': True, 'force': [0, 0, 120], 'taxels': taxels},
    ]}
    refresh(snapshot)
    shown = [obj for obj in scene.objects.values() if type(obj).__name__ == 'Texture' and obj.visible_]
    assert len(shown) == 1
    assert any(hand_view._FRAME_DIR.glob('0-0-*.png'))


def test_hand_view_keeps_tactile_point_matrix_without_data(page):
    hand, client = page
    refresh = hand_view.build(hand)
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    init_handlers = [event.handler for event in scene._event_listeners.values() if event.type == 'init']
    init_handlers[-1]()
    clouds = [obj for obj in scene.objects.values() if type(obj).__name__ == 'PointCloud']
    arrows = {obj.parent for obj in scene.objects.values() if isinstance(obj, ui.scene.cylinder)}
    surfaces = [obj for obj in scene.objects.values() if type(obj).__name__ == 'Texture']
    assert len(clouds) == len(arrows) == len(surfaces) == 15
    baseline_points = [list(map(list, cloud.args[0])) for cloud in clouds]
    baseline_colors = [cloud.args[1] for cloud in clouds]

    # 未连接：15 个点阵始终显示，合力箭头和无数据热力图不显示。
    refresh(hand.application_snapshot())  # 完全没有 tactile 数据
    assert all(cloud.visible_ for cloud in clouds)
    assert not any(arrow.visible_ for arrow in arrows)
    snapshot = hand.application_snapshot()
    snapshot['tactile'] = {'level': 'NONE', 'modules': [
        {'finger': finger, 'module': module, 'valid': False, 'force': None, 'taxels': None}
        for finger in range(5) for module in range(3)]}
    for _ in range(3):
        refresh(snapshot)
    assert all(cloud.visible_ for cloud in clouds)
    assert not any(arrow.visible_ for arrow in arrows)
    assert not any(surface.visible_ for surface in surfaces)
    assert [list(map(list, cloud.args[0])) for cloud in clouds] == baseline_points

    # 数据到达：点阵上色，合力箭头出现；数据中断后回到零压力点阵，箭头消失。
    def full_modules(valid):
        return {'level': 'FULL', 'modules': [
            {'finger': finger, 'module': module, 'valid': valid,
             'force': [0, 0, 100] if valid else None,
             'taxels': [[0.0, 0.0, 100.0]] * (52 if module == 0 else 25) if valid else None}
            for finger in range(5) for module in range(3)]}
    snapshot['tactile'] = full_modules(True)
    refresh(snapshot)
    assert all(cloud.visible_ for cloud in clouds)
    assert all(cloud.args[1] != baseline for cloud, baseline in zip(clouds, baseline_colors))
    assert all(arrow.visible_ for arrow in arrows)
    assert all(surface.visible_ for surface in surfaces)
    snapshot['tactile'] = full_modules(False)
    refresh(snapshot)
    assert all(cloud.visible_ for cloud in clouds)
    assert all(cloud.args[1] == baseline for cloud, baseline in zip(clouds, baseline_colors))
    assert not any(arrow.visible_ for arrow in arrows)
    assert not any(surface.visible_ for surface in surfaces)


def test_adaptive_control_is_after_fast_reversal_with_enable_button(page):
    hand, client = page
    hand.request_apply_control_parameters = Mock()
    act = Mock(side_effect=lambda callback: callback())
    refresh = control_parameters.build(hand, act)
    snapshot = idle_snapshot(hand)
    refresh(snapshot)
    expansions = [e.text for e in client.elements.values() if isinstance(e, ui.expansion)]
    assert expansions[expansions.index('Kd config') + 1] == 'Fast reversal'
    assert expansions[expansions.index('Fast reversal') + 1] == 'Adaptive Control'
    assert sum('Adaptive' in text for text in expansions) == 1
    labels = [e.label for e in client.elements.values() if isinstance(e, ui.number)]
    assert labels.count('Confirm deg') == 5
    assert labels.count('Takeup max') == 5
    assert labels.count('Exit travel deg') == 5
    assert labels.count('B0') == 5
    assert labels.count('Base vB') == 5
    assert 'Load limit' not in labels
    assert labels.count('Confirm ms') == 1 and labels.count('Takeup timeout ms') == 1
    assert labels.count('Lag limit s') == 1 and labels.count('Kp overshoot deg') == 1
    tables = [e for e in client.elements.values() if isinstance(e, ui.table)]
    assert any(any(column.get('name') == 'effective' for column in table.columns) for table in tables)
    adaptive = button(client, 'Enable Adaptive Control')
    snapshot['adaptive_kp'].update(valid=False)
    refresh(snapshot)
    assert any(text.startswith('Adaptive: waiting for P4 1 Hz packet')
               for text in label_texts(client))
    click(adaptive)
    proposed = hand.request_apply_control_parameters.call_args.args[0]
    assert proposed['adaptive_kp']['enabled'] == 1 and 'crc32' not in proposed
    snapshot['control_parameters']['adaptive_kp']['enabled'] = 1
    refresh(snapshot)
    assert button(client, 'Disable Adaptive Control') is not None
    snapshot['busy'] = True
    refresh(snapshot)
    assert not button(client, 'Disable Adaptive Control').enabled


def test_adaptive_logic_display_matches_firmware_defaults():
    from pathlib import Path
    root = Path(__file__).resolve().parents[3]
    header = (root / 'ESP32-P4/src/config/AdaptiveControlConfig.h').read_text(encoding='utf-8')
    for line in (
        '#define MMHAND_ADAPTIVE_KP_MAX 2.0f',
        '#define MMHAND_ADAPTIVE_KP_STEP 1.08f',
        '#ifndef MMHAND_ADAPTIVE_OVERSHOOT_EVENTS',
        '#ifndef MMHAND_ADAPTIVE_LAG_EVENTS',
        '#define MMHAND_ADAPTIVE_LAG_MS 300',
        '#ifndef MMHAND_ADAPTIVE_OVERSHOOT_ARM_DEG',
        '#ifndef MMHAND_ADAPTIVE_OVERSHOOT_DWELL_MS',
    ):
        assert line in header
    logic = dict(control_parameters.ADAPTIVE_LOGIC)
    assert logic['Kp max scale'] == '2.0×'
    assert logic['Kp adjustment window'] == '10 s'
    assert logic['Kp up step'] == '8% with repeated lag and zero overshoot'
    assert logic['Kp lag evidence'] == '300 ms'
    assert logic['Kp down step'] == '10% with repeated overshoot'
    assert logic['Kp reduction evidence'].startswith('Sustained lead')
    assert logic['Learned scales'] == 'persist across STOP/Apply; reflash resets'


def test_feedback_refresh_keeps_native_number_and_slider_draft_without_send(page):
    hand, client = page
    act = Mock()
    refresh = feedback_control.build(hand, act)
    number = next(e for e in client.elements.values() if isinstance(e, ui.number))
    number.set_value(15)
    for _ in range(3): refresh(hand.application_snapshot())
    assert number.value == 15
    act.assert_not_called()
    send = next(e for e in client.elements.values() if isinstance(e, ui.button) and e.text == 'Send')
    click = next(e for e in send._event_listeners.values() if e.type == 'click')
    click.handler(None)
    assert act.call_count == 1


def test_group_selection_refresh_updates_partial_state_without_selection_commands(page, monkeypatch):
    hand, client = page
    refresh = selection(hand, 'selected_motors', [0, 1], 'Motors')
    box = next(e for e in client.elements.values() if isinstance(e, ui.checkbox))
    update = Mock()
    selected = Mock()
    monkeypatch.setattr(box, 'update', update)
    monkeypatch.setattr(hand, 'select_motors', selected)
    refresh({'selected_motors': []})
    update.reset_mock()
    refresh({'selected_motors': [0]})
    assert box.value is False and box._props['indeterminate'] is True
    update.assert_called_once()
    refresh({'selected_motors': [0, 1]})
    assert box.value is True and box._props['indeterminate'] is False
    refresh({'selected_motors': []})
    assert box.value is False and box._props['indeterminate'] is False
    selected.assert_not_called()


def test_selection_box_is_locked_while_an_operation_runs(page):
    hand, client = page
    refresh = selection(hand, 'selected_motors', [0, 1], 'Motors')
    box = next(e for e in client.elements.values() if isinstance(e, ui.checkbox))
    refresh({'selected_motors': [0, 1], 'busy': False})
    assert box.enabled
    refresh({'selected_motors': [0, 1], 'busy': True})
    assert not box.enabled
    refresh({'selected_motors': [], 'busy': False})
    assert box.enabled


def slider_controls(page, direct):
    hand, client = page
    request = Mock()
    setattr(hand, 'request_motors' if direct else 'request_targets', request)
    act = Mock(side_effect=lambda callback: callback())
    refresh = direct_control.build(hand, act, Mock()) if direct else feedback_control.build(hand, act)
    snapshot = hand.application_snapshot()
    index = next(row['motor'] for row in snapshot['motors'] if row['joint'] in FINGERS[0][1]) if direct else 20
    if direct:
        snapshot['motors'][index].update(abs=125, limits=(-30719, 30719), online=True)
    refresh(snapshot)
    number = next(e for e in client.elements.values() if isinstance(e, ui.number))
    slider = next(e for e in client.elements.values() if isinstance(e, ui.slider))
    return refresh, snapshot, number, slider, index, request, act


def element_event(element, event_type, value):
    event = next(e for e in element._event_listeners.values() if e.type == event_type)
    event.handler(GenericEventArguments(sender=element, client=element.client, args=value))


@pytest.mark.parametrize('direct', [False, True])
def test_slider_drag_only_updates_draft_and_release_sends_final_value_once(page, direct):
    refresh, snapshot, number, slider, index, request, act = slider_controls(page, direct)
    lo, hi = slider._props['min'], slider._props['max']
    for value in (lo, (lo + hi) / 2):
        element_event(slider, 'update:modelValue', value)
        assert number.value == value
    request.assert_not_called()
    act.assert_not_called()
    # Release must use its payload even when a throttled drag value is older.
    element_event(slider, 'change', hi)
    request.assert_called_once_with({index: hi})
    assert number.value == slider.value == hi
    refresh(snapshot)
    request.assert_called_once()


@pytest.mark.parametrize('direct', [False, True])
def test_slider_drag_has_no_server_echo_or_polling_binding(page, direct, monkeypatch):
    from nicegui import binding
    refresh, snapshot, number, slider, index, request, act = slider_controls(page, direct)
    assert not slider.LOOPBACK and not slider._props['loopback']
    assert not any(source is number or source is slider or target is number or target is slider
                   for source, _, target, _, _ in binding.active_links)
    update = Mock()
    monkeypatch.setattr(slider, 'update', update)
    for value in range(100):
        element_event(slider, 'update:modelValue', value)
    assert number.value == slider.value == 99
    update.assert_not_called()
    act.assert_not_called()


@pytest.mark.parametrize('direct', [False, True])
def test_number_edit_and_clear_never_submit_slider_motion(page, direct):
    refresh, snapshot, number, slider, index, request, act = slider_controls(page, direct)
    value = (slider._props['min'] + slider._props['max']) / 2
    number.set_value(value)
    assert slider.value == value
    number.set_value(None)
    assert slider.value == value
    refresh(snapshot)
    assert number.value is None
    request.assert_not_called()
    act.assert_not_called()


def click(button):
    next(event for event in button._event_listeners.values() if event.type == 'click').handler(None)


def test_direct_draft_resets_only_after_confirmed_zero_generation(page):
    hand, client = page
    refresh = direct_control.build(hand, Mock(), Mock())
    snapshot = hand.application_snapshot()
    motors = [row['motor'] for _, joints in FINGERS for row in snapshot['motors']
              if row['joint'] in joints]
    numbers = dict(zip(motors, [e for e in client.elements.values() if isinstance(e, ui.number)]))
    snapshot.update(communication='Online', busy=False)
    row = snapshot['motors'][9]
    row.update(online=True, abs=125, limits=(-30719, 30719), abs_zero_generation=0)
    refresh(snapshot)
    numbers[9].set_value(777)
    row['abs'] = 0
    refresh(snapshot)
    assert numbers[9].value == 777
    row['abs_zero_generation'] = 1
    refresh(snapshot)
    assert numbers[9].value == 0
    numbers[9].set_value(66)
    refresh(snapshot)
    assert numbers[9].value == 66


def test_joint_page_has_no_manual_save_buttons_or_progress_panels(page):
    hand, client = page
    joint_calibration.build(hand, Mock(), Mock(), Mock())
    labels = [e.text for e in client.elements.values() if isinstance(e, ui.button)]
    assert labels.count('Set Min') == labels.count('Set Max') == 21
    assert 'Load Joint & Motor Calibration' in labels
    assert all(word not in ' '.join(labels) for word in ('Retry', 'Write Modified', 'Validate', 'Install', 'Read back'))

def test_shell_has_one_stop_default_recording_and_exact_navigation(page):
    hand, client = page
    build_page(hand)
    tabs = [e._props['name'] for e in client.elements.values() if isinstance(e, ui.tab)]
    buttons = [e for e in client.elements.values() if isinstance(e, ui.button)]
    assert TABS == ['Calibration', 'Control', 'Plot', 'Settings']
    assert SUBTABS['Calibration'] == ['Joint Calibration', 'Contact Calibration (optional)', 'Motor Calibration']
    assert tabs == [*TABS, *SUBTABS['Calibration'], *SUBTABS['Control'], *SUBTABS['Plot'], *SUBTABS['Settings']]
    assert sum('STOP' in e.text for e in buttons) == 1
    # The top button turns into Clear Faults and only enables with fresh P4 status.
    assert not next(e for e in buttons if 'STOP' in e.text).enabled
    assert 'Stop Recording' in [e.text for e in buttons]
    assert not any('Save Data:' in e.text for e in buttons)
    assert len([e for e in client.elements.values() if isinstance(e, ui.log)]) == 1
    navigation = next(e for e in client.elements.values() if isinstance(e, ui.tabs))
    assert navigation.value == 'Calibration'
    panels = next(e for e in client.elements.values() if isinstance(e, ui.tab_panels))
    toolbars = [e for e in client.elements.values() if 'page-toolbar' in e.classes]
    assert len(toolbars) == 11
    workspace = next(e for e in client.elements.values() if isinstance(e, ui.splitter))
    assert panels.parent_slot is workspace.before
    assert all(isinstance(toolbar.parent_slot.parent, ui.tab_panel) for toolbar in toolbars)
    assert {toolbar.parent_slot.parent._props['name'] for toolbar in toolbars} == {
        *(name for names in SUBTABS.values() for name in names)}
    assert all(next(child for child in toolbar.parent_slot.children
                    if 'hidden' not in child.classes) is toolbar for toolbar in toolbars)
    settings_panel = next(e for e in client.elements.values()
                          if isinstance(e, ui.tab_panel) and e._props['name'] == 'Settings')
    settings_children = settings_panel.default_slot.children
    assert isinstance(settings_children[0], ui.tabs)
    assert isinstance(settings_children[1], ui.tab_panels)
    navigation.set_value('Control')
    navigation.set_value('Settings')
    assert all(isinstance(toolbar.parent_slot.parent, ui.tab_panel) for toolbar in toolbars)

def test_save_data_dialog_starts_with_checked_tables(page, monkeypatch):
    hand, client = page
    build_page(hand)
    tick = next(e for e in client.elements.values() if isinstance(e, ui.timer)
                and getattr(e.callback, '__qualname__', '') == 'build_page.<locals>.refresh')
    hand._save_data = False
    tick.callback()
    click(button(client, 'Save Data'))
    dialog = next(e for e in client.elements.values() if isinstance(e, ui.dialog) and e.value)
    labels = {name.removesuffix('.csv'): topic for topic, name in CSV_TOPIC_FILENAMES.items()}
    boxes = {e.text: e for e in client.elements.values()
             if isinstance(e, ui.checkbox) and e.text in labels}
    assert len(boxes) == len(CSV_TOPIC_FILENAMES)
    assert {labels[text] for text, box in boxes.items() if box.value} == set(DEFAULT_TOPICS)
    boxes['08_raw_frames'].set_value(False)
    boxes['05_tactile_full'].set_value(True)
    request = Mock(return_value=Mock(accepted=True))
    monkeypatch.setattr(hand, 'request_recording', request)
    click(button(client, 'Start Recording'))
    assert request.call_args.args[0] is True
    assert set(request.call_args.args[1]) == (set(DEFAULT_TOPICS) - {'packet_frames'}) | {'tactile_full'}
    assert not dialog.value

def label_texts(client):
    return [element.text for element in client.elements.values()
            if isinstance(element, ui.label) and isinstance(element.text, str)]


def button(client, text):
    return next(element for element in client.elements.values()
                if isinstance(element, ui.button) and element.text == text)


def idle_snapshot(hand):
    """Snapshot with a fresh, idle P4 so maintenance buttons are allowed."""
    snapshot = hand.application_snapshot()
    snapshot.update(communication='Online', busy=False, control_mode='IDLE', stop_latched=False, device='Ready')
    return snapshot


def direct_zero_dialog(client):
    dialog = next(element for element in client.elements.values() if isinstance(element, ui.dialog))
    card = next(child for child in dialog.default_slot.children if isinstance(child, ui.card))
    row = next(child for child in card.default_slot.children if isinstance(child, ui.row))
    return dialog, {child.text: child for child in row.default_slot.children
                    if isinstance(child, ui.button)}


def click(button):
    next(listener for listener in button._event_listeners.values()
         if listener.type == 'click').handler(None)


def test_direct_control_prompt_blocks_the_page_until_zeroing(page):
    hand, client = page
    hand.request_direct_zero_all = Mock()
    leave = Mock()
    act = Mock(side_effect=lambda callback: callback())
    refresh = direct_control.build(hand, act, Mock(), leave)
    dialog, buttons = direct_zero_dialog(client)
    assert dialog._props.get('persistent')  # ESC / 遮罩都不能绕过
    assert not dialog.value
    snapshot = idle_snapshot(hand)
    snapshot['direct_zero_required'] = True
    refresh(snapshot)
    assert dialog.value
    # Cancel：关窗 + 回原页面，并且下次进来仍然先拦。
    click(buttons['Cancel'])
    assert not dialog.value
    leave.assert_called_once_with()
    refresh(snapshot)
    assert dialog.value
    # Confirm：发起全部归零，留在页面，不再重复弹。
    click(buttons['Initialize Motor Coordinates'])
    hand.request_direct_zero_all.assert_called_once_with()
    assert not dialog.value
    refresh(snapshot)
    assert not dialog.value


def zero_prompt_dialog(client):
    for element in client.elements.values():
        if not isinstance(element, ui.dialog):
            continue
        card = next((child for child in element.default_slot.children if isinstance(child, ui.card)), None)
        if card is None or not any(getattr(child, 'text', '') == direct_control.ZERO_PROMPT
                                  for child in card.default_slot.children):
            continue
        row = next(child for child in card.default_slot.children if isinstance(child, ui.row))
        return element, {child.text: child for child in row.default_slot.children
                         if isinstance(child, ui.button)}
    raise AssertionError('direct zero prompt was not built')


def test_cancelling_the_zero_prompt_returns_to_joint_calibration(page):
    from desktop.ui.browser_view import build_page
    hand, client = page
    build_page(hand)
    tabs = [element for element in client.elements.values() if isinstance(element, ui.tabs)]
    main = next(element for element in tabs if element.value == 'Calibration')
    calibration = next(element for element in tabs if element.value == 'Joint Calibration')
    control = next(element for element in tabs if element.value == 'Feedback Control')
    calibration.set_value('Motor Calibration')
    main.set_value('Control')            # 进入 Control 组后停在 Feedback Control
    control.set_value('Direct Control')
    snapshot = hand.application_snapshot(include_curves=False)
    snapshot['direct_zero_required'] = True
    hand.application_snapshot = lambda **_: snapshot
    heavy = next(element for element in client.elements.values() if isinstance(element, ui.timer)
                 and getattr(element.callback, '__qualname__', '') == 'build_page.<locals>.refresh_heavy')
    heavy.callback()
    dialog, buttons = zero_prompt_dialog(client)
    assert dialog.value
    click(buttons['Cancel'])
    assert not dialog.value
    # Cancel 固定回到 Joint Calibration，不能留在 Direct Control。
    assert main.value == 'Calibration' and calibration.value == 'Joint Calibration'


def test_direct_control_does_not_prompt_without_fresh_motor_state(page):
    hand, client = page
    refresh = direct_control.build(hand, Mock(), Mock())
    dialog, _buttons = direct_zero_dialog(client)
    for _ in range(3):
        refresh(hand.application_snapshot())
    assert not dialog.value


def test_joint_page_detail_is_manual_urdf_json_only_in_order(page):
    hand, client = page
    refresh = joint_calibration.build(hand, Mock(), Mock(), Mock())
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row.update(manual_min=-100, manual_max=200, span=300, urdf_span=310,
                   min=-5.5, max=10.5, json_status='Saved', raw=123)
    refresh(snapshot)
    details = [text for text in label_texts(client) if text.startswith('Manual Span:')]
    assert len(details) == 21
    lines = details[0].splitlines()
    assert len(lines) == 1
    assert lines[0].startswith('Manual Span:')
    for marker in ('URDF Span:', 'URDF Min (deg):', 'URDF Max (deg):', 'JSON: Saved'):
        assert marker in lines[0]
    assert 'Raw:' not in details[0]
    raw_labels = [element for element in client.elements.values()
                  if isinstance(element, ui.label) and (element.text or '').startswith('Raw:')]
    assert len(raw_labels) == 21
    assert raw_labels[0].text == 'Raw: 123'
    assert 'font-bold' in raw_labels[0].classes
    manual_inputs = [element for element in client.elements.values()
                     if isinstance(element, ui.input) and element.props.get('label') in ('Manual Min', 'Manual Max')]
    assert len(manual_inputs) == 42
    assert manual_inputs[0].value == '-100' and manual_inputs[1].value == '200'
    assert 'Auto' not in details[0] and 'Current' not in details[0] and 'RAM' not in details[0]
    maintenance = [element for element in client.elements.values()
                   if isinstance(element, ui.button) and element.text in (
                       'Set Min', 'Set Max', 'Load Joint & Motor Calibration',
                       'Clear Manual Selected', 'Release Selected Tendons')]
    assert len(maintenance) == 45 and all(element.enabled for element in maintenance)


def test_joint_page_maintenance_disabled_while_controlling_and_enabled_after_stop(page):
    hand, client = page
    refresh = joint_calibration.build(hand, Mock(), Mock(), Mock())
    snapshot = idle_snapshot(hand)
    refresh(snapshot)
    assert button(client, 'Load Joint & Motor Calibration').enabled
    snapshot['control_mode'] = 'FEEDBACK'
    refresh(snapshot)
    assert not button(client, 'Load Joint & Motor Calibration').enabled
    assert not button(client, 'Set Min').enabled and not button(client, 'Set Max').enabled
    snapshot['control_mode'] = 'IDLE'
    snapshot['stop_latched'] = True
    refresh(snapshot)
    # STOP no longer disables maintenance: the operation runs RESET itself.
    assert button(client, 'Set Min').enabled
    assert button(client, 'Release Selected Tendons').enabled


def test_pending_quality_badges_read_need_calibration(page):
    hand, client = page
    refresh = joint_calibration.build(hand, Mock(), Mock(), Mock())
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row['joint_quality'] = ['PENDING']
    refresh(snapshot)
    badges = [element.text for element in client.elements.values() if isinstance(element, ui.badge)]
    assert badges.count('NEED CALIBRATION') == 21
    assert 'PENDING' not in badges


def test_motor_page_has_compact_motor_columns_and_auto_fields(page):
    hand, client = page
    refresh = motor_calibration.build(hand, Mock(), Mock())
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row.update(auto_min=111, auto_max=222, auto_span=105, angle=1.5)
        row['result'] = dict(row.get('result') or {}, autoMinOffsetCounts=10, autoMaxShortfallCounts=20)
        row['motor_quality'] = ['READY']
    refresh(snapshot)
    tables = [element for element in client.elements.values() if isinstance(element, ui.table)]
    assert len(tables) == 21
    assert [column['label'] for column in tables[0].columns] == ['Motor', 'ABS', 'Load']
    details = [text for text in label_texts(client) if text.startswith('Auto Min:')]
    assert len(details) == 21
    lines = details[0].splitlines()
    assert len(lines) == 2
    assert lines[0].startswith('Auto Min: 111') and 'Auto Max: 222' in lines[0]
    assert 'Auto Span: 105' in lines[0] and 'Joint Angle:' in lines[0]
    assert 'Return offset: 10' in lines[1] and 'Travel shortfall: 20 counts' in lines[1]
    assert lines[1].startswith('ABS Limits:')
    texts = ' '.join(label_texts(client))
    assert 'Route' not in texts and 'SavedRaw' not in texts and 'BUS' not in texts


def test_motor_page_points_at_a_suspect_manual_endpoint(page):
    hand, client = page
    refresh = motor_calibration.build(hand, Mock(), Mock())
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row.update(motor_quality=['READY'],
                   result=dict(row.get('result') or {},
                               autoMinOffsetCounts=10, autoMaxShortfallCounts=20))
    # J00 的回程偏移超过 350：先怀疑 Manual 端点量偏了，而不是摩擦。
    snapshot['joints'][0].update(motor_quality=['OFFSET'],
                                 result=dict(snapshot['joints'][0]['result'],
                                             autoMinOffsetCounts=500))
    refresh(snapshot)

    def hints():
        return [element.text for element in client.elements.values()
                if isinstance(element, ui.tooltip)]

    assert [hint for hint in hints() if hint.startswith('Manual endpoints look wrong')] == [
        "Manual endpoints look wrong for J00 (offset 500, shortfall 20). "
        "Re-capture this joint's Manual Min/Max, then run Motor Calibration again."]
    # 其余关节仍然显示原来的摩擦/预紧解释。
    assert sum(hint.startswith('Return offset: 10') for hint in hints()) == 20

    snapshot['joints'][0]['result'] = dict(snapshot['joints'][0]['result'],
                                           autoMinOffsetCounts=10)
    refresh(snapshot)
    assert not [hint for hint in hints() if hint.startswith('Manual endpoints look wrong')]


def test_motor_calibrate_selected_passes_page_origin_and_disables_while_controlling(page):
    hand, client = page
    hand.request_calibration = Mock()
    act = Mock(side_effect=lambda callback: callback())
    refresh = motor_calibration.build(hand, act, Mock())
    snapshot = idle_snapshot(hand)
    refresh(snapshot)
    calibrate = button(client, 'Calibrate Selected')
    assert calibrate.enabled
    click(calibrate)
    hand.request_calibration.assert_called_once_with(origin='Motor Calibration')
    snapshot['control_mode'] = 'DIRECT'
    refresh(snapshot)
    assert not calibrate.enabled


def test_control_pages_show_joint_workspace_and_motor_limit_only_when_present(page):
    hand, client = page
    feedback_refresh = feedback_control.build(hand, Mock())
    direct_refresh = direct_control.build(hand, Mock(), Mock())
    snapshot = idle_snapshot(hand)
    snapshot['direct_zero_required'] = False
    for row in snapshot['joints']:
        row['angle_out_of_workspace'] = False
    for row in snapshot['motors']:
        row['motor_limit_reach'] = False
    feedback_refresh(snapshot)
    direct_refresh(snapshot)
    badges = [element.text for element in client.elements.values() if isinstance(element, ui.badge)]
    assert 'JOINT BEYOND WORKSPACE' not in badges
    assert 'MOTOR LIMIT: REACH' not in badges

    # J04 drives M05/M06: both warnings must appear only on that joint/motor.
    snapshot['joints'][4]['angle_out_of_workspace'] = True
    for motor in snapshot['joints'][4]['motors']:
        snapshot['motors'][motor]['motor_limit_reach'] = True
    feedback_refresh(snapshot)
    direct_refresh(snapshot)
    badges = [element.text for element in client.elements.values() if isinstance(element, ui.badge)]
    assert 'JOINT BEYOND WORKSPACE' in badges
    assert 'MOTOR LIMIT: REACH' in badges


def test_joint_and_direct_rows_show_offline_motor_badges(page):
    hand, client = page
    joint_refresh = joint_calibration.build(hand, Mock(), Mock(), Mock())
    motor_refresh = motor_calibration.build(hand, Mock(), Mock())
    feedback_refresh = feedback_control.build(hand, Mock())
    direct_refresh = direct_control.build(hand, Mock(), Mock())
    snapshot = idle_snapshot(hand)
    snapshot['direct_zero_required'] = False
    for row in snapshot['motors']:
        row['online'] = True
    motor = snapshot['joints'][4]['motors'][0]
    snapshot['motors'][motor]['online'] = False
    for refresh in (joint_refresh, motor_refresh, feedback_refresh, direct_refresh):
        refresh(snapshot)

    def losses():
        return [element.text for element in client.elements.values()
                if isinstance(element, ui.badge) and element.text.endswith(' LOSS')]

    # One badge on each of the four joint-row pages, never on an unrelated joint.
    assert losses() == [f'M{motor:02d} LOSS'] * 4

    # A stale/disconnected readout is unknown, not a loss.
    snapshot['motors'][motor]['online'] = None
    for refresh in (joint_refresh, motor_refresh, feedback_refresh, direct_refresh):
        refresh(snapshot)
    assert losses() == []

    # Recovery removes the badge again.
    snapshot['motors'][motor]['online'] = True
    for refresh in (joint_refresh, motor_refresh, feedback_refresh, direct_refresh):
        refresh(snapshot)
    assert losses() == []


def test_joint_and_direct_rows_show_servo_fault_badges(page):
    hand, client = page
    joint_refresh = joint_calibration.build(hand, Mock(), Mock(), Mock())
    motor_refresh = motor_calibration.build(hand, Mock(), Mock())
    feedback_refresh = feedback_control.build(hand, Mock())
    direct_refresh = direct_control.build(hand, Mock(), Mock())
    snapshot = idle_snapshot(hand)
    snapshot['direct_zero_required'] = False
    for row in snapshot['motors']:
        row.update(online=True, fault=0)
    motor = snapshot['joints'][4]['motors'][0]
    snapshot['motors'][motor]['fault'] = 0x04

    def fault_badges():
        return [element.text for element in client.elements.values()
                if isinstance(element, ui.badge) and element.text.endswith(' OVERTEMP')]

    for refresh in (joint_refresh, motor_refresh, feedback_refresh, direct_refresh):
        refresh(snapshot)
    assert fault_badges() == [f'M{motor:02d} OVERTEMP'] * 4

    # 只有电压异常 0x01 时不显示。
    snapshot['motors'][motor]['fault'] = 0x01
    for refresh in (joint_refresh, motor_refresh, feedback_refresh, direct_refresh):
        refresh(snapshot)
    assert fault_badges() == []


def test_control_pages_drop_duplicate_clear_faults_and_explain_handover(page):
    hand, client = page
    feedback_control.build(hand, Mock())
    direct_control.build(hand, Mock(), Mock())
    labels = [element.text for element in client.elements.values() if isinstance(element, ui.button)]
    assert 'Clear Faults' not in labels
    notes = [text for text in label_texts(client) if 'Tabs only change the view' in text]
    assert len(notes) == 2
    assert all('ENABLE prepares the device after STOP.' in text for text in notes)



def test_firmware_error_popup_is_global_and_once_per_online_session(page):
    hand, client = page
    build_page(hand)
    snapshot = hand.application_snapshot()
    snapshot['connections']['p4']['connected'] = True
    snapshot['motor_firmware_device'] = '0000123456789ABC'
    snapshot['motor_firmware_alerts'] = [dict(motor=2, generation=1, version='3.9', bus=0),
                                         dict(motor=3, generation=1, version='3.8', bus=1)]
    hand.application_snapshot = lambda **_: snapshot
    tick = next(e for e in client.elements.values() if isinstance(e, ui.timer)
                and getattr(e.callback, '__qualname__', '') == 'build_page.<locals>.refresh')
    dialog = next(e for e in client.elements.values() if isinstance(e, ui.dialog)
                  and any(isinstance(child, ui.label) and child.text == 'Motor firmware is too old'
                          for card in e.default_slot.children for child in card.default_slot.children))
    tick.callback()
    assert dialog.value
    assert any('M02 / BUS0 / ID2: 3.9' in text and 'M03 / BUS1 / ID3: 3.8' in text for text in label_texts(client))
    dialog.close()
    tick.callback()
    assert not dialog.value
    snapshot['motor_firmware_alerts'][0]['generation'] = 2
    tick.callback()
    assert dialog.value
    dialog.close()
    snapshot['connections']['p4']['connected'] = False
    snapshot['motor_firmware_alerts'] = []
    tick.callback()
    snapshot['connections']['p4']['connected'] = True
    snapshot['motor_firmware_alerts'] = [dict(motor=2, generation=2, version='3.9', bus=0)]
    tick.callback()
    assert dialog.value


def test_contact_calibration_preconditions_need_idle_and_manual_endpoints():
    rows = [dict(raw=1000, manual_min=1000, manual_max=5000, manual_valid=True)
            for _ in range(21)]
    snapshot = dict(communication='Online', control_mode='IDLE', busy=False, joints=rows)
    assert all(ok for _, ok in contact_view._preconditions(snapshot))
    rows[0]['manual_valid'] = False
    assert not dict(contact_view._preconditions(snapshot))['21/21 Manual']
    snapshot['control_mode'] = 'FEEDBACK'
    assert not dict(contact_view._preconditions(snapshot))['IDLE']


def _contact_snapshot(hand):
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row.update(raw=1000, manual_min=1000, manual_max=5000, manual_valid=True)
    hand.application_snapshot = lambda **_: snapshot
    return snapshot


def _contact_stream(hand, refresh, snapshot):
    history = TimestampedFeedbackHistory()
    hand._controller.comm = Mock(feedback_history=history)
    refresh(snapshot)
    return history


def _tactile_frames(history, timestamps, force, start, *, fingertip=3):
    for i, stamp in enumerate(timestamps):
        at = start + i * 0.030
        axes = [0] * 45
        axes[fingertip * 9 + 2] = force
        history.record('encoder_raw', stamp, (1000,) * 21, (1 << 21) - 1, at)
        history.record('tactile_summary', stamp, axes, 1 << (fingertip * 3), at)


def _capture_slide(hand, client, refresh, snapshot):
    history = _contact_stream(hand, refresh, snapshot)
    click(button(client, 'Start recording'))
    now = time.time()
    _tactile_frames(history, (10, 40), 8, now - 0.120)
    _tactile_frames(history, (70, 100), 0, now - 0.060)
    click_async(button(client, 'Stop recording'))
    refresh(snapshot)


async def _fake_cpu_bound(callback, *args, **kwargs):
    if getattr(callback, '__name__', '') == 'build_trajectory':
        return {'events': [{'c': [2000.0] * 21, 'y': 1,
                            'pair': (3, 4, 0), 'traj': 0}],
                'info': {'fingertip': 3, 'contacts': 1, 'noncontacts': 0}}
    return {
        'names': [f'joint{index}' for index in range(21)],
        'k': [0.01] * 21, 'b': [0.0] * 21, 'origins': {},
        'clearance_before_mm': 2.5, 'clearance_after_mm': 0.7,
        'continuity_before_mm': 5.0, 'continuity_after_mm': 1.0,
        'contact_pass': 10, 'contact_total': 12,
        'noncontact_pass': 8, 'noncontact_total': 10}


def run_ui_action(action):
    """Give NiceGUI background tasks a running loop."""
    async def runner():
        previous = core.loop
        core.loop = asyncio.get_running_loop()
        try:
            action()
            for _ in range(50):
                await asyncio.sleep(0)
        finally:
            core.loop = previous
    return asyncio.run(runner())


def click_async(button):
    run_ui_action(lambda: click(button))


def recorded_counts(client):
    return next(text for text in label_texts(client) if text.startswith('Recorded samples ·'))


def test_contact_page_has_zeroing_and_recording_controls(page):
    hand, client = page
    contact_view.build(hand, Mock())
    buttons = [element.text for element in client.elements.values()
               if isinstance(element, ui.button)]
    assert buttons == [
        'Tactile sensor force zeroing', 'Start recording', 'Stop recording',
        'Delete Last Contact Trajectory', 'Solve',
        'Save Contact Calibration', 'Clear Contact Calibration']
    assert not any(isinstance(element, ui.select)
                   for element in client.elements.values())
    checkboxes = [element for element in client.elements.values()
                  if isinstance(element, ui.checkbox)]
    assert [element.text for element in checkboxes] == [
        'Encoder correction (k/b)', 'Joint axis translation & rotation']
    assert checkboxes[0].value is True and checkboxes[1].value is False
    texts = ' '.join(element.text for element in client.elements.values()
                     if isinstance(element, ui.label) and isinstance(element.text, str))
    assert 'Blue: contact pair' in texts
    assert 'lift to finish the trajectory' in texts
    assert recorded_counts(client) == 'Recorded samples · Thumb 0 · Index 0 · Middle 0 · Ring 0 · Pinky 0'
    assert '\n' not in contact_view.INSTRUCTIONS


def test_contact_page_records_and_deletes_a_trajectory(page, monkeypatch):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    monkeypatch.setattr(contact_view.run, 'cpu_bound', _fake_cpu_bound)
    _capture_slide(hand, client, refresh, snapshot)
    assert 'Thumb 1 · Index 1' in recorded_counts(client)
    click(button(client, 'Delete Last Contact Trajectory'))
    assert 'Thumb 0 · Index 0' in recorded_counts(client)


def test_contact_page_solves_and_saves_with_fresh_solution(page, monkeypatch):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    monkeypatch.setattr(contact_view.run, 'cpu_bound', _fake_cpu_bound)
    save_mock = Mock()
    monkeypatch.setattr(contact_view, 'save_contact', save_mock)
    _capture_slide(hand, client, refresh, snapshot)
    click_async(button(client, 'Solve'))
    refresh(snapshot)
    assert 'Fit complete.' in label_texts(client)
    save_button = button(client, 'Save Contact Calibration')
    assert save_button.enabled
    click(save_button)
    save_mock.assert_called_once()


def test_contact_page_captures_dual_pad_slides_and_solves_with_holdout(page, monkeypatch):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    snapshot['connections']['s3']['connected'] = True
    pressure = TimestampedFeedbackHistory()
    hand.tactile_comm = Mock(feedback_history=pressure)
    p4 = _contact_stream(hand, refresh, snapshot)
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    [handler.handler for handler in scene._event_listeners.values() if handler.type == 'init'][-1]()
    now = time.time() - 2.05
    index = 0
    monkeypatch.setattr(contact_view, 'time', Mock(time=lambda: now + .03 * (index - 1)))

    def frame(a=None, b=None, *, low_force=False, missing_summary=False, pinky_mcp_offset=0,
              valid_mask=0x7fff):
        nonlocal index
        stamp, arrival = 30 * index, now + .03 * index
        batch = (230 + index) % 256
        axes, taxels = [0] * 45, [0] * 510
        for module, point in ((1, a), (8, b)):
            if point is not None:
                axes[module * 3 + 2] = 0 if low_force else 8
                taxels[(52 if module == 1 else 281) + point] = 24
        raw = [1000 + index] * 21
        raw[1] += pinky_mcp_offset
        p4.record('encoder_raw', stamp, raw, (1 << 21) - 1, arrival)
        if not missing_summary:
            p4.record('tactile_summary', stamp, axes, valid_mask, arrival, batch=batch)
        pressure.record('tactile_pressure', None, axes + taxels, valid_mask, arrival, batch=batch)
        index += 1

    def blue_patches():
        return [obj for obj in scene.objects.values() if isinstance(obj, ui.scene.point_cloud) and obj.visible_]

    dots = [obj for obj in scene.objects.values() if isinstance(obj, contact_view.CoverageDot)]
    pinky_mcp = next(dot for dot in dots if dot.name == 'J01 coverage')
    legend_title = next(element for element in client.elements.values()
                        if isinstance(element, ui.label) and element.text == 'Joint angle coverage')
    legend = legend_title.parent_slot.parent
    assert legend.visible
    assert [element.text for element in legend.default_slot.children if isinstance(element, ui.label)] == [
        'Joint angle coverage', 'No samples', 'Target reached']
    assert len(dots) == 21 and not any(dot.visible_ for dot in dots)
    for point in range(5):
        frame(point, 24 - point)
    frame()
    frame()
    refresh(snapshot)
    assert not blue_patches() and recorded_counts(client).endswith('Pinky 0')
    assert 'Dual tactile · Click Start recording.' not in label_texts(client)
    click(button(client, 'Start recording'))
    assert not button(client, 'Start recording').enabled and button(client, 'Stop recording').enabled
    assert all(dot.visible_ and dot.color == '#b91c1c' for dot in dots)
    for _ in range(68):
        frame()
    refresh(snapshot)
    assert any('Dual tactile · Ready' in text for text in label_texts(client))
    for point in range(5):
        frame(point, 24 - point)
    refresh(snapshot)
    assert {patch.name for patch in blue_patches()} == {SENSOR_LINKS[0, 1], SENSOR_LINKS[2, 2]}
    assert all(patch.color == '#153BA8' and patch.args[2] == .005 and len(patch.args[0]) == 25
               for patch in blue_patches())
    assert 'Dual tactile · Pinky distal / Middle proximal' in label_texts(client)
    assert pinky_mcp.color != '#b91c1c'
    assert sum('slide again.' in text for text in label_texts(client)) == 1
    for _ in range(2):
        frame(valid_mask=0x7fff ^ (1 << 8))
    frame(4, 20, missing_summary=True)
    frame(4, low_force=True)
    frame(4, low_force=True)
    refresh(snapshot)
    assert not blue_patches()
    assert not button(client, 'Solve').enabled
    frame()
    frame()
    for point in range(5):
        frame(point, 24 - point)
    frame()
    frame()
    refresh(snapshot)
    assert not blue_patches()
    saved_color = pinky_mcp.color
    for offset in (0, 600, 1200):
        frame(0, 24, pinky_mcp_offset=offset)
    refresh(snapshot)
    assert len(blue_patches()) == 2 and pinky_mcp.color == '#fecaca'
    index += 20
    refresh(snapshot)
    assert not blue_patches() and pinky_mcp.color == saved_color
    for offset in (0, 600, 1200):
        frame(0, 24, pinky_mcp_offset=offset)
    refresh(snapshot)
    assert len(blue_patches()) == 2 and pinky_mcp.color == '#fecaca'
    click(button(client, 'Stop recording'))
    assert not blue_patches() and not button(client, 'Stop recording').enabled
    assert pinky_mcp.color == saved_color and pinky_mcp.visible_
    assert recorded_counts(client) == 'Recorded samples · Thumb 0 · Index 0 · Middle 12 · Ring 0 · Pinky 12'
    fits = []

    async def solve(callback, *args, **kwargs):
        result = callback(*args, **kwargs)
        fits.append((kwargs, result))
        return result

    monkeypatch.setattr(contact_view.run, 'cpu_bound', solve)
    encoder, geometry = [el for el in client.elements.values() if isinstance(el, ui.checkbox)]
    encoder.set_value(False)
    geometry.set_value(True)
    assert encoder.value and not encoder.enabled
    click_async(button(client, 'Solve'))
    assert len(fits) == 1 and fits[0][0] == {'optimize_geometry': True}
    assert fits[0][1]['held_out'] and fits[0][1]['released'] == 1
    assert 'Fit complete.' in label_texts(client)
    assert not any('Gap P90' in text or 'Trajectories (' in text for text in label_texts(client))
    refresh(snapshot)
    click(button(client, 'Delete Last Contact Trajectory'))
    assert recorded_counts(client) == 'Recorded samples · Thumb 0 · Index 0 · Middle 6 · Ring 0 · Pinky 6'
    click(button(client, 'Delete Last Contact Trajectory'))
    assert all(dot.color == '#b91c1c' and not dot.visible_ for dot in dots)


def test_contact_page_solve_requires_at_least_one_correction(page, monkeypatch):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    monkeypatch.setattr(contact_view.run, 'cpu_bound', _fake_cpu_bound)
    _capture_slide(hand, client, refresh, snapshot)
    for element in client.elements.values():
        if isinstance(element, ui.checkbox):
            element.set_value(False)
    click_async(button(client, 'Solve'))
    assert 'Select at least one correction.' in label_texts(client)


def test_contact_page_zero_waits_for_matching_operation_result(page):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    request = hand.request_tactile_force_zero = Mock(
        return_value=OperationResult(True, 'zero-1', 'Accepted'))
    zero = button(client, 'Tactile sensor force zeroing')
    click(zero)
    request.assert_not_called()
    snapshot = _contact_snapshot(hand)
    refresh(snapshot)
    click(zero)
    click(zero)
    request.assert_called_once_with()
    assert not zero.enabled
    snapshot['operations'] = [dict(operation_id='zero-1', status='SUCCESS',
                                  message='Tactile zeroing: 3 verified, 0 unverified, 12 offline.')]
    refresh(snapshot)
    assert zero.enabled
    assert snapshot['operations'][0]['message'] in label_texts(client)


def test_hand_matches_contact_force_arrow_and_keeps_full_distribution(page):
    hand, client = page
    refresh_contact = contact_view.build(hand, Mock())
    refresh_hand = hand_view.build(hand)
    contact_scene, hand_scene = [element for element in client.elements.values()
                                 if isinstance(element, ui.scene)]
    for scene in (contact_scene, hand_scene):
        [event.handler for event in scene._event_listeners.values() if event.type == 'init'][-1]()

    snapshot = _contact_snapshot(hand)
    history = _contact_stream(hand, refresh_contact, snapshot)
    _tactile_frames(history, (10,), 4, time.time() - 0.030)
    tactile = dict(finger=3, module=0, valid=True, force=[0, 0, 4], taxels=None)
    snapshot['tactile'] = dict(level='SUMMARY', modules=[tactile])
    refresh_contact(snapshot)
    refresh_hand(snapshot)

    def visible_arrow(scene):
        return [obj for obj in scene.objects.values()
                if isinstance(obj, ui.scene.cylinder) and obj.parent.visible_]

    def appearance(obj):
        origin = obj.parent.parent
        return obj.color, obj.args, obj.y, obj.parent.R, obj.parent.sy, (origin.x, origin.y, origin.z)

    contact_arrow = visible_arrow(contact_scene)
    assert len(contact_arrow) == 2
    assert list(map(appearance, visible_arrow(hand_scene))) == list(map(appearance, contact_arrow))
    textures = [obj for obj in hand_scene.objects.values() if type(obj).__name__ == 'Texture']
    assert not any(texture.visible_ for texture in textures)

    tactile['taxels'] = [[0, 0, 25]] * 52
    snapshot['tactile']['level'] = 'FULL'
    refresh_hand(snapshot)
    assert list(map(appearance, visible_arrow(hand_scene))) == list(map(appearance, contact_arrow))
    texture, = [obj for obj in textures if obj.visible_]
    assert '/3-0-1.png?v=1' in texture.args[0]
    cloud, = [obj for obj in hand_scene.objects.values()
              if type(obj).__name__ == 'PointCloud' and obj.parent is texture.parent]
    assert cloud.visible_ and cloud.args[1] == hand_view.colormap([25] * 52)

    tactile['force'] = [0, 0, 0]
    refresh_hand(snapshot)
    assert not visible_arrow(hand_scene) and texture.visible_
    tactile.update(valid=False, force=[0, 0, 4])
    refresh_hand(snapshot)
    assert not visible_arrow(hand_scene) and not texture.visible_
    assert cloud.visible_ and cloud.args[1] == hand_view.colormap([0] * 52)


@pytest.mark.parametrize('segment', [0, 1, 2])
def test_contact_page_arrows_and_blue_highlight_clear_on_exit(page, monkeypatch, segment):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    [handler.handler for handler in scene._event_listeners.values() if handler.type == 'init'][-1]()
    monkeypatch.setattr(contact_view, 'infer_pair', lambda *_: (4, 3, segment, 0.0))
    history = _contact_stream(hand, refresh, snapshot)
    click(button(client, 'Start recording'))
    now = time.time()
    _tactile_frames(history, (10, 40), 8, now - 0.060, fingertip=4)
    refresh(snapshot)
    patches = [obj for obj in scene.objects.values() if isinstance(obj, ui.scene.point_cloud)]
    assert {patch.name for patch in patches if patch.visible_} == {SENSOR_LINKS[3, segment], SENSOR_LINKS[4, 0]}
    tips = [obj for obj in scene.objects.values() if isinstance(obj, ui.scene.cylinder)]
    assert sum(obj.parent.visible_ for obj in tips) == 2  # shaft and head of one arrow
    assert next(obj.parent.R for obj in tips if obj.parent.visible_)[2][1] == 1
    refresh(None)
    assert not any(patch.visible_ for patch in patches)
    refresh(snapshot)
    _tactile_frames(history, (70, 100), 0, now - 0.030)
    run_ui_action(lambda: refresh(snapshot))
    assert not any(obj.parent.visible_ for obj in tips)
    assert 'Thumb 0 · Index 0' in recorded_counts(client)


def test_contact_page_builds_gray_and_blue_models(page):
    hand, client = page
    contact_view.build(hand, Mock())
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    init_handlers = [event.handler for event in scene._event_listeners.values() if event.type == 'init']
    init_handlers[-1]()
    models = [obj for obj in scene.objects.values() if obj.parent.id == 'scene']
    assert len(models) == 2
    assert models[0].visible_ and not models[1].visible_


def test_errors_button_lists_failed_operations(page):
    hand, client = page
    build_page(hand)
    hand._application_operations.append({
        'operation_id': 'op1', 'name': 'Enable Direct Control', 'time': '10:00:00',
        'scope': 'System', 'status': 'FAILED', 'phase': 'failed',
        'message': 'M10–M14 not responding on the servo bus.',
        'user_issue': {'code': 'DIR-3102', 'title': 'Selected motors are not ready',
                       'impact': 'Reliable feedback is needed.', 'steps': ['Power-cycle the servo 12 V.'],
                       'scope': 'M10–M14', 'detail': 'M10–M14 · no response', 'category': 'offline',
                       'severity': 'Blocking', 'status': 'Last action failed', 'details': {}, 'count': 1}})
    tick = next(e for e in client.elements.values() if isinstance(e, ui.timer)
                and getattr(e.callback, '__qualname__', '') == 'build_page.<locals>.refresh')
    tick.callback()
    button = next(e for e in client.elements.values() if isinstance(e, ui.button) and e.text == 'Errors (1)')
    assert button._props.get('color') == 'negative'
    table = next(e for e in client.elements.values() if isinstance(e, ui.table)
                 and any(column.get('name') == 'detail' for column in e.columns))
    assert table.rows[0]['scope'] == 'M10–M14'
    assert table.rows[0]['detail'] == 'M10–M14 · no response'
    assert table.rows[0]['title'] == 'Selected motors are not ready'
    clear = next(e for e in client.elements.values() if isinstance(e, ui.button) and e.text == 'Clear errors')
    assert clear.enabled
    click(clear)
    tick.callback()
    assert not clear.enabled
    assert button.text == 'Errors (0)'
    assert 'color' not in button._props
    assert table.rows == []
