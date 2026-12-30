"""Native component and interaction regression; no serial devices or GUI runtime."""
import asyncio
import json
import time
from unittest.mock import Mock
import numpy as np
import pytest
from nicegui import Client, core, ui
from nicegui.events import GenericEventArguments
from desktop.core.hand_backend import HandBackend
from desktop.core.application_actions import OperationResult
from desktop.core.communication.feedback_history import TimestampedFeedbackHistory
from desktop.core.contact_recording import read_contact_recording
from desktop.core.data_recording.topic_schema import CSV_TOPIC_FILENAMES, DEFAULT_TOPICS
from desktop.core.tactile_geometry import SENSOR_LINKS
from desktop.ui.web import renumber_motors, joint_calibration, motor_calibration, feedback_control, direct_control
from desktop.ui.web import replay, plots, diagnostics, control_parameters, hand as hand_view
from desktop.core.visual_camera import VisualCamera
from desktop.ui.web import contact_calibration as contact_view, visual_calibration as visual_view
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
        visual_view.PAGE: lambda: visual_view.build(hand, VisualCamera()),
        'Motor Calibration': lambda: motor_calibration.build(hand, act, load, confirm),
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


def test_replay_loop_settings_progress_and_stop(page, monkeypatch):
    hand, client = page
    start, stop = Mock(), Mock()
    monkeypatch.setattr(hand, 'request_replay_start', start)
    monkeypatch.setattr(hand, 'request_replay_stop', stop)
    refresh = replay.build(hand, lambda action: action())
    snapshot = hand.application_snapshot()
    snapshot['replay'] = dict(file={'name': 'pose.csv'})
    refresh(snapshot)
    elements = client.elements.values()
    buttons = {e.text: e for e in elements if isinstance(e, ui.button)}
    loop = next(e for e in elements if isinstance(e, ui.checkbox) and e.text == 'Loop')
    count, interval = [e for e in elements if isinstance(e, ui.number)]
    assert not count.enabled and not interval.enabled and not buttons['Stop Replay'].enabled
    element_event(buttons['Play'], 'click', None)
    start.assert_called_once_with(repeat_count=1, interval_s=0.)
    loop.set_value(True)
    assert count.enabled and interval.enabled
    count.set_value(-1)
    count.sanitize()
    assert count.value == -1  # Let the backend reject this, never silently loop forever.
    count.set_value(0)
    interval.set_value(1.5)
    element_event(buttons['Play'], 'click', None)
    start.assert_called_with(repeat_count=0, interval_s=1.5)
    snapshot['replay'].update(starting=True)
    refresh(snapshot)
    assert buttons['Stop Replay'].enabled and not buttons['Play'].enabled
    snapshot['replay'].update(starting=False, state='running', round_index=3, repeat_count=0)
    refresh(snapshot)
    assert not loop.enabled and not count.enabled and not buttons['Import CSV'].enabled
    assert any('Round: 3/∞' in e.text for e in elements if isinstance(e, ui.label))
    element_event(buttons['Stop Replay'], 'click', None)
    stop.assert_called_once_with()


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


def test_motor_buzz_results_refresh_without_losing_new_id(page):
    hand, client = page
    refresh = renumber_motors.build(hand, Mock())
    snapshot = hand.application_snapshot()
    motor = snapshot['id_reset']['motor']
    motor.update(available=True, scanned=True, rows=[dict(bus=0, id=1), dict(bus=2, id=1)])
    refresh(snapshot)
    labels = [element for element in client.elements.values() if isinstance(element, ui.label)]
    assert any('Disconnect tendons first' in label.text for label in labels)
    draft = next(element for element in client.elements.values() if isinstance(element, ui.number))
    draft.value = 12
    motor['buzz_results']['BUS2 ID1'] = dict(outbound_load=198, return_load=200, high_count=3,
                                           verdict='FAULT — Replace motor', fault=True)
    refresh(snapshot)
    assert any(label.text == 'Outbound 198 · Return 200 · FAULT — Replace motor' for label in labels)
    assert sum(label.text == 'Median load: not tested' for label in labels) == 1
    assert draft.value == 12 and draft.enabled
    assert any(isinstance(element, ui.button) and element.text == 'Renumber All' and element.enabled
               for element in client.elements.values())
    motor['buzz_results']['BUS2 ID1'] = dict(running=True, high_count=3)
    refresh(snapshot)
    assert sum(label.text == 'Measuring load…' for label in labels) == 1
    assert not any('Outbound' in label.text for label in labels)
    motor['buzz_results']['BUS2 ID1'] = dict(error='Interrupted', high_count=3)
    refresh(snapshot)
    assert any(label.text == 'No result — Interrupted' for label in labels)
    assert draft.value == 12
    motor['buzz_results'].clear()
    refresh(snapshot)
    assert sum(label.text == 'Median load: not tested' for label in labels) == 2


def test_motor_buzz_click_starts_one_sequence_and_disables_while_busy(page, monkeypatch):
    hand, client = page
    request = Mock()
    monkeypatch.setattr(hand, 'request_motor_buzz', request)
    refresh = renumber_motors.build(hand, lambda action: action())
    snapshot = hand.application_snapshot()
    snapshot['id_reset']['motor'].update(available=True, scanned=True, rows=[dict(bus=0, id=1), dict(bus=2, id=1)])
    refresh(snapshot)
    buttons = [element for element in client.elements.values()
               if isinstance(element, ui.button) and element.text == 'Buzz']
    assert any('1 round trip' in label.text and '180°' in label.text and '11 s' in label.text
               and 'STOP' in label.text for label in client.elements.values() if isinstance(label, ui.label))
    element_event(buttons[0], 'click', None)
    request.assert_called_once_with(0, 1)
    snapshot['busy'] = True
    refresh(snapshot)
    assert not any(button.enabled for button in buttons)
    snapshot['busy'] = False
    refresh(snapshot)
    element_event(buttons[1], 'click', None)
    request.assert_called_with(2, 1)
    assert request.call_count == 2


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
        'Motor Calibration': lambda: motor_calibration.build(hand, Mock(), Mock(), Mock()),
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
    by_sensor = {surface.parent: surface for surface in surfaces}
    for cloud in clouds:
        surface = by_sensor[cloud.parent]
        tip = len(cloud.args[0]) == 52
        # Peak overlap of the interpolated grid with this URDF's housing, in metres.
        depth = .000682 if tip else .000572
        assert depth < surface.z < .001 and (surface.x, surface.y) == (0, 0)
        assert (cloud.x, cloud.y, cloud.z) == (0, 0, 0)
        np.testing.assert_array_equal(cloud.args[0], hand_view.module_points(0 if tip else 1))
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
    assert not any(text.startswith(('Hold', 'RESET', 'Locked')) for text in labels)
    assert all(word not in ' '.join(labels) for word in ('Retry', 'Write Modified', 'Validate', 'Install', 'Read back'))


def test_motor_tightening_only_enables_with_saved_endpoints_and_fresh_loads(page):
    hand, client = page
    act = Mock()
    refresh = motor_calibration.build(hand, act, Mock(), Mock())
    holds = [e for e in client.elements.values() if isinstance(e, ui.button) and e.text.startswith('Hold')]
    assert len(holds) == 27
    assert all(not b.enabled and {e.type for e in b._event_listeners.values()} == {'pointerdown'} for b in holds)
    assert any('Release or load 200 switches off torque on that motor only' in text for text in label_texts(client))

    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row.update(manual_valid=True, joint_quality=['READY'], raw=100)
    for m, row in enumerate(snapshot['motors']):
        row.update(online=True, telem_age_ms=0, load=-(0x400 | m))
    refresh(snapshot)
    assert all(b.enabled and b.text.startswith('RESET') and b.props['data-tightening'] == 'reset' for b in holds)
    snapshot['tightening_reset_pending'] = False
    refresh(snapshot)
    def loads():
        return {row['motor']: row['load'] for table in client.elements.values()
                if isinstance(table, ui.table) for row in table.rows}

    assert loads() == {f'M{m:02d}': str(m) for m in range(27)}
    by_id = {int(next(e.text for e in b.parent_slot.children if isinstance(e, ui.label))[1:]): b for b in holds}
    expected = dict.fromkeys(range(27), 'Hold to Tighten')
    for primary in (0, 5, 10, 15, 20, 25):
        expected[primary] = 'Hold MAX'
        expected[primary + 1] = 'Hold MIN'
    assert {m: b.text for m, b in by_id.items()} == expected
    assert all(b.enabled and b.props['color'] == 'primary' and b.props['outline'] for b in holds)
    snapshot['motors'][0]['load'] = -(0x400 | 200)
    snapshot['motors'][1]['load'] = 199
    snapshot['joints'][0]['joint_quality'] = ['OFFSET']
    snapshot['joints'][1]['joint_quality'] = ['OFFSET']
    snapshot['joints'][2]['manual_valid'] = False
    snapshot['joints'][3]['raw'] = None
    snapshot['joints'][8].update(joint_quality=['OFFSET'], span=2975, urdf_span=4096, difference=1121)
    refresh(snapshot)
    assert not by_id[0].enabled and by_id[1].enabled
    assert by_id[0].text == 'MAX · Taut' and by_id[1].text == 'Hold MIN'
    assert by_id[2].enabled and by_id[2].text == 'Hold to Tighten'
    assert by_id[11].enabled and by_id[11].text == 'Hold MIN'
    assert by_id[10].enabled and by_id[10].text == 'Hold MAX'
    assert not by_id[3].enabled and by_id[3].text == 'Check Manual'
    assert not by_id[4].enabled and by_id[4].text == 'No data'
    for quality in ('PENDING', 'UNKNOWN', 'FAILED'):
        snapshot['joints'][1]['joint_quality'] = [quality]
        refresh(snapshot)
        assert not by_id[2].enabled and by_id[2].text == 'Check Manual'
    for blocked, reason in ((dict(stop_latched=True), 'STOP'), (dict(fault_active=True), 'Fault'),
                            (dict(busy=True), 'Busy'), (dict(control_mode='DIRECT'), 'Busy')):
        refresh(dict(snapshot, **blocked))
        assert not any(b.enabled for b in holds)
        assert by_id[1].text == f'MIN · {reason}' and by_id[1].props['color'] == 'grey-9'

    snapshot['motors'][5].update(telem_age_ms=501)
    refresh(snapshot)
    assert not by_id[5].enabled and not by_id[6].enabled
    assert by_id[5].text == 'MAX · No data' and by_id[6].text == 'MIN · No data'
    snapshot['motors'][6].update(online=False)
    snapshot['motors'][7].update(load=None)
    snapshot['motors'][8].update(telem_age_ms=None)
    snapshot['motors'][9].update(telem_age_ms=500)
    refresh(snapshot)
    assert all(loads()[f'M{m:02d}'] == '—' for m in (5, 6, 7, 8))
    assert loads()['M09'] == '9'
    refresh(dict(snapshot, communication='Stale data'))
    assert set(loads().values()) == {'—'}
    assert not any(b.enabled for b in holds)
    act.assert_not_called()


def tightening_snapshot(hand, joint=4, reset_only=True):
    snapshot = idle_snapshot(hand)
    snapshot['tightening_reset_pending'] = reset_only
    row = snapshot['joints'][joint]
    row.update(manual_valid=True, joint_quality=['READY'], raw=0)
    for motor in row['motors']:
        snapshot['motors'][motor].update(online=True, telem_age_ms=0, load=0)
    hand.application_snapshot = Mock(return_value=snapshot)
    return snapshot


@pytest.mark.parametrize('reset_only, unknown', [(True, 6), (False, 5)])
def test_tightening_offers_zero_only_on_press_and_never_resumes(page, reset_only, unknown):
    hand, client = page
    snapshot = tightening_snapshot(hand, reset_only=reset_only)
    snapshot['diagnostics']['multi_turn_unknown_bitmap'] = 1 << unknown
    hand.request_manual_tightening = Mock(return_value=OperationResult(True, 'press', 'Accepted'))
    hand.request_direct_zero_all = Mock(side_effect=[OperationResult(False, None, 'Busy'),
                                                     OperationResult(True, 'zero', 'Accepted')])
    refresh = motor_calibration.build(hand, lambda action: action(), Mock(), Mock())
    refresh(snapshot)
    dialog, choices = motor_zero_dialog(client)
    assert not dialog.value
    assert any('untrusted' in text and 'ABS 2048' in text and 'saved calibration file' in text
               for text in label_texts(client))
    maximum = button(client, 'RESET · MAX' if reset_only else 'Hold MAX')

    def send(action, stamp):
        element_event(maximum, 'pointerdown', dict(action=action, id=stamp, reset_only=reset_only))

    send('start', 1)
    assert dialog.value
    click(choices['Cancel'])
    assert not dialog.value
    send('hold', 1)
    send('stop', 1)
    hand.request_direct_zero_all.assert_not_called()
    for stamp in (2, 3):  # A rejected initialization only retries on a new press and confirmation.
        send('start', stamp)
        assert dialog.value
        click(choices['Initialize Motor Coordinates'])
        assert not dialog.value
        click(choices['Initialize Motor Coordinates'])
        assert hand.request_direct_zero_all.call_count == stamp - 1
        send('hold', stamp)
    hand.request_direct_zero_all.assert_called_with()
    snapshot['diagnostics']['multi_turn_unknown_bitmap'] = 1 << 9  # Unrelated motor.
    snapshot['direct_zero_required'] = True  # ABS limits remain absent after zeroing.
    refresh(snapshot)
    send('hold', 3)
    send('stop', 3)
    hand.request_manual_tightening.assert_not_called()
    send('start', 4)
    assert not dialog.value
    hand.request_manual_tightening.assert_called_once()
    assert hand.request_manual_tightening.call_args.args == (5,)
    assert hand.request_manual_tightening.call_args.kwargs['reset_only'] is reset_only


@pytest.mark.parametrize('change', [dict(stop_latched=True), dict(fault_active=True), dict(busy=True),
                                    dict(communication='Stale data'), dict(motor_firmware_device='another P4'),
                                    dict(diagnostics={'multi_turn_unknown_bitmap': 0}), 'disconnect'])
def test_tightening_zero_rechecks_device_and_trust_before_confirmation(page, change):
    hand, client = page
    snapshot = tightening_snapshot(hand, joint=1)
    act = Mock()
    refresh = motor_calibration.build(hand, act, Mock(), Mock())
    refresh(snapshot)
    dialog, choices = motor_zero_dialog(client)
    snapshot['diagnostics']['multi_turn_unknown_bitmap'] = 1 << 2  # Changed since last page refresh.
    element_event(button(client, 'RESET P4'), 'pointerdown', dict(action='start', id=1, reset_only=True))
    assert dialog.value
    if change == 'disconnect':
        client.disconnect_handlers[-1]()
        assert not dialog.value
    else:
        snapshot.update(change)
    click(choices['Initialize Motor Coordinates'])
    assert not dialog.value
    act.assert_not_called()


@pytest.mark.parametrize('confirmed', [False, True])
def test_motor_tightening_startup_reset_requires_a_new_press(page, monkeypatch, confirmed):
    hand, client = page
    request = Mock(return_value=OperationResult(True, 'reset', 'Accepted'))
    monkeypatch.setattr(hand, 'request_manual_tightening', request)
    monkeypatch.setattr(motor_calibration, 'monotonic', lambda: 0.)
    refresh = motor_calibration.build(hand, lambda action: action(), Mock(), Mock())
    snapshot = tightening_snapshot(hand)
    refresh(snapshot)
    maximum, minimum = button(client, 'RESET · MAX'), button(client, 'RESET · MIN')
    assert any('RESET P4 only' in text for text in label_texts(client))
    element_event(maximum, 'pointerdown', dict(action='start', id=1, reset_only=True))
    held = request.call_args.kwargs['held']
    assert request.call_args.kwargs['reset_only'] and held()
    running = dict(operation_id='reset', status='RUNNING')
    refresh(dict(snapshot, busy=True, operations=[running], tightening_reset_pending=not confirmed))
    assert maximum.text == 'Resetting P4' and maximum.enabled and not minimum.enabled
    snapshot.update(tightening_reset_pending=not confirmed,
                    operations=[dict(running, status='SUCCESS' if confirmed else 'FAILED')])
    refresh(snapshot)
    assert maximum.text == 'MAX · Release' and maximum.enabled
    element_event(maximum, 'pointerdown', dict(action='hold', id=1))
    element_event(maximum, 'pointerdown', dict(action='start', id=2, reset_only=False))
    assert held() and request.call_count == 1
    element_event(maximum, 'pointerdown', dict(action='stop', id=1))
    assert not held() and minimum.enabled
    assert minimum.text == ('Hold MIN' if confirmed else 'RESET · MIN')
    assert minimum.props['data-tightening'] == ('wind' if confirmed else 'reset')
    element_event(minimum, 'pointerdown', dict(action='start', id=3, reset_only=not confirmed))
    assert request.call_count == 2 and request.call_args.kwargs['reset_only'] is not confirmed
    assert minimum.text == ('Tightening MIN' if confirmed else 'Resetting P4')


def test_motor_tightening_lease_expires_and_cannot_restart_or_affect_a_new_press(page, monkeypatch):
    hand, client = page
    request = Mock(return_value=OperationResult(True, 'wind', 'Accepted'))
    confirm = Mock()
    now = [0.0]
    monkeypatch.setattr(hand, 'request_manual_tightening', request)
    monkeypatch.setattr(motor_calibration, 'monotonic', lambda: now[0])
    refresh = motor_calibration.build(hand, lambda action: action(), Mock(), confirm)
    snapshot = tightening_snapshot(hand, reset_only=False)
    refresh(snapshot)
    def enabled(text):
        return next(b for b in client.elements.values() if isinstance(b, ui.button) and b.text == text and b.enabled)
    maximum, minimum = enabled('Hold MAX'), enabled('Hold MIN')
    def send(target, action, stamp):
        element_event(target, 'pointerdown', dict(action=action, id=stamp, reset_only=False))
    send(maximum, 'start', 12)
    request.assert_called_once()
    assert request.call_args.args == (5,)
    held = request.call_args.kwargs['held']
    assert maximum.text == 'Tightening MAX' and maximum.props['color'] == 'deep-orange-10'
    assert 'outline' not in maximum.props and not minimum.enabled
    assert minimum.text == 'MIN · Busy'
    for status in ('PENDING', 'RUNNING'):
        refresh(dict(snapshot, busy=True, control_mode='DIRECT', operations=[dict(operation_id='wind', status=status)]))
        assert maximum.enabled and not minimum.enabled and held()
        assert maximum.text == 'Tightening MAX'
    now[0] = .25
    send(maximum, 'hold', 12)
    now[0] = .5
    assert held()
    now[0] = .7
    send(maximum, 'hold', 12)
    send(maximum, 'start', 12)
    assert not held() and request.call_count == 1
    refresh(snapshot)
    assert maximum.text == 'Hold MAX' and maximum.props['outline']
    send(minimum, 'start', 13)
    assert request.call_args.args == (6,)
    second = request.call_args.kwargs['held']
    send(maximum, 'stop', 12)
    assert second() and not held() and minimum.text == 'Tightening MIN'
    send(minimum, 'stop', 13)
    assert not second() and minimum.text == 'Hold MIN'
    send(minimum, 'start', 14)
    third = request.call_args.kwargs['held']
    client.disconnect_handlers[-1]()
    assert not third() and minimum.text == 'Hold MIN'
    snapshot['joints'][4]['tightening_locked'] = True
    refresh(snapshot)
    assert not maximum.enabled and not minimum.enabled
    assert maximum.text == 'MAX · Locked' and minimum.text == 'MIN · Locked'
    inspect = next(b for b in client.elements.values() if isinstance(b, ui.button)
                   and b.text == 'Locked · Inspect' and b.visible)
    click(inspect)
    assert 'J04' in confirm.call_args.args[0]
    assert request.call_count == 3


@pytest.mark.parametrize('terminal', ['SUCCESS', 'FAILED'])
def test_motor_tightening_rejection_and_completion_do_not_leave_a_live_indicator(page, monkeypatch, terminal):
    hand, client = page
    monkeypatch.setattr(motor_calibration, 'monotonic', lambda: 0.)
    request = Mock(side_effect=[OperationResult(False, None, 'Busy'), OperationResult(True, 'wind', 'Accepted')])
    monkeypatch.setattr(hand, 'request_manual_tightening', request)
    refresh = motor_calibration.build(hand, lambda action: action(), Mock(), Mock())
    snapshot = tightening_snapshot(hand, joint=1, reset_only=False)
    refresh(snapshot)
    tighten = button(client, 'Hold to Tighten')

    element_event(tighten, 'pointerdown', dict(action='start', id=1, reset_only=False))
    rejected = request.call_args.kwargs['held']
    element_event(tighten, 'pointerdown', dict(action='hold', id=1))
    assert not rejected() and tighten.text == 'Hold to Tighten'
    element_event(tighten, 'pointerdown', dict(action='start', id=2, reset_only=False))
    held = request.call_args.kwargs['held']
    assert held() and tighten.text == 'Tightening'

    running = dict(operation_id='wind', status='RUNNING')
    snapshot['motors'][2]['load'] = 200
    refresh(dict(snapshot, busy=True, operations=[running]))
    # The captured button must still receive stop even when the load blocks new presses.
    assert tighten.enabled and tighten.text == 'Taut' and tighten.props['color'] == 'grey-9'
    snapshot['motors'][2]['load'] = 0
    refresh(dict(snapshot, operations=[dict(running, status=terminal), dict(running, operation_id='other')]))
    assert tighten.text == 'Release' and tighten.enabled
    element_event(tighten, 'pointerdown', dict(action='hold', id=2))
    element_event(tighten, 'pointerdown', dict(action='start', id=3))
    refresh(dict(snapshot, busy=True, operations=[running]))  # stale report for the finished request
    assert tighten.text == 'Release' and request.call_count == 2
    element_event(tighten, 'pointerdown', dict(action='stop', id=2))
    assert not held() and not tighten.enabled and tighten.text == 'Busy'
    refresh(snapshot)
    assert tighten.enabled and tighten.text == 'Hold to Tighten'


def test_shell_has_one_stop_default_recording_and_exact_navigation(page):
    hand, client = page
    build_page(hand)
    tabs = [e._props['name'] for e in client.elements.values() if isinstance(e, ui.tab)]
    buttons = [e for e in client.elements.values() if isinstance(e, ui.button)]
    assert TABS == ['Calibration', 'Control', 'Plot', 'Settings']
    assert SUBTABS['Calibration'] == ['Joint Calibration', 'Contact Calibration (optional)',
                                      'Visual Calibration (optional)', 'Motor Calibration']
    assert tabs == [*TABS, *SUBTABS['Calibration'], *SUBTABS['Control'], *SUBTABS['Plot'], *SUBTABS['Settings']]
    assert sum('STOP' in e.text for e in buttons) == 1
    assert not next(e for e in buttons if 'STOP' in e.text).enabled
    assert not any('Save Data:' in e.text for e in buttons)
    assert not any(isinstance(e, (ui.log, ui.splitter)) for e in client.elements.values())
    navigation, calibration, _, plot, _ = [e for e in client.elements.values() if isinstance(e, ui.tabs)]
    assert navigation.value == 'Calibration'
    assert calibration.value == 'Joint Calibration'
    panels = next(e for e in client.elements.values() if isinstance(e, ui.tab_panels))
    assert 'console-shell' in panels.parent_slot.parent.classes

    def toolbars():
        rows = [e for e in client.elements.values() if 'page-toolbar' in e.classes]
        assert all(isinstance(row.parent_slot.parent, ui.tab_panel) for row in rows)
        return {row.parent_slot.parent._props['name']: row for row in rows}

    lazy = {SUBTABS['Calibration'][1], visual_view.PAGE, 'Hand'}
    every = {name for names in SUBTABS.values() for name in names}
    assert set(toolbars()) == every - lazy
    assert not any(isinstance(e, ui.scene) for e in client.elements.values())
    for name in SUBTABS['Calibration'][1:3]:
        calibration.set_value(name)
        assert name in toolbars()
    button(client, 'Stop Recording')
    navigation.set_value('Plot')
    assert plot.value == 'Hand' and set(toolbars()) == every
    built = toolbars()
    plot.set_value('Curves')
    plot.set_value('Hand')
    navigation.set_value('Calibration')
    calibration.set_value(SUBTABS['Calibration'][1])
    calibration.set_value(visual_view.PAGE)
    assert toolbars() == built
    settings_panel = next(e for e in client.elements.values()
                          if isinstance(e, ui.tab_panel) and e._props['name'] == 'Settings')
    settings_children = settings_panel.default_slot.children
    assert isinstance(settings_children[0], ui.tabs)
    assert isinstance(settings_children[1], ui.tab_panels)

@pytest.mark.parametrize('view, expected', [('visual', visual_view.PAGE), ('unknown', 'Joint Calibration')])
def test_calibration_view_is_restored_without_reopening_camera(page, monkeypatch, view, expected):
    from desktop.ui import browser_view

    hand, client = page
    camera = Mock(spec=VisualCamera)
    camera.snapshot.return_value = (False, False, '', False, ())
    monkeypatch.setattr(browser_view, 'VISUAL', camera)
    build_page(hand, view=view)
    tabs, calibration, *_ = [e for e in client.elements.values() if isinstance(e, ui.tabs)]
    panels = [e for e in client.elements.values() if isinstance(e, ui.tab_panels)]
    assert tabs.value == 'Calibration' and calibration.value == panels[1].value == expected
    camera.start.assert_not_called()
    previews = [e for e in client.elements.values() if isinstance(e, visual_view.VisualPreview)]
    if view == 'visual':
        preview, = previews
        panel = next(parent for parent in preview.ancestors() if isinstance(parent, ui.tab_panel))
        record = next(e for e in panel.descendants() if isinstance(e, ui.button) and e.text == 'Start Recording')
        assert not record.enabled
        assert any('Interrupted recordings' in text for text in label_texts(client))
        tabs.set_value('Settings')
        camera.stop.assert_called_once()
    else:
        assert not previews
        camera.snapshot.assert_not_called()


def test_visual_connect_waits_for_first_frame_and_tag_selection(page):
    hand, client = page
    camera = Mock(spec=VisualCamera)
    camera.snapshot.return_value = (True, False, '', False, ())
    refresh = visual_view.build(hand, camera)
    snapshot = idle_snapshot(hand)
    refresh(snapshot)
    preview, = (e for e in client.elements.values() if isinstance(e, visual_view.VisualPreview))
    assert not preview._props['endpoint']
    assert 'Left infrared · AprilTag ID' in label_texts(client)
    camera.snapshot.return_value = (True, True, '', True, (0, 1))
    refresh(snapshot)
    assert preview._props['endpoint'].startswith('/visual-preview/')
    assert any('D435 connected' in text for text in label_texts(client))
    camera.preview_jitter.assert_not_called()
    palm = next(e for e in client.elements.values() if isinstance(e, ui.select) and e._props['label'] == 'Palm')
    camera.preview_jitter.return_value = {}
    run_ui_action(lambda: palm.set_value(0))
    camera.preview_jitter.assert_called_once()
    assert camera.preview_jitter.call_args.args[1] == [0]
    camera.preview_jitter.reset_mock()
    run_ui_action(lambda: palm.set_value(1))
    camera.preview_jitter.assert_called_once()
    assert camera.preview_jitter.call_args.args[1] == [1]
    camera.preview_jitter.reset_mock()
    run_ui_action(lambda: palm.set_value(None))
    camera.preview_jitter.assert_called_once()
    assert camera.preview_jitter.call_args.args[1] == ()
    camera.preview_jitter.reset_mock()
    run_ui_action(lambda: (palm.set_value(0), palm.set_value(1)))
    camera.preview_jitter.assert_called_once()
    assert camera.preview_jitter.call_args.args[1] == [1]
    camera.preview_jitter.reset_mock()
    run_ui_action(lambda: (palm.set_value(0), refresh(None)))
    camera.preview_jitter.assert_not_called()


def test_visual_scene_batches_creation_and_pose(page, monkeypatch):
    hand, client = page
    state = hand.get_state_snapshot()
    state.manual_reference_valid_bitmap = (1 << 21) - 1
    state.manual_reference_min_raw = [1000] * 21
    state.manual_reference_max_raw = [5000] * 21
    monkeypatch.setattr(hand, 'get_state_snapshot', lambda: state)
    refresh = visual_view.build(hand, VisualCamera())
    scene, = (e for e in client.elements.values() if isinstance(e, ui.scene))
    sent = Mock()
    monkeypatch.setattr(ui.element, 'run_method', sent)
    [event.handler for event in scene._event_listeners.values() if event.type == 'init'][-1]()
    assert sent.call_count == 1
    method, calls = sent.call_args.args
    assert method == 'run_methods' and len(calls) > 100

    snapshot = idle_snapshot(hand)
    for joint in snapshot['joints']:
        joint['raw'] = 1150
    sent.reset_mock()
    refresh(snapshot)
    assert sent.call_count == 1
    method, calls = sent.call_args.args
    assert method == 'run_methods' and sum(call[0] == 'rotate' for call in calls) == 21
    sent.reset_mock()
    refresh(snapshot)
    sent.assert_not_called()


def test_visual_preview_endpoint_never_caches(monkeypatch):
    from desktop.ui import browser_view

    camera = Mock(spec=VisualCamera)
    camera.preview_frame.side_effect = {'current': (9, b'latest'), 'waiting': (0, b'')}.get
    monkeypatch.setattr(browser_view, 'VISUAL', camera)
    read = browser_view.visual_preview_frame
    response = asyncio.run(read('current', after=8))
    assert response.status_code == 200 and response.body == b'latest'
    assert response.headers['content-type'] == 'image/jpeg'
    assert response.headers['x-frame-sequence'] == '9'
    assert response.headers['cache-control'] == 'no-store'
    for token, after, expected in [('current', 9, 204), ('waiting', 0, 204), ('stale', 0, 404)]:
        no_image = asyncio.run(read(token, after=after))
        assert no_image.status_code == expected and not no_image.body
        assert no_image.headers['cache-control'] == 'no-store'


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


def motor_zero_dialog(client):
    dialog = next(element for element in client.elements.values()
                  if isinstance(element, ui.dialog) and element.props.get('persistent'))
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
    dialog, buttons = motor_zero_dialog(client)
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
    dialog, _buttons = motor_zero_dialog(client)
    for _ in range(3):
        refresh(hand.application_snapshot())
    assert not dialog.value


def test_joint_page_detail_is_manual_urdf_json_only_in_order(page):
    hand, client = page
    refresh = joint_calibration.build(hand, Mock(), Mock(), Mock())
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row.update(manual_min=-100, manual_max=200, span=300,
                   min=-5.5, max=10.5, json_status='Saved', raw=123)
    snapshot['joints'][8].update(joint_quality=['OFFSET'], span=2975, urdf_span=4096, difference=1121)
    refresh(snapshot)
    assert any(isinstance(e, ui.tooltip) and 'difference 1121 counts' in e.text for e in client.elements.values())
    details = [text for text in label_texts(client) if text.startswith('Manual Span:')]
    assert len(details) == 21
    lines = details[0].splitlines()  # J20 (thumb CMC) is displayed first.
    assert len(lines) == 1
    assert lines[0].startswith('Manual Span: 300')
    for marker in ('URDF Span: 3413', 'URDF Min (deg): -55.00', 'URDF Max (deg): 20.00', 'JSON: Saved'):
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
    refresh = motor_calibration.build(hand, Mock(), Mock(), Mock())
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
    refresh = motor_calibration.build(hand, Mock(), Mock(), Mock())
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


@pytest.mark.parametrize('label, joints', [
    ('Calibrate Selected', [4]), ('Calibrate Selected', [4, 5, 6, 7]),
    ('Calibrate Selected', [4, 8]), ('Calibrate All', [4]),
])
def test_motor_calibrate_requires_confirmation_each_time(page, label, joints):
    hand, client = page
    snapshot = dict(idle_snapshot(hand), selected_joints=joints)
    hand.application_snapshot = Mock(return_value=snapshot)
    hand.request_calibration = Mock()
    hand.select_joints = Mock(return_value=Mock(accepted=True))
    act = Mock(side_effect=lambda callback: callback())
    refresh = motor_calibration.build(hand, act, Mock(), Mock())
    refresh(snapshot)
    calibrate = button(client, label)
    dialog = next(e for e in client.elements.values() if isinstance(e, ui.dialog))
    cancel, start = button(client, 'Cancel'), button(client, 'Start')
    assert calibrate.enabled and not dialog.value and not dialog.props.get('persistent')
    assert 'Confirm Automatic Calibration' in label_texts(client)
    assert 'Have all tendons been tightened?' in label_texts(client)
    assert cancel.background_color == 'red' and start.background_color == 'white'
    assert start.props['text-color'] == 'black'
    for dismiss in (lambda: click(cancel), dialog.close, client.disconnect_handlers[-1]):
        click(calibrate)
        assert dialog.value
        dismiss()
        assert not dialog.value
        click(start)
        dialog.set_value(True)  # A delayed browser update cannot restore a dismissed request.
        click(start)
        dialog.close()
    act.assert_not_called()
    hand.select_joints.assert_not_called()
    hand.request_calibration.assert_not_called()
    if label == 'Calibrate All':
        hand.select_joints.return_value.accepted = False
        click(calibrate)
        hand.select_joints.assert_not_called()
        click(start)
        hand.request_calibration.assert_not_called()
        hand.select_joints.return_value.accepted = True
        hand.select_joints.reset_mock()
    click(calibrate)
    hand.select_joints.assert_not_called()
    hand.request_calibration.assert_not_called()
    click(start)
    click(start)
    assert not dialog.value
    hand.request_calibration.assert_called_once_with(origin='Motor Calibration')
    if label == 'Calibrate All':
        hand.select_joints.assert_called_once_with(range(21))
    else:
        hand.select_joints.assert_not_called()
    click(calibrate)
    assert dialog.value
    snapshot['control_mode'] = 'DIRECT'
    refresh(snapshot)
    assert not dialog.value and not calibrate.enabled
    click(start)
    assert hand.request_calibration.call_count == 1


@pytest.mark.parametrize('change', [dict(busy=True), dict(communication='Stale data'),
                                    dict(stop_latched=True), dict(motor_firmware_device='another P4'),
                                    dict(selected_joints=[8])])
def test_auto_start_rechecks_scope_before_next_refresh(page, change):
    hand, client = page
    snapshot = dict(idle_snapshot(hand), selected_joints=[4])
    hand.application_snapshot = Mock(return_value=snapshot)
    act = Mock()
    motor_calibration.build(hand, act, Mock(), Mock())(snapshot)
    click(button(client, 'Calibrate Selected'))
    snapshot.update(change)
    click(button(client, 'Start'))
    act.assert_not_called()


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
    motor_refresh = motor_calibration.build(hand, Mock(), Mock(), Mock())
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
    motor_refresh = motor_calibration.build(hand, Mock(), Mock(), Mock())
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


def test_contact_calibration_preconditions_need_s3_idle_and_manual_endpoints():
    rows = [dict(raw=1000, manual_min=1000, manual_max=5000, manual_valid=True)
            for _ in range(21)]
    snapshot = dict(communication='Online', control_mode='IDLE', busy=False, joints=rows,
                    connections={'s3': {'connected': False}})
    assert not dict(contact_view._preconditions(snapshot))['S3 connected']
    snapshot['connections']['s3']['connected'] = True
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


def contact_cells(client, name):
    label = next(e for e in client.elements.values() if isinstance(e, ui.label) and e.text == name)
    return [cell.default_slot.children[0] for cell in label.parent_slot.parent.parent_slot.parent.default_slot.children]


def recorded_counts(client):
    return [int(contact_cells(client, name)[1].text) for name in reversed(contact_view.FINGER_NAMES)]


def test_contact_page_has_zeroing_and_recording_controls(page):
    hand, client = page
    contact_view.build(hand, Mock())
    buttons = [element.text for element in client.elements.values()
               if isinstance(element, ui.button)]
    assert buttons == [
        'Tactile sensor force zeroing', 'Start recording', 'Stop recording',
        'Delete Last Contact Trajectory', 'Solve',
        'Save Contact Calibration', 'Clear Optional Calibration', *(['Re-record'] * 5)]
    assert not any(isinstance(element, ui.select)
                   for element in client.elements.values())
    checkboxes = [element for element in client.elements.values()
                  if isinstance(element, ui.checkbox)]
    assert not checkboxes
    texts = ' '.join(element.text for element in client.elements.values()
                     if isinstance(element, ui.label) and isinstance(element.text, str))
    assert 'Blue: contact pair' in texts
    assert 'lift to finish the trajectory' in texts
    assert recorded_counts(client) == [0, 0, 0, 0, 0]
    assert '\n' not in contact_view.INSTRUCTIONS


def test_contact_page_captures_dual_pad_slides_and_solves_with_holdout(page, monkeypatch, tmp_path):
    monkeypatch.setattr(contact_view, 'LOG_DIR', tmp_path)
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    refresh(snapshot)
    start = button(client, 'Start recording')
    assert not start.enabled and 'Required: S3 connected' in label_texts(client)
    snapshot['connections']['s3']['connected'] = True
    pressure = TimestampedFeedbackHistory()
    hand.tactile_comm = Mock(feedback_history=pressure)
    p4 = _contact_stream(hand, refresh, snapshot)
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    [handler.handler for handler in scene._event_listeners.values() if handler.type == 'init'][-1]()
    now = time.time() - 2.05
    index = 0
    monkeypatch.setattr(contact_view, 'time', Mock(time=lambda: now + .03 * (index - 1)))

    def frame(a=None, b=None, *, low_force=False, missing_summary=False, missing_pressure=False,
              pinky_mcp_offset=0, valid_mask=0x7fff):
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
        if not missing_pressure:
            pressure.record('tactile_pressure', None, axes + taxels, valid_mask, arrival, batch=batch)
        index += 1

    def blue_patches():
        return [obj for obj in scene.objects.values() if isinstance(obj, ui.scene.point_cloud) and obj.visible_]

    pinky_mcp = contact_cells(client, 'Pinky')[4]
    assert 'Joint angle coverage' not in label_texts(client)
    assert not any(obj.name and obj.name.endswith(' coverage') for obj in scene.objects.values())
    for point in range(5):
        frame(point, 24 - point)
    frame()
    frame()
    refresh(snapshot)
    assert not blue_patches() and recorded_counts(client)[-1] == 0
    click(start)
    assert not start.enabled and button(client, 'Stop recording').enabled
    recording, = (tmp_path / 'contact_calibration').glob('contact_*.jsonl')
    assert f'Raw samples: {recording}' in label_texts(client)
    assert pinky_mcp.text == '—'
    frame(0, 24, missing_pressure=True)
    frame(1, 23, missing_pressure=True)
    refresh(snapshot)
    assert 'Waiting for synchronized P4 encoder and S3 pressure data.' in label_texts(client)
    assert not blue_patches() and recorded_counts(client)[-1] == 0
    for _ in range(68):
        frame()
    refresh(snapshot)
    assert 'Ready. Slide two sensors in contact, then lift.' in label_texts(client)
    frame(0)
    frame(1)
    refresh(snapshot)
    assert not blue_patches() and recorded_counts(client)[-1] == 0
    for point in range(5):
        frame(point, 24 - point)
    refresh(snapshot)
    assert {patch.name for patch in blue_patches()} == {SENSOR_LINKS[0, 1], SENSOR_LINKS[2, 2]}
    assert all(patch.color == '#153BA8' and patch.args[2] == .005 and len(patch.args[0]) == 25
               for patch in blue_patches())
    assert 'Pinky distal / Middle proximal' in label_texts(client)
    assert pinky_mcp.text != '—'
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
    saved_span = pinky_mcp.text
    for offset in (0, 600, 1200):
        frame(0, 24, pinky_mcp_offset=offset)
    refresh(snapshot)
    assert len(blue_patches()) == 2 and 'bg-green-100' in pinky_mcp._classes
    index += 20
    refresh(snapshot)
    assert not blue_patches() and pinky_mcp.text == saved_span
    for offset in (0, 600, 1200):
        frame(0, 24, pinky_mcp_offset=offset)
    refresh(snapshot)
    assert len(blue_patches()) == 2 and 'bg-green-100' in pinky_mcp._classes
    snapshot['connections']['s3']['connected'] = False
    refresh(snapshot)
    assert not blue_patches() and 'Required: S3 connected' in label_texts(client)
    snapshot['connections']['s3']['connected'] = True
    refresh(snapshot)
    frame()
    frame()
    refresh(snapshot)
    assert 'Keep both sensors unloaded for about 2 seconds.' in label_texts(client)
    click(button(client, 'Stop recording'))
    assert not blue_patches() and not button(client, 'Stop recording').enabled
    assert pinky_mcp.text == saved_span
    assert recorded_counts(client) == [0, 0, 12, 0, 12]
    before_solve = recording.read_bytes()
    header, endpoints, archived = read_contact_recording(recording)
    _, replay_endpoints, recaptured = read_contact_recording(recording, recapture=True)
    assert header['schema'] == 'mmhand.contact.recording.v1'
    assert endpoints == replay_endpoints == ((1000,) * 21, (5000,) * 21)
    batches = [json.loads(line) for line in before_solve.splitlines()[1:]]
    assert any(not batch['active'] for batch in batches)
    assert any(len(frame['values']) == 555 for batch in batches for frame in batch.get('s3', []))
    assert any(frame['kind'] == 'encoder_raw' for batch in batches for frame in batch.get('p4', []))
    fits = []

    async def solve(callback, *args, **kwargs):
        result = callback(*args, **kwargs)
        fits.append((kwargs, result, args[0]))
        return result

    monkeypatch.setattr(contact_view.run, 'cpu_bound', solve)
    click_async(button(client, 'Solve'))
    assert len(fits) == 1 and fits[0][0] == {}
    assert fits[0][1]['held_out'] and fits[0][1]['released'] == 1
    for events in (archived, recaptured):
        assert len(events) == len(fits[0][2]) == 12
        for actual, expected in zip(events, fits[0][2]):
            assert {k: v for k, v in actual.items() if k != 'centers'} == {
                k: v for k, v in expected.items() if k != 'centers'}
            np.testing.assert_array_equal(actual['centers'], expected['centers'])
    assert any('Fit complete. Held out' in text for text in label_texts(client))
    assert contact_cells(client, 'Pinky')[7].text != '—'
    save = Mock()
    monkeypatch.setattr(contact_view, 'save_contact', save)
    refresh(snapshot)
    assert button(client, 'Save Contact Calibration').enabled
    click(button(client, 'Save Contact Calibration'))
    save.assert_called_once()
    assert save.call_args.args[1] is fits[0][1]
    click(button(client, 'Delete Last Contact Trajectory'))
    assert recorded_counts(client) == [0, 0, 6, 0, 6]
    click(button(client, 'Delete Last Contact Trajectory'))
    assert pinky_mcp.text == '—'
    assert recording.read_bytes() == before_solve


def test_contact_recordings_survive_interruption_and_do_not_overwrite(page, monkeypatch, tmp_path):
    monkeypatch.setattr(contact_view, 'LOG_DIR', tmp_path)
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    snapshot['connections']['s3']['connected'] = True
    p4 = _contact_stream(hand, refresh, snapshot)
    hand.tactile_comm = Mock(feedback_history=TimestampedFeedbackHistory())
    started = time.time()
    monkeypatch.setattr(contact_view, 'time', Mock(time=lambda: started))
    start, stop = button(client, 'Start recording'), button(client, 'Stop recording')
    click(start)
    first, = (tmp_path / 'contact_calibration').glob('*.jsonl')
    p4.record('encoder_raw', 42, (123,) * 21, 0x1fffff, started)
    refresh(snapshot)
    refresh(None)
    original = first.read_bytes()
    assert b'"p4_time_ms":42' in original
    assert read_contact_recording(first, recapture=True)[2] == []
    refresh(snapshot)
    click(start)
    second, = set(first.parent.glob('*.jsonl')) - {first}
    click(stop)
    assert first.read_bytes() == original and second.name != first.name
    with second.open('ab') as stream:
        stream.write(b'{"now":')
    assert read_contact_recording(second, recapture=True)[2] == []


def test_contact_recording_does_not_continue_on_write_failure(page, monkeypatch, tmp_path):
    hand, client = page
    refresh = contact_view.build(hand, Mock())
    snapshot = _contact_snapshot(hand)
    snapshot['connections']['s3']['connected'] = True
    hand.tactile_comm = Mock(feedback_history=TimestampedFeedbackHistory())
    _contact_stream(hand, refresh, snapshot)
    start, stop = button(client, 'Start recording'), button(client, 'Stop recording')
    blocked = tmp_path / 'not-a-directory'
    blocked.touch()
    monkeypatch.setattr(contact_view, 'LOG_DIR', blocked)
    click(start)
    assert start.enabled and not stop.enabled
    assert any(text.startswith('Cannot start raw contact recording:') for text in label_texts(client))
    monkeypatch.setattr(contact_view, 'LOG_DIR', tmp_path)
    click(start)
    recording, = (tmp_path / 'contact_calibration').glob('*.jsonl')
    before = recording.read_bytes()
    monkeypatch.setattr(contact_view.ContactRecording, 'append', Mock(side_effect=OSError('disk full')))
    click(stop)
    assert start.enabled and not stop.enabled
    assert any('Raw contact recording stopped: disk full' in text for text in label_texts(client))
    assert recording.read_bytes() == before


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
    forces = [0] * 45
    forces[3 * 9 + 2] = 4
    history.record('tactile_summary', 10, forces, 1 << 9, time.time() - 0.030)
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


def test_display_urdf_drives_every_finger_and_sensor(page):
    from desktop.ui.web.hand_scene import HandScene

    view = HandScene(ui.scene())
    sensors = set()
    view.add_model('pose', '#808080', 1, on_link=lambda name, _: sensors.add(name))
    model = view.models['pose']
    assert view.roots == {'base_link'}
    assert len(model['meshes']) == 22 and 'thumb_fingertip' in model['meshes']
    assert set(SENSOR_LINKS.values()) <= sensors
    assert sorted(i for i, _, _ in model['motors']) == list(range(21))
    for i, prefix in enumerate(('f4', 'f3', 'f2', 'f1', 'thumb')):
        for j, suffix in enumerate(('aa', 'fe', 'pip', 'dip')):
            assert view.indices[f'{prefix}_{suffix}'] == 4 * i + j
    assert view.indices['thumb_cmc'] == 20
    view.apply('pose', [10] * 21)
    for _, _, rotation in model['motors']:
        assert np.isclose(np.trace(rotation.R), 1 + 2 * np.cos(np.radians(10)))


def test_contact_page_builds_gray_and_blue_models(page):
    hand, client = page
    contact_view.build(hand, Mock())
    scene = next(element for element in client.elements.values() if isinstance(element, ui.scene))
    init_handlers = [event.handler for event in scene._event_listeners.values() if event.type == 'init']
    init_handlers[-1]()
    models = [obj for obj in scene.objects.values() if obj.parent.id == 'scene']
    assert len(models) == 2
    assert models[0].visible_ and not models[1].visible_


def test_motor_configuration_errors_have_distinct_details(page, monkeypatch):
    from desktop.core.user_issues import snapshot_issues
    hand, client = page
    state = hand._controller.current_state
    state.has_servo_online_status = True
    state.servo_online_bitmap = (1 << 14) | (1 << 17)
    for motor in (14, 17):
        state.servo_online_check[motor] = 4
    original = hand.application_snapshot

    def snapshot(**kwargs):
        current = original(**kwargs)
        current['user_issues'] = snapshot_issues(state, {}, fresh=True)
        return current

    monkeypatch.setattr(hand, 'application_snapshot', snapshot)
    build_page(hand)
    click(button(client, 'Errors (2)'))
    table = next(e for e in client.elements.values() if isinstance(e, ui.table)
                 and 'body-cell-detail' in e.slots)
    assert {row['scope'] for row in table.rows} == {'M14', 'M17'}
    assert len({row['id'] for row in table.rows}) == 2


def test_errors_detail_keeps_each_failure_and_device_evidence(page, monkeypatch):
    import json
    from desktop.core.user_issues import operation_issue, snapshot_issues

    hand, client = page
    state = hand._controller.current_state
    state.safety_event_history = [dict(rule_id=3106, motor_channel=6, sequence=17)]
    original_snapshot = hand.application_snapshot

    def snapshot(**kwargs):
        current = original_snapshot(**kwargs)
        for row in current['joints'][:2]:
            row['encoder'] = 'FAULT'
        current['user_issues'] = [issue for issue in snapshot_issues(state, current, fresh=True)
                                  if issue['status'] == 'Current issue'] + current['user_issues']
        return current

    monkeypatch.setattr(hand, 'application_snapshot', snapshot)
    messages = ['Previous servo coordinate transaction is awaiting its result (0x00000060)',
                'The second release did not complete.']
    for i, (scope, message) in enumerate(zip(('J12', 'J16 / J17'), messages), 1):
        hand._application_operations.append(dict(
            operation_id=f'op{i}', name='Release Selected Tendons', time=f'10:00:0{i}',
            scope=scope, status='FAILED', phase='failed', message=message))
    hand._application_operations[-1]['user_issue'] = operation_issue(
        messages[1], scope='J16 / J17', details={'reached_mask': 0}).to_dict()
    build_page(hand)
    errors = button(client, 'Errors (4)')
    assert errors._props.get('color') == 'negative'
    click(errors)
    table = next(e for e in client.elements.values() if isinstance(e, ui.table)
                 and 'body-cell-detail' in e.slots)
    assert [(row['time'], row['scope']) for row in table.rows] == [
        ('Current issue', 'J00, J01'), ('10:00:02', 'J16 / J17'),
        ('10:00:01', 'J12'), ('P4 history', 'M06')]
    detail = table.slots['body-cell-detail'].children[0].default_slot.children[0]
    assert isinstance(detail, ui.button) and detail.text == 'Detail'

    def evidence(row):
        element_event(detail, 'click', row['id'])
        dialogs = [e for e in client.elements.values() if isinstance(e, ui.dialog) and e.value]
        assert len(dialogs) == 2
        card = dialogs[-1].default_slot.children[0]
        code = next(e for e in card.default_slot.children if isinstance(e, ui.code))
        toolbar = card.default_slot.children[0]
        click(next(e for e in toolbar.default_slot.children if isinstance(e, ui.button)))
        return json.loads(code.content)

    op2, op1 = table.rows[1:3]
    second = evidence(op2)
    assert second['original_message'] == messages[1] and second['reached_mask'] == 0
    assert evidence(op1)['original_message'] == messages[0]
    assert [(entry['scope'], entry['code'], entry['rule_id'])
            for entry in evidence(table.rows[0])['evidence']] == [
                ('J00', 'CTL-2003', 2003), ('J01', 'CTL-2003', 2003)]
    assert evidence(table.rows[-1])['evidence'][0]['sequence'] == 17

    clear = button(client, 'Clear failed operations and P4 history')
    refresh = next(e for e in client.elements.values() if isinstance(e, ui.timer)
                   and getattr(e.callback, '__qualname__', '') == 'build_page.<locals>.refresh').callback
    assert clear.enabled
    click(clear)
    refresh()
    assert not clear.enabled and errors.text == 'Errors (1)'
    assert [row['time'] for row in table.rows] == ['Current issue']
    assert original_snapshot()['diagnostics']['safety_events'][0]['sequence'] == 17
    element_event(detail, 'click', op1['id'])
    assert sum(e.value for e in client.elements.values() if isinstance(e, ui.dialog)) == 1

    state.safety_event_history.append(dict(rule_id=3106, motor_channel=6, sequence=18))
    refresh()
    assert clear.enabled and evidence(table.rows[-1])['evidence'][0]['sequence'] == 18
    click(clear)
    refresh()
    assert not clear.enabled and errors.text == 'Errors (1)'


def test_diagnostics_retains_operation_history_and_hardware_panels(page):
    hand, client = page
    refresh = diagnostics.build(hand, Mock())
    refresh(hand.application_snapshot())
    assert 'Operation History' in label_texts(client) and 'Selected Issue' not in label_texts(client)
    assert sum(isinstance(e, ui.table) for e in client.elements.values()) == 1
    assert [e.text for e in client.elements.values() if isinstance(e, ui.expansion)] == [
        'Servo Configuration', 'Task Runtime', 'Routes', 'Fingerprint', 'Raw Snapshot']
    assert 'Servo configuration unavailable' in label_texts(client)
    snapshot = hand.application_snapshot()
    snapshot['diagnostics']['servo_configuration'] = dict(
        ready=26, pending=0, failed=1, motors={'M17': {'error': 'reg=33 actual=1 expected=0'}})
    refresh(snapshot)
    assert any('Configured 26/27' in text and 'Failed 1' in text for text in label_texts(client))
    assert any('reg=33 actual=1' in e.content for e in client.elements.values() if isinstance(e, ui.code))


@pytest.mark.parametrize('interrupted', [False, True])
def test_visual_page_selects_palm_records_one_finger_and_compares_the_same_counts(page, monkeypatch, tmp_path, interrupted):
    import json

    import numpy as np
    from desktop.core.visual_camera import VisualFrame

    monkeypatch.setattr(visual_view, 'LOG_DIR', tmp_path)
    hand, client = page
    snapshot = idle_snapshot(hand)
    for row in snapshot['joints']:
        row['raw'] = 1020
    state = hand.get_state_snapshot()
    state.product_fingerprint = {'device_id': '1234567812345678'}
    state.manual_reference_valid_bitmap = 0xf << 12  # Only the index was calibrated.
    state.manual_reference_min_raw = [1000] * 21
    state.manual_reference_max_raw = [5000] * 21
    monkeypatch.setattr(hand, 'get_state_snapshot', lambda: state)
    monkeypatch.setattr(hand, 'application_snapshot', lambda **_: snapshot)
    monkeypatch.setattr(visual_view, 'time', Mock(time=lambda: 100.))
    clock = Mock(return_value=1.)
    monkeypatch.setattr(visual_view, 'monotonic', clock)
    mounts = Mock(side_effect=ValueError('Missing tag mounts for base_link, f1_fingertip'))
    monkeypatch.setattr(visual_view, 'load_tag_mounts', mounts)
    history = TimestampedFeedbackHistory()
    hand._controller.comm = Mock(feedback_history=history)
    camera = Mock(spec=VisualCamera)
    camera.snapshot.return_value = (True, True, '', True, (17, 42))
    camera.begin_recording.return_value = 1
    camera.preview_jitter.return_value = {17: (.12, .31), 42: None}
    camera.frames.return_value = ()
    models = Mock(models={'gray': {}})
    monkeypatch.setattr(visual_view, 'HandScene', lambda *_: models)
    refresh = visual_view.build(hand, camera, opening_from_url=True)
    refresh(snapshot)
    toolbar = next(e for e in client.elements.values() if 'page-toolbar' in e.classes)
    assert [e.text for e in toolbar.default_slot.children] == [
        'Disconnect Camera', 'Start Recording', 'Stop Recording', 'Solve', 'Save Visual Calibration']
    preview, = (e for e in client.elements.values() if isinstance(e, visual_view.VisualPreview))
    scene, = (e for e in client.elements.values() if isinstance(e, ui.scene))
    summary = next(e for e in client.elements.values() if isinstance(e, ui.label) and e.text.startswith('Use 50 mm AprilTags'))
    notices = summary.parent_slot.parent
    preview_row = scene.parent_slot.parent.parent_slot.parent
    assert preview.parent_slot.parent.parent_slot.parent.parent_slot.parent is preview_row
    siblings = preview_row.parent_slot.children
    assert siblings.index(notices) < siblings.index(preview_row)
    texts = [e.text for e in notices.default_slot.children]
    assert len(texts) == 2
    assert any('Interrupted recordings' in text for text in texts)
    assert any(text.startswith('Use 50 mm AprilTags') for text in texts)
    first_source = preview._props['endpoint']
    assert first_source.startswith('/visual-preview/') and first_source.endswith('.jpg')
    assert not any(isinstance(e, ui.timer) for e in client.elements.values())
    pickers = {e._props['label']: e for e in client.elements.values() if isinstance(e, ui.select)}
    assert list(pickers) == ['Palm', 'Thumb', 'Index', 'Middle', 'Ring', 'Little']
    assert not button(client, 'Start Recording').enabled
    run_ui_action(lambda: pickers['Palm'].set_value(17))
    run_ui_action(lambda: pickers['Thumb'].set_value(17))
    assert pickers['Palm'].value == 17 and pickers['Thumb'].value is None
    run_ui_action(lambda: pickers['Index'].set_value(42))
    assert summary.text == 'Palm: 0.12/0.31    Thumb: --    Index: Lost    Middle: --    Ring: --    Little: --'
    assert any('Jitter (3s RMS)' in text for text in label_texts(client))
    camera.snapshot.return_value = (True, False, '', True, (17, 42))
    refresh(snapshot)
    assert not button(client, 'Start Recording').enabled
    assert any('No usable D435 backend timestamps' in text for text in label_texts(client))
    assert preview._props['endpoint'] == first_source
    camera.snapshot.return_value = (True, True, '', True, (17, 42))
    refresh(snapshot)
    assert button(client, 'Start Recording').enabled
    assert not (tmp_path / 'visual_calibration').exists()
    click_async(button(client, 'Start Recording'))
    assert button(client, 'Stop Recording').enabled and not pickers['Palm'].enabled
    recording, = (tmp_path / 'visual_calibration').glob('visual_*.jsonl')
    assert not any('Raw samples:' in text or str(recording) in text for text in label_texts(client))
    assert summary.text == 'Palm ID: 17    Index: 0'
    for ms, raw in [(10, 1010), (30, 1030)]:
        history.record('encoder_raw', ms, (raw,) * 21, (1 << 21) - 1, 100 + ms / 1000)
    poses = {17: np.eye(4), 42: np.eye(4)}
    poses[42][:3, 3] = (.04, .02, .06)
    camera.frames.return_value = (VisualFrame(2, None, poses), VisualFrame(3, 100.02, poses))
    if interrupted:
        refresh(snapshot)  # A periodic capture writes before any Stop or Solve.
    else:
        click(button(client, 'Stop Recording'))
    assert summary.text == ('Palm ID: 17    Index: 1' if interrupted else 'Index: 1')
    assert camera.begin_recording.call_args.args[1] == 17
    assert tuple(camera.begin_recording.call_args.args[2]) == (42,)
    saved_samples = recording.read_text(encoding='utf-8')
    meta, row = map(json.loads, saved_samples.splitlines())
    assert meta['tip_tag_ids'] == {'Index': 42}
    assert meta['manual_min_raw'][12:16] == [1000] * 4
    assert row['t_s'] == 100.02 and row['finger'] == 'Index'
    assert row['signed_counts'] == pytest.approx([20.] * 4)
    np.testing.assert_allclose(row['palm_T_tip'], poses[42])
    if interrupted:
        refresh(None)
        assert preview._props['endpoint'] == ''
        camera.stop.assert_called_once()
        assert recording.read_text(encoding='utf-8') == saved_samples
    camera.end_recording.assert_called_once()
    if interrupted:
        return

    async def fit(fn, rows, mappings, *, mounts):
        assert fn is visual_view.solve_visual and list(rows) == [3]
        assert mounts is tag_poses
        assert rows[3][0][0] == pytest.approx([20.] * 4)
        return dict(k=[m['k'] for m in mappings], b=[m['b'] + 2 for m in mappings], origins={},
                    metrics={3: dict(samples=1, holdout=0, before=[2., 1.], after=[.4, .3])})

    monkeypatch.setattr(visual_view.run, 'cpu_bound', fit)
    models.add_model.assert_not_called()
    assert not button(client, 'Solve').enabled
    assert not button(client, 'Save Visual Calibration').enabled
    assert any('base_link, f1_fingertip' in text for text in label_texts(client))
    mounts.assert_called_once_with({3})
    tag_poses = {'base_link': np.eye(4), 'f1_fingertip': np.eye(4)}
    mounts.side_effect = None
    mounts.return_value = tag_poses
    clock.return_value += 2
    refresh(snapshot)
    assert button(client, 'Solve').enabled
    click_async(button(client, 'Solve'))
    models.add_model.assert_called_once_with('fitted', '#93c5fd', .55)
    assert button(client, 'Save Visual Calibration').enabled
    gray, fitted = [call.args[1] for call in models.apply.call_args_list[-2:]]
    assert fitted[12] - gray[12] == pytest.approx(2.)
    assert gray[16] is fitted[16] is None
    assert 'Index (no holdout, 0 removed) 2.00/1.00 → 0.40/0.30' in summary.text
    saver = Mock()
    monkeypatch.setattr(visual_view, 'save_contact', saver)
    mounts.side_effect = ValueError('Missing tag mounts for base_link')
    click(button(client, 'Save Visual Calibration'))
    saver.assert_not_called()
    assert not button(client, 'Save Visual Calibration').enabled
    mounts.side_effect = None
    clock.return_value += 2
    refresh(snapshot)
    assert button(client, 'Save Visual Calibration').enabled
    click(button(client, 'Save Visual Calibration'))
    assert saver.call_args.kwargs['device_id'] == '1234567812345678'
    refresh(None)
    camera.stop.assert_called_once()


def test_visual_rerecord_keeps_other_fingers_and_recovers_empty_or_interrupted_take(page, monkeypatch, tmp_path):
    tag_poses = {link: np.eye(4) for link in ('base_link', 'f3_fingertip', 'f1_fingertip')}
    monkeypatch.setattr(visual_view, 'load_tag_mounts', lambda _: tag_poses.copy())
    clock = Mock(return_value=1.)
    monkeypatch.setattr(visual_view, 'monotonic', clock)
    hand, client = page
    snapshot = idle_snapshot(hand)
    state = hand.get_state_snapshot()
    state.product_fingerprint = {'device_id': '1234567812345678'}
    state.manual_reference_valid_bitmap = (1 << 21) - 1
    state.manual_reference_min_raw = [1000] * 21
    state.manual_reference_max_raw = [5000] * 21
    monkeypatch.setattr(hand, 'get_state_snapshot', lambda: state)
    monkeypatch.setattr(hand, 'application_snapshot', lambda **_: snapshot)
    monkeypatch.setattr(hand, 'read_contact_feedback', lambda *_: ((hand, 0), ()))
    monkeypatch.setattr(visual_view, 'LOG_DIR', tmp_path)
    monkeypatch.setattr(visual_view, 'HandScene', lambda *_: Mock(models={}))
    camera = Mock(spec=VisualCamera)
    camera.snapshot.return_value = (True, True, '', True, (1, 2, 5))
    camera.preview_jitter.return_value = {}
    camera.frames.return_value = ()
    camera.begin_recording.return_value = 0
    takes = []
    def observe(take, *_):
        if take not in takes:
            takes.append(take)
    monkeypatch.setattr(visual_view.VisualRecording, 'observe', observe)
    refresh = visual_view.build(hand, camera)
    refresh(snapshot)
    assert not any(isinstance(e, ui.dialog) for e in client.elements.values())
    pickers = {e._props['label']: e for e in client.elements.values() if isinstance(e, ui.select)}
    for name, tag in [('Palm', 1), ('Ring', 2), ('Index', 5)]:
        run_ui_action(lambda: pickers[name].set_value(tag))
    calls = []
    async def fit(fn, rows, mappings, *, mounts):
        assert mounts.keys() == tag_poses.keys()
        calls.append(set(rows))
        js = [j for i in rows for j in visual_view.FINGER_JOINTS[i]]
        return dict(joints=js, names=list(map(str, range(21))), k=[1]*21, b=[len(calls)]*21,
                    params=[[len(calls)]]*21, origins={str(j): len(calls) for j in js},
                    metrics={i: dict(holdout=1, before=[5., 4.], after=[2., 3.]) for i in rows})
    monkeypatch.setattr(visual_view.run, 'cpu_bound', fit)
    saver = Mock()
    monkeypatch.setattr(visual_view, 'save_contact', saver)
    save = button(client, 'Save Visual Calibration')
    solve = button(client, 'Solve')
    click_async(button(client, 'Start Recording'))
    for rows in takes[-1].samples.values():
        rows.append(([0]*4, np.eye(4)))
    click(button(client, 'Stop Recording'))
    click_async(solve)
    assert save.enabled and not solve.enabled
    ring = [e for e in client.elements.values() if isinstance(e, ui.button) and e.text == 'Re-record'][3]
    camera.snapshot.return_value = (True, True, '', True, (1, 2))
    refresh(snapshot)
    assert not button(client, 'Start Recording').enabled and ring.enabled
    click(ring)
    assert ring.text == 'Stop Recording' and tuple(camera.begin_recording.call_args.args[2]) == (2,)
    click(ring)
    assert save.enabled and not solve.enabled
    click(ring)
    takes[-1].samples[1].append(([42]*4, np.eye(4)))
    refresh(None)
    refresh(snapshot)
    assert save.enabled and not solve.enabled
    click(ring)
    takes[-1].samples[1].append(([100]*4, np.eye(4)))
    click(ring)
    assert not save.enabled and solve.enabled
    click_async(solve)
    assert calls == [{1, 3}, {1}]
    click(save)
    result = saver.call_args.args[1]
    assert result['joints'] == [4, 5, 6, 7, 12, 13, 14, 15]
    assert result['b'][4] == 2 and result['b'][12] == 1
    assert result['origins']['4'] == 2 and result['origins']['12'] == 1

    # Editing the measured coordinates, not moving the tags, needs no new take.
    tag_poses['f1_fingertip'] = np.eye(4)
    tag_poses['f1_fingertip'][0, 3] = .002
    clock.return_value += 2
    refresh(snapshot)
    assert solve.enabled and not save.enabled
    click_async(solve)
    assert calls[-1] == {3} and save.enabled

    # A palm edit between refresh and Save must block the write and refit both.
    tag_poses['base_link'] = np.eye(4)
    tag_poses['base_link'][1, 3] = .001
    click(save)
    saver.assert_called_once()
    assert solve.enabled and not save.enabled
    click_async(solve)
    assert calls[-1] == {1, 3}
    click(save)
    assert saver.call_count == 2
    assert saver.call_args.args[1]['b'][4] == saver.call_args.args[1]['b'][12] == 4
    assert len(list((tmp_path / 'visual_calibration').glob('*.jsonl'))) == 4


def test_visual_motion_coverage_maps_thumb_cmc_and_rejects_spike():
    mappings = visual_view.initial_mappings([0]*21, [4000]*21)
    rows = [([i, 0, 0, 0, 2*i], None) for i in range(1001)]
    rows.append(([0, 0, 0, 0, 16000], None))
    coverage = visual_view._coverage(4, rows, mappings)
    assert coverage[16][1] == pytest.approx(.245, abs=.002)
    assert coverage[20][1] == pytest.approx(.49, abs=.002)
    assert coverage[19][0] == 0


def test_contact_retake_replaces_only_selected_pairs_after_stop(page, monkeypatch, tmp_path):
    hand, client = page
    monkeypatch.setattr(contact_view, 'LOG_DIR', tmp_path)
    snapshot = _contact_snapshot(hand)
    snapshot['connections']['s3']['connected'] = True
    hand.tactile_comm = Mock(feedback_history=TimestampedFeedbackHistory())
    refresh = contact_view.build(hand, Mock())
    _contact_stream(hand, refresh, snapshot)
    queue = []

    def observe(capture, *_):
        slides = queue[:]
        queue.clear()
        return slides

    monkeypatch.setattr(contact_view.DualContactCapture, 'observe', observe)
    raw = (1500,) * 21
    slide = [(raw, np.zeros((2, 3))), (raw, None)]
    queue.extend([((3, 12), slide), ((0, 9), slide)])
    click(button(client, 'Start recording'))
    click(button(client, 'Stop recording'))
    assert recorded_counts(client) == [2, 2, 0, 2, 2]
    ring = contact_cells(client, 'Ring')[-1]
    click(ring)
    assert ring.text == 'Stop Recording'
    click(ring)
    assert recorded_counts(client) == [2, 2, 0, 2, 2]
    queue.append(((3, 6), slide))
    click(ring)
    refresh(None)
    refresh(snapshot)
    assert recorded_counts(client) == [2, 2, 0, 2, 2]
    queue.append(((3, 6), slide))
    click(ring)
    click(ring)
    assert recorded_counts(client) == [0, 2, 2, 2, 2]
    assert ring.text == 'Re-record'
    fitted = []

    async def solve(fn, events, mappings):
        fitted.extend(events)
        return None

    monkeypatch.setattr(contact_view.run, 'cpu_bound', solve)
    click_async(button(client, 'Solve'))
    assert [(e['traj'], e['pair']) for e in fitted if e['y']] == [(1, (0, 9)), (2, (3, 6))]
