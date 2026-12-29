"""Each page keeps its own display transform and calibration source after a hand switch."""
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from nicegui import Client, ui

from desktop.core import contact_calibration
from desktop.ui.web import contact_calibration as contact_view, hand, visual_calibration
from desktop.ui.web.hand_scene import CAMERA
from test_native_pages import button, click, click_async, run_ui_action


@pytest.fixture
def client():
    page = Client(ui.page('/test-hand-side'))
    with page:
        yield page
    page.delete()


def test_hand_switch_mirrors_only_display_roots_and_camera(client, tmp_path, monkeypatch):
    store = Mock()
    store.return_value.load.return_value = {}
    monkeypatch.setattr(contact_calibration, 'CalibrationSnapshotStore', store)
    right = SimpleNamespace(hand_side='right', calibration_snapshot_path=tmp_path / 'right.json')
    left = SimpleNamespace(calibration_snapshot_path=tmp_path / 'left.json')  # Legacy fake.
    refresh = hand.build(right)
    contact_view.build(right, Mock())
    visual_calibration.build(right, Mock())
    reset = button(client, 'Reset view')
    hand.build(left)
    scenes = [e for e in client.elements.values() if isinstance(e, ui.scene)]
    for scene, sign, count in zip(scenes, (-1, -1, -1, 1), (2, 2, 1, 2), strict=True):
        [e.handler for e in scene._event_listeners.values() if e.type == 'init'][-1]()
        roots = [obj for obj in scene.objects.values() if obj.parent.id == 'scene']
        assert [(root.sx, root.sy, root.sz) for root in roots] == [(1, sign, 1)] * count
        assert scene.camera.y == sign * CAMERA['y']
        assert scene.camera.look_at_y == sign * CAMERA['look_at_y']
    scenes[0].move_camera(y=0, look_at_y=0)
    click(reset)
    assert scenes[0].camera.y == -CAMERA['y']
    assert scenes[0].camera.look_at_y == -CAMERA['look_at_y']
    refresh({'joints': [{} for _ in range(21)]})
    assert store.call_args_list == [call(right.calibration_snapshot_path),
                                    call(left.calibration_snapshot_path),
                                    call(right.calibration_snapshot_path)]


def test_old_contact_page_cannot_clear_calibration(client, tmp_path, monkeypatch):
    backend = SimpleNamespace(calibration_snapshot_path=tmp_path / 'test.json')
    clear = Mock()
    monkeypatch.setattr(contact_view, 'clear_contact', clear)
    contact_view.build(backend, Mock())
    clear_button = button(client, 'Clear Optional Calibration')
    click(clear_button)
    backend.application_closed = True
    click(clear_button)
    clear.assert_called_once_with(backend.calibration_snapshot_path)


def test_old_visual_page_releases_recording_and_cannot_reopen_camera(client, tmp_path, monkeypatch):
    monkeypatch.setattr(visual_calibration, 'LOG_DIR', tmp_path)
    snapshot = dict(communication='Online', control_mode='IDLE', busy=False)
    state = SimpleNamespace(product_fingerprint={'device_id': 'test'}, manual_reference_valid_bitmap=(1 << 21) - 1,
                            manual_reference_min_raw=[1000] * 21, manual_reference_max_raw=[5000] * 21)
    backend = SimpleNamespace(hand_side='right', calibration_snapshot_path=tmp_path / 'right.json',
                              application_snapshot=lambda **_: snapshot, get_state_snapshot=lambda: state,
                              read_contact_feedback=lambda *_: ((state, 0), ()))
    camera = Mock()
    camera.snapshot.return_value = (True, True, '', True, (1, 2))
    camera.preview_jitter.return_value = {}
    camera.begin_recording.return_value = 0
    camera.frames.return_value = ()
    refresh = visual_calibration.build(backend, camera)
    refresh(snapshot)
    tags = {e._props['label']: e for e in client.elements.values() if isinstance(e, ui.select)}
    run_ui_action(lambda: (tags['Palm'].set_value(1), tags['Index'].set_value(2)))
    click_async(button(client, 'Start Recording'))
    owner = camera.begin_recording.call_args.args[0]
    assert list((tmp_path / 'right' / 'visual_calibration').glob('*.jsonl'))
    backend.application_closed = True
    refresh(snapshot)
    camera.end_recording.assert_called_once_with(owner)
    camera.stop.assert_called_once_with(owner)
    camera.snapshot.return_value = (False, False, '', False, ())
    click(button(client, 'Disconnect Camera'))  # Late event from the old page.
    camera.start.assert_not_called()
