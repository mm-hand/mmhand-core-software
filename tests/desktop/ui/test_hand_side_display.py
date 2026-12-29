"""Each page keeps its own native hand model and calibration source after a switch."""
from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest
from nicegui import Client, ui

from desktop.core import contact_calibration
from desktop.core.kinematics import JOINT_NAMES
from desktop.paths import DEFAULT_URDF_PATH, hand_urdf_path
from desktop.ui.web import contact_calibration as contact_view, hand, visual_calibration
from desktop.ui.web.hand_scene import CAMERA, HandScene
from test_native_pages import button, click, click_async, run_ui_action


@pytest.fixture
def client():
    page = Client(ui.page('/test-hand-side'))
    with page:
        yield page
    page.delete()


def test_native_right_hand_drives_each_joint_in_logical_order(client):
    assert hand_urdf_path('left') == DEFAULT_URDF_PATH
    right = hand_urdf_path('right')
    assert right.name == 'assembly_mmhand_right.urdf'
    view = HandScene(ui.scene(), 'right')
    view.add_model('pose', '#808080', 1)
    model = view.models['pose']
    origins = model['origin_groups']
    assert origins['f1_aa'][1][1] == pytest.approx(0.066849704)
    assert origins['f4_aa'][1][1] == pytest.approx(-0.002629372)
    assert len(model['motors']) == 21
    view.apply('pose', range(1, 22))
    for index, axis, rotation in model['motors']:
        assert rotation.parent is origins[JOINT_NAMES[index]][0]
        assert np.trace(rotation.R) == pytest.approx(1 + 2 * np.cos(np.radians(index + 1)))
        if index == 20:
            assert axis == (0, 0, -1)


def test_hand_switch_uses_independent_meshes_and_camera(client, tmp_path, monkeypatch):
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
    right_pose = (0.067699704 - CAMERA['y'], 0.067699704 - CAMERA['look_at_y'])
    for scene, side, count in zip(scenes, ('right', 'right', 'right', 'left'), (2, 2, 1, 2), strict=True):
        [e.handler for e in scene._event_listeners.values() if e.type == 'init'][-1]()
        roots = [obj for obj in scene.objects.values() if obj.parent.id == 'scene']
        assert [(root.sx, root.sy, root.sz) for root in roots] == [(1, 1, 1)] * count
        urls = {obj.args[0] for obj in scene.objects.values() if isinstance(obj, ui.scene.stl)}
        meshes = hand_urdf_path(side).parent.parent / 'meshes'
        assert len(urls) == 22
        assert urls == {f'/hand-meshes/{side}/{path.name}' for path in meshes.glob('*.stl')}
        pose = right_pose if side == 'right' else (CAMERA['y'], CAMERA['look_at_y'])
        assert (scene.camera.y, scene.camera.look_at_y) == pytest.approx(pose)
    scenes[0].move_camera(y=0, look_at_y=0)
    click(reset)
    assert (scenes[0].camera.y, scenes[0].camera.look_at_y) == pytest.approx(right_pose)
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
