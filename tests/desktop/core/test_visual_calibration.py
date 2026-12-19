from queue import Queue, Empty
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from desktop.paths import DEFAULT_URDF_PATH
from desktop.core import contact_calibration as contact, visual_camera
from desktop.core.communication.feedback_history import FeedbackFrame
from desktop.core.kinematics import Kinematics
from desktop.core.visual_calibration import VisualRecording, solve_visual, tag_predictions
from desktop.core.visual_camera import CORNERS, VisualFrame, _pair_time, stereo_pose


def _rig(right_rotation=(0., 0., 0.)):
    k = np.array([[650., 0., 424.], [0., 650., 240.], [0., 0., 1.]])
    extr = np.eye(4)
    extr[:3, :3] = cv2.Rodrigues(np.asarray(right_rotation))[0]
    extr[0, 3] = -.05
    return (k, np.zeros(5)), (k, np.zeros(5)), extr


def _project(camera, T):
    return cv2.projectPoints(CORNERS, cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], *camera)[0].reshape(4, 2)


def test_stereo_pose_uses_both_cameras_and_known_square():
    rig = _rig((.01, -.02, .008))
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.array([3.03, .16, .08]))[0]
    T[:3, 3] = (.035, .025, .47)
    left, right = _project(rig[0], T), _project(rig[1], rig[2] @ T)
    right[0] += (.12, -.25)
    observed = stereo_pose(left, right, rig)
    np.testing.assert_allclose(observed[:3, 3], T[:3, 3], atol=.0006)
    assert np.linalg.norm(cv2.Rodrigues(T[:3, :3].T @ observed[:3, :3])[0]) < .02
    right[0] += (0, 28)
    assert stereo_pose(left, right, rig) is None


def _images(tag=17, bit_errors=0):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    markers = [cv2.aruco.generateImageMarker(dictionary, tag_id, 128) for tag_id in (tag, 42)]
    for row, col in ((2, 2), (3, 4))[:bit_errors]:
        cell = markers[0][row * 16:(row + 1) * 16, col * 16:(col + 1) * 16]
        cell[:] = 255 - cell
    source = np.float32([[0, 0], [127, 0], [127, 127], [0, 127]])
    rig = _rig()
    identity = np.eye(4)
    frames = []
    for camera, extrinsic in ((rig[0], identity), (rig[1], rig[2])):
        T = np.diag([1., -1., -1., 1.])
        projected = []
        for marker, x in zip(markers, (0., .13)):
            T[:3, 3] = (x, 0, .43)
            H = cv2.getPerspectiveTransform(source, _project(camera, extrinsic @ T).astype(np.float32))
            projected.append(cv2.warpPerspective(marker, H, visual_camera.SIZE, borderValue=255))
        frames.append(np.minimum(*projected))
    return *frames, rig, visual_camera._tag_detector()


def test_preview_marks_ids_and_stereo_uses_only_unique_pairs():
    left, right, rig, detector = _images()
    jpeg, ids, corners = visual_camera._left_preview(left, detector)
    preview = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    width = visual_camera.PREVIEW_WIDTH
    assert preview.shape[:2] == (round(left.shape[0] * width / left.shape[1]), width)
    assert np.any(preview[:, :, 0] != preview[:, :, 1])
    selected = {17, 42}
    assert set(ids) == selected
    hits = visual_camera._unique_corners(corners, ids, selected)
    poses = visual_camera._stereo_poses(hits, right, rig, detector, 17)
    assert set(poses) == selected
    # Preview can track a single tag, but still requires both eyes.
    tip = {42: hits[42]}
    assert set(visual_camera._stereo_poses(tip, right, rig, detector, None)) == {42}
    assert visual_camera._stereo_poses(tip, np.full_like(right, 255), rig, detector, None) == {}
    assert visual_camera._stereo_poses(tip, right, rig, detector, 17) == {}
    np.testing.assert_allclose(poses[17][:3, 3], [0, 0, .43], atol=.004)
    assert visual_camera._stereo_poses(hits, np.full_like(right, 255), rig, detector, 17) == {}
    assert set(visual_camera._unique_corners((*corners, corners[0]), (*ids, ids[0]), selected)) == selected - {ids[0]}


@pytest.mark.parametrize('background', [0, 255])
def test_green_id_and_outline_on_scaled_preview(monkeypatch, background):
    corners = np.float32([[[320, 140], [528, 140], [528, 340], [320, 340]]])
    monkeypatch.setattr(visual_camera, '_detect', lambda *_: ([corners], (42,)))
    jpeg, *_ = visual_camera._left_preview(np.full((480, 848), background, np.uint8), None)
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    b, g, r = cv2.split(image[125:165, 220:292])
    assert np.count_nonzero((g > 180) & (b < 100) & (r < 100)) > 50
    assert np.count_nonzero((g < 60) & (b < 60) & (r < 60)) > 50


def test_jitter_rms_wraparound_and_independent_loss():
    a, b = np.eye(4), np.eye(4)
    b[:3, 3] = [.006, .008, 0.]
    for pose, angle in [(a, 179.), (b, -179.)]:
        pose[:3, :3] = cv2.Rodrigues(np.array([0., 0., np.deg2rad(angle)]))[0]
    assert visual_camera._pose_rms([a, b]) == pytest.approx((5., 1.))
    histories = [visual_camera._Jitter(0.) for _ in range(6)]
    for i in range(25):
        for history in histories:
            history.add(i / 8, b if i == 0 else a)
    assert histories[0].window(2.9) == ()
    assert len(histories[0].window(3.)) == 25
    for history in histories[1:]:
        history.add(3.25, a)
        assert visual_camera._pose_rms(history.window(3.5)) == pytest.approx((0., 0.), abs=2e-6)
    assert histories[0].window(3.5) is None
    histories[0].add(3.6, a)
    assert histories[0].window(3.6) == ()


@pytest.mark.parametrize('bit_errors', [0, 1, 2])
def test_palm_tag_corrects_at_most_one_bit(bit_errors):
    left, right, rig, detector = _images(tag=0, bit_errors=bit_errors)
    _, ids, corners = visual_camera._left_preview(left, detector)
    expected = {0, 42} if bit_errors < 2 else {42}
    assert set(ids) == expected
    hits = visual_camera._unique_corners(corners, ids, {0, 42})
    poses = visual_camera._stereo_poses(hits, right, rig, detector, 0)
    assert set(poses) == (expected if bit_errors < 2 else set())
    if poses:
        np.testing.assert_allclose(poses[0][:3, 3], [0, 0, .43], atol=.004)


def test_camera_pairs_backend_timestamps_on_host_epoch():
    key = 'backend_timestamp'
    epoch = 1_796_655_850_000

    def frame(stamp):
        return SimpleNamespace(supports_frame_metadata=lambda field: field == key and stamp is not None,
                               get_frame_metadata=lambda _: stamp)

    left = frame(epoch)
    now = epoch / 1000 + 0.02
    assert _pair_time(left, frame(epoch + 12), key, now) == (2 * epoch + 12) / 2000
    assert _pair_time(left, frame(epoch + 13), key, now) is None
    assert _pair_time(left, None, key, now) is None
    assert _pair_time(left, frame(None), key, now) is None
    assert _pair_time(frame(epoch * 1000), frame(epoch * 1000), key, now) is None
    assert _pair_time(left, left, key, now + 1) is None

    def unreadable(_):
        raise RuntimeError('metadata unavailable')

    broken = frame(epoch)
    broken.get_frame_metadata = unreadable
    assert _pair_time(left, broken, key, now) is None


def test_single_camera_owner_and_preview_without_timestamp(monkeypatch):
    left, _, rig, _ = _images()
    closed, ready = threading.Event(), threading.Event()

    def frames(stop):
        try:
            yield left, None, rig, None
            ready.set()
            stop.wait(3)
        finally:
            closed.set()

    monkeypatch.setattr(visual_camera, '_real_frames', frames)
    camera = visual_camera.VisualCamera()
    owner, other = 'test-preview', 'different-preview'
    try:
        assert camera.start(owner)
        assert ready.wait(2)
        camera.stop(other)
        assert not camera.start(other)
        assert camera.snapshot(owner) == (True, False, '', True, (17, 42))
        assert camera.preview_frame(owner)[1]
        assert camera.preview_frame(other) is None
        assert camera.begin_recording(owner, 17, [42]) is None
        assert camera.frames(owner, 0) == ()
        camera.stop(owner)
        assert camera.preview_frame(owner) is None
    finally:
        camera.close()
    assert closed.is_set() and not camera.snapshot(owner)[0]


@pytest.mark.parametrize('restart', [False, True, 'preview'])
def test_recording_uses_latest_owned_pair_without_blocking_preview(monkeypatch, restart):
    inputs, consumed = Queue(), Queue()
    entered, release = threading.Event(), threading.Event()
    fits = []

    def frames(stop):
        right = np.empty((1, 1), np.uint8)
        while not stop.is_set():
            try:
                n = inputs.get(timeout=.05)
            except Empty:
                continue
            right.fill(n)
            yield n, right, None, float(n)
            consumed.put(n)

    def fit(left, right, _rig, _detector, palm):
        if not fits:
            entered.set()
            assert release.wait(3)
        fits.append((palm, left, int(right[0, 0])))
        return dict.fromkeys(left, np.eye(4))

    monkeypatch.setattr(visual_camera, '_real_frames', frames)
    monkeypatch.setattr(visual_camera, '_left_preview', lambda n, _: (bytes([n]), (17, 42, 99), (n, n, n)))
    monkeypatch.setattr(visual_camera, '_stereo_poses', fit)
    camera = visual_camera.VisualCamera()
    owner = 'preview-owner'

    def send(n):
        inputs.put(n)
        assert consumed.get(timeout=2) == n
        assert camera.preview_frame(owner) == (n, bytes([n]))

    try:
        assert camera.start(owner)
        send(1)
        assert not fits and not camera.frames(owner, 0)
        if restart == 'preview':
            assert camera.preview_jitter(owner, [42]) == {}
        else:
            assert camera.begin_recording(owner, 17, [42]) == 1
        send(2)
        assert entered.wait(2)
        send(3)
        send(4)
        assert not fits and not camera.frames(owner, 0)
        if restart:
            if restart != 'preview':
                camera.end_recording(owner)
            assert camera.begin_recording(owner, 17, [99]) == 4
            send(5)
        release.set()
        expected = [5] if restart else [2, 4]
        until = time.monotonic() + 2
        while len(camera.frames(owner, 0)) < len(expected) and time.monotonic() < until:
            time.sleep(.005)
        rows = camera.frames(owner, 0)
        assert [(f.sequence, f.stamp) for f in rows] == [(n, float(n)) for n in expected]
        assert fits == [(None, {42: 2}, 2) if restart == 'preview' else (17, {17: 2, 42: 2}, 2),
                        (17, {17: 5, 99: 5}, 5) if restart else (17, {17: 4, 42: 4}, 4)]
        assert camera.frames('another-tab', 0) == ()
        camera.end_recording(owner)
        send(6 if restart else 5)
        assert camera.frames(owner, rows[-1].sequence) == ()
    finally:
        release.set()
        camera.close()
    try:
        assert camera.start('reconnected')
        assert camera.preview_frame(owner) is None and camera.frames('reconnected', 0) == ()
        assert camera.preview_frame('reconnected') == (0, b'')
    finally:
        camera.close()


def _encoder(stamp, raw, arrival, mask=(1 << 21) - 1):
    return FeedbackFrame('encoder_raw', stamp, (raw,) * 21, mask, arrival, stamp)


def test_visual_recording_matches_frame_time_and_handles_wrap_and_occlusion(tmp_path):
    import json

    path = tmp_path / 'recordings' / 'samples.jsonl'
    capture = VisualRecording(17, {3: 42, 4: 32}, ((16370,) * 21, (1000,) * 21), 99.99, path=path)
    palm, tip = np.eye(4), np.eye(4)
    palm[:3, :3] = cv2.Rodrigues(np.array([.2, -.1, .3]))[0]
    palm[:3, 3], tip[:3, 3] = (.02, .03, .5), (.04, .05, .6)
    frame = VisualFrame(7, 100.010, {17: palm, 42: tip})
    capture.observe([_encoder(0xfffffff8, 16380, 100.)], [frame, frame])
    assert capture.samples == {3: [], 4: []}
    assert len(path.read_text(encoding='utf-8').splitlines()) == 1
    capture.observe([_encoder(12, 6, 100.024)], [])
    [(counts, transform, stamp, seq)] = capture.samples[3]
    assert (stamp, seq) == (100.010, 7)
    assert counts == pytest.approx([15.] * 4)
    np.testing.assert_allclose(transform, np.linalg.inv(palm) @ tip)
    assert not capture.samples[4]
    meta, row = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
    assert meta['schema'] == 'mmhand.visual.recording.v1'
    assert meta['palm_tag_id'] == 17 and meta['tip_tag_ids'] == {'Index': 42, 'Thumb': 32}
    assert meta['joint_indices']['Index'] == [12, 13, 14, 15]
    assert meta['manual_min_raw'] == [16370] * 21
    assert meta['manual_max_raw'] == [1000] * 21
    assert row == dict(frame_sequence=7, finger='Index', t_s=100.010,
                       signed_counts=counts, palm_T_tip=transform.tolist())


def test_visual_recording_drops_bad_timing_or_feedback_per_finger():
    capture = VisualRecording(17, {3: 42, 4: 32}, ((0,) * 21, (5000,) * 21), 99.9)
    poses = dict.fromkeys((17, 42, 32), np.eye(4))
    capture.observe([_encoder(0, 50, 100.), _encoder(40, 60, 100.04)],
                    [VisualFrame(1, 100.02, poses), VisualFrame(2, None, poses)])
    assert all(not rows for rows in capture.samples.values())
    capture.observe([_encoder(50, 90, 100.05, mask=(1 << 16) - 1)], [VisualFrame(3, 100.045, poses)])
    assert len(capture.samples[3]) == 1 and not capture.samples[4]
    with pytest.raises(ValueError, match='Encoder clock reset'):
        capture.observe([_encoder(8, 90, 100.06)], [])


def test_new_urdf_requires_explicit_tag_mounts_for_the_selected_fingers(tmp_path):
    from desktop.core.visual_calibration import load_tag_mounts
    import json

    path = tmp_path / 'mounts.json'
    path.write_text('{"base_link": null}', encoding='utf8')
    with pytest.raises(ValueError, match='base_link'):
        load_tag_mounts([3], path)
    palm = dict(xyz_m=[0, 0, 0], rpy_rad=[0, 0, 0])
    tip = dict(xyz_m=[.01, .02, .03], rpy_rad=[0, 0, .5])
    path.write_text(json.dumps(dict(base_link=palm, f1_fingertip=tip)), encoding='utf8')
    mounts = load_tag_mounts([3], path)
    assert set(mounts) == {'base_link', 'f1_fingertip'}
    np.testing.assert_allclose(mounts['f1_fingertip'][:3, 3], tip['xyz_m'])
    with pytest.raises(ValueError, match='thumb_fingertip'):
        load_tag_mounts([3, 4], path)
    tip['xyz_m'] = [1, 2, float('nan')]
    path.write_text(json.dumps(dict(base_link=palm, f1_fingertip=tip)), encoding='utf8')
    with pytest.raises(ValueError, match='f1_fingertip'):
        load_tag_mounts([3], path)


def test_visual_fit_is_projected_and_improves_independent_end_of_trajectory():
    model = Kinematics(DEFAULT_URDF_PATH)
    mappings = contact.initial_mappings()
    base = contact._geometry_from_mappings(mappings)
    truth = base.copy()
    joints = list(contact.FINGER_JOINTS[3])
    truth[joints[0], 5] *= 1.2
    truth[joints[1], 6] += 8
    truth[joints[-1], :3] = (.006, -.004, .001)
    truth[joints[0], 3] = .11
    counts = np.random.default_rng(401).uniform(800., 2300., (40, 21))
    mounts = {'base_link': np.eye(4), 'f1_fingertip': np.eye(4)}
    mounts['f1_fingertip'][:3, 3] = [.04, .002, .003]
    poses = tag_predictions(model, truth, counts, 3, mounts)
    result = solve_visual({3: list(zip(counts[:, joints], poses)), 4: []}, mappings, mounts=mounts)
    assert result['joints'] == joints
    # The synthetic 7.28 mm translation lies outside the 5 mm ball.
    assert result['k'][joints[0]] / base[joints[0], 5] == pytest.approx(1.2, abs=.015)
    assert result['k'][0] == result['base_k'][0] and model.names[0] not in result['origins']
    metrics = result['metrics'][3]
    params = np.asarray(result['params'])
    assert np.linalg.norm(params[:, :3], axis=1).max() <= .005000001
    assert np.rad2deg(np.linalg.norm(params[:, 3:5], axis=1)).max() <= 8.000001
    assert metrics['holdout'] == 8
    assert metrics['after'][0] < metrics['before'][0] * .05
    assert metrics['after'][1] < metrics['before'][1] * .05


def test_visual_cleaning_rejects_shared_frame_and_single_jump_without_touching_holdout():
    base = contact._geometry_from_mappings(contact.initial_mappings())
    samples = {}
    for i in range(3):
        rows = []
        for j in range(20):
            pose = np.eye(4)
            if (j == 7 and i < 2) or j == 18:
                pose[0, 3] = .025
            if j == 12 and i == 0:
                pose[1, 3] = .012
            rows.append(([1000]*4, pose, j*.05, j))
        samples[i] = rows
    from desktop.core.visual_calibration import _training_rows
    for i, _, _, target, train, split in _training_rows(samples, base, .2):
        assert split == 16 and target[18, 0, 3] == .025
        assert set(range(split)) - set(train) == ({7, 12} if i == 0 else {7})


def test_visual_zero_packet_is_rejected_before_interpolation():
    take = VisualRecording(17, {3: 42, 4: 32}, ((1000,) * 21, (5000,) * 21), 99.)
    bad = _encoder(0, 1150, 100.)
    from dataclasses import replace
    bad = replace(bad, values=(1150,)*12 + (0,)*4 + (1150,)*5)
    take.observe([bad, _encoder(20, 1200, 100.02)],
                 [VisualFrame(1, 100.01, dict.fromkeys((17, 42, 32), np.eye(4)))])
    assert not take.samples[3] and len(take.samples[4]) == 1
